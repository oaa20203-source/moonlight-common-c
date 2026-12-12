#include "Limelight-internal.h"

#include <stdlib.h>
#include "ControllerSpeakerPcm.h"
#include "ControllerDualSense.h"

static atomic_bool initialized;
static bool needsBatchedScroll;
static int batchedScrollDelta;

static LINKED_BLOCKING_QUEUE packetQueue;
static LINKED_BLOCKING_QUEUE packetHolderFreeList;
static PLT_THREAD inputSendThread;

static float absCurrentPosX;
static float absCurrentPosY;

// Limited by number of bits in activeGamepadMask
#define MAX_GAMEPADS 16

// Accelerometer and gyro
#define MAX_MOTION_EVENTS 2

static uint8_t currentPenButtonState;
static uint8_t currentPenToolType;

#define CLAMP(val, min, max) (((val) < (min)) ? (min) : (((val) > (max)) ? (max) : (val)))

#define MAX_QUEUED_INPUT_PACKETS 150

#define PAYLOAD_SIZE(x) BE32((x)->packet.header.size)
#define PACKET_SIZE(x) (PAYLOAD_SIZE(x) + sizeof(uint32_t))

// Matches Win32 WHEEL_DELTA definition
#define LI_WHEEL_DELTA 120

// If we try to send more than one stylus or mouse motion event
// per millisecond, we'll wait a little bit to try to batch with
// the next one. This batching wait paradoxically _decreases_
// effective input latency by avoiding packet queuing in ENet.
// Mouse movement goes out at most every 400 us (2500 Hz). Movement in between
// is summed into the next packet, so nothing is lost; the cap keeps uplink
// packets (which compete with incoming video for Wi-Fi airtime) bounded.
#define MOUSE_BATCHING_INTERVAL_US 400
// Overridable at launch with DECKVOID_MOUSE_SEND_US (100..10000) for A/B tests
static int mouseBatchingIntervalUs = MOUSE_BATCHING_INTERVAL_US;
// Mouse packets sent so far; the control stream logs the rate
volatile int LiMouseSendPacketCount = 0;
#define PEN_BATCHING_INTERVAL_MS 1

// !ink: button and key events are sent twice (an exact ENet re-send of the
// same command, ~3 ms apart); the host acks and discards the copy.
// Off by default since 2026-12-11 (Omar: "just remove the button presses
// twice"); INK_INPUT_DUPLICATE=1 turns it on.
static int inputDuplicateEnabled = 1;
static uint32_t lastDuplicatedButtons[16];
static uint8_t lastDuplicatedTriggerEdges[16];
static uint32_t inputDuplicateFlag(void) {
    return inputDuplicateEnabled ? ENET_PACKET_FLAG_INK_DUPLICATE : 0;
}

// !ink: relative mouse as running totals (INK_MOUSE_TOTALS_PACKET in Input.h),
// enabled by LiSetInputRunningTotals() when the host lists
// "input_running_totals". Each packet carries the running motion totals and
// the newest 8 button/wheel events, sent unsequenced, so a lost packet never
// holds a later one and the next packet heals it.
static atomic_bool runningTotalsEnabled;
static PLT_MUTEX totalsMutex;
static uint32_t totalsX, totalsY;
static uint16_t totalsPacketSeq, totalsEventSeq;
static INK_MOUSE_EVENT totalsEvents[INK_MOUSE_TOTALS_MAX_EVENTS];
static uint8_t totalsEventCount;
static uint32_t totalsEventGeneration;
static PLT_THREAD totalsResendThread;
static PLT_EVENT totalsResendEvent;
static bool totalsResendThreadStarted;

// Builds the current packet; caller holds totalsMutex
static void buildTotalsPacket(INK_MOUSE_TOTALS_PACKET* packet) {
    memset(packet, 0, sizeof(*packet));
    packet->header.size = BE32(sizeof(*packet) - sizeof(uint32_t));
    packet->header.magic = LE32(INK_MOUSE_TOTALS_MAGIC);
    packet->version = INK_MOUSE_TOTALS_VERSION;
    packet->eventCount = totalsEventCount;
    packet->seq = LE16(totalsPacketSeq);
    totalsPacketSeq++;
    packet->totalX = LE32(totalsX);
    packet->totalY = LE32(totalsY);
    for (int i = 0; i < totalsEventCount; i++) {
        packet->events[i].seq = LE16(totalsEvents[i].seq);
        packet->events[i].type = totalsEvents[i].type;
        packet->events[i].button = totalsEvents[i].button;
        packet->events[i].amount = LE16(totalsEvents[i].amount);
    }
}

static bool sendTotalsPacket(bool moreData) {
    INK_MOUSE_TOTALS_PACKET packet;
    PltLockMutex(&totalsMutex);
    buildTotalsPacket(&packet);
    PltUnlockMutex(&totalsMutex);
    if (sendInputPacketOnControlStream((unsigned char*)&packet, sizeof(packet), CTRL_CHANNEL_MOUSE,
                                       ENET_PACKET_FLAG_UNSEQUENCED, moreData) < 0) {
        Limelog("Input: running-totals packet failed to send\n");
        return false;
    }
    return true;
}

// Re-sends the latest packet at about +4, +16 and +50 ms after the last
// button/wheel event, so a release is not lost when the mouse then stops
static void totalsResendThreadProc(void* context) {
    static const uint32_t gapsMs[] = { 4, 12, 34 };
    (void)context;
    while (!PltIsThreadInterrupted(&totalsResendThread)) {
        PltWaitForEvent(&totalsResendEvent);
        PltClearEvent(&totalsResendEvent);
        if (PltIsThreadInterrupted(&totalsResendThread)) {
            break;
        }
        PltLockMutex(&totalsMutex);
        uint32_t generation = totalsEventGeneration;
        PltUnlockMutex(&totalsMutex);
        for (unsigned i = 0; i < sizeof(gapsMs) / sizeof(gapsMs[0]); i++) {
            PltSleepMs(gapsMs[i]);
            if (PltIsThreadInterrupted(&totalsResendThread)) {
                return;
            }
            PltLockMutex(&totalsMutex);
            bool newer = totalsEventGeneration != generation;
            PltUnlockMutex(&totalsMutex);
            if (newer) {
                break;  // a newer event restarted the schedule (the event is set again)
            }
            if (!atomic_load_explicit(&runningTotalsEnabled, memory_order_relaxed) || !sendTotalsPacket(false)) {
                break;
            }
        }
    }
}

// Adds a button/wheel event and sends the packet at once (any thread)
static int sendTotalsEvent(uint8_t type, uint8_t button, int16_t amount) {
    PltLockMutex(&totalsMutex);
    if (totalsEventCount == INK_MOUSE_TOTALS_MAX_EVENTS) {
        memmove(&totalsEvents[0], &totalsEvents[1], sizeof(totalsEvents[0]) * (INK_MOUSE_TOTALS_MAX_EVENTS - 1));
        totalsEventCount--;
    }
    INK_MOUSE_EVENT* event = &totalsEvents[totalsEventCount++];
    memset(event, 0, sizeof(*event));
    event->seq = totalsEventSeq++;
    event->type = type;
    event->button = button;
    event->amount = amount;
    totalsEventGeneration++;
    PltUnlockMutex(&totalsMutex);

    bool ok = sendTotalsPacket(false);
    PltSetEvent(&totalsResendEvent);
    return ok ? 0 : -1;
}

// !ink: gamepad state as latest-wins (INK_GAMEPAD_STATE_PACKET), enabled by
// LiSetInputGamepadLatest() when the host lists "input_gamepad_latest"
static atomic_bool gamepadLatestEnabled;
static PLT_MUTEX gamepadMutex;
typedef struct {
    INK_GAMEPAD_STATE_PACKET packet;  // latest state, host byte order except header
    uint16_t changeSeq;
    bool valid;
    // Re-send schedule, each controller's own: one that keeps moving must not
    // hold up another's
    uint8_t resendsLeft;
    uint64_t resendAtMs;
} INK_GAMEPAD_SENDER;
static INK_GAMEPAD_SENDER gamepadSenders[MAX_GAMEPADS];
// When each controller's arrival was queued (0 = never). Latest-wins state is
// unsequenced and can overtake the reliable arrival, which makes the host
// create a default Xbox pad; so a controller uses the ordered reliable path
// on its own channel until its arrival has been out for 250 ms.
static _Atomic uint64_t gamepadArrivalUs[MAX_GAMEPADS];
#define GAMEPAD_LATEST_AFTER_ARRIVAL_US 250000
// Re-sends go out about 4, 16 and 50 ms after a controller's last change
static const uint8_t gamepadResendGapsMs[] = { 4, 12, 34 };
#define GAMEPAD_RESENDS (sizeof(gamepadResendGapsMs) / sizeof(gamepadResendGapsMs[0]))
static PLT_THREAD gamepadResendThread;
static PLT_EVENT gamepadResendEvent;
static bool gamepadResendThreadStarted;

// Sends controller n's latest state; caller holds gamepadMutex
static bool sendGamepadStateLocked(uint8_t n) {
    INK_GAMEPAD_SENDER* sender = &gamepadSenders[n];
    INK_GAMEPAD_STATE_PACKET wire = sender->packet;
    wire.activeGamepadMask = LE16(wire.activeGamepadMask);
    wire.seq = LE16(sender->packet.seq);
    sender->packet.seq++;
    wire.buttonFlags = LE32(wire.buttonFlags);
    wire.leftStickX = LE16(wire.leftStickX);
    wire.leftStickY = LE16(wire.leftStickY);
    wire.rightStickX = LE16(wire.rightStickX);
    wire.rightStickY = LE16(wire.rightStickY);
    for (int i = 0; i < wire.changeCount; i++) {
        wire.changes[i].seq = LE16(wire.changes[i].seq);
        wire.changes[i].buttonFlags = LE32(wire.changes[i].buttonFlags);
    }
    if (sendInputPacketOnControlStream((unsigned char*)&wire, sizeof(wire), CTRL_CHANNEL_GAMEPAD_BASE + n,
                                       ENET_PACKET_FLAG_UNSEQUENCED, false) < 0) {
        Limelog("Input: gamepad state packet failed to send\n");
        return false;
    }
    return true;
}

static void gamepadResendThreadProc(void* context) {
    (void)context;
    while (!PltIsThreadInterrupted(&gamepadResendThread)) {
        PltWaitForEvent(&gamepadResendEvent);
        PltClearEvent(&gamepadResendEvent);
        bool pending = true;
        while (pending) {
            if (PltIsThreadInterrupted(&gamepadResendThread)) {
                return;
            }
            pending = false;
            PltLockMutex(&gamepadMutex);
            uint64_t nowMs = PltGetMillis();
            uint64_t sleepMs = gamepadResendGapsMs[0]; // at most: a change meanwhile is due this soon
            for (uint8_t n = 0; n < MAX_GAMEPADS; n++) {
                INK_GAMEPAD_SENDER* sender = &gamepadSenders[n];
                if (!atomic_load_explicit(&gamepadLatestEnabled, memory_order_relaxed)) {
                    sender->resendsLeft = 0;
                }
                if (sender->resendsLeft != 0 && nowMs >= sender->resendAtMs) {
                    sendGamepadStateLocked(n);
                    if (--sender->resendsLeft != 0) {
                        sender->resendAtMs = nowMs + gamepadResendGapsMs[GAMEPAD_RESENDS - sender->resendsLeft];
                    }
                }
                if (sender->resendsLeft != 0) {
                    pending = true;
                    if (sender->resendAtMs - nowMs < sleepMs) {
                        sleepMs = sender->resendAtMs - nowMs;
                    }
                }
            }
            PltUnlockMutex(&gamepadMutex);
            if (pending) {
                PltSleepMs((int)sleepMs);
            }
        }
    }
}

static int sendGamepadLatest(uint8_t n, uint16_t activeGamepadMask, uint32_t buttonFlags,
                             uint8_t leftTrigger, uint8_t rightTrigger,
                             int16_t leftStickX, int16_t leftStickY, int16_t rightStickX, int16_t rightStickY) {
    bool changed = false; // buttons: also listed in the packet's changes
    bool moved = true;    // anything: a lost "trigger released" must be repeated too
    PltLockMutex(&gamepadMutex);
    INK_GAMEPAD_SENDER* sender = &gamepadSenders[n];
    INK_GAMEPAD_STATE_PACKET* p = &sender->packet;
    if (!sender->valid) {
        memset(sender, 0, sizeof(*sender));
        p->header.size = BE32(sizeof(*p) - sizeof(uint32_t));
        p->header.magic = LE32(INK_GAMEPAD_STATE_MAGIC);
        p->version = INK_GAMEPAD_STATE_VERSION;
        p->controllerNumber = n;
        sender->valid = true;
        changed = buttonFlags != 0;
    }
    else {
        changed = p->buttonFlags != buttonFlags;
        moved = changed || p->activeGamepadMask != activeGamepadMask ||
                p->leftTrigger != leftTrigger || p->rightTrigger != rightTrigger ||
                p->leftStickX != leftStickX || p->leftStickY != leftStickY ||
                p->rightStickX != rightStickX || p->rightStickY != rightStickY;
    }
    if (changed) {
        if (p->changeCount == INK_GAMEPAD_MAX_CHANGES) {
            memmove(&p->changes[0], &p->changes[1], sizeof(p->changes[0]) * (INK_GAMEPAD_MAX_CHANGES - 1));
            p->changeCount--;
        }
        INK_GAMEPAD_CHANGE* change = &p->changes[p->changeCount++];
        change->seq = sender->changeSeq++;
        change->reserved = 0;
        change->buttonFlags = buttonFlags;
    }
    if (moved) {
        sender->resendsLeft = GAMEPAD_RESENDS;
        sender->resendAtMs = PltGetMillis() + gamepadResendGapsMs[0];
    }
    p->activeGamepadMask = activeGamepadMask;
    p->buttonFlags = buttonFlags;
    p->leftTrigger = leftTrigger;
    p->rightTrigger = rightTrigger;
    p->leftStickX = leftStickX;
    p->leftStickY = leftStickY;
    p->rightStickX = rightStickX;
    p->rightStickY = rightStickY;
    bool ok = sendGamepadStateLocked(n);
    PltUnlockMutex(&gamepadMutex);
    if (moved) {
        PltSetEvent(&gamepadResendEvent);
    }
    return ok ? 0 : -1;
}

void LiSetInputGamepadLatest(bool enabled) {
    if (atomic_load_explicit(&gamepadLatestEnabled, memory_order_relaxed) != enabled) {
        Limelog("Gamepad as latest state: %s\n", enabled ? "on" : "off");
    }
    atomic_store_explicit(&gamepadLatestEnabled, enabled, memory_order_release);
}

void LiSetInputRunningTotals(bool enabled) {
    if (atomic_load_explicit(&runningTotalsEnabled, memory_order_relaxed) != enabled) {
        Limelog("Mouse as running totals: %s\n", enabled ? "on" : "off");
    }
    atomic_store_explicit(&runningTotalsEnabled, enabled, memory_order_release);
}

// Don't batch up/down/cancel events
#define TOUCH_EVENT_IS_BATCHABLE(x) ((x) == LI_TOUCH_EVENT_HOVER || (x) == LI_TOUCH_EVENT_MOVE)

// Contains input stream packets
typedef struct _PACKET_HOLDER {
    LINKED_BLOCKING_QUEUE_ENTRY entry;
    uint32_t enetPacketFlags;
    uint8_t channelId;
    // Optional prefix for an arrival, sharing its queue slot and lifetime.
    uint64_t speakerOwner;

    int relMouseDeltaX;
    int relMouseDeltaY;

    // The union must be the last member since we abuse the NV_UNICODE_PACKET
    // text field to store variable length data which gets split before being
    // sent to the host.
    union {
        NV_INPUT_HEADER header;
        NV_KEYBOARD_PACKET keyboard;
        NV_REL_MOUSE_MOVE_PACKET mouseMoveRel;
        NV_ABS_MOUSE_MOVE_PACKET mouseMoveAbs;
        NV_MOUSE_BUTTON_PACKET mouseButton;
        NV_MULTI_CONTROLLER_PACKET multiController;
        NV_SCROLL_PACKET scroll;
        SS_HSCROLL_PACKET hscroll;
        NV_HAPTICS_PACKET haptics;
        SS_TOUCH_PACKET touch;
        SS_PEN_PACKET pen;
        SS_CONTROLLER_ARRIVAL_PACKET controllerArrival;
        uint8_t controllerSpeakerBinding[ML_SPEAKER_BIND_SIZE];
        uint8_t dualSenseAudioStatus[ML_DUALSENSE_AUDIO_STATUS_SIZE];
        SS_CONTROLLER_TOUCH_PACKET controllerTouch;
        SS_CONTROLLER_MOTION_PACKET controllerMotion;
        SS_CONTROLLER_BATTERY_PACKET controllerBattery;
        SS_STEAM_CONTROLLER_ATTRIBUTES_PACKET steamControllerAttributes;
        NV_UNICODE_PACKET unicode;
    } packet;
} PACKET_HOLDER, *PPACKET_HOLDER;

static PLT_MUTEX batchedInputMutex;

// Mouse uplink cadence, logged every 10 s while the mouse moves (host item 13:
// the host saw movement arrive in bunches). Gaps over 100 ms are pauses, not cadence.
static struct {
    uint64_t lastSendUs, nextLogUs;
    uint32_t rel, abs, gaps[6];
} mouseCadence;

static void noteMouseSend(uint64_t nowUs, bool absolute) {
    static const uint32_t edgesUs[] = { 2000, 4000, 8000, 12000, 20000 };
    if (mouseCadence.lastSendUs != 0 && nowUs - mouseCadence.lastSendUs < 100000) {
        uint64_t gapUs = nowUs - mouseCadence.lastSendUs;
        int bucket = 0;
        while (bucket < 5 && gapUs >= edgesUs[bucket]) {
            bucket++;
        }
        mouseCadence.gaps[bucket]++;
    }
    mouseCadence.lastSendUs = nowUs;
    if (absolute) {
        mouseCadence.abs++;
    }
    else {
        mouseCadence.rel++;
    }
    if (mouseCadence.nextLogUs == 0) {
        mouseCadence.nextLogUs = nowUs + 10000000;
    }
    else if (nowUs >= mouseCadence.nextLogUs) {
        Limelog("Mouse uplink (10 s): rel=%u abs=%u gaps <2ms=%u 2-4ms=%u 4-8ms=%u 8-12ms=%u 12-20ms=%u 20-100ms=%u\n",
                mouseCadence.rel, mouseCadence.abs, mouseCadence.gaps[0], mouseCadence.gaps[1], mouseCadence.gaps[2],
                mouseCadence.gaps[3], mouseCadence.gaps[4], mouseCadence.gaps[5]);
        memset(&mouseCadence, 0, sizeof(mouseCadence));
        mouseCadence.lastSendUs = nowUs;
        mouseCadence.nextLogUs = nowUs + 10000000;
    }
}
static PPACKET_HOLDER currentQueuedControllerPacket[MAX_GAMEPADS];
static PPACKET_HOLDER currentQueuedRelativeMousePacket;
static PPACKET_HOLDER currentQueuedAbsoluteMousePacket;
static struct {
    float x, y, z;
    bool dirty; // Update ready to send (queued packet holder in packetQueue)
} currentGamepadSensorState[MAX_GAMEPADS][MAX_MOTION_EVENTS];

// Initializes the input stream
int initializeInputStream(void) {
    // Set a high maximum queue size limit to ensure input isn't dropped
    // while the input send thread is blocked for short periods.
    LbqInitializeLinkedBlockingQueue(&packetQueue, MAX_QUEUED_INPUT_PACKETS);
    LbqInitializeLinkedBlockingQueue(&packetHolderFreeList, MAX_QUEUED_INPUT_PACKETS);

    // GFE hosts using NVVHCI for mouse/keyboard require batched scroll events.
    // Sunshine uses SendInput() so it's not affected.
    needsBatchedScroll = !IS_SUNSHINE();
    batchedScrollDelta = 0;
    {
        const char* env = getenv("INK_INPUT_DUPLICATE");
        inputDuplicateEnabled = env != NULL && strcmp(env, "1") == 0;
        memset(lastDuplicatedButtons, 0, sizeof(lastDuplicatedButtons));
        // Two triggers at rest: both "== 0" edge bits set
        memset(lastDuplicatedTriggerEdges, 0x3, sizeof(lastDuplicatedTriggerEdges));
        Limelog("Input duplicates for buttons and keys: %s\n", inputDuplicateEnabled ? "on" : "off");
    }
    memset(&mouseCadence, 0, sizeof(mouseCadence));

    currentPenButtonState = 0;
    currentPenToolType = 0;

    // Start with the virtual mouse centered
    absCurrentPosX = absCurrentPosY = 0.5f;

    memset(currentQueuedControllerPacket, 0, sizeof(currentQueuedControllerPacket));
    currentQueuedRelativeMousePacket = NULL;
    currentQueuedAbsoluteMousePacket = NULL;
    memset(currentGamepadSensorState, 0, sizeof(currentGamepadSensorState));
    PltCreateMutex(&batchedInputMutex);
    PltCreateMutex(&totalsMutex);
    PltCreateEvent(&totalsResendEvent);
    PltCreateMutex(&gamepadMutex);
    PltCreateEvent(&gamepadResendEvent);
    atomic_store_explicit(&gamepadLatestEnabled, false, memory_order_relaxed);
    memset(gamepadSenders, 0, sizeof(gamepadSenders));
    for (int i = 0; i < MAX_GAMEPADS; i++) {
        atomic_store_explicit(&gamepadArrivalUs[i], 0, memory_order_relaxed);
    }
    gamepadResendThreadStarted = false;
    // Totals start at 0 for every stream on both sides
    atomic_store_explicit(&runningTotalsEnabled, false, memory_order_relaxed);
    totalsX = totalsY = 0;
    totalsPacketSeq = totalsEventSeq = 0;
    totalsEventCount = 0;
    totalsEventGeneration = 0;
    totalsResendThreadStarted = false;

    return 0;
}

// Destroys and cleans up the input stream
void destroyInputStream(void) {
    PLINKED_BLOCKING_QUEUE_ENTRY entry, nextEntry;

    entry = LbqDestroyLinkedBlockingQueue(&packetQueue);

    while (entry != NULL) {
        nextEntry = entry->flink;

        // The entry is stored in the data buffer
        free(entry->data);

        entry = nextEntry;
    }

    entry = LbqDestroyLinkedBlockingQueue(&packetHolderFreeList);

    while (entry != NULL) {
        nextEntry = entry->flink;

        // The entry is stored in the data buffer
        free(entry->data);

        entry = nextEntry;
    }

    memset(currentQueuedControllerPacket, 0, sizeof(currentQueuedControllerPacket));
    currentQueuedRelativeMousePacket = NULL;
    currentQueuedAbsoluteMousePacket = NULL;
    PltDeleteMutex(&batchedInputMutex);
    PltDeleteMutex(&totalsMutex);
    PltCloseEvent(&totalsResendEvent);
    PltDeleteMutex(&gamepadMutex);
    PltCloseEvent(&gamepadResendEvent);
}

static void freePacketHolder(PPACKET_HOLDER holder) {
    LC_ASSERT(holder->packet.header.size != 0);

    // Place the packet holder back into the free list if it's a standard size entry
    if (PACKET_SIZE(holder) > sizeof(*holder) || LbqOfferQueueItem(&packetHolderFreeList, holder, &holder->entry) != LBQ_SUCCESS) {
        free(holder);
    }
}

static PPACKET_HOLDER allocatePacketHolder(size_t extraLength) {
    PPACKET_HOLDER holder;
    int err;

    // If we're using an extended packet holder, we can't satisfy
    // this allocation from the packet holder free list.
    if (extraLength > 0) {
        if (extraLength > SIZE_MAX - sizeof(*holder)) {
            return NULL;
        }

        // We over-allocate here a bit since we're always adding sizeof(*holder),
        // but this is on purpose. It allows us assume we have a full holder even
        // if packetLength < sizeof(*holder) and put this allocation into the free
        // list.
        return malloc(sizeof(*holder) + extraLength);
    }

    // Grab an entry from the free list (if available)
    err = LbqPollQueueElement(&packetHolderFreeList, (void**)&holder);
    if (err == LBQ_SUCCESS) {
        return holder;
    }
    else if (err == LBQ_INTERRUPTED) {
        // We're shutting down. Don't bother allocating.
        return NULL;
    }
    else {
        LC_ASSERT(err == LBQ_NO_ELEMENT);

        // Otherwise we'll have to allocate
        return malloc(sizeof(*holder));
    }
}

static bool sendInputPacket(PPACKET_HOLDER holder, bool moreData) {
    SOCK_RET err;

    // The entire control stream is encrypted, so we send the plaintext packet
    // through and the control stream code will do the encryption.
    err = (SOCK_RET)sendInputPacketOnControlStream((unsigned char*)&holder->packet,
                                                    PACKET_SIZE(holder),
                                                    holder->channelId,
                                                    holder->enetPacketFlags,
                                                    moreData || LbqGetItemCount(&packetQueue) > 0);
    if (err < 0) {
        Limelog("Input: sendInputPacketOnControlStream() failed: %d\n", (int) err);
        ListenerCallbacks.connectionTerminated(err);
        return false;
    }

    return true;
}

static void floatToNetfloat(float in, netfloat out) {
    if (IS_LITTLE_ENDIAN()) {
        memcpy(out, &in, sizeof(in));
    }
    else {
        uint8_t* inb = (uint8_t*)&in;
        out[0] = inb[3];
        out[1] = inb[2];
        out[2] = inb[1];
        out[3] = inb[0];
    }
}

// Returns the length in bytes of the UTF-8 code point at the given offset in the text,
// or 0 if the byte at that offset does not start a valid UTF-8 code point.
static uint32_t getUtf8CodePointLength(const char* utf8Text, uint32_t offset) {
    uint8_t firstByte = (uint8_t)utf8Text[offset];
    uint32_t codePointLength;

    if ((firstByte & 0x80) == 0x00) {
        // 1 byte code point
        codePointLength = 1;
    }
    else if ((firstByte & 0xE0) == 0xC0) {
        // 2 byte code point
        codePointLength = 2;
    }
    else if ((firstByte & 0xF0) == 0xE0) {
        // 3 byte code point
        codePointLength = 3;
    }
    else if ((firstByte & 0xF8) == 0xF0) {
        // 4 byte code point
        codePointLength = 4;
    }
    else {
        Limelog("Invalid unicode code point starting byte: %02x\n", firstByte);
        return 0;
    }

    return codePointLength;
}

// Input thread proc
static void inputSendThreadProc(void* context) {
    PltSetThreadPriority(PLT_THREAD_PRIO_INTERACTIVE);

    SOCK_RET err;
    PPACKET_HOLDER holder;
    uint64_t lastMousePacketTime = 0;
    uint64_t lastPenPacketTime = 0;

    {
        const char* env = getenv("DECKVOID_MOUSE_SEND_US");
        int us = env != NULL ? atoi(env) : 0;
        mouseBatchingIntervalUs = (us >= 100 && us <= 10000) ? us : MOUSE_BATCHING_INTERVAL_US;
        Limelog("Mouse send interval: %d us\n", mouseBatchingIntervalUs);
    }

    while (!PltIsThreadInterrupted(&inputSendThread)) {
        err = LbqWaitForQueueElement(&packetQueue, (void**)&holder);
        if (err != LBQ_SUCCESS) {
            return;
        }

        // If it's a multi-controller packet, latch it by clearing currentQueuedControllerPacket.
        // This will prevent another thread from batching additional data into it while we're
        // trying to send it.
        if (holder->packet.header.magic == LE32(MULTI_CONTROLLER_MAGIC)) {
            short controllerNumber = LE16(holder->packet.multiController.controllerNumber);

            PltLockMutex(&batchedInputMutex);

            // It's possible that the enqueuing code already moved on to batching into a new
            // packet because something (like a button change) forced it to end the batch.
            // We only need to stop batching into the current packet we're sending here, so
            // it's fine if the input code continues to update a later packet concurrently.
            LC_ASSERT(controllerNumber >= 0 && controllerNumber < MAX_GAMEPADS);
            if (controllerNumber >= 0 && controllerNumber < MAX_GAMEPADS &&
                holder == currentQueuedControllerPacket[controllerNumber]) {
                currentQueuedControllerPacket[controllerNumber] = NULL;
            }

            PltUnlockMutex(&batchedInputMutex);
        }
        // If it's a relative mouse move packet, we can do batching
        else if (holder->packet.header.magic == LE32(MOUSE_MOVE_REL_MAGIC)) {
            uint64_t now = PltGetMicroseconds();

            // Delay for batching if required
            if (now < lastMousePacketTime + (uint64_t)mouseBatchingIntervalUs) {
                flushInputOnControlStream();
                PltSleepUs((int)(lastMousePacketTime + mouseBatchingIntervalUs - now));
                now = PltGetMicroseconds();
            }

            PltLockMutex(&batchedInputMutex);

            if (holder == currentQueuedRelativeMousePacket) {
                currentQueuedRelativeMousePacket = NULL;
            }

            int deltaX = holder->relMouseDeltaX;
            int deltaY = holder->relMouseDeltaY;

            PltUnlockMutex(&batchedInputMutex);

            if (atomic_load_explicit(&runningTotalsEnabled, memory_order_acquire)) {
                PltLockMutex(&totalsMutex);
                totalsX += (uint32_t)deltaX;
                totalsY += (uint32_t)deltaY;
                PltUnlockMutex(&totalsMutex);
                bool ok = sendTotalsPacket(LbqGetItemCount(&packetQueue) > 0);
                lastMousePacketTime = now;
                LiMouseSendPacketCount++;
                noteMouseSend(now, false);
                freePacketHolder(holder);
                if (!ok) {
                    ListenerCallbacks.connectionTerminated(-1);
                    return;
                }
                continue;
            }

            // Send as many packets as it takes to get the entire delta through
            while (deltaX != 0 || deltaY != 0) {
                bool more = false;

                if (deltaX < INT16_MIN) {
                    holder->packet.mouseMoveRel.deltaX = BE16(INT16_MIN);
                    deltaX -= INT16_MIN;
                    more = true;
                }
                else if (deltaX > INT16_MAX) {
                    holder->packet.mouseMoveRel.deltaX = BE16(INT16_MAX);
                    deltaX -= INT16_MAX;
                    more = true;
                }
                else {
                    holder->packet.mouseMoveRel.deltaX = BE16(deltaX);
                    deltaX = 0;
                }

                if (deltaY < INT16_MIN) {
                    holder->packet.mouseMoveRel.deltaY = BE16(INT16_MIN);
                    deltaY -= INT16_MIN;
                    more = true;
                }
                else if (deltaY > INT16_MAX) {
                    holder->packet.mouseMoveRel.deltaY = BE16(INT16_MAX);
                    deltaY -= INT16_MAX;
                    more = true;
                }
                else {
                    holder->packet.mouseMoveRel.deltaY = BE16(deltaY);
                    deltaY = 0;
                }

                // Encrypt and send the split packet
                if (!sendInputPacket(holder, more)) {
                    freePacketHolder(holder);
                    return;
                }
            }

            lastMousePacketTime = now;
            LiMouseSendPacketCount++;
            noteMouseSend(now, false);

            // We sent everything we needed in the loop above, so we can just free the
            // holder of the original packet and wait for another input event.
            freePacketHolder(holder);
            continue;
        }
        // If it's an absolute mouse move packet, we should only send the latest
        else if (holder->packet.header.magic == LE32(MOUSE_MOVE_ABS_MAGIC)) {
            uint64_t now = PltGetMicroseconds();

            // Delay for batching if required
            if (now < lastMousePacketTime + (uint64_t)mouseBatchingIntervalUs) {
                flushInputOnControlStream();
                PltSleepUs((int)(lastMousePacketTime + mouseBatchingIntervalUs - now));
                now = PltGetMicroseconds();
            }

            PltLockMutex(&batchedInputMutex);

            if (holder == currentQueuedAbsoluteMousePacket) {
                currentQueuedAbsoluteMousePacket = NULL;
            }

            PltUnlockMutex(&batchedInputMutex);

            lastMousePacketTime = now;
            LiMouseSendPacketCount++;
            noteMouseSend(now, true);
        }
        // If it's a pen packet, we should only send the latest move or hover events
        else if (holder->packet.header.magic == LE32(SS_PEN_MAGIC) && TOUCH_EVENT_IS_BATCHABLE(holder->packet.pen.eventType)) {
            uint64_t now = PltGetMillis();

            // Delay for batching if required
            if (now < lastPenPacketTime + PEN_BATCHING_INTERVAL_MS) {
                flushInputOnControlStream();
                PltSleepMs((uint32_t)(lastPenPacketTime + PEN_BATCHING_INTERVAL_MS - now));
                now = PltGetMillis();
            }

            for (;;) {
                PPACKET_HOLDER penBatchHolder;

                // Peek at the next packet
                if (LbqPeekQueueElement(&packetQueue, (void**)&penBatchHolder) != LBQ_SUCCESS) {
                    break;
                }

                // If it's not a pen packet, we're done
                if (penBatchHolder->packet.header.magic != LE32(SS_PEN_MAGIC)) {
                    break;
                }

                // If the buttons, tool type, or event type is different, we cannot batch
                if (holder->packet.pen.penButtons != penBatchHolder->packet.pen.penButtons ||
                    holder->packet.pen.toolType != penBatchHolder->packet.pen.toolType ||
                    holder->packet.pen.eventType != penBatchHolder->packet.pen.eventType) {
                    break;
                }

                // Remove the next packet
                if (LbqPollQueueElement(&packetQueue, (void**)&penBatchHolder) != LBQ_SUCCESS) {
                    break;
                }

                // Propagate the reliable flag if any packet in this batch required reliability
                penBatchHolder->enetPacketFlags |= holder->enetPacketFlags;

                // Replace the current packet with the new one
                freePacketHolder(holder);
                holder = penBatchHolder;
            }

            lastPenPacketTime = now;
        }
        // If it's a motion packet, only send the latest for each sensor type
        else if (holder->packet.header.magic == LE32(SS_CONTROLLER_MOTION_MAGIC)) {
            uint8_t controllerNumber = holder->packet.controllerMotion.controllerNumber;
            uint8_t motionType = holder->packet.controllerMotion.motionType;

            LC_ASSERT(controllerNumber < MAX_GAMEPADS);
            LC_ASSERT(motionType - 1 < MAX_MOTION_EVENTS);

            PltLockMutex(&batchedInputMutex);

            // LI_MOTION_TYPE_* values are 1-based, so we have to subtract 1 to index into our state array
            float x = currentGamepadSensorState[controllerNumber][motionType - 1].x;
            float y = currentGamepadSensorState[controllerNumber][motionType - 1].y;
            float z = currentGamepadSensorState[controllerNumber][motionType - 1].z;

            // Motion events are so rapid that we can just drop any events that are lost in transit,
            // but we will treat (0, 0, 0) as a special value for gyro events to allow clients to
            // reliably set the gyro to a null state when sensor events are halted due to focus loss
            // or similar client-side constraints.
            if (motionType == LI_MOTION_TYPE_GYRO && x == 0.0f && y == 0.0f && z == 0.0f) {
                holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;
            }
            else {
                holder->enetPacketFlags = 0;
            }

            // Populate the packet with the latest state
            floatToNetfloat(x, holder->packet.controllerMotion.x);
            floatToNetfloat(y, holder->packet.controllerMotion.y);
            floatToNetfloat(z, holder->packet.controllerMotion.z);

            // The state change is no longer pending
            currentGamepadSensorState[controllerNumber][motionType - 1].dirty = false;

            PltUnlockMutex(&batchedInputMutex);
        }
        // If it's a UTF-8 text packet, we may need to split it into a several packets to send
        else if (holder->packet.header.magic == LE32(UTF8_TEXT_EVENT_MAGIC)) {
            PACKET_HOLDER splitPacket;
            uint32_t totalLength = PAYLOAD_SIZE(holder) - sizeof(uint32_t);
            uint32_t i = 0;

            if (!IS_SUNSHINE()) {
                // HACK: This is a workaround for the fact that GFE doesn't appear to synchronize keyboard
                // and UTF-8 text events with each other. We need to make sure any previous keyboard events
                // have been processed prior to sending these UTF-8 events to avoid interference between
                // the two (especially with modifier keys).
                flushInputOnControlStream();
                while (!PltIsThreadInterrupted(&inputSendThread) && isControlDataInTransit()) {
                    PltSleepMs(10);
                }

                // Finally, sleep an additional 50 ms to allow the events to be processed by Windows
                PltSleepMs(50);
            }

            while (i < totalLength && !PltIsThreadInterrupted(&inputSendThread)) {
                uint32_t chunkLength = 0;
                uint32_t remaining = totalLength - i;

                if (IS_SUNSHINE()) {
                    // Sunshine accepts multiple code points per packet, so we pack as many as
                    // fit within the NV_UNICODE_PACKET to send fewer packets overall. Code points
                    // are never split across packet boundaries.
                    while (chunkLength < remaining) {
                        uint32_t codePointLength = getUtf8CodePointLength(holder->packet.unicode.text, i + chunkLength);
                        if (codePointLength == 0) {
                            break;
                        }
                        if (chunkLength + codePointLength > UTF8_TEXT_EVENT_MAX_COUNT) {
                            break;
                        }
                        chunkLength += codePointLength;
                    }

                    // No code point fit, so stop sending
                    if (chunkLength == 0) {
                        break;
                    }
                }
                else {
                    // We send each Unicode code point individually. This way we can always ensure they will
                    // never straddle a packet boundary (which will cause a parsing error on the host).
                    uint32_t codePointLength = getUtf8CodePointLength(holder->packet.unicode.text, i);
                    if (codePointLength == 0) {
                        break;
                    }
                    chunkLength = codePointLength;
                }

                // Clamp the chunk if the final code point is truncated
                if (chunkLength > remaining) {
                    chunkLength = remaining;
                }

                // Use the original packet as a template and fixup to send the chunk
                splitPacket = *holder;
                splitPacket.packet.unicode.header.size = BE32(sizeof(uint32_t) + chunkLength);
                memcpy(splitPacket.packet.unicode.text, &holder->packet.unicode.text[i], chunkLength);

                // Encrypt and send the chunk
                if (!sendInputPacket(&splitPacket, i + chunkLength < totalLength)) {
                    freePacketHolder(holder);
                    return;
                }

                i += chunkLength;
            }

            freePacketHolder(holder);
            continue;
        }

        // Emit the optional binding immediately before its arrival, on the
        // same reliable controller channel. A failed prefix terminates sending
        // just like an ordinary packet failure; never send arrival after it.
        if (holder->packet.header.magic == LE32(SS_CONTROLLER_ARRIVAL_MAGIC) && holder->speakerOwner) {
            PACKET_HOLDER binding = {0};
            binding.channelId = holder->channelId;
            binding.enetPacketFlags = holder->enetPacketFlags;
            MlSpeakerPcmBuildBinding(binding.packet.controllerSpeakerBinding,
                                    ML_SPEAKER_BIND_SIZE,
                                    holder->packet.controllerArrival.controllerNumber,
                                    holder->speakerOwner);
            if (!sendInputPacket(&binding, true)) {
                freePacketHolder(holder);
                return;
            }
        }

        // Encrypt and send the input packet (sendInputPacket checks packetQueue for batching)
        if (!sendInputPacket(holder, false)) {
            freePacketHolder(holder);
            return;
        }

        freePacketHolder(holder);
    }
}

// This function tells GFE that we support haptics and it should send rumble events to us
static int sendEnableHaptics(void) {
    PPACKET_HOLDER holder;
    int err;

    // GameStream-only packet: Sunshine-based hosts (Apollo/Vibepollo) don't
    // implement it and log "Ignoring unknown input packet magic 0x0000000D".
    if (IS_SUNSHINE()) {
        return 0;
    }

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_GENERIC;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;
    holder->packet.haptics.header.size = BE32(sizeof(NV_HAPTICS_PACKET) - sizeof(uint32_t));
    holder->packet.haptics.header.magic = LE32(ENABLE_HAPTICS_MAGIC);
    holder->packet.haptics.enable = LE16(1);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

// Begin the input stream
int startInputStream(void) {
    int err;

    err = PltCreateThread("InputSend", inputSendThreadProc, NULL, &inputSendThread);
    if (err != 0) {
        return err;
    }

    if (PltCreateThread("InputTotalsResend", totalsResendThreadProc, NULL, &totalsResendThread) == 0) {
        totalsResendThreadStarted = true;
    }
    if (PltCreateThread("InputGamepadResend", gamepadResendThreadProc, NULL, &gamepadResendThread) == 0) {
        gamepadResendThreadStarted = true;
    }

    // Allow input packets to be queued now
    atomic_store_explicit(&initialized, true, memory_order_release);

    // GFE will not send haptics events without this magic packet first
    sendEnableHaptics();

    return err;
}

// Stops the input stream
int stopInputStream(void) {
    // No more packets should be queued now
    atomic_store_explicit(&initialized, false, memory_order_release);
    LbqSignalQueueShutdown(&packetHolderFreeList);

    // Signal the input send thread to drain all pending
    // input packets before shutting down.
    LbqSignalQueueDrain(&packetQueue);
    PltJoinThread(&inputSendThread);

    if (totalsResendThreadStarted) {
        PltInterruptThread(&totalsResendThread);
        PltSetEvent(&totalsResendEvent);
        PltJoinThread(&totalsResendThread);
        totalsResendThreadStarted = false;
    }
    atomic_store_explicit(&runningTotalsEnabled, false, memory_order_relaxed);

    if (gamepadResendThreadStarted) {
        PltInterruptThread(&gamepadResendThread);
        PltSetEvent(&gamepadResendEvent);
        PltJoinThread(&gamepadResendThread);
        gamepadResendThreadStarted = false;
    }
    atomic_store_explicit(&gamepadLatestEnabled, false, memory_order_relaxed);

    return 0;
}

// Send a mouse move event to the streaming machine
int LiSendMouseMoveEvent(short deltaX, short deltaY) {
    PPACKET_HOLDER holder;
    int err;
    bool enqueueHolder = false;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    if (deltaX == 0 && deltaY == 0) {
        return 0;
    }

    PltLockMutex(&batchedInputMutex);

    // Switching to relative motion ends any pending absolute mouse batch
    currentQueuedAbsoluteMousePacket = NULL;

    holder = currentQueuedRelativeMousePacket;
    if (!holder) {
        PltUnlockMutex(&batchedInputMutex);

        holder = allocatePacketHolder(0);
        if (holder == NULL) {
            return -1;
        }

        holder->channelId = CTRL_CHANNEL_MOUSE;

        // DeckVoid: relative mouse motion is sent unreliable-sequenced (ENet flags 0).
        // Reliable ordered delivery made every later move wait behind one lost packet
        // (ENet retransmits after RTT + 4*variance, ~40-250 ms on Wi-Fi) and made the
        // input thread sleep up to 10 ms per packet in sendMessageEnet(), which showed as
        // jitter while moving the mouse. A lost delta is a tiny under-rotation, not a
        // visible fault; Sunshine-family hosts accept gaps (the encrypted control seq is
        // only an IV there). sendMessageEnet() still forces reliable for GFE hosts.
        holder->enetPacketFlags = 0;

        holder->packet.mouseMoveRel.header.size = BE32(sizeof(NV_REL_MOUSE_MOVE_PACKET) - sizeof(uint32_t));
        holder->packet.mouseMoveRel.header.magic = LE32(MOUSE_MOVE_REL_MAGIC);

        holder->relMouseDeltaX = 0;
        holder->relMouseDeltaY = 0;

        enqueueHolder = true;

        PltLockMutex(&batchedInputMutex);
        currentQueuedRelativeMousePacket = holder;
    }

    // Combine previous deltas with the new one
    holder->relMouseDeltaX += deltaX;
    holder->relMouseDeltaY += deltaY;

    PltUnlockMutex(&batchedInputMutex);

    if (enqueueHolder) {
        err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
        if (err != LBQ_SUCCESS) {
            LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
            Limelog("Input queue reached maximum size limit\n");

            PltLockMutex(&batchedInputMutex);
            if (currentQueuedRelativeMousePacket == holder) {
                currentQueuedRelativeMousePacket = NULL;
            }
            PltUnlockMutex(&batchedInputMutex);

            freePacketHolder(holder);
        }
    }
    else {
        err = 0;
    }

    return err;
}

// Send a mouse position update to the streaming machine
int LiSendMousePositionEvent(short x, short y, short referenceWidth, short referenceHeight) {
    PPACKET_HOLDER holder;
    int err;
    bool enqueueHolder = false;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    PltLockMutex(&batchedInputMutex);

    // Switching to absolute position ends any pending relative mouse batch
    currentQueuedRelativeMousePacket = NULL;

    holder = currentQueuedAbsoluteMousePacket;
    if (!holder) {
        PltUnlockMutex(&batchedInputMutex);

        holder = allocatePacketHolder(0);
        if (holder == NULL) {
            return -1;
        }

        holder->channelId = CTRL_CHANNEL_MOUSE;

        // TODO: Send this as unreliable sequenced when we have a delayed reliable retransmission thread
        holder->enetPacketFlags = 0; // DeckVoid: unreliable-sequenced; a newer position supersedes a lost one

        holder->packet.mouseMoveAbs.header.size = BE32(sizeof(NV_ABS_MOUSE_MOVE_PACKET) - sizeof(uint32_t));
        holder->packet.mouseMoveAbs.header.magic = LE32(MOUSE_MOVE_ABS_MAGIC);
        holder->packet.mouseMoveAbs.unused = 0;

        enqueueHolder = true;

        PltLockMutex(&batchedInputMutex);
        currentQueuedAbsoluteMousePacket = holder;
    }

    // Overwrite the previous mouse location with the new one
    holder->packet.mouseMoveAbs.x = BE16(x);
    holder->packet.mouseMoveAbs.y = BE16(y);

    // There appears to be a rounding error in GFE's scaling calculation which prevents
    // the cursor from reaching the far edge of the screen when streaming at smaller
    // resolutions with a higher desktop resolution (like streaming 720p with a desktop
    // resolution of 1080p, or streaming 720p/1080p with a desktop resolution of 4K).
    // Subtracting one from the reference dimensions seems to work around this issue.
    holder->packet.mouseMoveAbs.width = BE16(referenceWidth - 1);
    holder->packet.mouseMoveAbs.height = BE16(referenceHeight - 1);

    PltUnlockMutex(&batchedInputMutex);

    if (enqueueHolder) {
        err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
        if (err != LBQ_SUCCESS) {
            LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
            Limelog("Input queue reached maximum size limit\n");

            PltLockMutex(&batchedInputMutex);
            if (currentQueuedAbsoluteMousePacket == holder) {
                currentQueuedAbsoluteMousePacket = NULL;
            }
            PltUnlockMutex(&batchedInputMutex);

            freePacketHolder(holder);
        }
    }
    else {
        err = 0;
    }

    // This is not thread safe, but it's not a big deal because callers that want to
    // use LiSendRelativeMotionAsMousePositionEvent() must not mix these function
    // without synchronization (otherwise the state of the cursor on the host is
    // undefined anyway).
    absCurrentPosX = CLAMP(x, 0, referenceWidth - 1) / (float)(referenceWidth - 1);
    absCurrentPosY = CLAMP(y, 0, referenceHeight - 1) / (float)(referenceHeight - 1);

    return err;
}

// Send a relative motion event using absolute position to the streaming machine
int LiSendMouseMoveAsMousePositionEvent(short deltaX, short deltaY, short referenceWidth, short referenceHeight) {
    // Convert the current position to be relative to the provided reference dimensions
    short oldPositionX = (short)(absCurrentPosX * referenceWidth);
    short oldPositionY = (short)(absCurrentPosY * referenceHeight);

    return LiSendMousePositionEvent(CLAMP(oldPositionX + deltaX, 0, referenceWidth),
                                    CLAMP(oldPositionY + deltaY, 0, referenceHeight),
                                    referenceWidth, referenceHeight);
}

// Send a mouse button event to the streaming machine
int LiSendMouseButtonEvent(char action, int button) {
    PPACKET_HOLDER holder;
    uint32_t magic;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    if (action == BUTTON_ACTION_PRESS) {
        magic = MOUSE_BUTTON_DOWN_EVENT_MAGIC;
    }
    else if (action == BUTTON_ACTION_RELEASE) {
        magic = MOUSE_BUTTON_UP_EVENT_MAGIC;
    }
    else {
        LC_ASSERT(false);
        return -3;
    }

    if (atomic_load_explicit(&runningTotalsEnabled, memory_order_acquire)) {
        return sendTotalsEvent(action == BUTTON_ACTION_PRESS ? INK_MOUSE_EVENT_BUTTON_DOWN : INK_MOUSE_EVENT_BUTTON_UP,
                               (uint8_t)button, 0);
    }

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_MOUSE;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE | inputDuplicateFlag();
    holder->packet.mouseButton.header.size = BE32(sizeof(NV_MOUSE_BUTTON_PACKET) - sizeof(uint32_t));
    holder->packet.mouseButton.header.magic = LE32(magic);
    holder->packet.mouseButton.button = (uint8_t)button;

    // End any current mouse motion batches so that mouse movements that occurred
    // before this button event are sent before it, and mouse movements that occur
    // after this button event are sent after it.
    PltLockMutex(&batchedInputMutex);
    currentQueuedRelativeMousePacket = NULL;
    currentQueuedAbsoluteMousePacket = NULL;
    PltUnlockMutex(&batchedInputMutex);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

// Send a key press event to the streaming machine
int LiSendKeyboardEvent2(short keyCode, char keyAction, char modifiers, char flags) {
    PPACKET_HOLDER holder;
    uint32_t magic;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    if (keyAction == KEY_ACTION_DOWN) {
        magic = KEY_DOWN_EVENT_MAGIC;
    }
    else if (keyAction == KEY_ACTION_UP) {
        magic = KEY_UP_EVENT_MAGIC;
    }
    else {
        LC_ASSERT(false);
        return -3;
    }

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_KEYBOARD;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE | inputDuplicateFlag();

    // For proper behavior, the MODIFIER flag must not be set on the modifier key down event itself
    // for the extended modifiers on the right side of the keyboard. If the MODIFIER flag is set,
    // GFE will synthesize an errant key down event for the non-extended key, causing that key to be
    // stuck down after the extended modifier key is raised. For non-extended keys, we must set the
    // MODIFIER flag for correct behavior.
    if (!IS_SUNSHINE()) {
        switch (keyCode & 0xFF) {
            case 0x5B: // VK_LWIN
            case 0x5C: // VK_RWIN
                // Any keyboard event with the META modifier flag is dropped by all known GFE versions.
                // This prevents us from sending shortcuts involving the meta key (Win+X, Win+Tab, etc).
                // The catch is that the meta key event itself would actually work if it didn't set its
                // own modifier flag, so we'll clear that here. This should be safe even if a new GFE
                // release comes out that stops dropping events with MODIFIER_META flag.
                modifiers &= ~MODIFIER_META;
                break;

            case 0xA0: // VK_LSHIFT
                modifiers |= MODIFIER_SHIFT;
                break;
            case 0xA1: // VK_RSHIFT
                modifiers &= ~MODIFIER_SHIFT;
                break;

            case 0xA2: // VK_LCONTROL
                modifiers |= MODIFIER_CTRL;
                break;
            case 0xA3: // VK_RCONTROL
                modifiers &= ~MODIFIER_CTRL;
                break;

            case 0xA4: // VK_LMENU
                modifiers |= MODIFIER_ALT;
                break;
            case 0xA5: // VK_RMENU
                modifiers &= ~MODIFIER_ALT;
                break;

            default:
                // No fixups
                break;
        }

        // MODIFIER_EXTENDED is a Sunshine extension
        modifiers &= ~MODIFIER_EXTENDED;
    }

    holder->packet.keyboard.header.size = BE32(sizeof(NV_KEYBOARD_PACKET) - sizeof(uint32_t));
    holder->packet.keyboard.header.magic = LE32(magic);
    holder->packet.keyboard.flags = IS_SUNSHINE() ? flags : 0;
    holder->packet.keyboard.keyCode = LE16(keyCode);
    holder->packet.keyboard.modifiers = modifiers;
    holder->packet.keyboard.zero2 = 0;

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

int LiSendKeyboardEvent(short keyCode, char keyAction, char modifiers) {
    return LiSendKeyboardEvent2(keyCode, keyAction, modifiers, 0);
}

int LiSendUtf8TextEvent(const char *text, unsigned int length) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    if (length == 0) {
        return 0;
    }

    if (text == NULL) {
        LC_ASSERT(text != NULL);
        return -3;
    }

    if (length > UINT32_MAX - sizeof(NV_INPUT_HEADER)) {
        return -3;
    }

    holder = allocatePacketHolder(length);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_KEYBOARD;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE | inputDuplicateFlag();

    // Magic + string length
    holder->packet.unicode.header.size = BE32((uint32_t)(sizeof(uint32_t) + length));
    holder->packet.unicode.header.magic = LE32(UTF8_TEXT_EVENT_MAGIC);
    memcpy(holder->packet.unicode.text, text, length);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

static int sendControllerEventInternal(uint8_t controllerNumber, uint16_t activeGamepadMask,
    int buttonFlags, unsigned char leftTrigger, unsigned char rightTrigger,
    short leftStickX, short leftStickY, short rightStickX, short rightStickY)
{
    PPACKET_HOLDER holder;
    int err;
    bool enqueueHolder = false;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // HACK: We previously used a short for the buttonFlags argument, but we switched to an
    // int to support additional buttons with Sunshine. Unfortunately, some clients still pass
    // a short, which gets sign extended to an int. This causes all the new button flags to be
    // set any time the user presses the Y button on their gamepad (since Y is 0x8000). To deal
    // with these clients, we will detect this condition by checking if the sign bit is set.
    // Since we know there's no valid button flag that uses the 31st bit, any case where the
    // input value is negative is an instance of bug so only the botton 16 bits are valid.
    if (buttonFlags < 0) {
        buttonFlags &= 0xFFFF;
    }

    if (!IS_SUNSHINE()) {
        // GFE only supports a maximum of 4 controllers
        controllerNumber %= 4;
        activeGamepadMask &= 0xF;

        // GFE doesn't support buttons that aren't present on an Xbox 360 controller,
        // so the extended button flags won't even be sent. For convenience, let's
        // map the MISC button to the SPECIAL (Guide) button. Some platforms reserve
        // the Guide button for OS functionality (Game Bar, Home button, etc.), so
        // this allows otherwise unused buttons to activate that functionality.
        if (buttonFlags & MISC_FLAG) {
            buttonFlags |= SPECIAL_FLAG;
        }
    }
    else {
        // Sunshine supports up to 16 (max number of bits in activeGamepadMask)
        controllerNumber %= MAX_GAMEPADS;

        // The host removes every controller missing from the mask, so the timed
        // re-sends of the other controllers must carry the current one too
        PltLockMutex(&gamepadMutex);
        for (int i = 0; i < MAX_GAMEPADS; i++) {
            gamepadSenders[i].packet.activeGamepadMask = activeGamepadMask;
        }
        PltUnlockMutex(&gamepadMutex);

        const uint64_t arrivalUs = atomic_load_explicit(&gamepadArrivalUs[controllerNumber], memory_order_acquire);
        if (atomic_load_explicit(&gamepadLatestEnabled, memory_order_acquire) &&
                arrivalUs != 0 && PltGetMicroseconds() - arrivalUs >= GAMEPAD_LATEST_AFTER_ARRIVAL_US) {
            return sendGamepadLatest(controllerNumber, activeGamepadMask, (uint32_t)buttonFlags,
                                     leftTrigger, rightTrigger, leftStickX, leftStickY, rightStickX, rightStickY);
        }
    }

    // The batched input mutex protects against the enqueued packet being processed
    // and freed from underneath us when we're trying to update it.
    PltLockMutex(&batchedInputMutex);

    // Start with the currently enqueued controller packet (if any)
    holder = currentQueuedControllerPacket[controllerNumber];

    // Check that this current input is compatible with the current batch
    if (holder) {
        // Preserve button changes and triggers leaving/returning to rest. Otherwise
        // a press and release queued before the sender runs collapse into a release.
        // The virtual Steam Controller also synthesizes a full-pull click at 0xF0.
        // Preserve that edge too; travel within each range can still be coalesced.
        if (holder->packet.multiController.buttonFlags != LE16((short)buttonFlags) ||
            holder->packet.multiController.buttonFlags2 != (IS_SUNSHINE() ? LE16((short)(buttonFlags >> 16)) : 0) ||
            (holder->packet.multiController.leftTrigger == 0) != (leftTrigger == 0) ||
            (holder->packet.multiController.rightTrigger == 0) != (rightTrigger == 0) ||
            (holder->packet.multiController.leftTrigger >= 0xF0) != (leftTrigger >= 0xF0) ||
            (holder->packet.multiController.rightTrigger >= 0xF0) != (rightTrigger >= 0xF0)) {
            // Pretend there wasn't a currently queued controller packet
            holder = NULL;
        }
    }

    if (!holder) {
        // Because we're not using the currently queued packet, it's safe
        // to unlock here without having to worry about the input thread
        // touching our packet holder behind our back.
        PltUnlockMutex(&batchedInputMutex);

        holder = allocatePacketHolder(0);
        if (holder == NULL) {
            return -1;
        }

        // Send each controller on a separate channel
        holder->channelId = CTRL_CHANNEL_GAMEPAD_BASE + controllerNumber;

        // TODO: Send this as unreliable sequenced when we have a delayed reliable retransmission thread
        holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;

        // A button or trigger edge (press, release, full pull) is sent twice;
        // stick and trigger travel is not (frequent, and the next packet heals it)
        if (controllerNumber < 16) {
            const uint8_t edges = (leftTrigger == 0) | ((rightTrigger == 0) << 1) |
                                  ((leftTrigger >= 0xF0) << 2) | ((rightTrigger >= 0xF0) << 3);
            if ((uint32_t)buttonFlags != lastDuplicatedButtons[controllerNumber] ||
                    edges != lastDuplicatedTriggerEdges[controllerNumber]) {
                holder->enetPacketFlags |= inputDuplicateFlag();
                lastDuplicatedButtons[controllerNumber] = (uint32_t)buttonFlags;
                lastDuplicatedTriggerEdges[controllerNumber] = edges;
            }
        }

        // Populate the constant fields before enqueuing to avoid a data race with
        // the input stream thread which reads the magic and controller number
        // values prior to acquiring the batchedInputMutex.
        holder->packet.multiController.header.size = BE32(sizeof(NV_MULTI_CONTROLLER_PACKET) - sizeof(uint32_t));
        holder->packet.multiController.header.magic = LE32(MULTI_CONTROLLER_MAGIC);
        holder->packet.multiController.headerB = LE16(MC_HEADER_B);
        holder->packet.multiController.controllerNumber = LE16(controllerNumber);
        holder->packet.multiController.midB = LE16(MC_MID_B);
        holder->packet.multiController.buttonFlags = LE16((short)buttonFlags);
        holder->packet.multiController.tailA = LE16(MC_TAIL_A);
        holder->packet.multiController.buttonFlags2 = IS_SUNSHINE() ? LE16((short)(buttonFlags >> 16)) : 0;
        holder->packet.multiController.tailB = LE16(MC_TAIL_B);

        // Remember that we need to enqueue this holder since it's new
        enqueueHolder = true;

        // Reacquire the batched input mutex before making it visible to
        // the input thread by storing this in the input queue or in the
        // currentQueuedControllerPacket array.
        PltLockMutex(&batchedInputMutex);
    }

    holder->packet.multiController.activeGamepadMask = LE16(activeGamepadMask);
    holder->packet.multiController.leftTrigger = leftTrigger;
    holder->packet.multiController.rightTrigger = rightTrigger;
    holder->packet.multiController.leftStickX = LE16(leftStickX);
    holder->packet.multiController.leftStickY = LE16(leftStickY);
    holder->packet.multiController.rightStickX = LE16(rightStickX);
    holder->packet.multiController.rightStickY = LE16(rightStickY);

    if (enqueueHolder) {
        // Keep the batching mutex through admission. Publishing an alias before
        // this succeeds lets another sender acknowledge an update to a holder
        // that can still be rejected by the queue. The queue consumer releases
        // its queue mutex before acquiring batchedInputMutex.
        err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
        if (err == LBQ_SUCCESS) {
            currentQueuedControllerPacket[controllerNumber] = holder;
        }
    }
    else {
        // The packet holder we updated was already admitted.
        err = 0;
    }
    PltUnlockMutex(&batchedInputMutex);

    if (enqueueHolder && err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED || err == LBQ_INTERRUPTED);
        Limelog("Input queue rejected controller packet\n");
        freePacketHolder(holder);
    }

    return err;
}

// Send a controller event to the streaming machine
int LiSendControllerEvent(int buttonFlags, unsigned char leftTrigger, unsigned char rightTrigger,
    short leftStickX, short leftStickY, short rightStickX, short rightStickY)
{
    return sendControllerEventInternal(0, 0x1, buttonFlags, leftTrigger, rightTrigger,
        leftStickX, leftStickY, rightStickX, rightStickY);
}

// Send a controller event to the streaming machine
int LiSendMultiControllerEvent(uint8_t controllerNumber, uint16_t activeGamepadMask,
    int buttonFlags, unsigned char leftTrigger, unsigned char rightTrigger,
    short leftStickX, short leftStickY, short rightStickX, short rightStickY)
{
    return sendControllerEventInternal(controllerNumber, activeGamepadMask,
        buttonFlags, leftTrigger, rightTrigger,
        leftStickX, leftStickY, rightStickX, rightStickY);
}

// Send a high resolution scroll event to the streaming machine
int LiSendHighResScrollEvent(short scrollAmount) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    if (scrollAmount == 0) {
        return 0;
    }

    if (atomic_load_explicit(&runningTotalsEnabled, memory_order_acquire)) {
        return sendTotalsEvent(INK_MOUSE_EVENT_VSCROLL, 0, scrollAmount);
    }

    // Newer version of GFE that use virtual HID devices have a bug that requires
    // the scroll events to be batched to WHEEL_DELTA. Due to the their HID report
    // descriptor, they don't actually support smooth scrolling. _Any_ scroll gets
    // converted into a full WHEEL_DELTA scroll, even if the actual delta is tiny.
    // Similarly, large scrolls are capped at +/- WHEEL_DELTA too so we'll need to
    // split those up too.
    if (needsBatchedScroll) {
        if ((batchedScrollDelta < 0 && scrollAmount > 0) ||
            (batchedScrollDelta > 0 && scrollAmount < 0)) {
            // Reset the accumulated scroll delta when the direction changes
            // FIXME: Maybe reset accumulated delta based on time too?
            batchedScrollDelta = 0;
        }

        batchedScrollDelta += scrollAmount;

        while (abs(batchedScrollDelta) >= LI_WHEEL_DELTA) {
            scrollAmount = batchedScrollDelta > 0 ? LI_WHEEL_DELTA : -LI_WHEEL_DELTA;

            holder = allocatePacketHolder(0);
            if (holder == NULL) {
                return -1;
            }

            holder->channelId = CTRL_CHANNEL_MOUSE;
            holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;

            holder->packet.scroll.header.size = BE32(sizeof(NV_SCROLL_PACKET) - sizeof(uint32_t));
            holder->packet.scroll.header.magic = LE32(SCROLL_MAGIC);
            holder->packet.scroll.scrollAmt1 = BE16(scrollAmount);
            holder->packet.scroll.scrollAmt2 = holder->packet.scroll.scrollAmt1;
            holder->packet.scroll.zero3 = 0;

            err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
            if (err != LBQ_SUCCESS) {
                LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
                Limelog("Input queue reached maximum size limit\n");
                freePacketHolder(holder);
                return err;
            }

            batchedScrollDelta -= scrollAmount;
        }

        err = 0;
    }
    else {
        holder = allocatePacketHolder(0);
        if (holder == NULL) {
            return -1;
        }

        holder->channelId = CTRL_CHANNEL_MOUSE;
        holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;

        holder->packet.scroll.header.size = BE32(sizeof(NV_SCROLL_PACKET) - sizeof(uint32_t));
        holder->packet.scroll.header.magic = LE32(SCROLL_MAGIC);
        holder->packet.scroll.scrollAmt1 = BE16(scrollAmount);
        holder->packet.scroll.scrollAmt2 = holder->packet.scroll.scrollAmt1;
        holder->packet.scroll.zero3 = 0;

        err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
        if (err != LBQ_SUCCESS) {
            LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
            Limelog("Input queue reached maximum size limit\n");
            freePacketHolder(holder);
        }
    }

    return err;
}

// Send a scroll event to the streaming machine
int LiSendScrollEvent(signed char scrollClicks) {
    return LiSendHighResScrollEvent(scrollClicks * LI_WHEEL_DELTA);
}

// Send a high resolution horizontal scroll event
int LiSendHighResHScrollEvent(short scrollAmount) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // This is a protocol extension only supported with Sunshine
    if (!IS_SUNSHINE()) {
        return LI_ERR_UNSUPPORTED;
    }

    if (scrollAmount != 0 && atomic_load_explicit(&runningTotalsEnabled, memory_order_acquire)) {
        return sendTotalsEvent(INK_MOUSE_EVENT_HSCROLL, 0, scrollAmount);
    }

    if (scrollAmount == 0) {
        return 0;
    }

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_MOUSE;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;

    holder->packet.hscroll.header.size = BE32(sizeof(SS_HSCROLL_PACKET) - sizeof(uint32_t));
    holder->packet.hscroll.header.magic = LE32(SS_HSCROLL_MAGIC);
    holder->packet.hscroll.scrollAmount = BE16(scrollAmount);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

int LiSendHScrollEvent(signed char scrollClicks) {
    return LiSendHighResHScrollEvent(scrollClicks * LI_WHEEL_DELTA);
}

int LiSendTouchEvent(uint8_t eventType, uint32_t pointerId, float x, float y, float pressureOrDistance,
                     float contactAreaMajor, float contactAreaMinor, uint16_t rotation) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // This is a protocol extension only supported with Sunshine
    if (!(SunshineFeatureFlags & LI_FF_PEN_TOUCH_EVENTS)) {
        return LI_ERR_UNSUPPORTED;
    }

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_TOUCH;

    // Allow move and hover events to be dropped if a newer one arrives, but don't allow
    // state changing events like up/down/leave events to be dropped.
    holder->enetPacketFlags = TOUCH_EVENT_IS_BATCHABLE(eventType) ? 0 : ENET_PACKET_FLAG_RELIABLE;

    holder->packet.touch.header.size = BE32(sizeof(SS_TOUCH_PACKET) - sizeof(uint32_t));
    holder->packet.touch.header.magic = LE32(SS_TOUCH_MAGIC);
    holder->packet.touch.eventType = eventType;
    holder->packet.touch.pointerId = LE32(pointerId);
    holder->packet.touch.rotation = LE16(rotation);
    memset(holder->packet.touch.zero, 0, sizeof(holder->packet.touch.zero));
    floatToNetfloat(x, holder->packet.touch.x);
    floatToNetfloat(y, holder->packet.touch.y);
    floatToNetfloat(pressureOrDistance, holder->packet.touch.pressureOrDistance);
    floatToNetfloat(contactAreaMajor, holder->packet.touch.contactAreaMajor);
    floatToNetfloat(contactAreaMinor, holder->packet.touch.contactAreaMinor);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

int LiSendPenEvent(uint8_t eventType, uint8_t toolType, uint8_t penButtons,
                   float x, float y, float pressureOrDistance,
                   float contactAreaMajor, float contactAreaMinor,
                   uint16_t rotation, uint8_t tilt) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // This is a protocol extension only supported with Sunshine
    if (!(SunshineFeatureFlags & LI_FF_PEN_TOUCH_EVENTS)) {
        return LI_ERR_UNSUPPORTED;
    }

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_PEN;

    // Allow move and hover events to be dropped if a newer one arrives (if no buttons or tool changed),
    // but don't allow state changing events like up/down/leave events to be dropped.
    holder->enetPacketFlags = (TOUCH_EVENT_IS_BATCHABLE(eventType) &&
                               penButtons == currentPenButtonState &&
                               toolType == currentPenToolType) ? 0 : ENET_PACKET_FLAG_RELIABLE;
    currentPenButtonState = penButtons;
    currentPenToolType = toolType;

    holder->packet.pen.header.size = BE32(sizeof(SS_PEN_PACKET) - sizeof(uint32_t));
    holder->packet.pen.header.magic = LE32(SS_PEN_MAGIC);
    holder->packet.pen.eventType = eventType;
    holder->packet.pen.toolType = toolType;
    holder->packet.pen.penButtons = penButtons;
    memset(holder->packet.pen.zero, 0, sizeof(holder->packet.pen.zero));
    floatToNetfloat(x, holder->packet.pen.x);
    floatToNetfloat(y, holder->packet.pen.y);
    floatToNetfloat(pressureOrDistance, holder->packet.pen.pressureOrDistance);
    holder->packet.pen.rotation = LE16(rotation);
    holder->packet.pen.tilt = tilt;
    memset(holder->packet.pen.zero2, 0, sizeof(holder->packet.pen.zero2));
    floatToNetfloat(contactAreaMajor, holder->packet.pen.contactAreaMajor);
    floatToNetfloat(contactAreaMinor, holder->packet.pen.contactAreaMinor);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

static int sendControllerArrivalEvent(uint8_t controllerNumber, uint16_t activeGamepadMask, uint8_t type,
                                 uint32_t supportedButtonFlags, uint16_t capabilities, uint64_t speakerOwner) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // Sunshine supports up to 16 controllers
    controllerNumber %= MAX_GAMEPADS;

    // Always set the older touchpad cap if we have dual touchpads
    if (capabilities & LI_CCAP_DUAL_TOUCHPAD) {
        capabilities |= LI_CCAP_TOUCHPAD;
    }

    // The arrival event is only supported by Sunshine
    if (IS_SUNSHINE()) {
        holder = allocatePacketHolder(0);
        if (holder == NULL) {
            return -1;
        }

        // Send each controller on a separate channel
        holder->channelId = CTRL_CHANNEL_GAMEPAD_BASE + controllerNumber;
        holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;

        holder->packet.controllerArrival.header.size = BE32(sizeof(SS_CONTROLLER_ARRIVAL_PACKET) - sizeof(uint32_t));
        holder->packet.controllerArrival.header.magic = LE32(SS_CONTROLLER_ARRIVAL_MAGIC);
        holder->packet.controllerArrival.controllerNumber = controllerNumber;
        holder->packet.controllerArrival.type = type;
        holder->packet.controllerArrival.capabilities = LE16(capabilities);
        holder->packet.controllerArrival.supportedButtonFlags = LE32(supportedButtonFlags);

        // Binding is a prefix of this admitted arrival, not a separate queue
        // item. Keep exactly the baseline arrival+MC capacity/allocation cost.
        holder->speakerOwner = speakerOwner;
        err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
        if (err != LBQ_SUCCESS) {
            LC_ASSERT(err == LBQ_BOUND_EXCEEDED || err == LBQ_INTERRUPTED);
            Limelog("Input queue reached maximum size limit\n");
            freePacketHolder(holder);
            return err;
        }
        atomic_store_explicit(&gamepadArrivalUs[controllerNumber % MAX_GAMEPADS], PltGetMicroseconds(),
                              memory_order_release);
    }

    // Send a MC event just in case the host software doesn't support arrival events.
    return LiSendMultiControllerEvent(controllerNumber, activeGamepadMask, 0, 0, 0, 0, 0, 0, 0);
}

int LiSendControllerSpeakerArrivalEvent(uint8_t controllerNumber, uint16_t activeGamepadMask,
    uint8_t type, uint32_t supportedButtonFlags, uint16_t capabilities, uint64_t speakerOwner) {
    if (!atomic_load_explicit(&initialized, memory_order_acquire)) return -2;
    if (controllerNumber >= MAX_GAMEPADS) return -1;
    if (!(IS_SUNSHINE() && ControllerSpeakerPcmCallback && speakerOwner &&
          type == LI_CTYPE_PS && (capabilities & LI_CCAP_PS_SPEAKER_PCM))) {
        speakerOwner = 0;
        if (type == LI_CTYPE_PS) capabilities &= ~LI_CCAP_PS_SPEAKER_PCM;
    }
    return sendControllerArrivalEvent(controllerNumber, activeGamepadMask, type,
                                      supportedButtonFlags, capabilities, speakerOwner);
}

int LiSendControllerArrivalEvent(uint8_t controllerNumber, uint16_t activeGamepadMask,
    uint8_t type, uint32_t supportedButtonFlags, uint16_t capabilities) {
    return sendControllerArrivalEvent(controllerNumber, activeGamepadMask, type,
                                      supportedButtonFlags, capabilities, 0);
}

int LiSendControllerTouchEvent2(uint8_t controllerNumber, uint8_t eventType, uint8_t touchpadIndex, uint32_t pointerId, float x, float y, float pressure) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // This is a protocol extension only supported with Sunshine
    if (!(SunshineFeatureFlags & LI_FF_CONTROLLER_TOUCH_EVENTS)) {
        return LI_ERR_UNSUPPORTED;
    }

    // Sunshine supports up to 16 controllers
    controllerNumber %= MAX_GAMEPADS;

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    // Send each controller on a separate channel
    holder->channelId = CTRL_CHANNEL_GAMEPAD_BASE + controllerNumber;

    // Allow move and hover events to be dropped if a newer one arrives, but don't allow
    // state changing events like up/down/leave events to be dropped.
    holder->enetPacketFlags = TOUCH_EVENT_IS_BATCHABLE(eventType) ? 0 : ENET_PACKET_FLAG_RELIABLE;

    holder->packet.controllerTouch.header.size = BE32(sizeof(SS_CONTROLLER_TOUCH_PACKET) - sizeof(uint32_t));
    holder->packet.controllerTouch.header.magic = LE32(SS_CONTROLLER_TOUCH_MAGIC);
    holder->packet.controllerTouch.controllerNumber = controllerNumber;
    holder->packet.controllerTouch.eventType = eventType;
    memset(&holder->packet.controllerTouch.zero, 0, sizeof(holder->packet.controllerTouch.zero));
    holder->packet.controllerTouch.touchpadIndex = touchpadIndex;
    holder->packet.controllerTouch.pointerId = LE32(pointerId);
    floatToNetfloat(x, holder->packet.controllerTouch.x);
    floatToNetfloat(y, holder->packet.controllerTouch.y);
    floatToNetfloat(pressure, holder->packet.controllerTouch.pressure);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

int LiSendControllerTouchEvent(uint8_t controllerNumber, uint8_t eventType, uint32_t pointerId, float x, float y, float pressure) {
    return LiSendControllerTouchEvent2(controllerNumber, eventType, 0, pointerId, x, y, pressure);
}

int LiSendControllerMotionEvent(uint8_t controllerNumber, uint8_t motionType, float x, float y, float z) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // Check for valid motion type values
    if (motionType <= 0 || motionType - 1 >= MAX_MOTION_EVENTS) {
        LC_ASSERT(motionType > 0);
        LC_ASSERT(motionType - 1 < MAX_MOTION_EVENTS);
        return -3;
    }

    // This is a protocol extension only supported with Sunshine
    if (!(SunshineFeatureFlags & LI_FF_CONTROLLER_TOUCH_EVENTS)) {
        return LI_ERR_UNSUPPORTED;
    }

    // Sunshine supports up to 16 controllers
    controllerNumber %= MAX_GAMEPADS;

    PltLockMutex(&batchedInputMutex);

    currentGamepadSensorState[controllerNumber][motionType - 1].x = x;
    currentGamepadSensorState[controllerNumber][motionType - 1].y = y;
    currentGamepadSensorState[controllerNumber][motionType - 1].z = z;

    // Queue a packet holder if this is the only pending sensor event
    if (!currentGamepadSensorState[controllerNumber][motionType - 1].dirty) {
        // Set the dirty flag to claim ownership of inserting the packet holder
        // and unlock to allow other threads to enqueue or process input.
        currentGamepadSensorState[controllerNumber][motionType - 1].dirty = true;
        PltUnlockMutex(&batchedInputMutex);

        holder = allocatePacketHolder(0);
        if (holder == NULL) {
            PltLockMutex(&batchedInputMutex);
            currentGamepadSensorState[controllerNumber][motionType - 1].dirty = false;
            PltUnlockMutex(&batchedInputMutex);
            return -1;
        }

        // Send each controller on a separate channel specific to motion sensors
        holder->channelId = CTRL_CHANNEL_SENSOR_BASE + controllerNumber;

        holder->packet.controllerMotion.header.size = BE32(sizeof(SS_CONTROLLER_MOTION_PACKET) - sizeof(uint32_t));
        holder->packet.controllerMotion.header.magic = LE32(SS_CONTROLLER_MOTION_MAGIC);
        holder->packet.controllerMotion.controllerNumber = controllerNumber;
        holder->packet.controllerMotion.motionType = motionType;
        memset(holder->packet.controllerMotion.zero, 0, sizeof(holder->packet.controllerMotion.zero));

        // Remaining fields are set in the input thread based on the latest currentGamepadSensorState values

        err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
        if (err != LBQ_SUCCESS) {
            LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
            Limelog("Input queue reached maximum size limit\n");
            freePacketHolder(holder);

            // We weren't able to insert the entry, so let the next call try again
            PltLockMutex(&batchedInputMutex);
            currentGamepadSensorState[controllerNumber][motionType - 1].dirty = false;
            PltUnlockMutex(&batchedInputMutex);
        }
    }
    else {
        // There's already a packet holder queued to send this event
        PltUnlockMutex(&batchedInputMutex);
        err = 0;
    }

    return err;
}

int LiSendControllerBatteryEvent(uint8_t controllerNumber, uint8_t batteryState, uint8_t batteryPercentage) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    // This is a protocol extension only supported with Sunshine
    if (!IS_SUNSHINE()) {
        return LI_ERR_UNSUPPORTED;
    }

    // Sunshine supports up to 16 controllers
    controllerNumber %= MAX_GAMEPADS;

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    // Send each controller on a separate channel
    holder->channelId = CTRL_CHANNEL_GAMEPAD_BASE + controllerNumber;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;

    holder->packet.controllerBattery.header.size = BE32(sizeof(SS_CONTROLLER_BATTERY_PACKET) - sizeof(uint32_t));
    holder->packet.controllerBattery.header.magic = LE32(SS_CONTROLLER_BATTERY_MAGIC);
    holder->packet.controllerBattery.controllerNumber = controllerNumber;
    holder->packet.controllerBattery.batteryState = batteryState;
    holder->packet.controllerBattery.batteryPercentage = batteryPercentage;
    memset(holder->packet.controllerBattery.zero, 0, sizeof(holder->packet.controllerBattery.zero));

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

// Copies at most sizeof(dst) - 1 characters, NUL terminates, and replaces anything outside
// printable ASCII with '?': the host logs these and hands them to a kernel driver.
static void copyAttributeString(char* dst, size_t dstSize, const char* src) {
    size_t i;

    memset(dst, 0, dstSize);
    if (src == NULL) {
        return;
    }
    for (i = 0; i + 1 < dstSize && src[i] != '\0'; i++) {
        dst[i] = (src[i] >= 0x20 && src[i] <= 0x7E) ? src[i] : '?';
    }
}

int LiSendSteamControllerAttributesEvent(uint8_t controllerNumber, const LI_STEAM_CONTROLLER_ATTRIBUTES* attributes) {
    PPACKET_HOLDER holder;
    PSS_STEAM_CONTROLLER_ATTRIBUTES_PACKET packet;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    if (attributes == NULL) {
        return -1;
    }

    // This is a protocol extension only supported with Sunshine-derived hosts
    if (!IS_SUNSHINE()) {
        return LI_ERR_UNSUPPORTED;
    }

    // Sunshine supports up to 16 controllers
    controllerNumber %= MAX_GAMEPADS;

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    // Same channel as the arrival event, reliable: the host sees the arrival first
    holder->channelId = CTRL_CHANNEL_GAMEPAD_BASE + controllerNumber;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;

    packet = &holder->packet.steamControllerAttributes;
    packet->header.size = BE32(sizeof(SS_STEAM_CONTROLLER_ATTRIBUTES_PACKET) - sizeof(uint32_t));
    packet->header.magic = LE32(SS_STEAM_CONTROLLER_ATTRIBUTES_MAGIC);
    packet->controllerNumber = controllerNumber;
    packet->transport = attributes->transport;
    packet->validMask = attributes->validMask;
    packet->reserved = 0;
    packet->firmwareBuildTime = LE32(attributes->firmwareBuildTime);
    packet->bootloaderBuildTime = LE32(attributes->bootloaderBuildTime);
    packet->boardRevision = LE32(attributes->boardRevision);
    packet->capabilities = LE32(attributes->capabilities);
    packet->radioFirmwareBuildTime = LE32(attributes->radioFirmwareBuildTime);
    packet->dongleFirmwareBuildTime = LE32(attributes->dongleFirmwareBuildTime);
    copyAttributeString(packet->buildId, sizeof(packet->buildId), attributes->buildId);
    copyAttributeString(packet->unitSerial, sizeof(packet->unitSerial), attributes->unitSerial);
    copyAttributeString(packet->boardSerial, sizeof(packet->boardSerial), attributes->boardSerial);

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED || err == LBQ_INTERRUPTED);  // interrupted while stopping
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

int LiSendDualSenseAudioStatusEvent(uint8_t controllerNumber, uint8_t flags) {
    PPACKET_HOLDER holder;
    int err;

    if (!atomic_load_explicit(&initialized, memory_order_acquire)) {
        return -2;
    }

    if (!IS_SUNSHINE()) {
        return LI_ERR_UNSUPPORTED;
    }

    if (controllerNumber >= MAX_GAMEPADS || (flags & ~ML_DS_AUDIO_STATUS_MASK) != 0) {
        return -1;
    }

    holder = allocatePacketHolder(0);
    if (holder == NULL) {
        return -1;
    }

    holder->channelId = CTRL_CHANNEL_GAMEPAD_BASE + controllerNumber;
    holder->enetPacketFlags = ENET_PACKET_FLAG_RELIABLE;
    if (!MlDualSenseAudioStatusBuild(holder->packet.dualSenseAudioStatus,
                                     ML_DUALSENSE_AUDIO_STATUS_SIZE,
                                     controllerNumber, flags)) {
        freePacketHolder(holder);
        return -1;
    }

    err = LbqOfferQueueItem(&packetQueue, holder, &holder->entry);
    if (err != LBQ_SUCCESS) {
        LC_ASSERT(err == LBQ_BOUND_EXCEEDED || err == LBQ_INTERRUPTED);
        Limelog("Input queue reached maximum size limit\n");
        freePacketHolder(holder);
    }

    return err;
}

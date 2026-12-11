#pragma once

#include <stdint.h>

#pragma pack(push, 1)

// netfloat is just a little-endian float in byte form
// for network transmission.
typedef uint8_t netfloat[4];

typedef struct _NV_INPUT_HEADER {
    uint32_t size; // Size of packet (excluding this field) - Big Endian
    uint32_t magic; // Packet type - Little Endian
} NV_INPUT_HEADER, *PNV_INPUT_HEADER;

#define ENABLE_HAPTICS_MAGIC 0x0000000D
typedef struct _NV_HAPTICS_PACKET {
    NV_INPUT_HEADER header;
    uint16_t enable;
} NV_HAPTICS_PACKET, *PNV_HAPTICS_PACKET;

#define KEY_DOWN_EVENT_MAGIC 0x00000003
#define KEY_UP_EVENT_MAGIC 0x00000004
typedef struct _NV_KEYBOARD_PACKET {
    NV_INPUT_HEADER header;
    char flags; // Sunshine extension (always 0 for GFE)
    short keyCode;
    char modifiers;
    short zero2;
} NV_KEYBOARD_PACKET, *PNV_KEYBOARD_PACKET;

#define UTF8_TEXT_EVENT_MAGIC 0x00000017
#define UTF8_TEXT_EVENT_MAX_COUNT 32
typedef struct _NV_UNICODE_PACKET {
    NV_INPUT_HEADER header;
    char text[UTF8_TEXT_EVENT_MAX_COUNT];
} NV_UNICODE_PACKET, *PNV_UNICODE_PACKET;

#define MOUSE_MOVE_REL_MAGIC 0x00000007
typedef struct _NV_REL_MOUSE_MOVE_PACKET {
    NV_INPUT_HEADER header;
    short deltaX;
    short deltaY;
} NV_REL_MOUSE_MOVE_PACKET, *PNV_REL_MOUSE_MOVE_PACKET;

#define MOUSE_MOVE_ABS_MAGIC 0x00000005
typedef struct _NV_ABS_MOUSE_MOVE_PACKET {
    NV_INPUT_HEADER header;

    short x;
    short y;

    short unused;

    // Used on the server-side as a reference to scale x and y
    // to screen coordinates.
    short width;
    short height;
} NV_ABS_MOUSE_MOVE_PACKET, *PNV_ABS_MOUSE_MOVE_PACKET;

#define MOUSE_BUTTON_DOWN_EVENT_MAGIC 0x00000008
#define MOUSE_BUTTON_UP_EVENT_MAGIC 0x00000009
typedef struct _NV_MOUSE_BUTTON_PACKET {
    NV_INPUT_HEADER header;
    uint8_t button;
} NV_MOUSE_BUTTON_PACKET, *PNV_MOUSE_BUTTON_PACKET;

#define MULTI_CONTROLLER_MAGIC 0x0000000C
#define MC_HEADER_B 0x001A
#define MC_MID_B 0x0014
#define MC_TAIL_A 0x009C
#define MC_TAIL_B 0x0055
typedef struct _NV_MULTI_CONTROLLER_PACKET {
    NV_INPUT_HEADER header;
    short headerB;
    short controllerNumber;
    short activeGamepadMask;
    short midB;
    short buttonFlags;
    unsigned char leftTrigger;
    unsigned char rightTrigger;
    short leftStickX;
    short leftStickY;
    short rightStickX;
    short rightStickY;
    short tailA;
    short buttonFlags2; // Sunshine protocol extension (always 0 for GFE)
    short tailB;
} NV_MULTI_CONTROLLER_PACKET, *PNV_MULTI_CONTROLLER_PACKET;

#define SCROLL_MAGIC 0x0000000A
typedef struct _NV_SCROLL_PACKET {
    NV_INPUT_HEADER header;
    short scrollAmt1;
    short scrollAmt2;
    short zero3;
} NV_SCROLL_PACKET, *PNV_SCROLL_PACKET;

#define SS_HSCROLL_MAGIC 0x55000001
typedef struct _SS_HSCROLL_PACKET {
    NV_INPUT_HEADER header;
    short scrollAmount;
} SS_HSCROLL_PACKET, *PSS_HSCROLL_PACKET;

#define SS_TOUCH_MAGIC 0x55000002
typedef struct _SS_TOUCH_PACKET {
    NV_INPUT_HEADER header;
    uint8_t eventType;
    uint8_t zero[1]; // Alignment/reserved
    uint16_t rotation;
    uint32_t pointerId;
    netfloat x;
    netfloat y;
    netfloat pressureOrDistance;
    netfloat contactAreaMajor;
    netfloat contactAreaMinor;
} SS_TOUCH_PACKET, *PSS_TOUCH_PACKET;

#define SS_PEN_MAGIC 0x55000003
typedef struct _SS_PEN_PACKET {
    NV_INPUT_HEADER header;
    uint8_t eventType;
    uint8_t toolType;
    uint8_t penButtons;
    uint8_t zero[1]; // Alignment/reserved
    netfloat x;
    netfloat y;
    netfloat pressureOrDistance;
    uint16_t rotation;
    uint8_t tilt;
    uint8_t zero2[1];
    netfloat contactAreaMajor;
    netfloat contactAreaMinor;
} SS_PEN_PACKET, *PSS_PEN_PACKET;

#define SS_CONTROLLER_ARRIVAL_MAGIC 0x55000004
typedef struct _SS_CONTROLLER_ARRIVAL_PACKET {
    NV_INPUT_HEADER header;
    uint8_t controllerNumber;
    uint8_t type;
    uint16_t capabilities;
    uint32_t supportedButtonFlags;
} SS_CONTROLLER_ARRIVAL_PACKET, *PSS_CONTROLLER_ARRIVAL_PACKET;

#define SS_CONTROLLER_TOUCH_MAGIC 0x55000005
typedef struct _SS_CONTROLLER_TOUCH_PACKET {
    NV_INPUT_HEADER header;
    uint8_t controllerNumber;
    uint8_t eventType;
    uint8_t zero; // Alignment/reserved
    uint8_t touchpadIndex;
    uint32_t pointerId;
    netfloat x;
    netfloat y;
    netfloat pressure;
} SS_CONTROLLER_TOUCH_PACKET, *PSS_CONTROLLER_TOUCH_PACKET;

#define SS_CONTROLLER_MOTION_MAGIC 0x55000006
typedef struct _SS_CONTROLLER_MOTION_PACKET {
    NV_INPUT_HEADER header;
    uint8_t controllerNumber;
    uint8_t motionType;
    uint8_t zero[2]; // Alignment/reserved
    netfloat x;
    netfloat y;
    netfloat z;
} SS_CONTROLLER_MOTION_PACKET, *PSS_CONTROLLER_MOTION_PACKET;

#define SS_CONTROLLER_BATTERY_MAGIC 0x55000007
typedef struct _SS_CONTROLLER_BATTERY_PACKET {
    NV_INPUT_HEADER header;
    uint8_t controllerNumber;
    uint8_t batteryState;
    uint8_t batteryPercentage;
    uint8_t zero[1]; // Alignment/reserved
} SS_CONTROLLER_BATTERY_PACKET, *PSS_CONTROLLER_BATTERY_PACKET;

// Vibepollo extension: the real Steam Controller's firmware attributes (LiSendSteamControllerAttributesEvent)
#define SS_STEAM_CONTROLLER_ATTRIBUTES_MAGIC 0x55000008
typedef struct _SS_STEAM_CONTROLLER_ATTRIBUTES_PACKET {
    NV_INPUT_HEADER header;
    uint8_t controllerNumber;
    uint8_t transport;                 // LI_SCATTR_TRANSPORT_*
    uint8_t validMask;                 // LI_SCATTR_* bits
    uint8_t reserved;                  // zero
    uint32_t firmwareBuildTime;        // all u32 fields little endian, like the arrival packet
    uint32_t bootloaderBuildTime;
    uint32_t boardRevision;
    uint32_t capabilities;
    uint32_t radioFirmwareBuildTime;
    uint32_t dongleFirmwareBuildTime;
    char buildId[16];                  // NUL padded, printable ASCII
    char unitSerial[16];
    char boardSerial[16];
} SS_STEAM_CONTROLLER_ATTRIBUTES_PACKET, *PSS_STEAM_CONTROLLER_ATTRIBUTES_PACKET;

// !ink: relative mouse as running totals (agreed with the host, "input
// running totals", step 3 of the faster input path). Only sent when the host
// lists "input_running_totals" in the features of /api/abr/capabilities;
// absolute (desktop) mouse stays on MOUSE_MOVE_ABS. Sent ENET_PACKET_FLAG_UNSEQUENCED
// on CTRL_CHANNEL_MOUSE (no new ENet channel), so a lost packet never holds
// a later one: the next packet carries the newer totals and heals it.
// All fields little-endian except header.size (big-endian, as every packet).
// Host rules:
//  - seq: newer if (int16_t)(seq - lastSeq) > 0; older or equal is ignored.
//  - totalX/totalY wrap; the host moves by (int32_t)(total - lastTotal).
//  - Totals start at 0 for every stream on both sides, so the first packet
//    moves by its full total. A step of more than 65535 on either axis is a
//    client reset: the host re-bases, moves nothing, and logs it.
//  - events[0..eventCount-1] are the newest button/wheel events, oldest
//    first, each with its own sequence; the host applies those newer than
//    the last it applied (same wrap rule), in order.
// Client rules: after any button/wheel event the latest packet is re-sent
// at about +4, +16 and +50 ms, so a release is not lost when the mouse then
// stops moving.
#define INK_MOUSE_TOTALS_MAGIC 0x494E0001
#define INK_MOUSE_TOTALS_VERSION 1
#define INK_MOUSE_TOTALS_MAX_EVENTS 8
#define INK_MOUSE_EVENT_BUTTON_DOWN 1
#define INK_MOUSE_EVENT_BUTTON_UP   2
#define INK_MOUSE_EVENT_VSCROLL     3
#define INK_MOUSE_EVENT_HSCROLL     4
typedef struct _INK_MOUSE_EVENT {
    uint16_t seq;       // event sequence, wraps
    uint8_t type;       // INK_MOUSE_EVENT_*
    uint8_t button;     // BUTTON_* for button events, else 0
    int16_t amount;     // scroll amount in WHEEL_DELTA units, else 0
    uint16_t reserved;  // 0
} INK_MOUSE_EVENT;      // 8 bytes
typedef struct _INK_MOUSE_TOTALS_PACKET {
    NV_INPUT_HEADER header;   // size = sizeof(packet) - 4 (fixed, 84 bytes total)
    uint8_t version;          // INK_MOUSE_TOTALS_VERSION
    uint8_t eventCount;       // 0..8 valid entries in events
    uint16_t seq;             // packet sequence, wraps
    uint32_t totalX;          // running sum of relative X, wraps
    uint32_t totalY;          // running sum of relative Y (+Y down), wraps
    INK_MOUSE_EVENT events[INK_MOUSE_TOTALS_MAX_EVENTS];
} INK_MOUSE_TOTALS_PACKET;

// !ink (agreed with the host): gamepad state as latest-wins. Full state in
// every packet plus a 16-bit sequence, sent ENET_PACKET_FLAG_UNSEQUENCED on
// the controller's own channel (CTRL_CHANNEL_GAMEPAD_BASE + number), so a
// lost packet never holds a later one. Sticks and triggers: the host applies
// only packets newer than the last ((int16_t)(seq - lastSeq) > 0). Buttons:
// changes[] carries the newest 4 button-state changes, oldest first, each
// with its own sequence; the host applies those newer than the last applied,
// in order, before the packet's state, so a quick tap (press then release)
// still reaches the game when the press packet is lost. Client re-sends the
// latest packet at +4, +16 and +50 ms after a button change. Feature string:
// "input_gamepad_latest". Arrival, motion, touch, battery stay on old packets.
// A state packet for a controller the host has not seen arrive creates a pad
// with the default type, like MULTI_CONTROLLER does.
#define INK_GAMEPAD_STATE_MAGIC 0x494E0002
#define INK_GAMEPAD_STATE_VERSION 1
#define INK_GAMEPAD_MAX_CHANGES 4
typedef struct _INK_GAMEPAD_CHANGE {
    uint16_t seq;          // change sequence, wraps
    uint16_t reserved;     // 0
    uint32_t buttonFlags;  // full button state after this change
} INK_GAMEPAD_CHANGE;      // 8 bytes
typedef struct _INK_GAMEPAD_STATE_PACKET {
    NV_INPUT_HEADER header;    // size BE = sizeof - 4, magic LE
    uint8_t version;           // INK_GAMEPAD_STATE_VERSION
    uint8_t controllerNumber;
    uint16_t activeGamepadMask;
    uint16_t seq;              // packet sequence, wraps (per controller)
    uint8_t changeCount;       // 0..4 valid entries in changes
    uint8_t reserved;          // 0
    uint32_t buttonFlags;      // current buttons (low 16 = buttonFlags, high 16 = buttonFlags2)
    uint8_t leftTrigger;
    uint8_t rightTrigger;
    int16_t leftStickX;
    int16_t leftStickY;
    int16_t rightStickX;
    int16_t rightStickY;
    uint16_t reserved2;        // 0
    INK_GAMEPAD_CHANGE changes[INK_GAMEPAD_MAX_CHANGES];
} INK_GAMEPAD_STATE_PACKET;

#pragma pack(pop)

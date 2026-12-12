#pragma once
// Messages between PicoA (the brain) and PicoB (the body), sent with link.h.
// Bodies are packed little-endian structs in SI units (m, rad, s); both Picos
// build from this one header, so the layout can't drift between them.
// Bump LINK_PROTOCOL_VERSION whenever a message changes: PicoB keeps the motors
// off until it has heard a HELLO carrying its own version.
// Robot frame: x forward, y left, z up. Angles: + = turned left, nose up, left side up.
#include <stdbool.h>
#include <stdint.h>

#define LINK_PROTOCOL_VERSION 8

// Timing both sides rely on.
#define LINK_HELLO_PERIOD_US   1000000 // HELLO repeats until answered
#define LINK_CONTROL_PERIOD_US 50000   // PicoA sends CONTROL this often, and at once when the motors switch
#define LINK_DRIVE_TIMEOUT_US  250000  // PicoB stops the motors without a CONTROL this long
#define LINK_ODOMETRY_PERIOD_US    20000   // PicoB sends ODOMETRY at 50 Hz
// The IMU measures 416 times a second; PicoB averages each 4 of its samples into one
// imu_record_t (104 a second) and sends each as soon as it is made.
#define IMU_RECORD_SAMPLES     4
#define IMU_RECORD_PERIOD_US   9615    // 4 / 416 Hz, on the sensor's own clock (it may run a little off)

enum {
    MESSAGE_HELLO = 1, // both ways, hello_message_t: each side repeats it until answered
    MESSAGE_CONTROL,   // A -> B, control_message_t, every LINK_CONTROL_PERIOD_US
    MESSAGE_ODOMETRY,  // B -> A, odometry_report_t, every LINK_ODOMETRY_PERIOD_US
    MESSAGE_LOG,       // B -> A, text without terminator: an answer's line, or an event (a safety stop)
    MESSAGE_IMU,       // B -> A, imu_record_t, one each IMU_RECORD_PERIOD_US, from PicoB's start
    MESSAGE_COMMAND,   // A -> B, command_message_t: one of PicoB's commands (picoB/app/console.h), as text
    MESSAGE_DONE,      // B -> A, done_message_t: the command has ended; its LOG lines came just before
};

// Debug data is an answer or an event, never a stream (doc/COMMUNICATION_PLAN.md).
// PicoB's commands travel as text, so a new one needs only PicoB's firmware: PicoA
// passes them through ("picob <text>", picoA/app/commands.h). PicoB runs a command at
// once, start to end: its LOG lines and DONE go back to back.
#define LINK_COMMAND_TEXT_MAX  63      // LINK_MAX_BODY (link.h) less the id: both ends check it
#define LINK_COMMAND_TIMEOUT_US 1000000 // PicoA gives up waiting for the DONE after this

typedef struct __attribute__((packed)) {
    uint8_t version;  // LINK_PROTOCOL_VERSION
    bool is_reply;    // answering the other side's HELLO; replies are not answered
} hello_message_t;

// What PicoA wants, repeated (the repeats are the retry). PicoB acts on motors_on only
// when request is new (PicoB echoes the last in odometry_report_t.motors_request): on
// clears a safety stop; a repeat after a stop doesn't undo it. Motors on: PicoB
// switches them on first, then takes the speed. Once PicoA sees a safety stop it sends
// motors off and speed 0 until it asks again, so a PicoB that restarts (its last
// request back to 0) never switches the motors on by itself.
typedef struct __attribute__((packed)) {
    bool motors_on;
    uint8_t request;  // 1-255, a new one with each switch; 0 is PicoB's "none yet"
    float v_mps;      // forward speed
    float w_radps;    // turn rate, + = left
} control_message_t;

// The body is the id, then the text: printable ASCII, no terminator, 1 to LINK_COMMAND_TEXT_MAX bytes.
typedef struct __attribute__((packed)) {
    uint8_t id;       // numbers each command; the ANSWER echoes it
    char text[LINK_COMMAND_TEXT_MAX];
} command_message_t;

typedef struct __attribute__((packed)) {
    uint8_t id;       // the COMMAND's
    bool ok;          // false: not a command, or a value refused (the LOG lines before say why)
    uint8_t lines;    // LOG lines PicoB sent for it: PicoA can tell if some were lost
} done_message_t;

// Why PicoB switched the motors off by itself. The motors stay off until PicoA
// switches them on again, which clears the reason. Texts fit in a LOG message.
// The wheel stops: a wheel on that side didn't follow its target (jammed, no encoder
// signal, or turning the wrong way). Tilt: pitch or roll too large (lifted,
// tipping over, climbing something). The limits are in picoB/app/drive.h.
enum { STOP_NONE, STOP_NO_DRIVE, STOP_LEFT_WHEELS, STOP_RIGHT_WHEELS, STOP_TILT };

static inline const char *stop_reason_text(uint8_t reason) {
    switch (reason) {
    case STOP_NONE: return "none";
    case STOP_NO_DRIVE: return "drive commands stopped arriving";
    case STOP_LEFT_WHEELS: return "left wheels not following (jam/encoder)";
    case STOP_RIGHT_WHEELS: return "right wheels not following (jam/encoder)";
    case STOP_TILT: return "tilted too far";
    default: return "unknown";
    }
}

// How PicoB has moved since it started. t_us: when PicoB sent it, on its clock (PicoA
// learns the clocks' offset from it, body.c). The odometry in it is from PicoB's latest
// IMU sample, up to one sample period (2.4 ms) earlier: ~0.1° at a fast turn, ignored.
typedef struct __attribute__((packed)) {
    uint32_t t_us;
    float x_m, y_m;          // x = forward at PicoB's start
    float yaw_rad;           // not wrapped: a full left turn adds 2π
    float v_mps, w_radps;
    float pitch_rad, roll_rad;
    bool stationary;         // wheels and gyro still for 0.5 s
    bool motors_on;
    uint8_t stop_reason;     // STOP_*: why PicoB switched the motors off by itself
    uint8_t motors_request;  // the last CONTROL request PicoB acted on (0 = none since it started)
    bool imu_error;          // no IMU: odometry is frozen and the motors stay off
} odometry_report_t;

// The IMU as it measured (doc/DATA_FLOW_PLAN.md, the imu record): IMU_RECORD_SAMPLES
// samples averaged (rounded to the nearest count, halves away from zero), in the
// sensor's own int16 counts and axes, nothing taken out (the gyro's bias neither):
// raw, for the PC to do its own. Scale: acceleration 0.061 mg a count (±2 g), gyro 8.75 mdps
// a count (±250 °/s) (picoB/drivers/imu.h). The sensor's axes turn into the robot's by
// imu.robot_from_sensor in common/mounting.json. t_us: the middle of the times PicoB
// read its samples (each a small, steady lag after the sensor measured it, with up to
// a loop's jitter), on the sender's clock (PicoB's on the link; PicoA's once body.h
// has turned it). The 4 samples are always consecutive: a skipped one starts a new
// record, so it shows as a gap in the times.
typedef struct __attribute__((packed)) {
    uint32_t t_us;
    int16_t acceleration[3];        // x, y, z
    int16_t gyro[3];         // x, y, z
} imu_record_t;

#pragma once
// PicoB as PicoA sees it: the robot's wheels, odometry and tilt, its IMU as it
// measured, and its commands (console). Hides the link protocol: greeting PicoB and
// checking its version, repeating CONTROL (the motor switch and the speed) often
// enough for PicoB's safety stop, decoding PicoB's reports, passing a command on and
// waiting for its DONE, and the two clocks. PicoB's log lines are printed on PicoA's
// stdout as "B: ...". When PicoB switches the motors off by itself
// (a safety stop, see odometry_report_t.stop_reason), they stay off until the next
// body_motors(true).
#include <stdbool.h>
#include <stdint.h>
#include "link_messages.h"

void body_init(void);          // starts the link
void body_update(void);        // call every loop iteration
// PicoB has greeted us with our protocol version and its reports are arriving.
bool body_connected(void);
const odometry_report_t *body_odometry(void);     // latest report; all zero until the first one
// When the latest report was measured, on PicoA's clock (time_us_32()). PicoB's
// clock is translated from the reports' t_us: within ~0.1 ms once a few seconds of
// reports have arrived, and kept right as the two clocks drift apart.
uint32_t body_odometry_time_us(void);
// Every report, numbered from 1 as it arrives; the last BODY_ODOMETRY_KEPT are kept, so
// a loop iteration longer than a report period (20 ms) doesn't lose any. Report n
// and when it was measured (PicoA's clock); false if n isn't kept (any more).
#define BODY_ODOMETRY_KEPT 16
uint32_t body_odometry_count(void);
bool body_odometry_get(uint32_t n, odometry_report_t *report, uint32_t *t_us);
// The PC's correction (doc/OUTLINE_MAP_PLAN.md, step F; correction.h): from now on every
// report's pose (body_odometry(), body_odometry_get()) is PicoB's corrected by it; the
// reports kept are moved to it too. Replaces the one before (0 at power-up). Speeds,
// pitch and roll stay as PicoB sent them. pose.h's pose_correct() calls it.
void body_correct(float x_m, float y_m, float yaw_rad);
void body_correction(float *x_m, float *y_m, float *yaw_rad); // the one applied now
// PicoB's imu records (104 a second), their t_us turned into PicoA's clock as they
// arrive (as body_odometry_time_us()). Kept only once PicoB has greeted us with our
// version and its clock is known (its first report after a hello); others are
// dropped. The oldest not yet taken; false if none waits. The newest BODY_IMU_KEPT wait (~0.3 s); older ones not taken
// are lost, counted.
#define BODY_IMU_KEPT 32
bool body_imu_take(imu_record_t *r);
uint32_t body_imu_received(void); // records kept since power-up
uint32_t body_imu_lost(void);     // ...and lost: not taken in time
void body_motors(bool on);     // on also clears PicoB's safety stop; sent at once
void body_drive(float v_mps, float w_radps); // + = forward / turn left; held until changed

// One of PicoB's commands, as text (picoB/app/console.h): passed on as it is. Its
// answer lines are printed as they come ("B: ..."). False if PicoB isn't connected,
// one still waits, or the text is empty or longer than LINK_COMMAND_TEXT_MAX.
bool body_command(const char *text);
typedef enum {
    BODY_COMMAND_NONE,      // none sent, or its end already taken
    BODY_COMMAND_WAITING,
    BODY_COMMAND_OK,
    BODY_COMMAND_REFUSED,   // PicoB said why, in its lines
    BODY_COMMAND_NO_ANSWER, // no DONE within LINK_COMMAND_TIMEOUT_US: it may have run
} body_command_end_t;
// How the last command ended; each end is given once (then NONE). With OK or
// REFUSED, *lines_lost: lines PicoB sent that didn't arrive. Every PicoB line that
// arrives while one waits counts as its own (an event, a safety stop's line, is rare
// then): such a line can hide a lost one. Not worth more.
body_command_end_t body_command_ended(uint8_t *lines_lost);

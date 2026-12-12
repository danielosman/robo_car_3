// Host test for picoB/app/brain.c: the greeting and version lock, CONTROL (a new
// request switches the motors, then the speed is taken; repeats don't undo a safety
// stop), the safety stops (no CONTROL, drive faults) reported once (a tilt stop with
// the tilt watch), no IMU, the report rate, the imu records (each sent as made, in
// order, from the start), PicoB's commands (run at once: their lines, then DONE with
// the count), against a fake link with the test playing PicoA and a fake `drive`,
// odometry and console. Run from the repo root:
//   cc -std=c11 -Wall -Wextra -IpicoB/app/test/stubs -Icommon/test/fakes -Icommon -o build/test_brain picoB/app/test/test_brain.c && build/test_brain
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../brain.c"

// Fake drive and odometry: what brain.c uses of them.
static bool drive_on;
static drive_fault_t fault_now;
static float drive_v, drive_w;
static odometry_t odometry;
void drive_enable(bool on) { drive_on = on; if (on) fault_now = DRIVE_OK; }
bool drive_enabled(void) { return drive_on; }
void drive_set(float v_mps, float w_radps) { drive_v = v_mps; drive_w = w_radps; }
drive_fault_t drive_fault(void) { return fault_now; }
const odometry_t *odometry_get(void) { return &odometry; }
// Odometry's imu records: one made every 10 ms of run(), numbered in acceleration[0].
static imu_record_t imu_made[64];
static int n_made, n_taken;
static int watch_resets;
void odometry_tilt_watch_reset(void) { watch_resets++; }
// Fake console: "two" answers two lines, ok; anything else one line, refused.
static char last_command[LINK_COMMAND_TEXT_MAX + 1];
bool console_run(const char *text) {
    snprintf(last_command, sizeof last_command, "%s", text);
    if (!strcmp(text, "two")) { brain_log("one"); brain_log("two"); return true; }
    brain_log("not a command");
    return false;
}
void console_print_tilt_watch(void) { brain_log("tilt watch"); }
bool odometry_imu_take(imu_record_t *r) {
    if (n_taken == n_made) return false;
    *r = imu_made[n_taken++ % 64];
    return true;
}
static void make_imu(void) {
    assert(n_made - n_taken < 64);
    imu_record_t *r = &imu_made[n_made % 64];
    r->t_us = time_us_32();
    r->acceleration[0] = (int16_t)n_made; r->acceleration[1] = -1; r->acceleration[2] = 16384;
    r->gyro[0] = -32768; r->gyro[1] = 32767; r->gyro[2] = (int16_t)-n_made;
    n_made++;
}

// What PicoB sent since the last reset.
static int sent[16];
static odometry_report_t last_odometry;
static char last_log[LINK_MAX_BODY + 1];
static hello_message_t last_hello;
static imu_record_t last_imu;
static done_message_t last_done;
static int imu_out_of_order; // a record sent not right after the one before
static int hello_replies;
static control_message_t control; // what the test, as PicoA, wants

static void reset_counts(void) { memset(sent, 0, sizeof sent); hello_replies = 0; }

static void run(int ms) {
    for (int i = 0; i < ms; i++) {
        fake_now_us += 1000;
        static int ms_run;
        if (++ms_run % 10 == 0) make_imu();
        brain_update();
        for (int k = 0; k < fake_sent_n; k++) {
            const link_message_t *m = &fake_sent[k];
            sent[m->type]++;
            if (m->type == MESSAGE_ODOMETRY) memcpy(&last_odometry, m->body, sizeof last_odometry);
            if (m->type == MESSAGE_DONE) { assert(m->len == sizeof last_done); memcpy(&last_done, m->body, sizeof last_done); }
            if (m->type == MESSAGE_HELLO) { memcpy(&last_hello, m->body, sizeof last_hello); hello_replies += last_hello.is_reply; }
            if (m->type == MESSAGE_LOG) { memcpy(last_log, m->body, m->len); last_log[m->len] = '\0'; }
            if (m->type == MESSAGE_IMU) {
                assert(m->len == sizeof(imu_record_t));
                int16_t before = last_imu.acceleration[0];
                memcpy(&last_imu, m->body, sizeof last_imu);
                if (sent[MESSAGE_IMU] > 1 && last_imu.acceleration[0] != (int16_t)(before + 1)) imu_out_of_order++;
            }
        }
        fake_sent_n = 0;
    }
}

static void a_hello(uint8_t version, bool is_reply) {
    hello_message_t h = {.version = version, .is_reply = is_reply};
    fake_link_deliver(MESSAGE_HELLO, &h, sizeof h);
}
static void a_control(void) { fake_link_deliver(MESSAGE_CONTROL, &control, sizeof control); }
// PicoA switches the motors: a new request, sent at once.
static void a_motors(bool on) {
    control.motors_on = on;
    if (++control.request == 0) control.request = 1;
    a_control();
}
// PicoA keeps driving: CONTROL every 50 ms for `ms`.
static void run_driving(int ms, float v) {
    control.v_mps = v;
    for (int t = 0; t < ms; t += 50) { a_control(); run(50); }
}
static void a_command(uint8_t id, const char *text) {
    uint8_t body[LINK_MAX_BODY];
    body[0] = id;
    memcpy(body + 1, text, strlen(text));
    fake_link_deliver(MESSAGE_COMMAND, body, 1 + strlen(text));
}

int main(void) {
    fake_now_us = FAKE_CLOCK_WRAP_US - 3000000; // the clock wraps during the test
    brain_init(true);

    // The odometry report lost the peaks (jolt and tilt, 16 B) and the wheel distances (8 B);
    // an imu record is 16 B.
    assert(sizeof(odometry_report_t) == 37 && sizeof(imu_record_t) == 16);

    // Before PicoA greets: HELLO once a second, ODOMETRY at 50 Hz, nothing else by
    // itself; CONTROL and commands ignored; the imu records are sent as made (PicoA
    // decides which it keeps).
    a_motors(true);
    a_command(1, "two");
    run(2000);
    assert(sent[MESSAGE_HELLO] == 2 && hello_replies == 0);
    assert(sent[MESSAGE_ODOMETRY] >= 99 && sent[MESSAGE_ODOMETRY] <= 101);
    assert(sent[MESSAGE_DONE] == 0 && sent[MESSAGE_LOG] == 0);
    assert(!drive_on && last_odometry.motors_request == 0);
    assert(sent[MESSAGE_IMU] == 200 && imu_out_of_order == 0 && n_made == 200 && n_taken == n_made);

    // The wrong protocol version: answered, but the motors stay off.
    reset_counts();
    a_hello(LINK_PROTOCOL_VERSION + 1, false);
    a_motors(true);
    run(10);
    assert(hello_replies == 1 && strstr(last_log, "motors stay off"));
    assert(!drive_on);

    // The right version: greeted, stops its own HELLOs.
    a_hello(LINK_PROTOCOL_VERSION, false);
    run(10);
    reset_counts();
    run(2000);
    assert(sent[MESSAGE_HELLO] == 0);
    // Greeted: each imu record goes out in the loop it was made, unchanged, in order.
    assert(sent[MESSAGE_IMU] == 200 && imu_out_of_order == 0 && n_taken == n_made);
    assert(last_imu.acceleration[0] == (int16_t)(n_made - 1) && last_imu.acceleration[2] == 16384 && last_imu.gyro[0] == -32768 &&
           last_imu.gyro[1] == 32767 && last_imu.gyro[2] == (int16_t)-(n_made - 1) && last_imu.t_us == imu_made[(n_made - 1) % 64].t_us);
    // Several made in one loop (a long iteration): all sent, oldest first.
    reset_counts();
    make_imu(); make_imu(); make_imu();
    run(1);
    assert(sent[MESSAGE_IMU] == 3 && imu_out_of_order == 0 && last_imu.acceleration[0] == (int16_t)(n_made - 1));
    // A command runs at once: its lines, then DONE with their count and how it went.
    reset_counts();
    a_command(7, "two");
    run(1);
    assert(!strcmp(last_command, "two") && sent[MESSAGE_LOG] == 2 && sent[MESSAGE_DONE] == 1);
    assert(last_done.id == 7 && last_done.ok && last_done.lines == 2 && !strcmp(last_log, "two"));
    a_command(8, "nonsense");
    run(1);
    assert(last_done.id == 8 && !last_done.ok && last_done.lines == 1);
    a_command(9, "");                     // no text: not a command message
    run(1);
    assert(last_done.id == 8 && sent[MESSAGE_DONE] == 2);

    // Motors on with a speed in the same CONTROL: switched on first, then the speed
    // taken (switching on zeroes it); the tilt watch starts again.
    control.v_mps = 0.05f;
    int resets = watch_resets;
    a_motors(true);
    run(30);
    assert(drive_on && last_odometry.motors_on && last_odometry.motors_request == control.request);
    assert(drive_v == 0.05f && watch_resets == resets + 1);
    assert(strcmp(last_log, "Motors on") == 0);

    // CONTROL is applied; without it for 250 ms the motors go off, reported once.
    run_driving(500, 0.1f);
    assert(drive_on && drive_v == 0.1f);
    reset_counts();
    run(LINK_DRIVE_TIMEOUT_US / 1000 + 10);
    assert(!drive_on && last_odometry.stop_reason == STOP_NO_DRIVE && sent[MESSAGE_LOG] == 1);

    // A drive fault (tilt): motors off, reported once with the matching stop reason,
    // and the tilt watch with it.
    a_motors(true);
    run_driving(200, 0.1f);
    assert(drive_on && last_odometry.stop_reason == STOP_NONE);
    drive_on = false;
    fault_now = DRIVE_TILTED;            // what drive_update() does
    reset_counts();
    // The repeats of the request already acted on (PicoA hadn't seen our ODOMETRY yet)
    // don't undo the stop.
    run_driving(500, 0.1f);
    assert(!drive_on && last_odometry.stop_reason == STOP_TILT && sent[MESSAGE_LOG] == 2);
    assert(strcmp(last_log, "tilt watch") == 0);

    // Motors off after the stop: clears the reason, and the old fault isn't reported again.
    a_motors(false);
    reset_counts();
    run_driving(500, 0);
    assert(!drive_on && last_odometry.stop_reason == STOP_NONE && sent[MESSAGE_LOG] == 1);
    assert(strcmp(last_log, "Motors off") == 0);

    // A wheel fault after switching on again maps to its own stop reason.
    a_motors(true);
    run_driving(200, 0.1f);
    drive_on = false;
    fault_now = DRIVE_RIGHT_NOT_FOLLOWING;
    run_driving(100, 0.1f);
    assert(last_odometry.stop_reason == STOP_RIGHT_WHEELS);

    // PicoA restarts: its request numbers start again at 1, and that's not ignored.
    a_hello(LINK_PROTOCOL_VERSION, false);
    control.request = 0;
    a_motors(true);
    run_driving(100, 0.1f);
    assert(drive_on && last_odometry.motors_request == 1);

    // No IMU: motors on is acknowledged but refused.
    a_motors(false);
    run(10);
    imu_ok = false;
    a_motors(true);
    run_driving(100, 0.1f);
    assert(!drive_on && last_odometry.motors_request == control.request && last_odometry.imu_error);
    assert(strcmp(last_log, "No IMU: motors stay off") == 0);

    // The wrong version again: the imu records still go (PicoA drops them).
    a_hello(LINK_PROTOCOL_VERSION + 1, false);
    run(10);
    reset_counts();
    run(500);
    assert(sent[MESSAGE_IMU] == 50 && n_taken == n_made);

    printf("OK: brain greets, applies CONTROL, stops safely and reports each stop once, runs commands, sends the imu records from the start\n");
    return 0;
}

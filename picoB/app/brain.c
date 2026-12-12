#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "link.h"
#include "link_messages.h"
#include "odometry.h"
#include "drive.h"
#include "console.h"
#include "brain.h"

_Static_assert(sizeof(command_message_t) == LINK_MAX_BODY, "a command's text fills a message's body");

static bool imu_ok;
static bool greeted;          // PicoA's HELLO with our protocol version has arrived
static uint8_t stop_reason;   // STOP_*: why we switched the motors off ourselves
static uint8_t motors_request; // the last CONTROL request acted on; 0 = none yet
static drive_fault_t reported_fault; // so a fault is reported once, not again after motors off
static uint32_t lines_logged;  // every brain_log line since the start: a command's answer counts its own
static absolute_time_t drive_deadline, next_odometry, next_hello;

// What PicoA is told when `drive` switches the motors off by itself.
static const uint8_t stop_for_fault[] = {
    [DRIVE_OK] = STOP_NONE,
    [DRIVE_LEFT_NOT_FOLLOWING] = STOP_LEFT_WHEELS,
    [DRIVE_RIGHT_NOT_FOLLOWING] = STOP_RIGHT_WHEELS,
    [DRIVE_TILTED] = STOP_TILT,
};

void brain_log(const char *fmt, ...) {
    char text[LINK_MAX_BODY + 1];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(text, sizeof text, fmt, args);
    va_end(args);
    if (n < 0) return;
    if (n > LINK_MAX_BODY) n = LINK_MAX_BODY;
    printf("%s\n", text);
    link_send(MESSAGE_LOG, text, (size_t)n);
    lines_logged++;
}

// The motors are already off; record why and tell PicoA. A tilt stop says what the
// tilt saw, once (the event; nothing else is sent by itself).
static void stop_safely(uint8_t reason) {
    stop_reason = reason;
    brain_log("Motors off: %s", stop_reason_text(reason));
    if (reason == STOP_TILT) console_print_tilt_watch();
}

static void send_hello(bool is_reply) {
    hello_message_t h = {.version = LINK_PROTOCOL_VERSION, .is_reply = is_reply};
    link_send(MESSAGE_HELLO, &h, sizeof h);
}

static void on_hello(const hello_message_t *h) {
    bool ok = h->version == LINK_PROTOCOL_VERSION;
    if (ok && !greeted) brain_log("PicoA connected");
    if (!ok) {
        brain_log("PicoA protocol v%u, mine v%u: motors stay off", h->version, LINK_PROTOCOL_VERSION);
        drive_enable(false);
    }
    greeted = ok;
    if (!h->is_reply) {
        motors_request = 0; // PicoA (re)started: its request numbers start again
        send_hello(true);
    }
}

// A new request switches the motors (on also clears a safety stop); a repeat of the
// last one doesn't, so one arriving after a safety stop doesn't undo it. Then the speed.
static void switch_motors(bool on) {
    if (on && !imu_ok) { brain_log("No IMU: motors stay off"); return; }
    if (on == drive_enabled() && stop_reason == STOP_NONE) return;
    drive_enable(on);
    if (on) {
        reported_fault = DRIVE_OK; // drive_enable(true) cleared the fault
        odometry_tilt_watch_reset();
    }
    stop_reason = STOP_NONE;
    brain_log("Motors %s", on ? "on" : "off");
}

static void on_control(const control_message_t *c) {
    if (!greeted) return;
    if (c->request != motors_request) {
        motors_request = c->request;
        switch_motors(c->motors_on);
    }
    drive_set(c->v_mps, c->w_radps);
    drive_deadline = make_timeout_time_us(LINK_DRIVE_TIMEOUT_US);
}

// One of PicoB's commands (console.h): run at once; its lines, then DONE with their count.
static void on_command(const uint8_t *body, uint8_t len) {
    if (!greeted || len < 2) return;
    char text[LINK_COMMAND_TEXT_MAX + 1];
    memcpy(text, body + 1, len - 1u);
    text[len - 1] = 0;
    uint32_t before = lines_logged;
    done_message_t d = {.id = body[0], .ok = console_run(text)};
    d.lines = (uint8_t)(lines_logged - before);
    link_send(MESSAGE_DONE, &d, sizeof d);
}

static void on_message(const link_message_t *m) {
    switch (m->type) {
    case MESSAGE_HELLO:
        if (m->len == sizeof(hello_message_t)) on_hello((const hello_message_t *)m->body);
        break;
    case MESSAGE_CONTROL:
        if (m->len == sizeof(control_message_t)) on_control((const control_message_t *)m->body);
        break;
    case MESSAGE_COMMAND:
        on_command(m->body, m->len);
        break;
    default:
        break;
    }
}

static void send_odometry(void) {
    const odometry_t *o = odometry_get();
    odometry_report_t r = {
        .t_us = time_us_32(),
        .x_m = o->x_m, .y_m = o->y_m, .yaw_rad = o->yaw_rad,
        .v_mps = o->v_mps, .w_radps = o->w_radps,
        .pitch_rad = o->pitch_rad, .roll_rad = o->roll_rad,
        .stationary = o->stationary,
        .motors_on = drive_enabled(),
        .stop_reason = stop_reason,
        .motors_request = motors_request,
        .imu_error = !imu_ok,
    };
    link_send(MESSAGE_ODOMETRY, &r, sizeof r);
}

// Each imu record as it is made (104 a second), from the start: PicoA decides which
// it can keep (body.c).
static void send_imu(void) {
    imu_record_t r;
    while (odometry_imu_take(&r)) link_send(MESSAGE_IMU, &r, sizeof r);
}

void brain_init(bool imu_present) {
    imu_ok = imu_present;
    link_init();
    next_odometry = next_hello = get_absolute_time();
    if (!imu_ok) brain_log("IMU error: WHO_AM_I is not 0x6B; check the ISM330DHCX wiring");
}

void brain_update(void) {
    link_message_t m;
    while (link_receive(&m)) on_message(&m);

    if (drive_enabled() && time_reached(drive_deadline)) {
        drive_enable(false);
        stop_safely(STOP_NO_DRIVE);
    }
    drive_fault_t fault = drive_fault();
    if (fault != DRIVE_OK && fault != reported_fault) {
        reported_fault = fault;
        stop_safely(stop_for_fault[fault]);
    }
    send_imu();
    if (time_reached(next_odometry)) {
        next_odometry = make_timeout_time_us(LINK_ODOMETRY_PERIOD_US);
        send_odometry();
    }
    if (!greeted && time_reached(next_hello)) {
        next_hello = make_timeout_time_us(LINK_HELLO_PERIOD_US);
        send_hello(false);
    }
}

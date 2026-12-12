#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "link.h"
#include "body.h"
#include "correction.h"

_Static_assert(LINK_CONTROL_PERIOD_US * 4 < LINK_DRIVE_TIMEOUT_US, "a lost CONTROL or two doesn't stop the robot");
_Static_assert(sizeof(command_message_t) == LINK_MAX_BODY, "a command's text fills a message's body");
#define REPORT_TIMEOUT_US (10 * LINK_ODOMETRY_PERIOD_US)
// Clock offset (PicoA - PicoB): the smallest arrival delay over the last few
// seconds is the one with no waiting in buffers or loops. Blocks of 1 s, so the
// estimate follows the clocks drifting apart.
#define OFFSET_BLOCK_US   1000000
#define OFFSET_BLOCKS     4
#define OFFSET_JUMP_US    100000  // a bigger change means PicoB restarted its clock: start over
// The shortest possible delay: an ODOMETRY frame on the wire (COBS, type, sequence,
// CRC and the delimiter add 6 bytes).
#define ODOMETRY_WIRE_US      ((uint32_t)((sizeof(odometry_report_t) + 6) * 10 * 1000000ull / LINK_BAUD))

static bool greeted;
static control_message_t control; // what we want, repeated; request numbers each switch, PicoB echoes the last it acted on
static odometry_report_t odometry;
static struct { odometry_report_t report; uint32_t t_us; } kept[BODY_ODOMETRY_KEPT]; // report n at n % BODY_ODOMETRY_KEPT
static uint32_t odometry_count;
static planar_t correction; // the PC's, applied to every report as it arrives (body_correct)
// The PicoB command waiting for its DONE (body_command()).
static struct { bool waiting; uint8_t id; uint8_t lines; absolute_time_t deadline; body_command_end_t end; uint8_t lost; } command;
static imu_record_t imu[BODY_IMU_KEPT]; // record n at n % BODY_IMU_KEPT
static uint32_t imu_kept, imu_taken, imu_lost;
static absolute_time_t last_report, next_control, next_hello;
static uint32_t block_min[OFFSET_BLOCKS], block_start_us, offset_us;
static int blocks_full;    // completed blocks in block_min, up to OFFSET_BLOCKS
static bool clock_known;

static void restart_clock(void) { clock_known = false; blocks_full = 0; }

// A time on PicoB's clock on PicoA's: the offset holds the smallest delay of an ODOMETRY,
// which includes its time on the wire.
static uint32_t on_picoa_clock(uint32_t picob_us) { return picob_us + offset_us - ODOMETRY_WIRE_US; }

// d = arrival on PicoA's clock - PicoB's clock at sending. The two clocks wrap at
// the same time, so differences of uint32 values stay right across wraps.
static void track_clock(uint32_t d, uint32_t now_us) {
    if (clock_known && (uint32_t)abs((int32_t)(d - offset_us)) > OFFSET_JUMP_US) restart_clock();
    if (!clock_known) {
        clock_known = true;
        block_start_us = now_us;
        block_min[0] = offset_us = d;
        return;
    }
    uint32_t *current = &block_min[blocks_full % OFFSET_BLOCKS];
    if (now_us - block_start_us >= OFFSET_BLOCK_US) {
        block_start_us = now_us;
        blocks_full++;
        current = &block_min[blocks_full % OFFSET_BLOCKS];
        *current = d;
    } else if ((int32_t)(d - *current) < 0) {
        *current = d;
    }
    int n = blocks_full < OFFSET_BLOCKS ? blocks_full + 1 : OFFSET_BLOCKS;
    offset_us = *current;
    for (int i = 0; i < n; i++)
        if ((int32_t)(block_min[i] - offset_us) < 0) offset_us = block_min[i];
}

// A report's pose, corrected by `from`, corrected by `to` instead (from 0: as PicoB sent it).
// Speeds, pitch and roll are the robot's own: they don't change.
static void corrected_by(odometry_report_t *r, planar_t from, planar_t to) {
    planar_t p = correction_move(from, to, (planar_t){r->x_m, r->y_m, r->yaw_rad});
    r->x_m = p.x_m;
    r->y_m = p.y_m;
    r->yaw_rad = p.yaw_rad;
}

static void send_hello(bool is_reply) {
    hello_message_t h = {.version = LINK_PROTOCOL_VERSION, .is_reply = is_reply};
    link_send(MESSAGE_HELLO, &h, sizeof h);
}

static void send_control(void) {
    link_send(MESSAGE_CONTROL, &control, sizeof control);
    next_control = make_timeout_time_us(LINK_CONTROL_PERIOD_US);
}

static void command_ended(body_command_end_t end, uint8_t lost) {
    command.waiting = false;
    command.end = end;
    command.lost = lost;
}

static void on_hello(const hello_message_t *h) {
    if (h->version != LINK_PROTOCOL_VERSION) {
        printf("PicoB protocol v%u, mine v%d: reflash both Picos\n", h->version, LINK_PROTOCOL_VERSION);
        greeted = false;
        return;
    }
    if (!h->is_reply && greeted) printf("PicoB restarted\n");
    if (!h->is_reply) restart_clock();
    greeted = true;
    if (!h->is_reply) send_hello(true);
}

static void on_message(const link_message_t *m) {
    switch (m->type) {
    case MESSAGE_HELLO:
        if (m->len == sizeof(hello_message_t)) on_hello((const hello_message_t *)m->body);
        break;
    case MESSAGE_ODOMETRY:
        if (m->len == sizeof odometry) {
            memcpy(&odometry, m->body, sizeof odometry);
            corrected_by(&odometry, (planar_t){0, 0, 0}, correction);
            last_report = get_absolute_time();
            track_clock(time_us_32() - odometry.t_us, time_us_32());
            odometry_count++;
            kept[odometry_count % BODY_ODOMETRY_KEPT].report = odometry;
            kept[odometry_count % BODY_ODOMETRY_KEPT].t_us = body_odometry_time_us();
        }
        break;
    case MESSAGE_DONE:
        if (m->len == sizeof(done_message_t) && command.waiting && ((const done_message_t *)m->body)->id == command.id) {
            const done_message_t *d = (const done_message_t *)m->body;
            command_ended(d->ok ? BODY_COMMAND_OK : BODY_COMMAND_REFUSED, d->lines > command.lines ? (uint8_t)(d->lines - command.lines) : 0);
        }
        break;
    case MESSAGE_IMU:
        // Kept only once PicoB has greeted us with our version and its clock is known
        // (its first report, again after it restarts): before, PicoA can't place it.
        if (m->len == sizeof(imu_record_t) && greeted && clock_known) {
            imu_record_t *r = &imu[imu_kept++ % BODY_IMU_KEPT];
            memcpy(r, m->body, sizeof *r);
            r->t_us = on_picoa_clock(r->t_us);
            if (imu_kept - imu_taken > BODY_IMU_KEPT) {
                imu_lost += imu_kept - imu_taken - BODY_IMU_KEPT;
                imu_taken = imu_kept - BODY_IMU_KEPT;
            }
        }
        break;
    case MESSAGE_LOG:
        printf("B: %.*s\n", m->len, (const char *)m->body);
        if (command.waiting) command.lines++;
        break;
    default:
        break;
    }
}

void body_init(void) {
    link_init();
    last_report = nil_time;
    next_control = next_hello = get_absolute_time();
}

void body_update(void) {
    link_message_t m;
    while (link_receive(&m)) on_message(&m);

    if (!greeted) {
        if (time_reached(next_hello)) {
            next_hello = make_timeout_time_us(LINK_HELLO_PERIOD_US);
            send_hello(false);
        }
        return;
    }
    // PicoB acted on our last request, then switched the motors off by itself (its
    // LOG says why): respect that, and say so in every CONTROL from now on (same
    // request, motors off), so a PicoB that restarts doesn't switch them on again.
    // Switching them on again is a decision for whoever called body_motors().
    bool acted_on = odometry.motors_request == control.request;
    if (control.motors_on && acted_on && !odometry.motors_on && odometry.stop_reason != STOP_NONE) {
        control.motors_on = false;
        control.v_mps = control.w_radps = 0;
    }
    // The repeats are the retry: a lost CONTROL, or PicoB restarting (it then echoes 0).
    if (time_reached(next_control)) send_control();
    if (command.waiting && time_reached(command.deadline)) command_ended(BODY_COMMAND_NO_ANSWER, 0);
}

bool body_connected(void) {
    return greeted && !is_nil_time(last_report) &&
           absolute_time_diff_us(last_report, get_absolute_time()) < REPORT_TIMEOUT_US;
}

const odometry_report_t *body_odometry(void) { return &odometry; }

uint32_t body_odometry_time_us(void) { return on_picoa_clock(odometry.t_us); }

uint32_t body_odometry_count(void) { return odometry_count; }

bool body_odometry_get(uint32_t n, odometry_report_t *report, uint32_t *t_us) {
    if (n == 0 || n > odometry_count || odometry_count - n >= BODY_ODOMETRY_KEPT) return false;
    *report = kept[n % BODY_ODOMETRY_KEPT].report;
    *t_us = kept[n % BODY_ODOMETRY_KEPT].t_us;
    return true;
}

void body_correct(float x_m, float y_m, float yaw_rad) {
    planar_t to = {x_m, y_m, yaw_rad};
    corrected_by(&odometry, correction, to);
    for (int i = 0; i < BODY_ODOMETRY_KEPT; i++) corrected_by(&kept[i].report, correction, to);
    correction = to;
}

void body_correction(float *x_m, float *y_m, float *yaw_rad) {
    *x_m = correction.x_m;
    *y_m = correction.y_m;
    *yaw_rad = correction.yaw_rad;
}

bool body_command(const char *text) {
    size_t len = strlen(text);
    if (!body_connected() || command.waiting || len == 0 || len > LINK_COMMAND_TEXT_MAX) return false;
    command_message_t c;
    c.id = ++command.id;
    memcpy(c.text, text, len);
    command.waiting = true;
    command.lines = 0;
    command.end = BODY_COMMAND_WAITING;
    command.deadline = make_timeout_time_us(LINK_COMMAND_TIMEOUT_US);
    link_send(MESSAGE_COMMAND, &c, 1 + len);
    return true;
}

body_command_end_t body_command_ended(uint8_t *lines_lost) {
    body_command_end_t end = command.end;
    if (end != BODY_COMMAND_WAITING) {
        *lines_lost = command.lost;
        command.end = BODY_COMMAND_NONE;
    }
    return end;
}

bool body_imu_take(imu_record_t *r) {
    if (imu_taken == imu_kept) return false;
    *r = imu[imu_taken++ % BODY_IMU_KEPT];
    return true;
}

uint32_t body_imu_received(void) { return imu_kept; }
uint32_t body_imu_lost(void) { return imu_lost; }

void body_motors(bool on) {
    control.motors_on = on;
    if (++control.request == 0) control.request = 1; // 0 is PicoB's "none yet"
    if (!on) control.v_mps = control.w_radps = 0;
    if (greeted) send_control(); // at once: switching mustn't wait for the next repeat
}

void body_drive(float v_mps, float w_radps) {
    control.v_mps = v_mps;
    control.w_radps = w_radps;
}

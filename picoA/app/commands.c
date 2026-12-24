#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "units.h"
#include "link.h"
#include "body.h"
#include "pose.h"
#include "behaviour.h"
#include "move.h"
#include "tof.h"
#include "cell_map.h"
#include "link_pc.h"
#include "wire.h"
#include "loop_statistics.h"
#include "mode.h"
#include "snapshot.h"
#include "setting.h"
#include "watch.h"
#include "guard.h"
#include "commands.h"

#define GREETING_DELAY_US 1000000  // the Mac drops what arrives the moment the port opens
#define LINE_MAX          48
// printf takes doubles; the (double) casts below are for printing only.

static bool usb_was_connected, wifi_was_connected, greeted;
static bool picob_waiting;    // a picob command waits for PicoB (body_command): its number
static uint32_t picob_n;
static absolute_time_t greeting_time;

static void greet(void) {
    printf("\nPicoA robot firmware. Commands, one per line: drive <cm>, rotate <deg>, goto <x cm> <y cm>,\n"
           "watch <s>, guard <s> [tof] [camera] [light], snap, map, clear_map, set <name> <value>, get, correct <x mm> <y mm> <yaw 0.01 deg>,\n"
           "mode idle|manual, stop, status, picob <PicoB's command>\n");
}

static void print_link(void) {
    link_statistics_t s = link_statistics();
    printf("Link: rx %lu bytes, %lu messages, %lu bad, %lu lost; tx %lu messages, %lu dropped\n",
           (unsigned long)s.rx_bytes, (unsigned long)s.rx_messages, (unsigned long)s.rx_bad,
           (unsigned long)s.rx_lost, (unsigned long)s.tx_messages, (unsigned long)s.tx_dropped);
}

static void print_body(void) {
    if (!body_connected()) {
        link_statistics_t s = link_statistics();
        printf("PicoB not connected (received %lu bytes so far%s)\n", (unsigned long)s.rx_bytes,
               s.rx_bytes ? "" : ": check that PicoB runs picoB_app and the UART wiring");
        return;
    }
    const odometry_report_t *o = body_odometry();
    printf("x %+6.1f cm  y %+6.1f cm  yaw %+7.1f deg  v %+5.1f cm/s  w %+6.1f deg/s  "
           "pitch %+5.1f  roll %+5.1f  %s  motors %s%s%s\n",
           (double)(o->x_m * 100), (double)(o->y_m * 100), (double)(o->yaw_rad * DEG_PER_RAD),
           (double)(o->v_mps * 100), (double)(o->w_radps * DEG_PER_RAD),
           (double)(o->pitch_rad * DEG_PER_RAD), (double)(o->roll_rad * DEG_PER_RAD),
           o->stationary ? "still " : "moving", o->motors_on ? "on" : "off",
           o->stop_reason != STOP_NONE ? " (safety stop)" : "", o->imu_error ? "  IMU ERROR" : "");
}

// The RAM no static variable uses (the linker's heap: nothing calls malloc but lwIP's
// own pools, which are static too). Fixed at build time.
static void print_ram(void) {
    extern char __end__, __HeapLimit;
    printf("RAM free %lu KB\n", (unsigned long)((uintptr_t)&__HeapLimit - (uintptr_t)&__end__) / 1024);
}

static void print_correction(void) {
    float x, y, yaw;
    body_correction(&x, &y, &yaw);
    printf("Correction (the PC's): x %+.1f cm  y %+.1f cm  yaw %+.2f deg\n", (double)(x * 100), (double)(y * 100),
           (double)(yaw * DEG_PER_RAD));
}

// "corrected": the correction applied now, so the PC files what follows by it (wire.h).
static void send_corrected(void) {
    wire_corrected_t k;
    body_correction(&k.x_m, &k.y_m, &k.yaw_rad);
    uint8_t message[WIRE_HEADER + WIRE_CORRECTED_SIZE];
    uint32_t len = wire_encode_corrected(&k, message);
    link_pc_send_control(message, len);
}

static void print_status(void) {
    print_body();
    print_correction();
    print_link();
    link_pc_print_status();
    loop_statistics_print();
    printf("ToF: %d Hz set, %.1f frames a second\n", tof_hz(), (double)tof_frames_per_s());
    print_ram();
    printf("Mode: %s\n", mode_name(mode_get()));
    snapshot_print_status();
    printf("Moves: %lu ended; still %d ms before and %d ms after each (set pre_ms, post_ms)\n",
           (unsigned long)move_endings(NULL), move_pre_ms(), move_post_ms());
    printf("IMU: %lu records from PicoB (104 a second), %lu not taken in time (PicoB's own: picob report)\n",
           (unsigned long)body_imu_received(), (unsigned long)body_imu_lost());
}

// The answer: how command n ended, where the robot is (x, y in m, yaw in rad);
// for a move also how far it went, for a snapshot its number (a->has says which).
static void answer_with(wire_answer_t *a) {
    uint8_t message[WIRE_HEADER + WIRE_ANSWER_SIZE];
    uint32_t n = wire_encode_answer(a, message);
    link_pc_send_control(message, n);
}

static void answer(uint32_t n, wire_end_t end) {
    const odometry_report_t *o = body_odometry();
    wire_answer_t a = {.n = n, .end = (uint8_t)end, .x_m = o->x_m, .y_m = o->y_m, .yaw_rad = o->yaw_rad};
    answer_with(&a);
}

// Answers a guard that ended without a change (one that saw one is answered as its
// snapshot is).
static void answer_guard(void) {
    uint32_t n;
    bool stopped;
    if (guard_ended(&n, &stopped)) answer(n, stopped ? WIRE_END_STOPPED : WIRE_END_OK);
}

// Another command takes over from a running guard, which is answered first.
static void end_guard(void) {
    guard_stop();
    answer_guard();
}

// The sensors named after a guard's seconds ("tof light"), as a set; none named: all; 0:
// a word that isn't one.
static unsigned sensors_named(const char *text) {
    static const char *const name[WATCH_SENSORS] = {"tof", "camera", "light"};
    unsigned sensors = 0;
    char sensor[8];
    for (int used; sscanf(text, "%7s%n", sensor, &used) == 1; text += used) {
        int s = 0;
        while (s < WATCH_SENSORS && strcmp(sensor, name[s])) s++;
        if (s == WATCH_SENSORS) return 0;
        sensors |= 1u << s;
    }
    return sensors ? sensors : (1u << WATCH_SENSORS) - 1;
}

// A move starts: a guard ends, and in idle the robot is now steered by hand.
static void take_over(void) { end_guard(); if (mode_get() == MODE_IDLE) mode_set(MODE_MANUAL); }

static void stop(void) {
    end_guard();
    move_stop();
    body_motors(false);
    printf("Stopped, motors off\n");
    mode_set(MODE_IDLE);
}

static bool within(int v, int lo, int hi) { return v >= lo && v <= hi; }

static bool send_map_window(void) {
    uint8_t message[WIRE_HEADER + WIRE_MAP_PART_SIZE];
    int ox, oy;
    const uint8_t *cells = cell_map_window(&ox, &oy);
    for (uint8_t part = 0; part < WIRE_MAP_PARTS; part++) {
        uint32_t len = wire_encode_map_part(part, (int16_t)ox, (int16_t)oy, cells + part * WIRE_MAP_PART_CELLS, message);
        if (!link_pc_send_bulk(message, len)) return false;
    }
    return true;
}

// A command not run: the robot's line says why (the value, the limit), the answer
// names the reason (wire.h), so the PC can say it too.
static void refuse(uint32_t n, const char *line, wire_end_t end, const char *why) {
    printf("Command refused: \"%s\": %s\n", line, why);
    answer(n, end);
}

// Why a go to's point is out of range, or NULL: at most COMMAND_GOTO_MAX_CM from where
// the robot is now (not from where it was switched on).
static const char *goto_out_of_range(int x_cm, int y_cm, char *why, size_t size) {
    const odometry_report_t *o = body_odometry();
    float d = hypotf((float)x_cm - o->x_m * 100, (float)y_cm - o->y_m * 100);
    if (abs(x_cm) <= COMMAND_POINT_MAX_CM && abs(y_cm) <= COMMAND_POINT_MAX_CM && d <= COMMAND_GOTO_MAX_CM) return NULL;
    snprintf(why, size, "the point is %.1f cm from the robot at %.0f, %.0f cm; a goto reaches at most %d cm", (double)d,
             (double)(o->x_m * 100), (double)(o->y_m * 100), COMMAND_GOTO_MAX_CM);
    return why;
}

// One command line, its number already taken off. Moves and snapshots are answered
// when they end (commands_update); the rest at once. A command not run is answered
// with its reason (refuse).
static void run(const char *line, uint32_t n) {
    int a, b, c, end = -1;
    char word[8], why[160];
#define IS(fmt, count, ...) (end = -1, sscanf(line, fmt "%n", __VA_ARGS__, &end) == (count) && end >= 0 && line[end] == 0)
#define IS_WORD(name) (strcmp(line, name) == 0)
#define RANGE(what, lo, hi, unit) (snprintf(why, sizeof why, "%s takes %d to %d %s", what, lo, hi, unit), why)
    if (IS("drive %d", 1, &a)) {
        if (!within(a, -COMMAND_DRIVE_MAX_CM, COMMAND_DRIVE_MAX_CM))
            { refuse(n, line, WIRE_END_OUT_OF_RANGE, RANGE("drive", -COMMAND_DRIVE_MAX_CM, COMMAND_DRIVE_MAX_CM, "cm")); return; }
        take_over();
        behaviour_drive((float)a / 100, n);
    } else if (IS("rotate %d", 1, &a)) {
        if (!within(a, -COMMAND_ROTATE_MAX_DEG, COMMAND_ROTATE_MAX_DEG))
            { refuse(n, line, WIRE_END_OUT_OF_RANGE,
                          RANGE("rotate", -COMMAND_ROTATE_MAX_DEG, COMMAND_ROTATE_MAX_DEG, "degrees")); return; }
        take_over();
        behaviour_rotate((float)a * RAD_PER_DEG, n);
    } else if (IS("goto %d %d", 2, &a, &b)) {
        if (goto_out_of_range(a, b, why, sizeof why)) { refuse(n, line, WIRE_END_OUT_OF_RANGE, why); return; }
        take_over();
        behaviour_goto((float)a / 100, (float)b / 100, 0, n);
    } else if (IS("watch %d", 1, &a)) {
        if (!within(a, COMMAND_WATCH_MIN_S, COMMAND_WATCH_MAX_S))
            { refuse(n, line, WIRE_END_OUT_OF_RANGE, RANGE("watch", COMMAND_WATCH_MIN_S, COMMAND_WATCH_MAX_S, "s")); return; }
        take_over();
        behaviour_watch((float)a, n);
    } else if (!strncmp(line, "guard ", 6)) {
        int used = 0;
        if (sscanf(line, "guard %d%n", &a, &used) != 1 || (line[used] && line[used] != ' ') || !sensors_named(line + used))
            { refuse(n, line, WIRE_END_REFUSED, "guard takes seconds, then any of tof, camera, light"); return; }
        if (!within(a, 0, COMMAND_GUARD_MAX_S))
            { refuse(n, line, WIRE_END_OUT_OF_RANGE, RANGE("guard", 0, COMMAND_GUARD_MAX_S, "s")); return; }
        end_guard();
        if (a == 0) { answer(n, WIRE_END_OK); return; }
        move_stop(); // from USB one may run: guard stands still, motors off
        guard_start((float)a, sensors_named(line + used), n);
    } else if (IS_WORD("snap")) {
        snapshot_request(SNAPSHOT_COMMAND, n);
    } else if (IS_WORD("map")) {
        if (!send_map_window()) { refuse(n, line, WIRE_END_BUSY_BULK, "the bulk lane is full (frames or a snapshot going out)"); return; }
        answer(n, WIRE_END_OK);
    } else if (IS_WORD("clear_map")) {
        const odometry_report_t *o = body_odometry();
        cell_map_clear(o->x_m, o->y_m);
        printf("Map cleared\n");
        uint8_t message[WIRE_HEADER];
        uint32_t n_message = wire_encode_map_cleared(message);
        link_pc_send_control(message, n_message);
        answer(n, WIRE_END_OK);
    } else if (IS_WORD("get")) {
        setting_list_t list;
        list.settings = move_settings(&list.n);
        char text[SETTING_TEXT_MAX];
        for (int i = 0; setting_line(&list, 1, i, text, sizeof text); i++) printf("%s\n", text);
        answer(n, WIRE_END_OK);
    } else if (!strncmp(line, "set ", 4)) {
        setting_list_t list;
        list.settings = move_settings(&list.n);
        char text[SETTING_TEXT_MAX];
        bool ok = setting_set(&list, 1, line + 4, text, sizeof text);
        if (!ok) { refuse(n, line, WIRE_END_OUT_OF_RANGE, text); return; }
        printf("Set: %s\n", text);
        answer(n, WIRE_END_OK);
    } else if (!strncmp(line, "picob ", 6)) {
        if (!body_connected()) { refuse(n, line, WIRE_END_PICOB_LOST, "PicoB is not connected"); return; }
        if (picob_waiting) { refuse(n, line, WIRE_END_REFUSED, "a picob command still waits for PicoB's answer"); return; }
        if (!body_command(line + 6)) { refuse(n, line, WIRE_END_REFUSED, "PicoB's command is empty or too long"); return; }
        picob_waiting = true; // answered when PicoB's DONE comes (picob_ended)
        picob_n = n;
    } else if (IS("correct %d %d %d", 3, &a, &b, &c)) {
        if (!within(a, -COMMAND_CORRECT_MAX_MM, COMMAND_CORRECT_MAX_MM) || !within(b, -COMMAND_CORRECT_MAX_MM, COMMAND_CORRECT_MAX_MM))
            { refuse(n, line, WIRE_END_OUT_OF_RANGE, RANGE("correct's x and y: each", -COMMAND_CORRECT_MAX_MM, COMMAND_CORRECT_MAX_MM, "mm")); return; }
        if (!within(c, -COMMAND_CORRECT_MAX_CDEG, COMMAND_CORRECT_MAX_CDEG))
            { refuse(n, line, WIRE_END_OUT_OF_RANGE, RANGE("correct's yaw", -COMMAND_CORRECT_MAX_CDEG, COMMAND_CORRECT_MAX_CDEG, "x 0.01 deg")); return; }
        // Nothing older may wait in the bulk lane, so "corrected" (control, sent first) can't
        // overtake a frame or snapshot made with the old correction.
        if (*move_running()) {
            snprintf(why, sizeof why, "a move runs (%s); a correction waits until it has ended", move_running());
            refuse(n, line, WIRE_END_BUSY_MOVE, why);
            return;
        }
        if (snapshot_busy()) { refuse(n, line, WIRE_END_BUSY_SNAPSHOT, "a snapshot is asked for or going out"); return; }
        if (link_pc_bulk_waiting()) {
            snprintf(why, sizeof why, "%lu bytes still wait on the bulk lane (frames, a snapshot, the map)",
                     (unsigned long)link_pc_bulk_waiting());
            { refuse(n, line, WIRE_END_BUSY_BULK, why); return; }
        }
        pose_correct((float)a / 1000, (float)b / 1000, (float)c / 100 * RAD_PER_DEG);
        print_correction();
        send_corrected();
        answer(n, WIRE_END_OK);
    } else if (IS("mode %7s", 1, word) && (!strcmp(word, "idle") || !strcmp(word, "manual"))) {
        if (!strcmp(word, "idle")) stop();
        else mode_set(MODE_MANUAL);
        answer(n, WIRE_END_OK);
    } else if (IS_WORD("stop")) {
        stop();
        answer(n, WIRE_END_OK);
    } else if (IS_WORD("status")) {
        print_status();
        answer(n, WIRE_END_OK);
    } else {
        refuse(n, line, WIRE_END_REFUSED, "not a command (drive, rotate, goto, watch, guard, snap, map, clear_map, set, get, "
                                          "correct, mode, stop, status, picob)");
    }
#undef IS
#undef IS_WORD
#undef RANGE
}

// A command's text: spaces at either end taken off.
static void run_text(char *text, uint32_t n) {
    size_t len = strlen(text);
    while (len && text[len - 1] == ' ') text[--len] = 0;
    while (*text == ' ') text++;
    if (*text) run(text, n);
}

// A whole line typed on USB: the command, and its number after '#' if there is one.
static void line_done(char *line) {
    uint32_t n = 0;
    char *hash = strchr(line, '#');
    if (hash) {
        n = (uint32_t)strtoul(hash + 1, NULL, 10);
        *hash = 0;
    }
    run_text(line, n);
}

// Answers the moves, guards and snapshots that ended since the last call.
static void answer_ended(void) {
    move_record_t e;
    while (move_next_ended(&e)) { // every one, oldest first: a refused move and the running one can end together
        const odometry_report_t *o = body_odometry();
        wire_answer_t a = {.n = e.command, .end = move_wire_end(&e), .has = WIRE_HAS_MOVE, .x_m = o->x_m, .y_m = o->y_m,
                           .yaw_rad = o->yaw_rad, .moved_m = e.moved_m, .rotated_rad = e.rotated_rad, .goal_m = e.goal_m};
        if (e.goal_m > 0) a.has |= WIRE_HAS_GOAL;
        answer_with(&a);
    }
    answer_guard();
    snapshot_sent_t s;
    if (snapshot_sent(&s)) {
        wire_answer_t a = {.n = s.command, .end = WIRE_END_OK, .has = WIRE_HAS_SNAPSHOT, .x_m = s.x_m, .y_m = s.y_m,
                           .yaw_rad = s.yaw_rad, .snapshot = s.sequence};
        answer_with(&a);
    }
}

// The picob command's answer, once PicoB's DONE has come (or didn't, in time).
static void picob_ended(void) {
    uint8_t lost = 0;
    body_command_end_t end = body_command_ended(&lost);
    if (!picob_waiting || end == BODY_COMMAND_WAITING || end == BODY_COMMAND_NONE) return;
    picob_waiting = false;
    if (lost) printf("PicoB: %u of its lines lost on the link\n", lost);
    if (end == BODY_COMMAND_NO_ANSWER) printf("PicoB didn't answer in %d ms; the command may have run\n", LINK_COMMAND_TIMEOUT_US / 1000);
    answer(picob_n, end == BODY_COMMAND_OK ? WIRE_END_OK : end == BODY_COMMAND_REFUSED ? WIRE_END_REFUSED : WIRE_END_PICOB_LOST);
}

void commands_status(wire_status_t *s) {
    const odometry_report_t *o = body_odometry();
    s->x_m = o->x_m;
    s->y_m = o->y_m;
    s->yaw_rad = o->yaw_rad;
    snprintf(s->mode, sizeof s->mode, "%s", mode_name(mode_get()));
    snprintf(s->action, sizeof s->action, "%s", move_running());
}

void commands_update(void) {
    answer_ended();
    picob_ended();
    bool usb = stdio_usb_connected(), wifi = link_pc_connected();
    // A new connection: the correction again, if there is one (a "corrected" lost with
    // the old connection would leave the PC filing what follows by the one before).
    if (wifi && !wifi_was_connected) {
        float x, y, yaw;
        body_correction(&x, &y, &yaw);
        if (x != 0 || y != 0 || yaw != 0) send_corrected();
    }
    if ((usb && !usb_was_connected) || (wifi && !wifi_was_connected)) {
        greeted = false;
        greeting_time = make_timeout_time_us(GREETING_DELAY_US);
    }
    // Losing the monitor doesn't stop the robot: a test can run with the cable
    // pulled. PicoB's safety stops (wheels, tilt) still apply.
    usb_was_connected = usb;
    wifi_was_connected = wifi;
    if (!usb && !wifi) return;
    if (!greeted) {
        if (!time_reached(greeting_time)) return;
        greeted = true;
        greet();
    }
    // The PC's commands, each a message.
    wire_command_t c;
    while (link_pc_received(&c)) {
        run_text(c.text, c.n);
        answer_ended(); // each command's move answered before the next can end another
    }
    // Everything typed on USB; a line may come over several loop iterations.
    static char line[LINE_MAX + 1];
    static int len;
    for (int ch; (ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT;) {
        if (ch == '\n' || ch == '\r') {
            line[len] = 0;
            len = 0;
            line_done(line);
            answer_ended();
        } else if (ch >= ' ' && len < LINE_MAX) {
            line[len++] = (char)ch; // control characters are skipped
        }
    }
}

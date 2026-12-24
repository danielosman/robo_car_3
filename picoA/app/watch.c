#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "clock_start.h"
#include "units.h"
#include "geometry.h"
#include "stamp.h"
#include "body.h"
#include "camera.h"
#include "watch_tof.h"
#include "watch_camera.h"
#include "tracker.h"
#include "watch.h"

#define LOG_PERIOD_US 500000 // while movement goes on
#define MAX_OBSERVATIONS 4
#define SEEN_MAX_AGE_US 300000 // movement older than a few frames: its sensor has stopped
#define LIGHT_SHARE    0.3f    // the light has changed: this share off its average...
#define LIGHT_MIN_LUX  1.0f    // ...and at least this much (a dark room's noise)...
#define LIGHT_READINGS 2       // ...in this many readings in a row
#define LIGHT_FOLLOW   0.05f   // a reading pulls the average this much: ~8 s at 2.5 a second
#define LIGHT_SETTLE   1       // readings skipped after a stop: begun while the robot moved

// One detector's latest movement, for watch_sees and the log.
typedef struct {
    const char *name, *cells; // "ToF", "zones"
    bool moving;
    uint32_t last_log_us;
    watch_observation_t seen[MAX_OBSERVATIONS]; // its latest movement...
    int n;
    uint32_t seen_us;                           // ...reported then
    bool fresh;                                 // ...and that is not long ago (forget_old)
} detector_t;

static detector_t tof_log = {.name = "ToF", .cells = "zones"}, camera_log = {.name = "camera", .cells = "blocks"};
static bool still, logging;
static uint32_t adjustments, last_target_log_us;
static bool moving;          // the latest ToF frame had movement...
static float strongest_rad;  // ...the biggest blob's direction (+ = left)...
static uint32_t strongest_us; // ...measured then

// Robot time in seconds, in front of every line of the movement log.
void watch_stamp(void) { printf("%8.1f ", (double)((float)(clock_since_start_us() / 1000) / 1000.0f)); }

static bool robot_still(void) {
    return !body_connected() || body_odometry()->stationary;
}

bool watch_init(const mounting_t *m) { return watch_camera_init(m); }

// The robot while a ToF frame was measured: its yaw at the start and the end of the
// measurement (the frame's middle ± half its turn). A frame without a pose: where
// the last one with a pose was, not turning (none yet: at the origin).
static tof_view_t last_view; // the latest frame's

static tof_view_t tof_view(const posed_frame_t *f) {
    if (!f->pose_known) return (tof_view_t){.yaw_start_rad = last_view.yaw_end_rad, .yaw_end_rad = last_view.yaw_end_rad,
                                            .x_m = last_view.x_m, .y_m = last_view.y_m};
    return (tof_view_t){.yaw_start_rad = f->yaw_rad - f->turn_rad / 2, .yaw_end_rad = f->yaw_rad + f->turn_rad / 2,
                        .x_m = f->x_m, .y_m = f->y_m};
}

static float turn_dps; // the last ToF frame's turn rate, for the log

static void print_movement(const detector_t *d) {
    watch_stamp();
    printf("Movement (%s):", d->name);
    for (int k = 0; k < d->n; k++) {
        const watch_observation_t *o = &d->seen[k];
        float bearing_deg = bearing_rad(o->where) * DEG_PER_RAD;
        float up_deg = asinf(o->where[2]) * DEG_PER_RAD;
        printf("%s %d %s, %+.0f deg (+ = left), %+.0f deg up", k ? ";" : "", o->cells, d->cells,
               (double)bearing_deg, (double)up_deg);
        if (o->range_m >= 0) printf(", %.2f m", (double)o->range_m);
        else if (d == &tof_log) printf(", range ?"); // no sure reading in this frame
    }
    if (d == &tof_log && fabsf(turn_dps) >= 5.0f) printf(" (turning at %+.0f deg/s)", (double)turn_dps);
    printf("\n");
}

// A detector's movement in its latest frame (n: 0, none): kept, and logged.
static void keep_movement(detector_t *d, const watch_observation_t *observations, int n) {
    uint32_t now = time_us_32();
    for (int k = 0; k < n; k++) d->seen[k] = observations[k];
    d->n = n;
    d->seen_us = now;
    d->fresh = n > 0;
    if (n == 0) {
        if (d->moving && logging) { watch_stamp(); printf("Movement (%s) ended\n", d->name); }
        d->moving = false;
        return;
    }
    if (d->moving && now - d->last_log_us < LOG_PERIOD_US) return;
    d->moving = true;
    d->last_log_us = now;
    if (logging) print_movement(d);
}

// The target the tracker follows: printed when found, twice a second while it is
// seen, and when it is lost (and how).
static void log_target(track_event_t e, uint32_t frame_us) {
    const target_t *t = tracker_target();
    uint32_t now = time_us_32();
    if (!logging || !t) return;
    if (e == TRACK_NOTHING && t->last_seen_us != frame_us) return; // not seen in this frame
    if (e == TRACK_NOTHING && now - last_target_log_us < LOG_PERIOD_US) return;
    last_target_log_us = now;
    watch_stamp();
    float bearing = t->bearing_rad * DEG_PER_RAD, rate = t->rate_radps * DEG_PER_RAD;
    if (e == TRACK_LEAVING_LEFT || e == TRACK_LEAVING_RIGHT)
        printf("Target leaving the view on the %s at %+.0f deg, %.0f deg/s\n", e == TRACK_LEAVING_LEFT ? "left" : "right",
               (double)bearing, (double)fabsf(rate));
    else if (e == TRACK_EXITED_LEFT || e == TRACK_EXITED_RIGHT)
        printf("Target left the view on the %s at %+.0f deg\n", e == TRACK_EXITED_LEFT ? "left" : "right",
               (double)bearing);
    else if (e == TRACK_STOPPED) printf("Target stopped (or too small to see) at %+.0f deg\n", (double)bearing);
    else {
        printf("Target%s: %+.0f deg (+ = left), %+.0f deg up, ", e == TRACK_NEW ? " (new)" : "", (double)bearing,
               (double)(t->up_rad * DEG_PER_RAD));
        if (t->range_m >= 0) printf("%.2f m, ", (double)t->range_m);
        if (fabsf(rate) < 3.0f) printf("about still\n");
        else printf("going %s at %.0f deg/s\n", rate > 0 ? "left" : "right", (double)fabsf(rate));
    }
}

// The light: its slow average while the robot stands still, and its last change.
static bool light_known, light_fresh; // fresh: it changed just now (forget_old)
static int light_skip, light_off;  // readings still to skip; readings in a row off the average (< 0: darker)
static float light_average, light_before, light_after; // lux; before and after the last change
static uint32_t light_changed_us;

// Whether the robot stands still (PicoB says so; with no PicoB it can't move). A
// change: the tracker's target is forgotten when it starts moving, the camera learns
// the view again.
static void follow_still(void) {
    bool now_still = robot_still();
    if (!now_still && still && tracker_target()) {
        tracker_reset();
        if (logging) { watch_stamp(); printf("Target forgotten: the robot moves\n"); }
    }
    if (now_still != still) {
        watch_camera_restart(); // moving: the exposure follows the view; still: learn it
        light_skip = LIGHT_SETTLE;
        light_known = false;
    }
    if (!now_still) {
        if (camera_log.moving) keep_movement(&camera_log, 0, 0);
    }
    still = now_still;
}

void watch_add(const posed_frame_t *pf) {
    follow_still();
    const tof_frame_t *f = &pf->frame;
    tof_view_t view = last_view = tof_view(pf);
    turn_dps = (view.yaw_end_rad - view.yaw_start_rad) / ((float)f->period_us * 1e-6f) * DEG_PER_RAD;
    watch_observation_t observations[MAX_OBSERVATIONS];
    int n = watch_tof_add(f, &view, observations, MAX_OBSERVATIONS);
    keep_movement(&tof_log, observations, n);
    moving = n > 0;
    if (moving) { strongest_rad = bearing_rad(observations[0].where); strongest_us = f->t_us; }
    // Diagnosis (robot test 9 Oct: the robot twitched towards one-zone blobs at the
    // edges): the zone's reading and its background.
    if (logging && n > 0 && observations[0].cells == 1)
        for (int z = 0; z < TOF_ZONES; z++)
            if (watch_tof_moved(z))
                printf("         zone row %d col %d: reads %u mm (%s), background %u mm (0: nothing)\n", z / TOF_COLS + 1,
                       z % TOF_COLS + 1, (unsigned)f->zone[z].distance_mm,
                       tof_valid(&f->zone[z]) ? "valid" : f->zone[z].kind == TOF_NOTHING ? "nothing" : "unsure",
                       (unsigned)watch_tof_background_mm(z)); // 1-8 (README)
    // The tracker follows directions as the robot sees them: only while it stands still.
    if (!still || !watch_tof_ready()) return;
    track_event_t e = tracker_add(observations, n, f->t_us);
    log_target(e, f->t_us);
}

static void update_camera(void) {
    camera_frame_t f;
    if (!camera_frame(&f) || !still) return;
    watch_observation_t observations[MAX_OBSERVATIONS];
    int n = watch_camera_add(&f, observations, MAX_OBSERVATIONS);
    if (n >= 0) keep_movement(&camera_log, observations, n);
    if (watch_camera_exposure_adjustments() != adjustments) {
        adjustments = watch_camera_exposure_adjustments();
        if (camera_log.moving) keep_movement(&camera_log, 0, 0);
        if (logging) { watch_stamp(); printf("Camera: adjusting the exposure, then learning the view again\n"); }
    }
}

// Every loop, so that no age is ever long enough to wrap (a sensor that stopped while
// something moved, a light change an hour ago).
static void forget_old(void) {
    uint32_t now = time_us_32();
    if (stamp_us(now, tof_log.seen_us) > SEEN_MAX_AGE_US) tof_log.fresh = false;
    if (stamp_us(now, camera_log.seen_us) > SEEN_MAX_AGE_US) camera_log.fresh = false;
    if (stamp_us(now, light_changed_us) > SEEN_MAX_AGE_US) light_fresh = false;
}

void watch_update(void) {
    forget_old();
    follow_still();
    update_camera();
}

bool watch_watching(void) {
    bool camera_ready = watch_camera_ready() || camera_frames_captured() == 0; // no camera: the VL53 alone
    return still && watch_tof_ready() && camera_ready;
}
bool watch_still(void) { return still; }

void watch_light(float lux) {
    if (!still) return;
    if (light_skip) { light_skip--; return; }
    if (!light_known) { light_known = true; light_average = lux; light_off = 0; return; }
    float off = lux - light_average;
    if (fabsf(off) <= fmaxf(LIGHT_MIN_LUX, LIGHT_SHARE * light_average)) {
        light_off = 0;
        light_average += LIGHT_FOLLOW * off;
        return;
    }
    if (off > 0) light_off = light_off > 0 ? light_off + 1 : 1;
    else light_off = light_off < 0 ? light_off - 1 : -1;
    if (abs(light_off) < LIGHT_READINGS) return;
    light_before = light_average;
    light_average = light_after = lux;
    light_off = 0;
    light_fresh = true;
    light_changed_us = time_us_32();
}

bool watch_sees(watch_sensor_t sensor) {
    return still && (sensor == WATCH_LIGHT ? light_fresh : sensor == WATCH_TOF ? tof_log.fresh : camera_log.fresh);
}

void watch_print(watch_sensor_t sensor) {
    if (sensor != WATCH_LIGHT) { print_movement(sensor == WATCH_TOF ? &tof_log : &camera_log); return; }
    watch_stamp();
    printf("Light changed: %.1f lux, was %.1f lux\n", (double)light_after, (double)light_before);
}

bool watch_strongest(float *bearing_rad, uint32_t *t_us) {
    if (!moving || stamp_us(time_us_32(), strongest_us) > SEEN_MAX_AGE_US) return false;
    *bearing_rad = strongest_rad;
    *t_us = strongest_us;
    return true;
}
void watch_log(bool on) { logging = on; }

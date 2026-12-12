// Host test for picoB/app/console.c: report (with the largest numbers each line can
// hold, all within a log line), get and set over odometry's and drive's settings (the
// real common/setting.c), a command that isn't one; against fakes of brain_log,
// odometry and drive. Run from the repo root (run_tests.sh does).
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "link.h"
#include "../console.c"
#include "../../../common/setting.c"

static char lines[16][LINK_MAX_BODY + 32];
static int n_lines;
void brain_log(const char *fmt, ...) {
    assert(n_lines < 16);
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(lines[n_lines++], sizeof lines[0], fmt, args);
    va_end(args);
    assert(n <= LINK_MAX_BODY); // brain_log would cut it
}

static odometry_t odometry;
static odometry_tilt_watch_t watch;
static float tau = 0.5f, limit = 15;
static const setting_t odometry_list[] = {{"tilt_tau_s", &tau, 0.05f, 10, false, "s"}};
static const setting_t drive_list[] = {{"tilt_max_deg", &limit, 5, 60, false, "deg"}};
const odometry_t *odometry_get(void) { return &odometry; }
const odometry_tilt_watch_t *odometry_tilt_watch(void) { return &watch; }
uint32_t odometry_imu_lost(void) { return 4000000000u; }
uint32_t odometry_imu_skipped(void) { return 4000000000u; }
const setting_t *odometry_settings(int *n) { *n = 1; return odometry_list; }
const setting_t *drive_settings(int *n) { *n = 1; return drive_list; }

static bool run(const char *text) { n_lines = 0; return console_run(text); }

int main(void) {
    watch = (odometry_tilt_watch_t){4000000000u, 4000000000u, 4000000000u, 4000000000u, 0.01f, 3.46f, 3.14f, -3.14f};
    odometry.gyro_bias_radps = -0.0123f;
    assert(run("report") && n_lines == 6);
    for (int i = 0; i < n_lines; i++) printf("report: %s\n", lines[i]);
    assert(!strcmp(lines[2], "Settings: power-up values"));

    assert(run("get") && n_lines == 2);
    assert(!strcmp(lines[0], "tilt_tau_s 0.5 s (0.05-10)") && !strcmp(lines[1], "tilt_max_deg 15 deg (5-60)"));
    assert(run("set tilt_max_deg 20") && n_lines == 1 && limit == 20 && !strcmp(lines[0], "tilt_max_deg 20 deg (was 15)"));
    assert(!run("set tilt_max_deg 99") && n_lines == 1 && limit == 20);
    assert(run("report") && !strcmp(lines[2], "Settings: some set since start (get)"));
    assert(!run("reboot") && n_lines == 1 && !strcmp(lines[0], "\"reboot\": not a command (report, get, set)"));
    printf("OK: console: report, get, set, refuses the rest\n");
    return 0;
}

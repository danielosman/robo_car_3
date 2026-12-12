#include <string.h>
#include "units.h"
#include "setting.h"
#include "odometry.h"
#include "drive.h"
#include "brain.h"
#include "console.h"

// printf takes doubles; the (double) casts below are for printing only.

void console_print_tilt_watch(void) {
    const odometry_tilt_watch_t *w = odometry_tilt_watch();
    brain_log("Tilt watch: %lu samples, %lu not gravity", (unsigned long)w->samples, (unsigned long)w->not_gravity);
    brain_log("Clipped: %lu acceleration, %lu gyro", (unsigned long)w->acceleration_clipped,
              (unsigned long)w->gyro_clipped);
    brain_log("Length %.2f-%.2f g; largest pitch %.1f, roll %.1f deg", (double)w->min_g, (double)w->max_g,
              (double)(w->max_pitch_rad * DEG_PER_RAD), (double)(w->max_roll_rad * DEG_PER_RAD));
}

static void report(void) {
    brain_log("Gyro bias %+.4f deg/s", (double)(odometry_get()->gyro_bias_radps * DEG_PER_RAD));
    brain_log("IMU records: %lu lost (queue full), %lu skipped",
              (unsigned long)odometry_imu_lost(), (unsigned long)odometry_imu_skipped());
    brain_log("Settings: %s", setting_changed() ? "some set since start (get)" : "power-up values");
    console_print_tilt_watch();
}

// Every module's settings, in one list of lists.
static int all_settings(setting_list_t lists[2]) {
    lists[0].settings = odometry_settings(&lists[0].n);
    lists[1].settings = drive_settings(&lists[1].n);
    return 2;
}

bool console_run(const char *text) {
    setting_list_t lists[2];
    int n = all_settings(lists);
    char line[SETTING_TEXT_MAX];
    if (!strcmp(text, "report")) { report(); return true; }
    if (!strcmp(text, "get")) {
        for (int i = 0; setting_line(lists, n, i, line, sizeof line); i++) brain_log("%s", line);
        return true;
    }
    if (!strncmp(text, "set ", 4)) {
        bool ok = setting_set(lists, n, text + 4, line, sizeof line);
        brain_log("%s", line);
        return ok;
    }
    brain_log("\"%.30s\": not a command (report, get, set)", text);
    return false;
}

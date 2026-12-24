#include "pico/stdlib.h"
#include "snapshot.h"
#include "watch.h"
#include "guard.h"

static bool guarding, ended, ended_stopped;
static unsigned guard_sensors;
static uint32_t command, ended_command;
static absolute_time_t until;

static void end(bool stopped) {
    guarding = false;
    ended = true;
    ended_stopped = stopped;
    ended_command = command;
}

void guard_start(float seconds, unsigned sensors, uint32_t number) {
    guarding = true;
    guard_sensors = sensors;
    command = number;
    until = make_timeout_time_us((uint64_t)(seconds * 1e6f));
}

void guard_stop(void) { if (guarding) end(true); }

void guard_update(void) {
    if (!guarding) return;
    bool woke = false;
    for (int s = 0; s < WATCH_SENSORS; s++)
        if ((guard_sensors & (1u << s)) && watch_sees((watch_sensor_t)s)) {
            watch_print((watch_sensor_t)s);
            woke = true;
        }
    if (woke) {
        guarding = false;
        snapshot_request(SNAPSHOT_COMMAND, command);
    } else if (time_reached(until)) end(false);
}

bool guard_ended(uint32_t *number, bool *stopped) {
    if (!ended) return false;
    ended = false;
    *number = ended_command;
    *stopped = ended_stopped;
    return true;
}

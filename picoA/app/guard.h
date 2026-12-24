#pragma once
// Guard (doc/ARCHITECTURE.md, guard): the robot stands still, motors off, until a sensor
// sees a change (watch_sees) or the time is over; at a change it prints what each sensor
// saw and asks for a snapshot under its command's number, so the command is answered as a
// snap is. It never drives and decides nothing: what happens next is up to whoever sent
// it. Not a move: nothing goes to the PC while it waits, so it can run for hours.
#include <stdbool.h>
#include <stdint.h>

// Starts guarding for that long, for changes seen by `sensors` (a set of 1 << watch_sensor_t);
// number: its command's. The caller ends a running guard or move first (commands.c).
void guard_start(float seconds, unsigned sensors, uint32_t number);
void guard_stop(void);   // ends the running guard: another command came. None runs: nothing
void guard_update(void); // call every loop iteration, after watch
// A guard that ended without a change: its command's number, and whether it was stopped
// or its time was over; true once per such guard. (Woken: snapshot_sent() has it.)
bool guard_ended(uint32_t *number, bool *stopped);

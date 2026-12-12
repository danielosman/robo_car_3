#pragma once
// PicoB's commands, from PicoA as text (MESSAGE_COMMAND, link_messages.h; on the PC
// "robot picob <text>"; doc/COMMUNICATION_PLAN.md). A command runs at once, start to
// end, and answers with log lines (brain_log, at most LINK_MAX_BODY characters each),
// which reach the PC as its printout. A new command needs only PicoB's firmware.
//   report                the gyro bias; imu records lost and skipped; whether a set
//                         has changed a setting since the start (also if set back);
//                         the tilt watch
//   get                   every setting (common/setting.h): name, value, unit, range
//   set <name> <value>    one setting, until PicoB restarts
// Nothing else is sent by itself but the tilt watch on a tilt stop (brain.c).
#include <stdbool.h>

bool console_run(const char *text); // false: not a command, or a value refused (a line says why)
void console_print_tilt_watch(void); // the tilt watch since the motors last went on (odometry.h)

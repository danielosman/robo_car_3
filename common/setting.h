#pragma once
// Settings: named numbers a Pico's console reads and sets while it runs ("get",
// "set <name> <value>"; doc/COMMUNICATION_PLAN.md). Each module owns its own, as a
// list it hands out; this module finds a name, checks a value against its range and
// writes the answer's text. It prints nothing: each Pico prints the text its own way.
// A setting starts at its power-up value on every start: nothing is stored.
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    const char *name;
    float *value;
    float min, max;   // set refuses values outside
    bool whole;       // set refuses a fraction
    const char *unit;
} setting_t;

typedef struct {
    const setting_t *settings;
    int n;
} setting_list_t;

#define SETTING_TEXT_MAX 64 // an answer line: fits a PicoB log line (LINK_MAX_BODY)

// Line i of "get" (every setting of every list, in order: name, value, unit, range) into
// out; false past the last.
bool setting_line(const setting_list_t *lists, int n_lists, int i, char *out, size_t size);
// "set": args is "<name> <value>". True if set; out says what changed, or why not.
bool setting_set(const setting_list_t *lists, int n_lists, const char *args, char *out, size_t size);
// A set has changed a value since the start: the settings aren't all power-up values.
bool setting_changed(void);

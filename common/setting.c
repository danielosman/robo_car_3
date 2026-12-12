#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "setting.h"

// printf takes doubles; the (double) casts below are for printing only.

static bool changed;

// The i-th setting of all lists, or NULL.
static const setting_t *nth(const setting_list_t *lists, int n_lists, int i) {
    for (int k = 0; k < n_lists; k++) {
        if (i < lists[k].n) return &lists[k].settings[i];
        i -= lists[k].n;
    }
    return NULL;
}

bool setting_line(const setting_list_t *lists, int n_lists, int i, char *out, size_t size) {
    const setting_t *s = i >= 0 ? nth(lists, n_lists, i) : NULL;
    if (!s) return false;
    snprintf(out, size, "%s %g %s (%g-%g)", s->name, (double)*s->value, s->unit, (double)s->min, (double)s->max);
    return true;
}

bool setting_set(const setting_list_t *lists, int n_lists, const char *args, char *out, size_t size) {
    const char *space = strchr(args, ' ');
    size_t len = space ? (size_t)(space - args) : strlen(args);
    const setting_t *s = NULL;
    for (int i = 0; (s = nth(lists, n_lists, i)) != NULL; i++)
        if (strlen(s->name) == len && !strncmp(s->name, args, len)) break;
    if (!s) { snprintf(out, size, "%.*s is not a setting (get lists them)", (int)(len > 24 ? 24 : len), args); return false; }
    char *end;
    float v = space ? strtof(space + 1, &end) : 0;
    bool ok = space && end != space + 1 && *end == 0 && v >= s->min && v <= s->max && (!s->whole || v == floorf(v));
    if (!ok) {
        snprintf(out, size, "%s takes %g to %g %s%s", s->name, (double)s->min, (double)s->max, s->unit,
                 s->whole ? ", whole" : "");
        return false;
    }
    snprintf(out, size, "%s %g %s (was %g)", s->name, (double)v, s->unit, (double)*s->value);
    if (v != *s->value) changed = true;
    *s->value = v;
    return true;
}

bool setting_changed(void) { return changed; }

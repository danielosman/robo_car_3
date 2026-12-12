// Host test for common/setting.c: "get" lines over two lists, "set" with its checks
// (unknown name, no value, not a number, out of range, a fraction where whole) and
// its answers. Run from the repo root (run_tests.sh does).
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../setting.c"

static float a = 0.5f, b = 200, c = 15;
static const setting_t first[] = {{"tau_s", &a, 0.05f, 10, false, "s"}, {"pre_ms", &b, 0, 2000, true, "ms"}};
static const setting_t second[] = {{"tilt_max_deg", &c, 5, 60, false, "deg"}};
static const setting_list_t lists[] = {{first, 2}, {second, 1}};

static bool set(const char *args, const char *answer) {
    char out[SETTING_TEXT_MAX];
    bool ok = setting_set(lists, 2, args, out, sizeof out);
    if (strcmp(out, answer)) { printf("set %s: \"%s\", not \"%s\"\n", args, out, answer); assert(0); }
    return ok;
}

int main(void) {
    char out[SETTING_TEXT_MAX];
    assert(setting_line(lists, 2, 0, out, sizeof out) && !strcmp(out, "tau_s 0.5 s (0.05-10)"));
    assert(setting_line(lists, 2, 1, out, sizeof out) && !strcmp(out, "pre_ms 200 ms (0-2000)"));
    assert(setting_line(lists, 2, 2, out, sizeof out) && !strcmp(out, "tilt_max_deg 15 deg (5-60)"));
    assert(!setting_line(lists, 2, 3, out, sizeof out) && !setting_line(lists, 2, -1, out, sizeof out));
    printf("get: every setting of every list, in order\n");

    assert(!setting_changed());
    assert(!set("tau", "tau is not a setting (get lists them)"));
    assert(!set("tau_s", "tau_s takes 0.05 to 10 s"));
    assert(!set("tau_s x", "tau_s takes 0.05 to 10 s"));
    assert(!set("tau_s 0.3x", "tau_s takes 0.05 to 10 s"));
    assert(!set("tau_s 11", "tau_s takes 0.05 to 10 s"));
    assert(!set("pre_ms 2.5", "pre_ms takes 0 to 2000 ms, whole"));
    assert(a == 0.5f && b == 200 && !setting_changed());
    assert(set("pre_ms 200", "pre_ms 200 ms (was 200)") && !setting_changed()); // the same value: still power-up
    assert(set("tilt_max_deg 20", "tilt_max_deg 20 deg (was 15)") && c == 20 && setting_changed());
    assert(set("tau_s 0.05", "tau_s 0.05 s (was 0.5)") && a == 0.05f);
    printf("set: checked against the range and whole; says what changed\n");
    printf("OK: setting\n");
    return 0;
}

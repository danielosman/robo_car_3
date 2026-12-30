// PicoB bring-up: tilt the base about the IMU's X axis to drive one side
// forward. Breakout's +Y end tipped up (tilt X > 0) runs the right wheels,
// tipped down (tilt X < 0) the left wheels; the other side coasts. +-15 deg
// dead zone, then power ramps linearly to 100 % at 90 deg.
// Keys 1-4 instead run one wheel alone: power ramps to 100 % and stays there even if
// the wheel stands still, so a weak motor shows the power it starts at.
// Nothing is printed and the drivers stay in standby until a serial monitor
// is open; closing it stops the motors. Each wheel's revolutions and rpm are
// printed with the sign encoder.c gives them: + must mean forward.
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "imu.h"
#include "motor.h"
#include "encoder.h"

#define DEAD_ZONE_DEG 15.0f
#define FULL_DEG      90.0f
#define FILTER_TAU_S  0.5f  // complementary filter: gyro below this time scale, gravity above
#define RAD_TO_DEG    57.29578f
#define PRINT_US      100000
#define WHEEL_RAMP_S  3.0f  // one wheel's test: 0 to full power...
#define WHEEL_TEST_S  8.0f  // ...then full power until this long after the start

static const struct { const char *name; encoder_id_t encoder; bool left, front; } wheels[] = { // keys 1-4
    {"LF", ENCODER_LEFT_FRONT, true, true},   {"LR", ENCODER_LEFT_REAR, true, false},
    {"RF", ENCODER_RIGHT_FRONT, false, true}, {"RR", ENCODER_RIGHT_REAR, false, false},
};

static float tilt_to_power(float deg) {
    float a = fabsf(deg);
    if (a < DEAD_ZONE_DEG) return 0;
    float p = (a - DEAD_ZONE_DEG) / (FULL_DEG - DEAD_ZONE_DEG);
    return p > 1 ? 1 : p;
}

static void help(void) {
    printf("Commands: g = go (enable motors), s = stop, z = zero revolutions\n"
           "1 2 3 4 = run LF LR RF RR alone, up to full power, %.0f s; r = reverse the next ones\n", WHEEL_TEST_S);
}

int main(void) {
    stdio_init_all();
    motor_init();
    encoder_init();
    bool imu_ok = imu_init();
    if (imu_ok) imu_calibrate_gyro(400); // ~1 s at 416 Hz: keep the robot still at power-up

    for (;;) {
        motor_enable(false);
        while (!stdio_usb_connected()) sleep_ms(100);
        sleep_ms(200); // let the monitor finish opening before the first line
        printf("\nPicoB tilt -> motor test\n");
        if (!imu_ok) {
            printf("IMU error: WHO_AM_I is not 0x6B. Check the ISM330DHCX wiring, then reset.\n");
            while (stdio_usb_connected()) sleep_ms(100);
            continue;
        }
        printf("Tilt about IMU X axis: +Y up = right wheels, +Y down = left wheels (forward);\n"
               "dead zone +-%.0f deg, full power at +-%.0f deg\n", DEAD_ZONE_DEG, FULL_DEG);
        help();
        printf("Units: tilt deg, acceleration g, gyro deg/s, L/R power; per wheel (LF LR RF RR = left/right front/rear)\n"
               "output-shaft revolutions / rpm, + = forward\n");
        printf("Motors are STOPPED. Press g to enable.\n");

        bool running = false;
        int wheel = -1; // the wheel under test, or none
        float direction = 1;
        absolute_time_t wheel_start = get_absolute_time();
        float tilt_x = 0, tilt_y = 0;
        bool have_tilt = false;
        absolute_time_t last_sample = get_absolute_time();
        absolute_time_t next_print = make_timeout_time_us(PRINT_US);
        int32_t last_count[ENCODER_COUNT];
        for (int i = 0; i < ENCODER_COUNT; i++) last_count[i] = encoder_count(i);

        while (stdio_usb_connected()) {
            int c = getchar_timeout_us(0);
            if (c == 'g') { wheel = -1; running = true; motor_enable(true); printf("Motors ENABLED\n"); }
            else if (c == 's') { wheel = -1; running = false; motor_enable(false); printf("Motors STOPPED\n"); }
            else if (c == 'z') { encoder_reset(); for (int i = 0; i < ENCODER_COUNT; i++) last_count[i] = 0; printf("Revolutions zeroed\n"); }
            else if (c == 'r') { direction = -direction; printf("Next wheel tests: %s\n", direction > 0 ? "forward" : "backward"); }
            else if (c >= '1' && c <= '4') {
                wheel = c - '1';
                running = false;
                wheel_start = get_absolute_time();
                motor_enable(true);
                printf("Wheel %s %s\n", wheels[wheel].name, direction > 0 ? "forward" : "backward");
            }
            else if (c == 'h' || c == '?') help();

            static imu_sample_t s;
            if (imu_read(&s, NULL)) {
                absolute_time_t now = get_absolute_time();
                float dt = absolute_time_diff_us(last_sample, now) * 1e-6f;
                last_sample = now;
                // Gravity direction from the accelerometer (right-hand rotations about X and Y).
                float acceleration_x = atan2f(s.ay, s.az) * RAD_TO_DEG;
                float acceleration_y = atan2f(-s.ax, s.az) * RAD_TO_DEG;
                if (have_tilt) {
                    float w = dt / (FILTER_TAU_S + dt);
                    tilt_x = (1 - w) * (tilt_x + s.gx * dt) + w * acceleration_x;
                    tilt_y = (1 - w) * (tilt_y + s.gy * dt) + w * acceleration_y;
                } else {
                    tilt_x = acceleration_x;
                    tilt_y = acceleration_y;
                }
                have_tilt = true;
            }
            // At rest the accelerometer reads +1 g along whichever axis points up,
            // so ay (and tilt X) is positive when the +Y end is raised.
            float power = running ? tilt_to_power(tilt_x) : 0;
            float left = tilt_x < 0 ? power : 0;
            float right = tilt_x > 0 ? power : 0;
            float wheel_power = 0;
            if (wheel >= 0) {
                float t = absolute_time_diff_us(wheel_start, get_absolute_time()) * 1e-6f;
                if (t >= WHEEL_TEST_S) { wheel = -1; motor_enable(false); printf("Wheel test done\n"); }
                else {
                    wheel_power = direction * fminf(t / WHEEL_RAMP_S, 1);
                    motor_set_wheel(wheels[wheel].left, wheels[wheel].front, wheel_power);
                }
            } else motor_set(left, right);

            if (time_reached(next_print)) {
                next_print = delayed_by_us(next_print, PRINT_US);
                float revs[ENCODER_COUNT], rpm[ENCODER_COUNT];
                for (int i = 0; i < ENCODER_COUNT; i++) {
                    int32_t count = encoder_count(i);
                    revs[i] = count / ENCODER_COUNTS_PER_REV;
                    rpm[i] = (count - last_count[i]) / ENCODER_COUNTS_PER_REV * (60e6f / PRINT_US);
                    last_count[i] = count;
                }
                if (wheel >= 0) {
                    encoder_id_t e = wheels[wheel].encoder;
                    printf("%s power %+4.0f%%  LF %+6.2f/%+4.0f  LR %+6.2f/%+4.0f  RF %+6.2f/%+4.0f  RR %+6.2f/%+4.0f  count %ld\n",
                           wheels[wheel].name, wheel_power * 100,
                           revs[ENCODER_LEFT_FRONT], rpm[ENCODER_LEFT_FRONT], revs[ENCODER_LEFT_REAR], rpm[ENCODER_LEFT_REAR],
                           revs[ENCODER_RIGHT_FRONT], rpm[ENCODER_RIGHT_FRONT], revs[ENCODER_RIGHT_REAR], rpm[ENCODER_RIGHT_REAR],
                           (long)last_count[e]);
                } else printf("tiltX %+6.1f tiltY %+6.1f  ax %+4.1f ay %+4.1f az %+4.1f  gx %+6.1f gy %+6.1f gz %+6.1f  "
                       "L %3.0f%% R %3.0f%%  LF %+5.0f/%+4.0f  LR %+5.0f/%+4.0f  RF %+5.0f/%+4.0f  RR %+5.0f/%+4.0f  %s\n",
                       tilt_x, tilt_y, s.ax, s.ay, s.az, s.gx, s.gy, s.gz,
                       left * 100, right * 100,
                       revs[ENCODER_LEFT_FRONT], rpm[ENCODER_LEFT_FRONT], revs[ENCODER_LEFT_REAR], rpm[ENCODER_LEFT_REAR],
                       revs[ENCODER_RIGHT_FRONT], rpm[ENCODER_RIGHT_FRONT], revs[ENCODER_RIGHT_REAR], rpm[ENCODER_RIGHT_REAR],
                       running ? "RUN" : "STOP");
            }
        }
    }
}

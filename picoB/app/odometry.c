#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "imu.h"
#include "encoder.h"
#include "odometry.h"
#include "units.h"

#define WHEEL_DIAMETER_M  0.090f
#define M_PER_COUNT       (PI_F * WHEEL_DIAMETER_M / ENCODER_COUNTS_PER_REV)
#define MAX_DT_S          0.1f   // longer gaps (a stalled loop) are not trusted

#define WHEEL_SPEED_TAU_S 0.03f  // low-pass on wheel speeds from encoder steps
// The tilt's settings (console.h: get, set), at their power-up values. Complementary
// filter: gyro below tilt_tau_s, gravity above. The accelerometer is gravity alone only
// when its length is near 1 g; a shake moves it far from that and clips it at the ±2 g
// range; then the gyro alone carries the tilt.
static float tilt_tau_s = 0.5f, gravity_min_g = 0.85f, gravity_max_g = 1.15f;
static const setting_t settings[] = {
    {"tilt_tau_s", &tilt_tau_s, 0.05f, 10, false, "s"},
    {"gravity_min_g", &gravity_min_g, 0, 1, false, "g"}, // 0 and 4: every sample (the longest, clipped: 3.5 g)
    {"gravity_max_g", &gravity_max_g, 1, 4, false, "g"},
};
static odometry_tilt_watch_t watch;
#define STILL_SPEED_MPS   0.005f
#define STILL_TURN_DPS    3.0f   // excludes being turned by hand with the wheels still
#define STILL_TIME_S      0.5f
#define BIAS_TAU_S        5.0f   // gyro bias tracking while stationary

static odometry_t o;
static bool imu_ok, have_tilt;
static float yaw_bias_dps;       // on top of the power-up calibration in imu.c
static float still_s;
static int32_t last_count[ENCODER_COUNT];
static uint64_t last_us;

// How the ISM330DHCX breakout is mounted (common/mounting.json: Z up, X backward, Y
// right, turned 180° about Z). Verified in the M0 test: nose up raises pitch, left
// side up raises roll, turning left raises yaw.
static int8_t robot_from_sensor[3][3];

// The imu records: the samples summed so far (acceleration x, y, z, gyro x, y, z) and when
// they were read; the records made, made - taken of them waiting.
static int32_t sum[6];
static int summed;
static uint32_t first_us, offsets_us; // the first sample's time; the others' times after it, added
static imu_record_t made[ODOMETRY_IMU_KEPT];
static uint32_t made_n, taken_n, lost_n;
static uint32_t skipped_n; // partial records dropped after a skipped sample
static uint32_t last_sample_us;
// A sample this long after the one before: one (or more) was skipped (3605 µs, 1.5
// sample times).
#define SAMPLE_GAP_US (3 * 1000000 / 416 / 2)

static void to_robot_frame(const imu_sample_t *s, float acceleration_g[3], float gyro_dps[3]) {
    const float a[3] = {s->ax, s->ay, s->az}, g[3] = {s->gx, s->gy, s->gz};
    for (int i = 0; i < 3; i++) {
        acceleration_g[i] = gyro_dps[i] = 0;
        for (int k = 0; k < 3; k++) {
            acceleration_g[i] += (float)robot_from_sensor[i][k] * a[k];
            gyro_dps[i] += (float)robot_from_sensor[i][k] * g[k];
        }
    }
}

bool odometry_init(const mounting_t *m) {
    memcpy(robot_from_sensor, m->imu.robot_from_sensor, sizeof robot_from_sensor);
    imu_ok = imu_init();
    if (imu_ok) imu_calibrate_gyro(400); // ~1 s at 416 Hz
    encoder_init();
    for (int i = 0; i < ENCODER_COUNT; i++) last_count[i] = encoder_count(i);
    last_us = time_us_64();
    return imu_ok;
}

static void update_wheels(float dt) {
    float step_m[ENCODER_COUNT];
    float k = dt / (WHEEL_SPEED_TAU_S + dt);
    for (int i = 0; i < ENCODER_COUNT; i++) {
        int32_t count = encoder_count(i);
        step_m[i] = (float)(count - last_count[i]) * M_PER_COUNT;
        last_count[i] = count;
        o.wheel_mps[i] += k * (step_m[i] / dt - o.wheel_mps[i]);
    }
    // Both wheels of a side roll together (skid steering), so averaging them halves
    // the counting steps and evens out a wheel that slips for a moment.
    float dl = 0.5f * (step_m[ENCODER_LEFT_FRONT] + step_m[ENCODER_LEFT_REAR]);
    float dr = 0.5f * (step_m[ENCODER_RIGHT_FRONT] + step_m[ENCODER_RIGHT_REAR]);
    o.wheel_left_mps = 0.5f * (o.wheel_mps[ENCODER_LEFT_FRONT] + o.wheel_mps[ENCODER_LEFT_REAR]);
    o.wheel_right_mps = 0.5f * (o.wheel_mps[ENCODER_RIGHT_FRONT] + o.wheel_mps[ENCODER_RIGHT_REAR]);
    o.v_mps = 0.5f * (o.wheel_left_mps + o.wheel_right_mps);

    // Distance from the encoders, direction from the gyro heading halfway through the step.
    float d = 0.5f * (dl + dr);
    float yaw_mid = o.yaw_rad - 0.5f * o.w_radps * dt;
    o.x_m += d * cosf(yaw_mid);
    o.y_m += d * sinf(yaw_mid);
}

static void update_heading(float yaw_rate_raw_dps, float dt) {
    float rate_dps = yaw_rate_raw_dps - yaw_bias_dps;
    bool still = fabsf(o.wheel_left_mps) < STILL_SPEED_MPS &&
                 fabsf(o.wheel_right_mps) < STILL_SPEED_MPS &&
                 fabsf(rate_dps) < STILL_TURN_DPS;
    still_s = still ? still_s + dt : 0;
    o.stationary = still_s >= STILL_TIME_S;
    if (o.stationary) {
        yaw_bias_dps += dt / BIAS_TAU_S * (yaw_rate_raw_dps - yaw_bias_dps);
        rate_dps = 0;
    }
    // The IMU is mounted Z up, so its z bias is the robot's yaw bias with the same sign.
    o.gyro_bias_radps = (imu_gyro_bias_z() + yaw_bias_dps) * RAD_PER_DEG;
    o.w_radps = rate_dps * RAD_PER_DEG;
    o.yaw_rad += o.w_radps * dt;
}

static void update_tilt(const float acceleration_g[3], const float gyro_dps[3], float dt) {
    // At rest the accelerometer reads +1 g along whichever axis points up:
    // nose up gives +x, left side up gives +y.
    float acceleration_pitch = atan2f(acceleration_g[0], acceleration_g[2]);
    float acceleration_roll = atan2f(acceleration_g[1], acceleration_g[2]);
    if (!have_tilt) {
        o.pitch_rad = acceleration_pitch;
        o.roll_rad = acceleration_roll;
        have_tilt = true;
        return;
    }
    float length_g = sqrtf(acceleration_g[0] * acceleration_g[0] + acceleration_g[1] * acceleration_g[1] +
                           acceleration_g[2] * acceleration_g[2]);
    bool gravity = length_g >= gravity_min_g && length_g <= gravity_max_g;
    float w = gravity ? dt / (tilt_tau_s + dt) : 0;
    // Nose up is a negative rotation about the left (y) axis; left side up is positive about x.
    o.pitch_rad = (1 - w) * (o.pitch_rad - gyro_dps[1] * RAD_PER_DEG * dt) + w * acceleration_pitch;
    o.roll_rad = (1 - w) * (o.roll_rad + gyro_dps[0] * RAD_PER_DEG * dt) + w * acceleration_roll;

    watch.samples++;
    if (!gravity) watch.not_gravity++;
    watch.min_g = watch.samples == 1 ? length_g : fminf(watch.min_g, length_g);
    watch.max_g = fmaxf(watch.max_g, length_g);
    watch.max_pitch_rad = fmaxf(watch.max_pitch_rad, fabsf(o.pitch_rad));
    watch.max_roll_rad = fmaxf(watch.max_roll_rad, fabsf(o.roll_rad));
}

// A count at the end of its range: the sensor clipped.
static bool clipped(const int16_t v[3]) {
    for (int i = 0; i < 3; i++) if (v[i] == INT16_MAX || v[i] == INT16_MIN) return true;
    return false;
}

void odometry_tilt_watch_reset(void) { memset(&watch, 0, sizeof watch); }

const odometry_tilt_watch_t *odometry_tilt_watch(void) { return &watch; }

const setting_t *odometry_settings(int *n) {
    *n = (int)(sizeof settings / sizeof settings[0]);
    return settings;
}

// The average of IMU_RECORD_SAMPLES counts that add up to total: the nearest count,
// halves away from zero. Always within int16: the sum of 4 int16 is at most 4 × 32767.
static int16_t average(int32_t total) {
    const int32_t n = IMU_RECORD_SAMPLES;
    return (int16_t)(total >= 0 ? (total + n / 2) / n : (total - n / 2) / n);
}

// One sample's raw counts, read at t_us: each IMU_RECORD_SAMPLES-th makes a record, stamped
// with the middle of its samples' times (the clock's wrap included: uint32 differences).
static void update_record(const imu_counts_t *c, uint32_t t_us) {
    // A sample skipped (a slow loop): the partial record goes, so every record is 4
    // consecutive samples and the skip shows as a gap in the records' times.
    if (summed > 0 && t_us - last_sample_us > SAMPLE_GAP_US) { memset(sum, 0, sizeof sum); summed = 0; skipped_n++; }
    last_sample_us = t_us;
    if (summed == 0) { first_us = t_us; offsets_us = 0; }
    offsets_us += t_us - first_us;
    for (int i = 0; i < 3; i++) {
        sum[i] += c->acceleration[i];
        sum[3 + i] += c->gyro[i];
    }
    if (++summed < IMU_RECORD_SAMPLES) return;
    imu_record_t *r = &made[made_n++ % ODOMETRY_IMU_KEPT];
    r->t_us = first_us + (offsets_us + IMU_RECORD_SAMPLES / 2) / IMU_RECORD_SAMPLES;
    for (int i = 0; i < 3; i++) {
        r->acceleration[i] = average(sum[i]);
        r->gyro[i] = average(sum[3 + i]);
    }
    memset(sum, 0, sizeof sum);
    summed = 0;
    if (made_n - taken_n > ODOMETRY_IMU_KEPT) { // the oldest not taken are lost, counted
        lost_n += made_n - taken_n - ODOMETRY_IMU_KEPT;
        taken_n = made_n - ODOMETRY_IMU_KEPT;
    }
}

uint32_t odometry_imu_lost(void) { return lost_n; }

uint32_t odometry_imu_skipped(void) { return skipped_n; }

bool odometry_imu_take(imu_record_t *r) {
    if (taken_n == made_n) return false;
    *r = made[taken_n++ % ODOMETRY_IMU_KEPT];
    return true;
}

void odometry_update(void) {
    imu_sample_t s;
    imu_counts_t counts;
    if (!imu_ok || !imu_read(&s, &counts)) return;
    update_record(&counts, time_us_32());
    uint64_t now = time_us_64();
    float dt = (float)(now - last_us) * 1e-6f;
    last_us = now;
    if (dt <= 0) return;
    if (dt > MAX_DT_S) dt = MAX_DT_S;

    float acceleration_g[3], gyro_dps[3];
    to_robot_frame(&s, acceleration_g, gyro_dps);
    update_heading(gyro_dps[2], dt); // first: the wheel step uses this step's turn
    update_wheels(dt);
    uint32_t taken = watch.samples;
    update_tilt(acceleration_g, gyro_dps, dt);
    if (watch.samples != taken) { // the tilt took it (not the first sample, which only starts it)
        if (clipped(counts.acceleration)) watch.acceleration_clipped++;
        if (clipped(counts.gyro)) watch.gyro_clipped++;
    }
}

const odometry_t *odometry_get(void) { return &o; }

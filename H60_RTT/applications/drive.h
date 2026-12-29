#ifndef H60_DRIVE_H
#define H60_DRIVE_H
#include <stdint.h>

enum drive_socket { DRIVE_MA, DRIVE_MB, DRIVE_MC, DRIVE_MD, DRIVE_SOCKETS };
enum drive_wheel { DRIVE_FL, DRIVE_RL, DRIVE_FR, DRIVE_RR, DRIVE_WHEELS };

struct drive_encoder
{
    const char *wheel;
    enum drive_socket socket;
    int sign;
};

extern const struct drive_encoder drive_encoders[DRIVE_WHEELS];

#define DRIVE_COUNTS_PER_REV (1024u * 30u * 4u)

struct drive_feedback
{
    uint16_t raw[DRIVE_SOCKETS];
    int delta[DRIVE_SOCKETS];
    int step[DRIVE_WHEELS];       /* Forward-positive counts in this sample. */
    int64_t total[DRIVE_WHEELS];  /* Forward-positive counts since boot. */
#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_MOVE_BUILD)
    uint32_t sample_ms, dt_ms;
    int rpm_x100[DRIVE_WHEELS];
    int timed, rpm_valid;
#endif
};

/* Start with zero state and zeroed hardware counters. The true change
 * between adjacent samples must be strictly less than 32768 in magnitude. */
void drive_sample(struct drive_feedback *state, const uint16_t raw[DRIVE_SOCKETS]);
#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_MOVE_BUILD)
void drive_sample_timed(struct drive_feedback *state, const uint16_t raw[DRIVE_SOCKETS],
                        uint32_t now_ms);
#endif

/* Body axes: +x forward, +y left, +turn counterclockwise.
 * turn = yaw rate times the sum of half-track and half-wheelbase, in mm/s.
 * Output order: front left, rear left, front right, rear right. */
void drive_mix(int16_t x, int16_t y, int16_t turn, uint16_t limit, int out[4]);
int drive_delta(uint16_t now, uint16_t prev);
int drive_selftest(void);

enum { IMU_CAL_SAMPLES = 200, IMU_MAX_GAP_MS = 30, IMU_ONE_G = 16384 };
struct drive_attitude
{
    uint32_t last_ms;
    unsigned count;
    int32_t bias[3], rate[3]; /* mdps */
    int32_t roll_udeg, pitch_udeg, yaw_udeg;
    int32_t sum[3];
    int16_t initial_accel[3], initial_gyro[3];
};

/* Sensor axes. At rest the positive Z axis points up on a level board.
 * Heading is a relative Z integral for a near-level chassis. */
void drive_attitude_update(struct drive_attitude *a, const int16_t accel[3],
                           const int16_t gyro[3], uint32_t ms);
void drive_attitude_reset(struct drive_attitude *a);

#if defined(H60_QEMU) || defined(H60_MOVE_BUILD) || defined(H60_X5_BUILD)
struct drive_scale
{
    uint32_t counts_per_rev;
    uint32_t circumference_um;
};

extern const struct drive_scale drive_trial_scale;
int drive_speed(const struct drive_scale *scale, int step, uint16_t elapsed_ms, int *mm_s);

/* Discrete gains in thousandths per 10 ms sample. No hardware polarity. */
struct drive_gains { uint16_t kp, ki, kd, limit_permille; };
struct drive_pid { int integral, previous, direction; };
/* MOVE uses a single, immutable vector. Change direction only at rest. */
enum {
    DRIVE_START_MS = 60, DRIVE_START_BACK = 8, DRIVE_START_EDGES = 3,
    DRIVE_FIRST_EDGE_MS = 180, DRIVE_RECOVER_MS = 20,
    DRIVE_RECOVER_DEADLINE_MS = DRIVE_FIRST_EDGE_MS + DRIVE_RECOVER_MS,
    DRIVE_START_PROGRESS = 16, DRIVE_MAX_SPEED = 80, DRIVE_MIN_SPEED = 40,
    DRIVE_RAMP_STEP = 5, DRIVE_MAX_DUTY = 400, DRIVE_DUTY_STEP = 25
};
enum drive_guard_fault {
    DRIVE_GUARD_OK, DRIVE_GUARD_RECOVERY_TIME, DRIVE_GUARD_REVERSE_LIMIT,
    DRIVE_GUARD_AFTER_FORWARD, DRIVE_GUARD_LATE_REVERSE,
    DRIVE_GUARD_EARLY_EDGES, DRIVE_GUARD_EARLY_TIME
};
struct drive_guard {
    int position;
    unsigned reverse, edges, recover_until, first_reverse_ms;
    int established;
    enum drive_guard_fault fault;
};
int drive_guard_step(struct drive_guard *g, int along, unsigned elapsed_ms);
struct drive_motion {
    int target[DRIVE_WHEELS], goal[DRIVE_WHEELS], speed[DRIVE_WHEELS], duty[DRIVE_WHEELS];
    struct drive_pid pid[DRIVE_WHEELS];
    int peak, ramp;
#if defined(H60_MOVE10_BUILD) || defined(H60_MOTOR_BENCH)
    /* Observation only. Signed PID trim and request before actuator limits. */
    int16_t fr_trim, fr_request;
#endif
};
int drive_plan(struct drive_motion *m, int16_t x, int16_t y, int16_t turn);
int drive_plan_wheels(struct drive_motion *m, const int target[DRIVE_WHEELS]);
int drive_turn_units(int counts, int units_per_turn);
int drive_regulate(struct drive_motion *m, const int step[DRIVE_WHEELS], unsigned dt, int slowing);
#ifdef H60_QEMU
int drive_preview(struct drive_pid loop[DRIVE_WHEELS], const struct drive_gains *gains,
                  const int goal[DRIVE_WHEELS], const int step[DRIVE_WHEELS],
                  uint16_t elapsed_ms, int effort[DRIVE_WHEELS]);

#endif
#if defined(H60_QEMU) || defined(H60_X5_BUILD) || defined(H60_LINK_BUILD)
/* Short-term relative yaw, positive CCW. Supply a fresh, bias-corrected
 * body rate in millidegrees/s, elapsed_ms = 0 for a missing sample. */
struct drive_heading { int32_t offset_udeg; int tracking; };
struct drive_heading_gains {
    uint16_t mm_s_per_deg, mm_per_deg, max_turn_mm_s;
    uint16_t min_wheel_mm_s; /* Zero for a model without a wheel-speed floor. */
};
int drive_hold(struct drive_heading *hold, const struct drive_heading_gains *g,
               int16_t x, int16_t y, int16_t turn, uint16_t limit,
               int32_t rate_mdps, uint16_t elapsed_ms, int goal[DRIVE_WHEELS]);
#endif
#endif
#endif

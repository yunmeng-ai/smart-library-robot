#include "drive.h"

/* Physical sockets per schematic V3.2.2. H60-LIB/1 printed C and D swapped.
 * Encoder polarity was measured by hand and does not select motor polarity. */
const struct drive_encoder drive_encoders[DRIVE_WHEELS] = {
    [DRIVE_FL] = {"FL", DRIVE_MB, -1},
    [DRIVE_RL] = {"RL", DRIVE_MD, -1},
    [DRIVE_FR] = {"FR", DRIVE_MA,  1},
    [DRIVE_RR] = {"RR", DRIVE_MC,  1},
};

void drive_mix(int16_t x, int16_t y, int16_t turn, uint16_t limit, int out[4])
{
    int peak = 0;
    out[DRIVE_FL] = x - y - turn;
    out[DRIVE_RL] = x + y - turn;
    out[DRIVE_FR] = x + y + turn;
    out[DRIVE_RR] = x - y + turn;
    for (int i = 0; i < 4; ++i)
    {
        int magnitude = out[i] < 0 ? -out[i] : out[i];
        if (magnitude > peak) peak = magnitude;
    }
    if (peak > limit)
        for (int i = 0; i < 4; ++i)
            out[i] = (int)((int64_t)out[i] * limit / peak);
}

int drive_delta(uint16_t now, uint16_t prev)
{
    unsigned delta = (uint16_t)(now - prev);
    return delta >= 32768u ? (int)delta - 65536 : (int)delta;
}

void drive_sample(struct drive_feedback *state, const uint16_t raw[DRIVE_SOCKETS])
{
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
    {
        state->delta[i] = drive_delta(raw[i], state->raw[i]);
        state->raw[i] = raw[i];
    }
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        const struct drive_encoder *encoder = &drive_encoders[i];
        state->step[i] = encoder->sign * state->delta[encoder->socket];
        state->total[i] += state->step[i];
    }
}

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_MOVE_BUILD)
#include "board.h"

void drive_sample_timed(struct drive_feedback *s, const uint16_t raw[DRIVE_SOCKETS],
                        uint32_t now_ms)
{
    drive_sample(s, raw);
    uint32_t dt = s->timed ? now_ms - s->sample_ms : 0;
    s->sample_ms = now_ms;
    s->timed = 1;
    s->dt_ms = dt;
    s->rpm_valid = dt && dt < 2u * H60_SAMPLE_MS;
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
        if (s->delta[i] < -H60_TURN_MAX_STEP || s->delta[i] > H60_TURN_MAX_STEP)
            s->rpm_valid = 0;
    /* 60000 ms/min * 100 / counts per revolution, reduced for 32-bit math. */
    _Static_assert(6000000u * 64u == DRIVE_COUNTS_PER_REV * 3125u, "RPM scale");
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
        s->rpm_x100[i] = s->rpm_valid ? s->step[i] * 3125 / (64 * (int)dt) : 0;
}
#endif

int drive_selftest(void)
{
    int v[4];
    drive_mix(600, 300, 300, 1000, v);
    return v[0] == 0 && v[1] == 500 && v[2] == 1000 && v[3] == 500 &&
           drive_delta(2, 65534) == 4 && drive_delta(65534, 2) == -4;
}

enum {
    IMU_GYRO_SCALE = 131, IMU_MAX_BIAS_DPS = 5,
    IMU_STILL_ACCEL = IMU_ONE_G / 16, IMU_STILL_GYRO = IMU_GYRO_SCALE,
    IMU_FILTER_MS = 450, HALF_TURN_UDEG = 180000000
};

static int wrap_angle(int value)
{
    if (value >= HALF_TURN_UDEG) return value - 2 * HALF_TURN_UDEG;
    if (value < -HALF_TURN_UDEG) return value + 2 * HALF_TURN_UDEG;
    return value;
}

/* Vectoring CORDIC. atan(2^-i) in microdegrees. */
static int tilt_angle(int y, int x)
{
    static const int angles[] = {
        45000000, 26565051, 14036243, 7125016, 3576334, 1789911, 895174, 447614,
        223811, 111906, 55953, 27976, 13988, 6994, 3497, 1749
    };
    int angle = 0;
    if (x < 0)
    {
        angle = y < 0 ? -HALF_TURN_UDEG : HALF_TURN_UDEG;
        x = -x;
        y = -y;
    }
    x *= 1024;
    y *= 1024;
    for (unsigned i = 0; y && i < sizeof(angles) / sizeof(angles[0]); ++i)
    {
        int sign = y > 0 ? 1 : -1;
        int previous = x;
        x += sign * (y >> i);
        y -= sign * (previous >> i);
        angle += sign * angles[i];
    }
    return wrap_angle(angle);
}

static int tilt_pitch(const int16_t acc[3])
{
    unsigned yz = (unsigned)(acc[1] * acc[1]) + (unsigned)(acc[2] * acc[2]);
    unsigned root = 0;
    for (unsigned bit = 1u << 15; bit; bit >>= 1)
    {
        unsigned trial = root | bit;
        if (trial * trial <= yz) root = trial;
    }
    return tilt_angle(-acc[0], (int)root);
}

void drive_attitude_reset(struct drive_attitude *a)
{
    a->count = 0;
    a->roll_udeg = a->pitch_udeg = a->yaw_udeg = 0;
    for (unsigned i = 0; i < 3; ++i)
        a->sum[i] = a->bias[i] = a->rate[i] = 0;
}

static int within(int value, int limit)
{
    return value >= -limit && value <= limit;
}

static int imu_still(struct drive_attitude *a, const int16_t acc[3], const int16_t gyro[3])
{
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!a->count)
        {
            a->initial_accel[i] = acc[i];
            a->initial_gyro[i] = gyro[i];
        }
        if (!within(gyro[i], IMU_MAX_BIAS_DPS * IMU_GYRO_SCALE) ||
            !within(gyro[i] - a->initial_gyro[i], IMU_STILL_GYRO) ||
            !within(acc[i] - a->initial_accel[i], IMU_STILL_ACCEL)) return 0;
    }
    return 1;
}

static int fuse_tilt(int predicted, int measured, int dt)
{
    int error = wrap_angle(measured - predicted);
    return wrap_angle(predicted + (int)((int64_t)error * dt / (IMU_FILTER_MS + dt)));
}

void drive_attitude_update(struct drive_attitude *a, const int16_t acc[3],
                           const int16_t gyro[3], uint32_t ms)
{
    uint32_t elapsed = ms - a->last_ms;
    a->last_ms = ms;
    if (a->count && (!elapsed || elapsed > IMU_MAX_GAP_MS))
    {
        drive_attitude_reset(a);
        return;
    }
    unsigned norm2 = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!within(acc[i], INT16_MAX - 1) || !within(gyro[i], INT16_MAX - 1))
        {
            drive_attitude_reset(a);
            return;
        }
        norm2 += (unsigned)(acc[i] * acc[i]);
    }
    if (!norm2)
    {
        drive_attitude_reset(a);
        return;
    }
    const unsigned low = IMU_ONE_G * 9 / 10, high = IMU_ONE_G * 11 / 10;
    int gravity = norm2 >= low * low && norm2 <= high * high;
    if (a->count < IMU_CAL_SAMPLES)
    {
        if (!gravity || !imu_still(a, acc, gyro))
        {
            drive_attitude_reset(a);
            return;
        }
        for (unsigned i = 0; i < 3; ++i) a->sum[i] += gyro[i];
        if (++a->count < IMU_CAL_SAMPLES) return;
        for (unsigned i = 0; i < 3; ++i)
            a->bias[i] = a->sum[i] * 1000 / (IMU_CAL_SAMPLES * IMU_GYRO_SCALE);
        a->roll_udeg = tilt_angle(acc[1], acc[2]);
        a->pitch_udeg = tilt_pitch(acc);
        return;
    }
    int dt = (int)elapsed;
    for (unsigned i = 0; i < 3; ++i)
        a->rate[i] = gyro[i] * 1000 / IMU_GYRO_SCALE - a->bias[i];
    a->roll_udeg = wrap_angle(a->roll_udeg + a->rate[0] * dt);
    a->pitch_udeg = wrap_angle(a->pitch_udeg + a->rate[1] * dt);
    a->yaw_udeg = wrap_angle(a->yaw_udeg + a->rate[2] * dt);
    if (gravity)
    {
        a->roll_udeg = fuse_tilt(a->roll_udeg, tilt_angle(acc[1], acc[2]), dt);
        a->pitch_udeg = fuse_tilt(a->pitch_udeg, tilt_pitch(acc), dt);
    }
}

#if defined(H60_QEMU) || defined(H60_MOVE_BUILD) || defined(H60_X5_BUILD)
#include "board.h"

/* Provisional 1024-line encoder, 30:1 gearbox, x4 and nominal 97 mm tyre.
 * The hand turns do not identify the encoder or the loaded rolling radius. */
const struct drive_scale drive_trial_scale = {DRIVE_COUNTS_PER_REV, 304734u};

int drive_speed(const struct drive_scale *scale, int step, uint16_t elapsed_ms, int *mm_s)
{
    *mm_s = 0;
    if (!scale->counts_per_rev || !scale->circumference_um || !elapsed_ms ||
        step <= -32768 || step >= 32768) return 0;

    /* um/ms equals mm/s. Round the magnitude so both signs behave alike. */
    int64_t magnitude = step < 0 ? -step : step;
    int64_t divisor = (int64_t)scale->counts_per_rev * elapsed_ms;
    int64_t speed = (magnitude * scale->circumference_um + divisor / 2) / divisor;
    if (speed > INT32_MAX) return 0;
    *mm_s = step < 0 ? -(int)speed : (int)speed;
    return 1;
}

static int clamp_signed(int64_t value, int limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return (int)value;
}

static int speed_pid(struct drive_pid *state, const struct drive_gains *g, int goal, int speed)
{
    int direction = (goal > 0) - (goal < 0);
    if (!goal || (state->direction && state->direction != direction))
    {
        *state = (struct drive_pid){0};
        return 0;
    }
    int limit = g->limit_permille * 1000;
    int64_t error = (int64_t)goal - speed;
    int64_t change = state->direction ? (int64_t)speed - state->previous : 0;
    int64_t pd = g->kp * error - g->kd * change;
    int next = clamp_signed(state->integral + g->ki * error, limit);
    /* Freeze only when the error would push further into saturation. */
    if (!((pd + next > limit && error > 0) || (pd + next < -limit && error < 0)))
        state->integral = next;
    state->previous = speed;
    state->direction = direction;
    return clamp_signed(pd + state->integral, limit) / 1000;
}

static int guard_fail(struct drive_guard *g, enum drive_guard_fault why)
{
    g->fault = why;
    return 0;
}

/* A late first displacement may be split across PWM samples. Its deadline
 * is measured from fire, within the existing startup budget. Keep the
 * excursion bound, reject a second episode and latch the first failure. */
int drive_guard_step(struct drive_guard *g, int along, unsigned elapsed_ms)
{
    if (g->fault) return 0;
    /* A late positive sample cannot retroactively meet an expired deadline. */
    if (g->recover_until && g->position < 0 && elapsed_ms > g->recover_until)
        return guard_fail(g, DRIVE_GUARD_RECOVERY_TIME);
    g->position += along;
    if (along < 0)
    {
        if (!g->reverse) g->first_reverse_ms = elapsed_ms;
        g->reverse += (unsigned)-along;
        if (g->established) return guard_fail(g, DRIVE_GUARD_AFTER_FORWARD);
        if (g->reverse > DRIVE_START_BACK) return guard_fail(g, DRIVE_GUARD_REVERSE_LIMIT);
        if (elapsed_ms >= DRIVE_START_MS)
        {
            if (elapsed_ms >= DRIVE_FIRST_EDGE_MS) return guard_fail(g, DRIVE_GUARD_LATE_REVERSE);
            if (g->position != -(int)g->reverse) return guard_fail(g, DRIVE_GUARD_AFTER_FORWARD);
            if (!g->recover_until) g->recover_until = DRIVE_RECOVER_DEADLINE_MS;
        }
        else if (++g->edges >= DRIVE_START_EDGES)
            return guard_fail(g, DRIVE_GUARD_EARLY_EDGES);
    }
    else if (along > 0)
    {
        g->edges = 0;
        if (g->position >= DRIVE_START_PROGRESS) g->established = 1;
    }
    if (elapsed_ms < DRIVE_START_MS || g->position >= 0 || elapsed_ms < g->recover_until)
        return 1;
    return guard_fail(g, g->recover_until ? DRIVE_GUARD_RECOVERY_TIME : DRIVE_GUARD_EARLY_TIME);
}

int drive_plan(struct drive_motion *m, int16_t x, int16_t y, int16_t turn)
{
    *m = (struct drive_motion){0};
    if (!within(x, DRIVE_MAX_SPEED) || !within(y, DRIVE_MAX_SPEED) ||
        !within(turn, DRIVE_MAX_SPEED)) return 0;
    int target[DRIVE_WHEELS];
    drive_mix(x, y, turn, DRIVE_MAX_SPEED, target);
    return drive_plan_wheels(m, target);
}

int drive_plan_wheels(struct drive_motion *m, const int target[DRIVE_WHEELS])
{
    *m = (struct drive_motion){0};
    int peak = 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (!within(target[w], DRIVE_MAX_SPEED)) return 0;
        int value = target[w] < 0 ? -target[w] : target[w];
        if (value && value < DRIVE_MIN_SPEED) return 0;
        if (value > peak) peak = value;
    }
    if (!peak) return 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) m->target[w] = target[w];
    m->peak = peak;
    return 1;
}

/* MOVE measurements stay below 1 million counts, even at the step limits. */
int drive_turn_units(int counts, int units_per_turn)
{
    int64_t value = (int64_t)counts * units_per_turn;
    int half = DRIVE_COUNTS_PER_REV / 2;
    return (int)((value + (value < 0 ? -half : half)) / DRIVE_COUNTS_PER_REV);
}

/* Nominal feed-forward plus a bounded correction. No reverse braking.
 * Slew the whole vector together, never accelerate on a normal stop. */
int drive_regulate(struct drive_motion *m, const int step[DRIVE_WHEELS], unsigned dt, int slowing)
{
    static const struct drive_gains trim = {1200, 125, 180, 160};
    enum { FRICTION = 180, FRICTION_SLOPE = 10 };
    if (!m->peak || dt != H60_SAMPLE_MS) goto invalid;
#ifdef H60_HAS_MOVE10
    m->fr_trim = m->fr_request = 0;
#endif
    m->ramp += slowing ? -DRIVE_RAMP_STEP : DRIVE_RAMP_STEP;
    if (m->ramp > m->peak) m->ramp = m->peak;
    if (m->ramp < 0) m->ramp = 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (!drive_speed(&drive_trial_scale, step[w], dt, &m->speed[w])) goto invalid;
        int goal = m->goal[w] = m->target[w] * m->ramp / m->peak;
        if (!goal)
        {
            m->pid[w] = (struct drive_pid){0};
            m->duty[w] = 0;
            continue;
        }
        int sign = goal < 0 ? -1 : 1;
        int magnitude = sign * goal;
        int friction = magnitude * FRICTION_SLOPE;
        int base = magnitude + (friction < FRICTION ? friction : FRICTION);
        int before = m->pid[w].integral;
        int requested = base + sign * speed_pid(&m->pid[w], &trim, goal, m->speed[w]);
#ifdef H60_HAS_MOVE10
        if (w == DRIVE_FR)
        {
            m->fr_trim = sign * (requested - base);
            m->fr_request = sign * requested;
        }
#endif
        int cap = sign * m->duty[w] + (slowing ? 0 : DRIVE_DUTY_STEP);
        if (cap > DRIVE_MAX_DUTY) cap = DRIVE_MAX_DUTY;
        if (slowing && cap > DRIVE_MAX_DUTY * m->ramp / m->peak)
            cap = DRIVE_MAX_DUTY * m->ramp / m->peak;
        if ((requested > cap && magnitude > sign * m->speed[w]) ||
            (requested < 0 && magnitude < sign * m->speed[w]))
            m->pid[w].integral = before;
        m->duty[w] = sign * (requested < 0 ? 0 : requested > cap ? cap : requested);
    }
    return 1;
invalid:
    *m = (struct drive_motion){0};
    return 0;
}

#ifdef H60_QEMU
int drive_preview(struct drive_pid loop[DRIVE_WHEELS], const struct drive_gains *gains,
                  const int goal[DRIVE_WHEELS], const int step[DRIVE_WHEELS],
                  uint16_t elapsed_ms, int effort[DRIVE_WHEELS])
{
    int speed[DRIVE_WHEELS];
    int valid = elapsed_ms == H60_SAMPLE_MS && gains->limit_permille &&
                gains->limit_permille <= 1000;
    for (unsigned i = 0; valid && i < DRIVE_WHEELS; ++i)
        valid = drive_speed(&drive_trial_scale, step[i], elapsed_ms, &speed[i]);
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        if (!valid) loop[i] = (struct drive_pid){0};
        effort[i] = valid ? speed_pid(&loop[i], gains, goal[i], speed[i]) : 0;
    }
    return valid;
}

#endif
#if defined(H60_QEMU) || defined(H60_X5_BUILD) || defined(H60_LINK_BUILD)
int drive_hold(struct drive_heading *hold, const struct drive_heading_gains *g,
               int16_t x, int16_t y, int16_t turn, uint16_t limit,
               int32_t rate_mdps, uint16_t elapsed_ms, int goal[DRIVE_WHEELS])
{
    int valid = elapsed_ms == H60_SAMPLE_MS && g->max_turn_mm_s <= INT16_MAX;
    int bound = g->max_turn_mm_s;
    if (valid && limit && g->min_wheel_mm_s)
    {
        /* Keep the requested translation and every wheel's original sign.
         * A parked wheel or a saturated vector leaves no symmetric trim. */
        drive_mix(x, y, turn, limit, goal);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            int speed = goal[w] < 0 ? -goal[w] : goal[w];
            if (!speed) { bound = 0; continue; }
            if (speed < g->min_wheel_mm_s) { valid = 0; break; }
            if (bound > speed - g->min_wheel_mm_s) bound = speed - g->min_wheel_mm_s;
            if (bound > limit - speed) bound = limit - speed;
        }
    }
    if (!valid || !limit || turn || (!x && !y))
    {
        *hold = (struct drive_heading){0};
        drive_mix(x, y, turn, valid ? limit : 0, goal);
        return valid;
    }

    /* The first interval predates the reference. Integrate only later samples.
     * Reduce to the shortest signed angle before applying rate damping. */
    const int32_t half_turn = 180000000;
    int64_t offset = hold->tracking ?
                     hold->offset_udeg + (int64_t)rate_mdps * elapsed_ms : 0;
    offset %= 2 * half_turn;
    if (offset >= half_turn) offset -= 2 * half_turn;
    if (offset < -half_turn) offset += 2 * half_turn;
    hold->offset_udeg = (int32_t)offset;
    hold->tracking = 1;
    int64_t correction = -(offset * g->mm_s_per_deg +
                           (int64_t)rate_mdps * g->mm_per_deg * 1000) / 1000000;
    drive_mix(x, y, (int16_t)clamp_signed(correction, bound), limit, goal);
    return 1;
}
#endif
#endif

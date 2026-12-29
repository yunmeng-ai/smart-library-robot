#include <rtthread.h>
#include <rtdevice.h>
#include <finsh.h>
#include "board.h"
#include "drive.h"

static struct drive_feedback feedback;
static uint32_t samples;
static uint32_t link_rx;
static rt_device_t link;

#ifdef H60_X5_BUILD
#include "x5_link.h"
static struct h60_x5 x5;

static void x5_print(void)
{
    rt_enter_critical();
    struct h60_x5 view = x5;
    uint32_t age = rt_tick_get() - view.last_rx;
    rt_exit_critical();
    rt_kprintf("x5=PREVIEW_ONLY phase=%u reason=%u seq=%u age_ms=%u low=%u hold=%u\n",
               (unsigned)view.phase, (unsigned)view.reason, (unsigned)view.seq,
               (unsigned)age, (unsigned)view.low, (unsigned)view.heading);
    rt_kprintf("accepted=%u rejected=%u crc_errors=%u partial_timeout=%u uart_errors=%u\n",
               view.accepted, view.rejected, view.bad_crc, view.truncated, h60_x5_uart_errors());
    rt_kprintf("target fl=%d fr=%d rl=%d rr=%d\n", view.target[DRIVE_FL], view.target[DRIVE_FR],
               view.target[DRIVE_RL], view.target[DRIVE_RR]);
    rt_kprintf("goal fl=%d fr=%d rl=%d rr=%d\n", view.goal[DRIVE_FL], view.goal[DRIVE_FR],
               view.goal[DRIVE_RL], view.goal[DRIVE_RR]);
}
#endif

#ifdef H60_JOG_BUILD
static const char *jog_state(void)
{
    switch (h60_jog_phase())
    {
    case JOG_IDLE: return "IDLE";
    case JOG_READY: return "READY";
    case JOG_RUNNING: return "RUNNING";
    case JOG_STOPPED: return "STOPPED";
    default: return "FAULT";
    }
}

static int h60_jog(int argc, char **argv)
{
    int ok = h60_jog_command(argc, argv);
    rt_kprintf("jog=%s state=%s\n", ok ? "ACCEPTED" : "REJECTED", jog_state());
    return ok ? RT_EOK : -RT_EINVAL;
}
MSH_CMD_EXPORT(h60_jog, Single wheel service test with manual battery confirmation);
#endif

#ifdef H60_TURN_BUILD
static const char *turn_state_name(enum h60_turn_phase phase)
{
    switch (phase)
    {
    case TURN_IDLE: return "IDLE";
    case TURN_READY: return "READY";
    case TURN_RUNNING: return "RUNNING";
    case TURN_SETTLING: return "SETTLING";
    case TURN_GAP: return "GAP";
    case TURN_DONE: return "DONE";
    case TURN_STOPPED: return "STOPPED";
    default: return "FAULT";
    }
}

static const char *turn_result_name(enum h60_turn_result result)
{
    static const char *const names[] = {
        [TURN_NONE] = "NONE", [TURN_ACTIVE] = "ACTIVE",
        [TURN_SETTLING_RESULT] = "SETTLING", [TURN_DONE_RESULT] = "DONE",
        [TURN_REVERSE] = "REVERSE", [TURN_STEP] = "ABNORMAL_STEP",
        [TURN_OTHER_WHEEL] = "OTHER_WHEEL", [TURN_STALL] = "STALL",
        [TURN_TIMEOUT] = "TIMEOUT", [TURN_SAMPLE] = "SAMPLE",
        [TURN_ROUTE] = "ROUTE", [TURN_SWITCH] = "SWITCH",
        [TURN_ADC] = "ADC", [TURN_IMU] = "IMU", [TURN_CANCELLED] = "CANCELLED",
        [TURN_WATCHDOG] = "WATCHDOG", [TURN_RANGE] = "OUT_OF_RANGE",
        [TURN_EXPIRED] = "EXPIRED"
    };
    return (unsigned)result < sizeof(names) / sizeof(names[0]) && names[result]
               ? names[result] : "FAULT";
}

static void turn_print_route(const struct h60_turn_report *r)
{
    if (r->wheel >= DRIVE_WHEELS)
        rt_kprintf("wheel=NONE route=NONE\n");
    else
    {
        if (r->sequence)
            rt_kprintf("SEQ4 step=%u/4 FL FR RL RR gap_ms=%u\n", r->sequence, H60_TURN_GAP_MS);
        const struct drive_encoder *enc = &drive_encoders[r->wheel];
        rt_kprintf("wheel=%s route=M%c/IN%u dir=%s\n", enc->wheel,
                   'A' + enc->socket, 1u + r->reverse, r->reverse ? "REV" : "FWD");
    }
}

static int h60_turn(int argc, char **argv)
{
    int ok = h60_turn_command(argc, argv);
    struct h60_turn_report report = h60_turn_report();
    rt_kprintf("turn=%s state=%s result=%s progress=%d target=%d error=%d duty=%u\n",
               ok ? "ACCEPTED" : "REJECTED", turn_state_name(report.phase),
               turn_result_name(report.result), report.progress, report.target,
               report.error, report.duty_permille);
    turn_print_route(&report);
    return ok ? RT_EOK : -RT_EINVAL;
}
MSH_CMD_EXPORT(h60_turn, One wheel or SEQ4 FWD 360);
#endif

#ifdef H60_MOVE_BUILD
static void move_print(int detail)
{
    static const char *const phases[] = {"IDLE", "READY", "RUN", "SLOW", "DONE", "FAULT"};
    static const char *const reasons[] = {
        "OK", "ESTOP", "SWITCH", "VIN", "IMU", "ROUTE", "SAMPLE", "WATCHDOG",
        "LINK_LOST", "TIMEOUT", "REVERSE", "ABNORMAL_STEP", "STALL", "OTHER_WHEEL",
        "OVERSPEED", "COMMAND", "CANCELLED",
#ifdef H60_QUAD_BUILD
        [MOVE_RANGE] = "OUT_OF_RANGE", [MOVE_TIMING] = "SLOT_TIMING"
#endif
    };
#ifdef H60_QUAD_BUILD
    struct move_report r;
    struct quad_report q;
    h60_quad_snapshot(&r, detail ? &q : RT_NULL);
#elif defined(H60_HAS_MOVE9)
    struct move_report r;
    struct move9_report m;
    h60_move9_snapshot(&r, detail ? &m : RT_NULL);
#else
    struct move_report r = h60_move_report();
#endif
    rt_kprintf("move=%s reason=%s wheel=%s ticket=%u seq=%u elapsed_ms=%u\n",
#ifdef H60_QUAD_BUILD
               r.phase == MOVE_DONE && r.settle != MOVE_STILL ? "SETTLING" :
#endif
               phases[r.phase], reasons[r.reason],
               r.wheel < DRIVE_WHEELS && r.reason ? drive_encoders[r.wheel].wheel : "NONE",
               r.ticket, r.sequence, r.elapsed);
#ifdef H60_QUAD_BUILD
    if (!detail || r.phase == MOVE_RUN) return;
    static const char *const states[] = {"NONE", "COAST", "STILL", "UNSTABLE", "INVALID"};
    rt_kprintf("FWD360 target=%u tolerance=%u max_permille=%u lease_ms=%u timeout_ms=%u settle=%s\n",
               QUAD_TARGET, H60_TURN_TOLERANCE, DRIVE_MAX_DUTY, MOVE_LEASE_MS, QUAD_LIMIT_MS,
               states[r.settle]);
    rt_kprintf("bits=FL1,RL2,FR4,RR8 cut=%u stalled=%u outside=%u rows=%u pin_fault=%u\n",
               q.cut, q.stalled, q.outside, q.rows, q.pin_fault);
    rt_kprintf("gaps=%u min_us=%u max_us=%u max_after=%u bad_clock=%u\n",
               q.gaps, q.min_us, q.max_us, q.max_after, q.bad_clock);
    static const unsigned order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        unsigned w = order[i];
        int error = r.count[w] - QUAD_TARGET;
        rt_kprintf("%s count=%d deg_x100=%d error=%d off=%d off_ms=%u lead=%u first_ms=%u peak_rpm_x100=%d\n",
                   drive_encoders[w].wheel, r.count[w], drive_turn_units(r.count[w], 36000),
                   error, r.off[w], q.off_ms[w], q.lead[w], r.first_forward_ms[w], r.peak_rpm_x100[w]);
        rt_kprintf("%s sent=%u verified=%u high=%u peak_duty=%u back=%u retreat=%u rollback=%u\n",
                   drive_encoders[w].wheel, r.sent[w], r.verified[w], q.high[w],
                   r.peak_duty[w], r.reverse[w], q.retreat[w], q.rollback[w]);
    }
#else
#ifdef H60_MOVE10_BUILD
    /* The heartbeat reply uses the same snapshot, never a live trace dump. */
    if (!detail || r.phase == MOVE_RUN || r.phase == MOVE_SLOW)
    {
        rt_kprintf("fr_count=%d fr_mm_s=%d\n", r.count[DRIVE_FR], r.speed[DRIVE_FR]);
        return;
    }
    rt_kprintf("fr_rows=%u page=%u\n", h60_move10_rows(), MOVE10_PAGE);
#else
    if (!detail) return;
#endif
    static const char *const states[] = {"NONE", "COAST", "STILL", "UNSTABLE", "INVALID"};
#ifdef H60_START_BUILD
    rt_kprintf("open_loop slots_on=%u verified=%u settle=%s\n",
               r.pulses, r.confirmed, states[r.settle]);
    rt_kprintf("FR MA/IN1 diagnostic ms=%u duty=%u pulse_limit=%u\n",
               START_MS, START_DUTY, START_PULSES);
    if (r.settle != MOVE_NONE)
    {
        struct h60_start_timing t = h60_start_timing();
        rt_kprintf("delay_ms=%u last_slot_us=%u max_error_us=%u pin_high=%u TIM1_cnt=%u..%u\n",
                   t.delay_ms, t.last_us, t.max_error_us, t.observed, t.min_cnt, t.max_cnt);
        struct move_trace_row row;
        for (unsigned i = 0; i < h60_start_trace(i, &row); ++i)
            rt_kprintf("trace_ms=%u adc=%u FR=%d raw=%u flags=%u\n",
                       (unsigned)row.ms, (unsigned)row.raw, (int)row.fr_duty,
                       (unsigned)row.fr_counter, (unsigned)row.fr_status);
    }
#else
    rt_kprintf("limit_mm_s=%u max_permille=%u lease_ms=%u slots_on=%u verified=%u settle=%s\n",
               DRIVE_MAX_SPEED, DRIVE_MAX_DUTY, MOVE_LEASE_MS, r.pulses, r.confirmed,
               states[r.settle]);
    rt_kprintf("cruise_frames=%u\n", r.cruise_frames);
#endif
#ifdef H60_HAS_MOVE9
    rt_kprintf("launch_ms=%u launch_limit=%u delay_ms=%u last_check_us=%u max_error_us=%u retreat_limit=%u rollback_limit=%u\n",
               START_MS, MOVE9_LAUNCH_COUNTS, m.delay_ms, m.last_us, m.max_error_us,
               MOVE9_RETREAT_LIMIT, MOVE9_ROLLBACK_LIMIT);
#endif
    if (r.reason == MOVE_REVERSE)
        rt_kprintf("reverse_cause=%u first_reverse_ms=%u recover_until_ms=%u\n",
                   r.reverse_cause, r.first_reverse_ms, r.recover_until_ms);
    static const unsigned order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        unsigned w = order[i];
        rt_kprintf("%s target=%d goal=%d speed=%d duty=%d along=%d back=%u count=%d\n",
                   drive_encoders[w].wheel, r.target[w], r.goal[w], r.speed[w], r.duty[w],
                   r.along[w], r.reverse[w], r.count[w]);
        if (r.settle != MOVE_NONE)
            rt_kprintf("%s off=%d rev_x10000=%d deg_x100=%d peak_rpm_x100=%d pulses=%u verified=%u\n",
                       drive_encoders[w].wheel, r.off[w], drive_turn_units(r.count[w], 10000),
                       drive_turn_units(r.count[w], 36000), r.peak_rpm_x100[w],
                       r.sent[w], r.verified[w]);
        if (r.settle != MOVE_NONE)
            rt_kprintf("%s first_forward_ms=%u peak_duty=%u\n", drive_encoders[w].wheel,
                       (unsigned)r.first_forward_ms[w], (unsigned)r.peak_duty[w]);
#ifdef H60_HAS_MOVE9
        if (r.settle != MOVE_NONE)
            rt_kprintf("%s launch=%u exit=%u handoff_count=%d handoff=%d retreat=%u rollback=%u first_back_ms=%u\n",
                       drive_encoders[w].wheel, m.launch[w], (unsigned)m.exit[w], m.handoff_count[w],
                       m.handoff[w], m.retreat[w], m.rollback[w], m.first_back_ms[w]);
#endif
        if (r.cruise_frames && r.settle != MOVE_NONE)
            rt_kprintf("%s mean_mm_s_x10=%d\n", drive_encoders[w].wheel,
                       r.cruise_sum[w] * 10 / (int)r.cruise_frames);
    }
#endif
}

#ifdef H60_QUAD_BUILD
static int h60_quad(int argc, char **argv)
{
    int accepted = h60_quad_command(argc, argv);
#elif defined(H60_START_BUILD)
static int h60_start(int argc, char **argv)
{
    int accepted = h60_start_command(argc, argv);
#elif defined(H60_LINK_BUILD)
static int h60_link(int argc, char **argv)
{
    int accepted = h60_link_command(argc, argv);
#else
static int h60_move(int argc, char **argv)
{
    int accepted = h60_move_command(argc, argv);
#endif
    rt_kprintf("cmd=%s ", accepted ? "ACCEPTED" : "REJECTED");
    move_print(0);
    return accepted ? RT_EOK : -RT_EINVAL;
}
#ifdef H60_QUAD_BUILD
MSH_CMD_EXPORT(h60_quad, Four wheels forward one turn);
#elif defined(H60_START_BUILD)
MSH_CMD_EXPORT(h60_start, FR only one shot);
#elif defined(H60_LINK_BUILD)
MSH_CMD_EXPORT(h60_link, One UART3 session);
#elif defined(H60_MOVE8_BUILD)
MSH_CMD_EXPORT(h60_move, Battery only test with heartbeat);
#else
MSH_CMD_EXPORT(h60_move, Limited four wheel test with battery confirmation and live heartbeat);
#endif
#endif

#ifdef H60_MOVE10_BUILD
/* Explicit, bounded, read-only pages. The default status stays compact.
 * One line per row, in the order documented in section 49. */
static int move10_print(int argc, char **argv)
{
    int first = h60_move10_page(argc, argv);
    if (first < 0)
    {
        rt_kprintf("fr10=UNAVAILABLE\n");
        return -RT_EINVAL;
    }
    rt_kprintf("FR10 ticket=%u rows=%u first=%d\n", h60_move_report().ticket,
               h60_move10_rows(), first);
    for (unsigned i = first; i < (unsigned)first + MOVE10_PAGE; ++i)
    {
        const struct move10_row *r = h60_move10_row(i);
        if (!r) break;
        rt_kprintf("T%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%d\n",
                   i, r->ms, r->sample_ms, r->phase, r->stage, r->settle, r->target,
                   r->goal, r->raw, r->step, (int)r->count, r->speed, r->error,
                   (int)r->integral, r->trim, r->request, r->limited, r->duty,
                   r->sent, r->verified, (unsigned)r->ticks, r->exit, r->handoff_ms, r->adc);
    }
    return RT_EOK;
}
#endif

static int h60_status(int argc, char **argv)
{
#ifdef H60_QUAD_BUILD
    if (argc > 1)
    {
        /* Read only after shutdown. Nothing in the trace path can arm. */
        if (argc != 2 || rt_strcmp(argv[1], "trace") || !h60_quad_row(0))
            return -RT_EINVAL;
        rt_kprintf("Q ms adc FL FR RL RR pwmFL pwmFR pwmRL pwmRR\n");
        for (unsigned i = 0; i < QUAD_ROWS; ++i)
        {
            const struct quad_row *s = h60_quad_row(i);
            if (!s) break;
            rt_kprintf("Q %u %u %d %d %d %d %u %u %u %u\n", s->ms, s->adc,
                       (int)s->count[DRIVE_FL], (int)s->count[DRIVE_FR],
                       (int)s->count[DRIVE_RL], (int)s->count[DRIVE_RR],
                       s->duty[DRIVE_FL], s->duty[DRIVE_FR], s->duty[DRIVE_RL], s->duty[DRIVE_RR]);
        }
        return RT_EOK;
    }
#endif
#ifdef H60_MOVE10_BUILD
    if (argc > 1) return move10_print(argc, argv);
#endif
    (void)argc; (void)argv;
    rt_kprintf(H60_FIRMWARE " cpu=%u tick_hz=%u tick=%u samples=%u\n",
               (unsigned)SystemCoreClock, RT_TICK_PER_SECOND,
               (unsigned)rt_tick_get(), (unsigned)samples);
#ifdef H60_JOG_BUILD
    static const char *const results[] = {
        [JOG_NONE] = "NONE", [JOG_ACTIVE] = "ACTIVE", [JOG_DONE] = "DONE",
        [JOG_UNVERIFIED] = "UNVERIFIED", [JOG_ESTOP] = "ESTOP", [JOG_SWITCH] = "SWITCH",
        [JOG_WATCHDOG] = "WATCHDOG", [JOG_ROUTE] = "ROUTE", [JOG_SAMPLE] = "SAMPLE",
        [JOG_CANCELLED] = "CANCELLED", [JOG_PIN] = "PIN_MISMATCH", [JOG_TIMING] = "SAMPLE_MISSED"
    };
    struct h60_jog_report report = h60_jog_report();
    rt_kprintf("jog=%s pulse_ms=%u permille=%u supply_check=MANUAL dip_mode=HOLD_ON\n",
               jog_state(), (unsigned)H60_JOG_MS, (unsigned)H60_JOG_PERMILLE);
    rt_kprintf("pwm_hz=%u timer_expected=%u\n", (unsigned)H60_JOG_HZ, (unsigned)H60_JOG_PULSES);
    rt_kprintf("jog_result=%s timer_starts=%u timer_confirmed=%u\n",
               (unsigned)report.result < sizeof(results) / sizeof(results[0])
                   ? results[report.result] : "FAULT", report.starts, report.confirmed);
    rt_kprintf("pin_high=%u pin_expected=%u\n", report.pin_high, (unsigned)H60_JOG_PULSES);
#endif
#ifdef H60_TURN_BUILD
    struct h60_turn_report turn = h60_turn_report();
    rt_kprintf("turn=%s result=%s pwm_hz=%u max_permille=%u target=%u timeout_ms=%u stall_ms=%u\n",
               turn_state_name(turn.phase), turn_result_name(turn.result),
               (unsigned)H60_TURN_PWM_HZ, (unsigned)H60_TURN_MAX_PERMILLE,
               (unsigned)turn.target, (unsigned)H60_TURN_TIMEOUT_MS,
               (unsigned)H60_TURN_STALL_MS);
    rt_kprintf("min_permille=%u brake_margin_counts=%u\n",
               (unsigned)H60_TURN_MIN_PERMILLE, (unsigned)H60_TURN_BRAKE_MARGIN);
    turn_print_route(&turn);
    rt_kprintf("settle_ms=%u tolerance=%u supply_check=MANUAL\n",
               (unsigned)H60_TURN_SETTLE_MS, (unsigned)H60_TURN_TOLERANCE_FOR(turn.target));
    rt_kprintf("turn_progress=%d error=%d duty=%u timer_starts=%u timer_confirmed=%u pin_high=%u elapsed_ms=%u\n",
               turn.progress, turn.error, turn.duty_permille,
               (unsigned)turn.starts, (unsigned)turn.confirmed, (unsigned)turn.pin_high,
               (unsigned)turn.elapsed_ms);
    rt_kprintf("cutoff=%d lead=%u speed_counts_10ms=%u coast=%d reverse_step=%d settled=%u\n",
               turn.cutoff, turn.lead, turn.speed_counts_10ms, turn.coast,
               turn.reverse_step, turn.settled);
    rt_kprintf("rollback=%u limit=%u max_retreat=%u retreat_limit=%u\n",
               turn.rollback, H60_TURN_ROLLBACK_MAX, turn.max_retreat, H60_TURN_RETREAT_MAX);
    if (turn.settled)
    {
        int position = turn.cutoff + turn.coast;
        rt_kprintf("settled_pos=%d settled_error=%d\n", position, position - (int)turn.target);
    }
    rt_kprintf("other_raw offset_limit=%d travel_limit=%u",
               H60_TURN_OTHER_MAX_OFFSET, H60_TURN_OTHER_MAX_TRAVEL);
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
        if (turn.wheel >= DRIVE_WHEELS || i != drive_encoders[turn.wheel].socket)
            rt_kprintf(" M%c=%d/%u", 'A' + i, turn.other[i].offset, turn.other[i].travel);
    rt_kprintf("\n");
    /* Avoid long wireless replies during motion. Slots stay available at rest. */
    if (turn.sequence && (turn.phase == TURN_DONE || turn.phase == TURN_FAULT ||
                          turn.phase == TURN_STOPPED))
    {
        struct h60_turn_report past;
        for (unsigned i = 0; h60_turn_completed(i, &past); ++i)
            rt_kprintf("pass=%s pos=%d err=%d cut=%d speed=%u coast=%d back=%u peak_drop=%u pulses=%u\n",
                       drive_encoders[past.wheel].wheel, past.progress, past.error, past.cutoff,
                       past.speed_counts_10ms, past.coast, past.rollback, past.max_retreat, past.starts);
    }
#endif
#ifdef H60_MOVE_BUILD
    move_print(1);
#endif
#ifdef H60_X5_BUILD
    x5_print();
#elif defined(H60_LINK_BUILD)
    rt_enter_critical();
    struct h60_link_stats stats = h60_link_stats();
    rt_exit_critical();
    rt_kprintf("UART3 gate=%u hold=%u valid=%u rejected=%u crc_errors=%u partial=%u errors=%u\n",
               stats.stage, stats.heading, stats.accepted, stats.rejected, stats.bad_crc,
               stats.truncated, h60_x5_uart_errors());
#endif
    rt_kprintf("console=uart1 link=%s baud=%u rx=%u motor=%s math=%s\n",
               link ? "uart3" : "missing", H60_BAUD, (unsigned)link_rx,
#ifdef H60_JOG_BUILD
               h60_jog_phase() == JOG_RUNNING ? "PULSE" :
#elif defined(H60_TURN_BUILD)
               h60_turn_phase() == TURN_RUNNING ? "TURN" :
#elif defined(H60_MOVE_BUILD)
               h60_move_running() ? "MOVE" :
#endif
               h60_locked() ? "LOCKED" : "FAULT", drive_selftest() ? "PASS" : "FAIL");
    return 0;
}
#ifdef H60_MOVE8_BUILD
MSH_CMD_EXPORT(h60_status, Firmware and safety status);
#else
MSH_CMD_EXPORT(h60_status, Show H60 firmware and safety status);
#endif

/* Hold the scheduler only for the copy, including the 64-bit totals. */
static uint32_t feedback_snapshot(struct drive_feedback *out)
{
    rt_enter_critical();
    *out = feedback;
    uint32_t sample = samples;
    rt_exit_critical();
    return sample;
}

static int h60_enc(int argc, char **argv)
{
    struct drive_feedback view;
    (void)argc; (void)argv;
    feedback_snapshot(&view);
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
        rt_kprintf("M%c raw=%u delta=%d\n", 'A' + i, (unsigned)view.raw[i], view.delta[i]);
    return 0;
}
#ifdef H60_MOVE8_BUILD
MSH_CMD_EXPORT(h60_enc, MA MB MC MD raw counters);
#else
MSH_CMD_EXPORT(h60_enc, Read raw counters in physical socket order MA through MD);
#endif

static int h60_wheel(int argc, char **argv)
{
    struct drive_feedback view;
    (void)argc; (void)argv;
    uint32_t sample = feedback_snapshot(&view);
#if defined(H60_TURN_BUILD) || defined(H60_MOVE_BUILD)
    rt_kprintf("sample=%u dt_ms=%u rpm_valid=%d forward-positive\n",
               (unsigned)sample, (unsigned)view.dt_ms, view.rpm_valid);
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
        rt_kprintf("%s socket=M%c step=%d total=%lld rpm_x100=%d\n", drive_encoders[i].wheel,
                   'A' + drive_encoders[i].socket, view.step[i], (long long)view.total[i],
                   view.rpm_x100[i]);
#else
    rt_kprintf("sample=%u period_ms=%u counts forward-positive since boot\n",
               (unsigned)sample, (unsigned)H60_SAMPLE_MS);
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
        rt_kprintf("%s socket=M%c step=%d total=%lld\n", drive_encoders[i].wheel,
                   'A' + drive_encoders[i].socket, view.step[i], (long long)view.total[i]);
#endif
    return 0;
}
#ifdef H60_MOVE8_BUILD
MSH_CMD_EXPORT(h60_wheel, Wheel counts forward positive);
#else
MSH_CMD_EXPORT(h60_wheel, Read signed wheel steps and totals with forward positive);
#endif

enum { IMU_PRIORITY = 14, IMU_RETRY_MS = 1000, IMU_STACK_BYTES = 1536 };
_Static_assert(RT_TICK_PER_SECOND == 1000, "IMU timestamps require millisecond ticks");
static struct rt_thread imu_thread;
ALIGN(RT_ALIGN_SIZE)
static rt_uint8_t imu_stack[IMU_STACK_BYTES];

struct imu_snapshot
{
    struct h60_imu_frame frame;
    struct drive_attitude attitude;
    enum h60_imu_result result;
    uint32_t samples, errors, resets;
    uint8_t id;
};

static struct imu_snapshot imu_view = {.result = H60_IMU_WAIT};
static int imu_started;

static void imu_publish(const struct imu_snapshot *view)
{
    rt_enter_critical();
    imu_view = *view;
    rt_exit_critical();
}

static void imu_worker(void *arg)
{
    static struct imu_snapshot view;
    (void)arg;
    for (;;)
    {
        view.result = h60_imu_init(&view.id);
        rt_tick_t next = rt_tick_get();
        uint32_t last_ready = next;
        while (view.result == H60_IMU_OK || view.result == H60_IMU_WAIT)
        {
            view.result = h60_imu_read(&view.frame);
            uint32_t now = rt_tick_get();
            if (view.result == H60_IMU_OK)
            {
                unsigned was_ready = view.attitude.count == IMU_CAL_SAMPLES;
                drive_attitude_update(&view.attitude, view.frame.accel, view.frame.gyro, now);
                if (was_ready && !view.attitude.count) ++view.resets;
                ++view.samples;
                last_ready = now;
            }
            else if (view.result != H60_IMU_WAIT || now - last_ready > IMU_MAX_GAP_MS)
                break;
            imu_publish(&view);
            rt_thread_delay_until(&next, H60_SAMPLE_MS);
        }
        if (view.attitude.count == IMU_CAL_SAMPLES) ++view.resets;
        drive_attitude_reset(&view.attitude);
        ++view.errors;
        imu_publish(&view);
        rt_thread_mdelay(IMU_RETRY_MS);
    }
}

static void imu_start_worker(void)
{
    if (rt_thread_init(&imu_thread, "imu", imu_worker, RT_NULL, imu_stack,
                       sizeof(imu_stack), IMU_PRIORITY, 5) == RT_EOK)
        imu_started = rt_thread_startup(&imu_thread) == RT_EOK;
}

static int h60_imu(int argc, char **argv)
{
    static const char *const states[] = {
        "OK", "WAIT_DATA", "BUS_ERROR", "WRONG_ID", "CONFIG_ERROR", "BAD_FRAME"
    };
    (void)argc; (void)argv;
    rt_enter_critical();
    struct imu_snapshot view = imu_view;
    uint32_t age = rt_tick_get() - view.attitude.last_ms;
    rt_exit_critical();

    const struct drive_attitude *a = &view.attitude;
    const struct h60_imu_frame *f = &view.frame;
    const char *state = states[view.result];
    if (!imu_started) state = "NO_THREAD";
    else if (view.result == H60_IMU_OK)
    {
        if (age > IMU_MAX_GAP_MS) state = "STALE";
        else if (a->count < IMU_CAL_SAMPLES) state = "CALIBRATING";
    }
    rt_kprintf("MPU6050 id=0x%02x state=%s samples=%u errors=%u resets=%u cal=%u/%u\n",
               (unsigned)view.id, state, (unsigned)view.samples, (unsigned)view.errors,
               (unsigned)view.resets, a->count, IMU_CAL_SAMPLES);
    if (!imu_started || view.result != H60_IMU_OK || age > IMU_MAX_GAP_MS) return 0;
    rt_kprintf("sensor_xyz tick=%u age_ms=%u temp_centiC=%d\n",
               (unsigned)a->last_ms, (unsigned)age, 3653 + f->temp * 100 / 340);
    rt_kprintf("accel_raw=%d,%d,%d gyro_raw=%d,%d,%d\n", f->accel[0], f->accel[1],
               f->accel[2], f->gyro[0], f->gyro[1], f->gyro[2]);
    rt_kprintf("accel_mg=%d,%d,%d\n", f->accel[0] * 1000 / IMU_ONE_G,
               f->accel[1] * 1000 / IMU_ONE_G, f->accel[2] * 1000 / IMU_ONE_G);
    if (a->count != IMU_CAL_SAMPLES) return 0;
    rt_kprintf("bias_mdps=%d,%d,%d gyro_mdps=%d,%d,%d\n",
               (int)a->bias[0], (int)a->bias[1], (int)a->bias[2],
               (int)a->rate[0], (int)a->rate[1], (int)a->rate[2]);
    rt_kprintf("roll_mdeg=%d pitch_mdeg=%d yaw_rel_mdeg=%d\n",
               (int)a->roll_udeg / 1000, (int)a->pitch_udeg / 1000, (int)a->yaw_udeg / 1000);
    return 0;
}
#ifdef H60_MOVE8_BUILD
MSH_CMD_EXPORT(h60_imu, IMU and relative attitude);
#else
MSH_CMD_EXPORT(h60_imu, Read MPU6050 sample and relative attitude in sensor axes);
#endif

static struct h60_vin vin;
static struct h60_panel panel;
static uint32_t io_tick;

static void io_sample(uint32_t now)
{
    unsigned faults = h60_locked() ? 0 : H60_FAULT_LOCK;
#ifdef H60_JOG_BUILD
    /* During an accepted pulse the ISR checks the selected timer and all pins. */
    if (h60_jog_phase() == JOG_RUNNING) faults = 0;
#endif
#ifdef H60_TURN_BUILD
    /* The turn target is unlocked only while its own pulse engine is active. */
    if (h60_turn_phase() == TURN_RUNNING) faults = 0;
#endif
#ifdef H60_MOVE_BUILD
    if (h60_move_running()) faults = 0;
    if (h60_move_report().phase == MOVE_FAULT) faults |= H60_FAULT_LOCK;
#endif
    h60_vin_poll(&vin);
    if (vin.status == H60_VIN_CLIP || vin.status == H60_VIN_ERROR)
        faults |= H60_FAULT_ADC;
    /* IMU publishes snapshots under the scheduler lock. A missing sensor
     * or stale sample must not look like a healthy stationary chassis. */
    if (!imu_started || imu_view.result >= H60_IMU_BUS ||
        (imu_view.samples && now - imu_view.attitude.last_ms > IMU_MAX_GAP_MS) ||
        (imu_view.result == H60_IMU_WAIT && imu_view.errors))
        faults |= H60_FAULT_IMU;
    h60_panel_poll(&panel, faults, now);
#ifdef H60_JOG_BUILD
    unsigned moving = 0;
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
        if (feedback.step[i]) moving |= 1u << i;
    int imu_ready = imu_started && imu_view.result == H60_IMU_OK &&
                    imu_view.attitude.count == IMU_CAL_SAMPLES &&
                    now - imu_view.attitude.last_ms <= IMU_MAX_GAP_MS;
    h60_jog_sample(&panel, &vin, imu_ready, moving);
#endif
    io_tick = now;
}

static int h60_io(int argc, char **argv)
{
    static const char *const states[] = {"START", "OK", "NEAR_ZERO", "CLIPPED", "ADC_ERROR"};
    (void)argc; (void)argv;
    rt_enter_critical();
    struct h60_vin v = vin;
    struct h60_panel p = panel;
    uint32_t age = rt_tick_get() - io_tick;
    rt_exit_critical();
    rt_kprintf("io_age_ms=%u vin=%s adc_raw=%u adc_errors=%u\n",
               (unsigned)age, states[v.status], v.raw, v.errors);
    if (v.status == H60_VIN_OK)
        rt_kprintf("vin_est_mV=%u vref_nominal_mV=%u window=%u\n", v.mv, H60_VREF_MV, v.count);
    rt_kprintf("key=%u stop_latched=%u service=%u sound_switch=%u buzzer=%u\n",
               (unsigned)p.pressed, (unsigned)p.stop, (unsigned)p.service,
               (unsigned)p.sound, (unsigned)p.buzzer);
    rt_kprintf("fault_lock=%d fault_adc=%d fault_imu=%d\n",
               !!(p.faults & H60_FAULT_LOCK), !!(p.faults & H60_FAULT_ADC),
               !!(p.faults & H60_FAULT_IMU));
#ifdef H60_JOG_BUILD
    rt_kprintf("jog=%s\n", jog_state());
#endif
#ifdef H60_MOVE_BUILD
    move_print(0);
#endif
#ifdef H60_TURN_BUILD
    struct h60_turn_report turn = h60_turn_report();
    rt_kprintf("turn=%s result=%s progress=%d error=%d\n",
               turn_state_name(turn.phase), turn_result_name(turn.result),
               turn.progress, turn.error);
    turn_print_route(&turn);
#endif
    return 0;
}
#ifdef H60_MOVE8_BUILD
MSH_CMD_EXPORT(h60_io, VIN estimate and panel faults);
#else
MSH_CMD_EXPORT(h60_io, Read VIN estimate and latched panel status);
#endif

static int parse_speed(const char *s, int16_t *out)
{
    int sign = *s == '-' ? -1 : 1;
    int n = 0;
    if (sign < 0) ++s;
    if (!*s) return 0;
    while (*s)
    {
        if (*s < '0' || *s > '9') return 0;
        n = n * 10 + (*s++ - '0');
        if (n > 1000) return 0;
    }
    *out = (int16_t)(n * sign);
    return 1;
}

static int h60_mix(int argc, char **argv)
{
    int16_t x, y, turn;
    int speed[4];
    if (argc != 4 || !parse_speed(argv[1], &x) || !parse_speed(argv[2], &y) ||
        !parse_speed(argv[3], &turn))
    {
        rt_kprintf("h60_mix forward left turn_mm_s [-1000..1000] (preview only)\n");
        return -RT_EINVAL;
    }
    drive_mix(x, y, turn, 1000, speed);
    rt_kprintf("PREVIEW mm/s FL=%d RL=%d FR=%d RR=%d\n", speed[0], speed[1], speed[2], speed[3]);
    return 0;
}
#ifdef H60_MOVE8_BUILD
MSH_CMD_EXPORT(h60_mix, Preview only no motion);
#else
MSH_CMD_EXPORT(h60_mix, Preview Mecanum wheel speeds without motion);
#endif

#ifdef H60_X5_BUILD
/* UART1 remains the console. No UART3 frame can request motor enable. */
static void x5_poll(uint8_t *bytes, uint32_t now)
{
    uint8_t reply[X5_REPLY];
    unsigned n = link ? rt_device_read(link, 0, bytes, X5_RX_LIMIT) : 0;
    link_rx += n;
    struct x5_sample a = {
        .ms = now,
        .rate_mdps = imu_view.attitude.rate[2],
        .imu_ok = imu_started && imu_view.result == H60_IMU_OK &&
                  imu_view.attitude.count == IMU_CAL_SAMPLES &&
                  now - imu_view.attitude.last_ms <= IMU_MAX_GAP_MS,
        .still = 1
    };
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        if (feedback.step[w]) a.still = 0;
    /* A full read can be a backlog. Do not treat buffered traffic as fresh. */
    if (panel.stop || panel.pressed) a.fault = X5_ESTOP;
    else if (!h60_locked()) a.fault = X5_LOCK;
    else if (!link || n >= X5_RX_LIMIT || h60_x5_uart_errors()) a.fault = X5_SERIAL;
    if (h60_x5_receive(&x5, bytes, n, &a, reply) && link)
        h60_x5_transmit(reply); /* Busy is latched by the UART and checked next sample. */
}
#endif

int main(void)
{
#if defined(H60_X5_BUILD) || defined(H60_LINK_BUILD)
    uint8_t bytes[X5_RX_LIMIT];
#else
    uint8_t bytes[128];
#endif
    h60_enc_init();
#if !defined(H60_JOG_BUILD) && !defined(H60_TURN_BUILD) && !defined(H60_MOVE_BUILD)
    h60_panel_init();
#endif
    h60_vin_init();
    link = rt_device_find("uart3");
    if (link && rt_device_open(link, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX) != RT_EOK)
        link = RT_NULL;
    rt_kprintf("\n" H60_FIRMWARE " OpenCTR H60 V3.2 ready. Motor outputs locked.\n");
    h60_status(0, RT_NULL);
    imu_start_worker();
    rt_tick_t next = rt_tick_get();
    while (1)
    {
        uint16_t raw[DRIVE_SOCKETS];
        for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
            raw[i] = h60_counter(i);
#if defined(H60_TURN_BUILD) || defined(H60_MOVE_BUILD)
        drive_sample_timed(&feedback, raw, rt_tick_get());
#else
        drive_sample(&feedback, raw);
#endif
#ifdef H60_X5_BUILD
        uint32_t stamp = rt_tick_get();
        io_sample(stamp);
        x5_poll(bytes, stamp);
#elif defined(H60_LINK_BUILD)
        unsigned received = link ? rt_device_read(link, 0, bytes, sizeof(bytes)) : 0;
        link_rx += received;
        io_sample(rt_tick_get());
#else
        /* UART3 is receive-only at the application layer. Never parse motion commands. */
        if (link) link_rx += rt_device_read(link, 0, bytes, sizeof(bytes));
        io_sample(rt_tick_get());
#endif
        ++samples;
#if defined(H60_TURN_BUILD) || defined(H60_MOVE_BUILD)
        uint32_t now = rt_tick_get();
        int ready = imu_started && imu_view.result == H60_IMU_OK &&
                    imu_view.attitude.count == IMU_CAL_SAMPLES &&
                    now - imu_view.attitude.last_ms <= IMU_MAX_GAP_MS;
#ifdef H60_MOVE_BUILD
#ifdef H60_LINK_BUILD
        struct x5_sample a = {
            .ms = feedback.sample_ms, .imu_ok = ready, .still = feedback.rpm_valid,
            .rate_mdps = imu_view.attitude.rate[2]
        };
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            if (feedback.step[w]) a.still = 0;
        if (panel.pressed || panel.stop) a.fault = X5_ESTOP;
        else if (!link || h60_x5_uart_errors()) a.fault = X5_SERIAL;
        h60_link_receive(bytes, received, &a);
#endif
        h60_move_update(&panel, &vin, ready, &feedback, samples);
#ifdef H60_LINK_BUILD
        /* No motor state comes from a response. Reuse the drained RX buffer. */
        if (h60_link_feedback(bytes) && link) h60_x5_transmit(bytes);
#endif
#else
        h60_turn_update(&panel, &vin, ready, samples, now);
#endif
#endif
        rt_thread_delay_until(&next, rt_tick_from_millisecond(H60_SAMPLE_MS));
    }
}

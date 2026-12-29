#ifndef H60_BOARD_H
#define H60_BOARD_H
#include "stm32f4xx.h"
#ifdef H60_QEMU
/* Only the ARM test target redirects peripheral addresses into synthetic RAM. */
enum { H60_TEST_WORDS = (RCC_BASE - PERIPH_BASE + sizeof(RCC_TypeDef)) / 4 };
extern uint32_t h60_test_peripherals[H60_TEST_WORDS];
#undef PERIPH_BASE
#define PERIPH_BASE ((uintptr_t)h60_test_peripherals)
#endif

#define H60_BAUD 115200u
#define H60_LED_PIN 4u
#define H60_LED_PERIOD_MS 500
#define H60_SAMPLE_MS 10
#if defined(H60_QUAD_BUILD) && (!defined(H60_QUAD_EXPLICIT) || !defined(H60_MOVE_BUILD) || defined(H60_MOVE10_BUILD) || defined(H60_MOVE9_BUILD) || defined(H60_MOVE8_BUILD) || defined(H60_START_BUILD) || defined(H60_LINK_BUILD) || defined(H60_X5_BUILD))
#error "H60_QUAD_BUILD requires the isolated four-wheel turn target"
#endif
#if defined(H60_MOVE10_BUILD) && (!defined(H60_MOVE10_EXPLICIT) || !defined(H60_MOVE_BUILD) || defined(H60_MOVE9_BUILD) || defined(H60_MOVE8_BUILD) || defined(H60_START_BUILD) || defined(H60_LINK_BUILD) || defined(H60_X5_BUILD))
#error "H60_MOVE10_BUILD requires the isolated telemetry target"
#endif
#if defined(H60_MOVE9_BUILD) && (!defined(H60_MOVE9_EXPLICIT) || !defined(H60_MOVE_BUILD) || defined(H60_MOVE8_BUILD) || defined(H60_START_BUILD) || defined(H60_LINK_BUILD) || defined(H60_X5_BUILD))
#error "H60_MOVE9_BUILD requires the isolated closed-loop target"
#endif
#if defined(H60_START_BUILD) && (!defined(H60_START_EXPLICIT) || !defined(H60_MOVE_BUILD) || defined(H60_MOVE8_BUILD) || defined(H60_LINK_BUILD))
#error "H60_START_BUILD requires the isolated FR target"
#endif
#if defined(H60_LINK_BUILD) && (!defined(H60_LINK_EXPLICIT) || !defined(H60_MOVE_BUILD) || defined(H60_MOVE8_BUILD) || defined(H60_X5_BUILD))
#error "H60_LINK_BUILD requires the isolated UART3 target"
#endif
#if defined(H60_MOVE8_BUILD) && !defined(H60_MOVE_BUILD)
#error "H60_MOVE8_BUILD requires the explicit MOVE hardware profile"
#endif
#if defined(H60_X5_BUILD)
#if !defined(H60_X5_EXPLICIT) || defined(H60_QEMU) || defined(H60_MOTOR_BENCH) || defined(H60_JOG_BUILD) || defined(H60_TURN_BUILD) || defined(H60_MOVE_BUILD)
#error "H60_X5_BUILD requires an isolated locked preview"
#endif
#define H60_FIRMWARE "H60-X5/1"
#elif defined(H60_MOVE_BUILD)
#if defined(H60_TURN_BUILD) || defined(H60_JOG_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_QEMU) || !defined(H60_MOVE_EXPLICIT)
#error "H60_MOVE_BUILD requires an isolated hardware target"
#endif
#if defined(H60_QUAD_BUILD)
#define H60_FIRMWARE "H60-QUAD/1"
#elif defined(H60_START_BUILD)
#define H60_FIRMWARE "H60-START/1"
#elif defined(H60_LINK_BUILD)
#define H60_FIRMWARE "H60-LINK/1"
#elif defined(H60_MOVE10_BUILD)
#define H60_FIRMWARE "H60-MOVE/10"
#elif defined(H60_MOVE9_BUILD)
#define H60_FIRMWARE "H60-MOVE/9"
#elif defined(H60_MOVE8_BUILD)
#define H60_FIRMWARE "H60-MOVE/8"
#else
#define H60_FIRMWARE "H60-MOVE/7"
#endif
#elif defined(H60_TURN_BUILD) && defined(H60_JOG_BUILD)
#error "H60_TURN_BUILD and H60_JOG_BUILD are separate hardware targets"
#elif defined(H60_TURN_BUILD)
#if defined(H60_QEMU) || defined(H60_MOTOR_BENCH) || !defined(H60_TURN_EXPLICIT)
#error "H60_TURN_BUILD requires the separate authorized hardware target"
#endif
#define H60_FIRMWARE "H60-TURN/10"
#elif defined(H60_JOG_BUILD)
#if defined(H60_QEMU) || defined(H60_MOTOR_BENCH) || !defined(H60_JOG_EXPLICIT)
#error "H60_JOG_BUILD requires the separate hardware jog target"
#endif
#define H60_FIRMWARE "H60-JOG/5"
#else
#define H60_FIRMWARE "H60-LIB/4"
#endif

#if defined(H60_MOTOR_BENCH) && !defined(H60_QEMU)
#error "H60_MOTOR_BENCH requires simulated peripherals (H60_QEMU)"
#endif
#if defined(H60_MOTOR_BENCH) || defined(H60_JOG_BUILD)
/* Not exported to the console. IN1 / IN2 select electrical inputs, not wheel direction. */
#define H60_BENCH_MAX_PERMILLE 400u
#define H60_BENCH_MAX_MS 100u
enum { H60_BENCH_WATCHDOG_MS = 2 * H60_SAMPLE_MS };
enum { H60_JOG_WINDOW_MS = 15000, H60_JOG_PERMILLE = 400, H60_JOG_MS = 30 };
enum {
    H60_JOG_HZ = 4000, H60_JOG_TICKS_PER_MS = H60_JOG_HZ / 1000,
    H60_JOG_PULSES = H60_JOG_MS * H60_JOG_TICKS_PER_MS
};
enum h60_jog_phase { JOG_IDLE, JOG_READY, JOG_RUNNING, JOG_STOPPED };
enum h60_jog_result {
    JOG_NONE, JOG_ACTIVE, JOG_DONE, JOG_UNVERIFIED, JOG_ESTOP,
    JOG_SWITCH, JOG_WATCHDOG, JOG_ROUTE, JOG_SAMPLE, JOG_CANCELLED,
    JOG_PIN, JOG_TIMING
};
struct h60_jog_report {
    enum h60_jog_result result;
    unsigned starts, confirmed, pin_high;
};
struct h60_jog_report h60_jog_report(void);
struct h60_panel;
struct h60_vin;
void h60_jog_sample(struct h60_panel *panel, const struct h60_vin *vin,
                    int imu_ready, unsigned moving_wheels);
int h60_jog_command(int argc, char **argv);
enum h60_jog_phase h60_jog_phase(void);
#ifdef H60_MOTOR_BENCH
/* Simulation inputs only. VIN cannot establish which supplies are attached. */
enum { H60_BENCH_BATTERY = 1u, H60_BENCH_DAP_5V = 2u };
void h60_bench_sample(const struct h60_panel *panel, const struct h60_vin *vin,
                      unsigned supplies, int imu_ready);
int h60_bench_start(unsigned socket, unsigned input, unsigned permille, unsigned ms);
void h60_bench_tick(void);
void h60_bench_stop(void);
#endif
#endif

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_MOVE_BUILD)
#include "drive.h"
#define H60_TURN_MAX_STEP 6144
#endif

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_QUAD_BUILD)
#define H60_TURN_PWM_HZ 4000u
#define H60_TURN_IRQ_HZ (2u * H60_TURN_PWM_HZ)
#define H60_TURN_TICKS_PER_MS (H60_TURN_PWM_HZ / 1000u)
#define H60_TURN_MAX_PERMILLE 400u
#define H60_TURN_START_PERMILLE 400u
#define H60_TURN_MIN_PERMILLE 300u
#define H60_TURN_COUNTS_PER_REV DRIVE_COUNTS_PER_REV
#define H60_TURN_HALF_REV (H60_TURN_COUNTS_PER_REV / 2u)
/* Only after verified cutoff. At 122880 counts/rev, 64 counts = 0.1875 deg. */
#define H60_TURN_RETREAT_MAX 64u
#define H60_TURN_ROLLBACK_MAX (2u * H60_TURN_RETREAT_MAX)
#define H60_TURN_GAP_MS 500u
/* Begin the taper with a quarter turn left and keep the drive above
 * the low-duty region where TURN/3 lost forward progress. */
#define H60_TURN_BRAKE_MARGIN (H60_TURN_COUNTS_PER_REV / 4u)
/* TURN/6 FL coasted 10869 counts at ~833 counts/10 ms. This is the
 * distance/speed ratio, not a timer. Bound extrapolation to 10% of a turn. */
#define H60_TURN_FL_COAST_MS 130u
#define H60_TURN_FL_MAX_LEAD (H60_TURN_COUNTS_PER_REV / 10u)
#define H60_TURN_SEQ_COAST_MS 130u
#define H60_TURN_SEQ_MAX_LEAD (H60_TURN_COUNTS_PER_REV / 10u)
/* FR measured 2,880-count coast at 419 counts/10 ms on 2026-12-25. */
#define H60_TURN_FR_COAST_MS 70u
#define H60_TURN_FR_MAX_LEAD (H60_TURN_COUNTS_PER_REV / 10u)
#define H60_TURN_TIMEOUT_MS 30000u
#define H60_TURN_STALL_MS 200u
#define H60_TURN_MIN_PROGRESS 8
#define H60_TURN_SETTLE_SAMPLES 15u
#define H60_TURN_SETTLE_MS (H60_SAMPLE_MS * H60_TURN_SETTLE_SAMPLES)
/* Per unpowered wheel, in raw encoder counts over the entire move and coast. */
#define H60_TURN_OTHER_MAX_OFFSET 40
#define H60_TURN_OTHER_MAX_TRAVEL 400u
#define H60_TURN_WINDOW_MS 5000u
#define H60_TURN_TOLERANCE_FOR(target) ((target) / 50)
#define H60_TURN_TOLERANCE H60_TURN_TOLERANCE_FOR(H60_TURN_COUNTS_PER_REV)
#define H60_TURN_WATCHDOG_TICKS (2u * H60_SAMPLE_MS * H60_TURN_TICKS_PER_MS)
#endif

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH)

enum h60_turn_phase {
    TURN_IDLE, TURN_READY, TURN_RUNNING, TURN_SETTLING, TURN_GAP, TURN_DONE, TURN_FAULT, TURN_STOPPED
};
enum h60_turn_result {
    TURN_NONE, TURN_ACTIVE, TURN_SETTLING_RESULT, TURN_DONE_RESULT,
    TURN_REVERSE, TURN_STEP, TURN_OTHER_WHEEL, TURN_STALL, TURN_TIMEOUT,
    TURN_SAMPLE, TURN_ROUTE, TURN_SWITCH, TURN_ADC, TURN_IMU, TURN_CANCELLED,
    TURN_WATCHDOG, TURN_RANGE, TURN_EXPIRED
};
struct h60_turn_motion
{
    int offset;
    unsigned travel;
};
struct h60_turn_report
{
    enum h60_turn_result result;
    enum h60_turn_phase phase;
    enum drive_wheel wheel; /* DRIVE_WHEELS until a valid prepare selects one. */
    int reverse; /* REV requests IN2. Progress is positive along the requested direction. */
    int progress, target, error;
    uint32_t starts, confirmed, pin_high, elapsed_ms;
    unsigned lead, speed_counts_10ms;
    int cutoff, coast, reverse_step;
    unsigned settled, rollback, retreat, max_retreat;
    unsigned sequence; /* 0 for a single wheel, 1..4 in SEQ4 order. */
    unsigned duty_permille;
    struct h60_turn_motion other[DRIVE_SOCKETS];
};
struct h60_panel;
struct h60_vin;
struct h60_turn_report h60_turn_report(void);
int h60_turn_completed(unsigned index, struct h60_turn_report *out);
enum h60_turn_phase h60_turn_phase(void);
int h60_turn_command(int argc, char **argv);
void h60_turn_update(struct h60_panel *panel, const struct h60_vin *vin,
                    int imu_ready, uint32_t sample, uint32_t now_ms);
#ifdef H60_MOTOR_BENCH
void h60_test_turn_reset(void);
void h60_test_turn_tick(int midpoint);
#endif
#endif

#if defined(H60_MOVE_BUILD) || defined(H60_MOTOR_BENCH)
enum {
    MOVE_PWM_HZ = 4000, MOVE_IRQ_HZ = MOVE_PWM_HZ * 2,
    MOVE_TICKS_MS = MOVE_PWM_HZ / 1000, MOVE_FRAME_MS = 2 * H60_SAMPLE_MS,
    MOVE_LEASE_MS = 200, MOVE_READY_MS = 3000, MOVE_BRAKE_MS = 1000,
    MOVE_MAX_MS = 1200, MOVE_STALL_MS = 200, MOVE_PROGRESS = 8,
    MOVE_BREAKAWAY_MS = 120, MOVE_BREAKAWAY_SPEED = 80,
    MOVE_OTHER_OFFSET = 40, MOVE_OTHER_TRAVEL = 400, MOVE_OVERSPEED = 240,
    MOVE_STEP_LIMIT = 1600, MOVE_SLOT_LIMIT = 160,
    MOVE_STILL_MS = 150, MOVE_COAST_MS = 1000
};
enum move_phase { MOVE_IDLE, MOVE_READY, MOVE_RUN, MOVE_SLOW, MOVE_DONE, MOVE_FAULT };
enum move_reason {
    MOVE_OK, MOVE_ESTOP, MOVE_SWITCH, MOVE_VIN, MOVE_IMU, MOVE_ROUTE, MOVE_SAMPLE,
    MOVE_WATCHDOG, MOVE_LINK, MOVE_TIMEOUT, MOVE_REVERSE, MOVE_STEP, MOVE_STALL,
    MOVE_OTHER, MOVE_SPEED, MOVE_COMMAND, MOVE_CANCEL, MOVE_RANGE, MOVE_TIMING
};
enum move_settle { MOVE_NONE, MOVE_COAST, MOVE_STILL, MOVE_UNSTABLE, MOVE_INVALID };
struct move_report {
    enum move_settle settle;
    enum move_phase phase;
    enum move_reason reason;
    unsigned wheel, ticket, sequence, elapsed, pulses, confirmed;
    unsigned reverse_cause, first_reverse_ms, recover_until_ms;
    int goal[DRIVE_WHEELS], speed[DRIVE_WHEELS], duty[DRIVE_WHEELS];
    int along[DRIVE_WHEELS];
    unsigned reverse[DRIVE_WHEELS];
    int target[DRIVE_WHEELS], peak_rpm_x100[DRIVE_WHEELS];
    int cruise_sum[DRIVE_WHEELS];
    unsigned cruise_frames;
    int count[DRIVE_WHEELS], off[DRIVE_WHEELS]; /* signed, from fire */
    unsigned sent[DRIVE_WHEELS], verified[DRIVE_WHEELS];
    /* First net progress in the requested direction (0 if absent).
     * Peak absolute duty request actually used for an output pulse. */
    uint16_t first_forward_ms[DRIVE_WHEELS], peak_duty[DRIVE_WHEELS];
};
struct h60_panel;
struct h60_vin;
void h60_move_update(struct h60_panel *panel, const struct h60_vin *vin, int imu_ready,
                     const struct drive_feedback *f, uint32_t sample);
#if defined(H60_QUAD_BUILD) || defined(H60_MOTOR_BENCH)
#define H60_HAS_QUAD
/* One bounded angle trial. A cut channel cannot be re-enabled. */
enum {
    QUAD_TARGET = DRIVE_COUNTS_PER_REV, QUAD_LIMIT_MS = 6000,
    QUAD_KEEP_MIN_MS = 40, QUAD_ALL = (1u << DRIVE_WHEELS) - 1u,
    QUAD_ROWS = MOVE_STALL_MS / H60_SAMPLE_MS + 1,
    QUAD_END = 500 + H60_TURN_START_PERMILLE / 2
};
struct quad_report {
    unsigned cut, stalled, outside, rows, pin_fault;
    unsigned gaps, min_us, max_us, max_after, bad_clock;
    unsigned high[DRIVE_WHEELS], off_ms[DRIVE_WHEELS], lead[DRIVE_WHEELS];
    unsigned rollback[DRIVE_WHEELS], retreat[DRIVE_WHEELS];
};
struct quad_row {
    uint16_t ms, adc;
    int32_t count[DRIVE_WHEELS];
    uint16_t duty[DRIVE_WHEELS];
};
int h60_quad_command(int argc, char **argv);
void h60_quad_snapshot(struct move_report *base, struct quad_report *detail);
const struct quad_row *h60_quad_row(unsigned index);
#endif
#if !defined(H60_START_BUILD) && !defined(H60_LINK_BUILD) && !defined(H60_QUAD_BUILD)
int h60_move_command(int argc, char **argv);
#endif
#if defined(H60_MOVE10_BUILD) || defined(H60_MOTOR_BENCH)
#define H60_HAS_MOVE10
/* One row per control/coast sample plus the asynchronous cutoff and fault.
 * Use cumulative PWM counters: an IRQ can occur between sampling and commit. */
enum { MOVE10_ROWS = (MOVE_MAX_MS + MOVE_COAST_MS) / H60_SAMPLE_MS + 4,
       MOVE10_PAGE = 8 };
enum move10_stage {
    MOVE10_LAUNCH = 1, MOVE10_PID, MOVE10_CRUISE, MOVE10_SLOW,
    MOVE10_OFF, MOVE10_COAST, MOVE10_FAULT
};
struct move10_row {
    uint32_t ticks;
    int32_t count, integral;
    uint16_t ms, sample_ms, raw, adc, sent, verified;
    int16_t step, target, goal, speed, error, trim, request, limited, duty;
    uint16_t handoff_ms;
    uint8_t phase, stage, exit, settle;
};
unsigned h60_move10_rows(void);
const struct move10_row *h60_move10_row(unsigned index);
int h60_move10_page(int argc, char **argv);
#endif
#if defined(H60_START_BUILD) || defined(H60_MOVE9_BUILD) || defined(H60_HAS_MOVE10)
#define H60_HAS_START_CLOCK
enum { START_MS = 30, START_DUTY = 400, START_PULSES = START_MS * MOVE_TICKS_MS };
struct h60_start_timing {
    unsigned delay_ms, last_us, max_error_us, observed, min_cnt, max_cnt;
};
#endif
#if defined(H60_MOVE9_BUILD) || defined(H60_HAS_MOVE10)
#define H60_HAS_MOVE9
/* Encoder counts. Stop forcing the startup duty at 0.375 nominal degrees
 * (FR trial 19770 reached 122 counts). The two smaller bounds apply only
 * after verified shutdown. All three are trial values, not calibration. */
enum { MOVE9_LAUNCH_COUNTS = 128, MOVE9_RETREAT_LIMIT = 8, MOVE9_ROLLBACK_LIMIT = 16,
       MOVE9_RETREAT_FAULT = DRIVE_GUARD_EARLY_TIME + 1, MOVE9_ROLLBACK_FAULT };
enum move9_exit { MOVE9_NONE, MOVE9_TIME, MOVE9_COUNTS, MOVE9_SPEED, MOVE9_BACK };
struct move9_report {
    unsigned delay_ms, last_us, max_error_us;
    unsigned launch[DRIVE_WHEELS], retreat[DRIVE_WHEELS], rollback[DRIVE_WHEELS];
    unsigned first_back_ms[DRIVE_WHEELS];
    int handoff[DRIVE_WHEELS], handoff_count[DRIVE_WHEELS];
    uint8_t exit[DRIVE_WHEELS];
};
void h60_move9_snapshot(struct move_report *base, struct move9_report *detail);
#endif
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
struct h60_start_timing h60_start_timing(void);
int h60_start_command(int argc, char **argv);
#endif
int h60_move_running(void);
struct move_report h60_move_report(void);
#if defined(H60_MOVE8_BUILD) || defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
#define H60_HAS_START_TRACE
enum { MOVE_TRACE_ROWS = MOVE_STALL_MS / H60_SAMPLE_MS + 1 };
struct move_trace_row {
    uint16_t ms, raw;
    int16_t fr_duty;
    uint16_t fr_counter, fr_status;
    int16_t fl_duty;
    uint16_t fl_counter, fl_status;
};
_Static_assert(sizeof(struct move_trace_row) == 16, "MOVE/8 trace layout");
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
unsigned h60_start_trace(unsigned index, struct move_trace_row *row);
#endif
#endif
#ifdef H60_MOTOR_BENCH
int h60_test_move_retarget(const int target[DRIVE_WHEELS]);
unsigned h60_test_move_trace(unsigned index, struct move_trace_row *row);
/* Replay the previous duty curve in the simulated peripheral build only. */
extern int h60_test_move_legacy_waveform;
void h60_test_move_reset(void);
void h60_test_move9_select(void);
void h60_test_move10_select(void);
extern void (*h60_test_move9_precommit)(void);
void h60_test_uart_reset(void);
void h60_test_move_tick(int midpoint);
#endif
#endif

void h60_led(int on);
void h60_enc_init(void);
uint16_t h60_counter(unsigned channel);
int h60_locked(void);
void h60_uart_init(void);
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
#include "x5_link.h"
/* Main loop order: drain UART3, receive, move_update, feedback. */
int h60_link_command(int argc, char **argv);
void h60_link_receive(const uint8_t *data, unsigned size, const struct x5_sample *a);
unsigned h60_link_feedback(uint8_t reply[X5_REPLY]);
struct h60_link_stats { unsigned stage, accepted, rejected, bad_crc, truncated, heading; };
struct h60_link_stats h60_link_stats(void);
void h60_x5_feedback(uint8_t reply[X5_REPLY], unsigned seq, unsigned result,
                     const struct move_report *report);
#endif
#if defined(H60_X5_BUILD) || defined(H60_LINK_BUILD) || defined(H60_QEMU)
int h60_x5_transmit(const uint8_t *reply);
unsigned h60_x5_uart_errors(void);
#endif
void h60_af(GPIO_TypeDef *gpio, unsigned pin, unsigned af);

enum h60_imu_result {
    H60_IMU_OK, H60_IMU_WAIT, H60_IMU_BUS, H60_IMU_ID, H60_IMU_CONFIG, H60_IMU_DATA
};
struct h60_imu_frame { int16_t accel[3], temp, gyro[3]; };
enum h60_imu_result h60_imu_init(uint8_t *id);
enum h60_imu_result h60_imu_read(struct h60_imu_frame *frame);

/* Nominal reference until calibrated against a meter on this board. */
#define H60_VREF_MV 3300u
enum h60_vin_status {
    H60_VIN_START, H60_VIN_OK, H60_VIN_ZERO, H60_VIN_CLIP, H60_VIN_ERROR
};
enum { H60_VIN_WINDOW = 8 };
struct h60_vin
{
    enum h60_vin_status status;
    unsigned raw, mv, errors;
    unsigned sum, next, count;
    uint16_t history[H60_VIN_WINDOW];
    int pending;
};
void h60_vin_init(void);
void h60_vin_poll(struct h60_vin *vin);

enum h60_fault {
    H60_FAULT_LOCK = 1u, H60_FAULT_ADC = 2u, H60_FAULT_IMU = 4u
};
struct h60_panel
{
    unsigned faults;
    uint32_t tone_ms;
    uint8_t service, sound, pressed, stop, buzzer, released;
    uint8_t debounce[3];
};
void h60_panel_init(void);
void h60_panel_poll(struct h60_panel *panel, unsigned faults, uint32_t now_ms);
#endif

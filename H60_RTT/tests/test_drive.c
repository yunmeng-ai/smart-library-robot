#ifdef H60_QEMU
extern void test_done(int status) __attribute__((noreturn));
#define TEST_STRING_(x) #x
#define TEST_STRING(x) TEST_STRING_(x)
extern void check_x5(void);
void test_write(const char *message)
{
    register unsigned reason __asm__("r0") = 4; /* Semihosting SYS_WRITE0. */
    register const char *text __asm__("r1") = message;
    __asm__ volatile ("bkpt 0xab" : "+r"(reason) : "r"(text) : "memory");
}

__attribute__((noreturn)) void test_failure(const char *message)
{
    test_write(message);
    test_done(1);
}
#define assert(condition) do { if (!(condition)) \
    test_failure("test_drive.c:" TEST_STRING(__LINE__) ": " #condition "\n"); } while (0)
#else
#include <assert.h>
#include <stdio.h>
#endif
#include "drive.h"

#ifdef H60_QEMU
#include "board.h"
#include "x5_link.h"

/* MPS2 has no F407 peripherals. Use RAM for the register window through RCC. */
uint32_t h60_test_peripherals[H60_TEST_WORDS];
int h60_test_move_legacy_waveform;
uint32_t SystemCoreClock;

/* Mirror the two open-drain lines. Decode transactions on SCL rising edges,
 * including repeated starts, slave ACKs and the master's final NACK. */
enum { SCL = 1u << 6, SDA = 1u << 7 };
static struct {
    uint8_t reg[256], address, shift;
    unsigned pins, bit, byte, starts, stops, writes, reads;
    int active, reading, absent, stuck, ignore_write, slave_low;
} bus;

void h60_test_i2c(unsigned mask, int release)
{
    unsigned prev = bus.pins;
    if (release) bus.pins |= mask;
    else bus.pins &= ~mask;
    if (mask == SDA && (prev & SCL) && ((prev ^ bus.pins) & SDA))
    {
        if (release)
        {
            ++bus.stops;
            bus.active = 0;
        }
        else
        {
            ++bus.starts;
            bus.active = 1;
            bus.byte = bus.bit = bus.reading = bus.shift = 0;
        }
    }
    if (!(bus.pins & SCL)) bus.slave_low = 0;
    if (bus.active && !(prev & SCL) && (bus.pins & SCL))
    {
        unsigned level = !!(bus.pins & SDA);
        if (bus.bit < 8)
        {
            if (bus.reading)
            {
                assert(level);
                bus.slave_low = !(bus.reg[bus.address] & (0x80u >> bus.bit));
            }
            else bus.shift = (bus.shift << 1) | level;
            ++bus.bit;
        }
        else
        {
            if (bus.reading)
            {
                assert(level == (bus.address == 0x48 || bus.address < 0x3a || bus.address > 0x48));
                ++bus.reads;
                ++bus.address;
                if (level) bus.reading = 0;
            }
            else
            {
                assert(level);
                bus.slave_low = !bus.absent;
                if (!bus.byte)
                {
                    assert((bus.shift >> 1) == 0x68);
                    bus.reading = bus.shift & 1;
                }
                else if (bus.byte == 1) bus.address = bus.shift;
                else
                {
                    ++bus.writes;
                    if (!bus.ignore_write) bus.reg[bus.address] = bus.shift;
                    ++bus.address;
                }
            }
            bus.bit = bus.shift = 0;
            ++bus.byte;
        }
    }
    GPIOB->IDR = bus.pins & ~(bus.slave_low ? SDA : 0u) & ~(bus.stuck ? SCL : 0u);
}

static void check_mpu(void)
{
    struct h60_imu_frame frame;
    uint8_t id;
    bus.pins = SCL | SDA;
    bus.stuck = 1;
    assert(h60_imu_init(&id) == H60_IMU_BUS);
    bus.stuck = 0;
    bus.absent = 1;
    assert(h60_imu_init(&id) == H60_IMU_BUS);
    bus.absent = 0;
    bus.reg[0x75] = 0x70;
    assert(h60_imu_init(&id) == H60_IMU_ID && id == 0x70 && !bus.writes);
    bus.reg[0x75] = 0x68;
    bus.ignore_write = 1;
    assert(h60_imu_init(&id) == H60_IMU_CONFIG);
    bus.ignore_write = 0;
    assert(h60_imu_init(&id) == H60_IMU_OK && id == 0x68);
    assert(bus.reg[0x6b] == 1 && bus.reg[0x19] == 4 && bus.reg[0x1a] == 4);
    assert(!bus.reg[0x1b] && !bus.reg[0x1c] && bus.reg[0x38] == 1);
    assert((GPIOB->OTYPER & (SCL | SDA)) == (SCL | SDA));
    assert((GPIOB->MODER & (15u << 12)) == (5u << 12));
    assert(h60_imu_read(&frame) == H60_IMU_WAIT);
    bus.reg[0x3a] = 1;
    assert(h60_imu_read(&frame) == H60_IMU_DATA);
    for (unsigned reg = 0x3b; reg <= 0x48; ++reg) bus.reg[reg] = 0xff;
    assert(h60_imu_read(&frame) == H60_IMU_DATA);
    for (unsigned reg = 0x3b; reg <= 0x48; ++reg) bus.reg[reg] = 0;
    bus.reg[0x3b] = 0xe0;
    bus.reg[0x3e] = 0x01;
    bus.reg[0x3f] = 0x40;
    bus.reg[0x41] = 0xfe; bus.reg[0x42] = 0xac;
    bus.reg[0x43] = 0xff; bus.reg[0x44] = 0x7d;
    bus.reg[0x46] = 0x83;
    bus.reg[0x47] = 0x80;
    unsigned before = bus.reads;
    assert(h60_imu_read(&frame) == H60_IMU_OK && bus.reads == before + 15);
    assert(frame.accel[0] == -8192 && frame.accel[1] == 1 && frame.accel[2] == 16384);
    assert(frame.temp == -340 && frame.gyro[0] == -131 && frame.gyro[1] == 131);
    assert(frame.gyro[2] == -32768 && bus.pins == (SCL | SDA) && !bus.active);
    assert(bus.starts > bus.stops && h60_locked());
}

static void check_attitude(void)
{
    static struct drive_attitude a;
    int16_t acc[] = {0, 0, 16384}, gyro[] = {131, -131, 262};
    uint32_t now = UINT32_MAX - 1000;
    for (unsigned n = 0; n < 60; ++n)
        drive_attitude_update(&a, acc, gyro, now += 10);
    assert(a.count == 60);
    gyro[0] = 6000;
    drive_attitude_update(&a, acc, gyro, now += 10);
    assert(!a.count);
    gyro[0] = 131;
    for (unsigned n = 0; n < IMU_CAL_SAMPLES; ++n)
        drive_attitude_update(&a, acc, gyro, now += 10);
    assert(a.count == IMU_CAL_SAMPLES && a.bias[0] == 1000 && a.bias[1] == -1000);
    assert(a.bias[2] == 2000 && !a.yaw_udeg && !a.pitch_udeg && !a.roll_udeg);
    gyro[2] += 90 * 131;
    for (unsigned n = 0; n < 100; ++n)
        drive_attitude_update(&a, acc, gyro, now += (n & 1) ? 11 : 9);
    assert(a.rate[2] == 90000 && a.yaw_udeg == 90000000);
    for (unsigned n = 0; n < 101; ++n)
        drive_attitude_update(&a, acc, gyro, now += 10);
    assert(a.yaw_udeg == -179100000);
    drive_attitude_update(&a, acc, gyro, now += 100);
    assert(!a.count && !a.yaw_udeg);
    gyro[2] = 262;
    acc[1] = 8192; acc[2] = 14189;
    for (unsigned n = 0; n < IMU_CAL_SAMPLES; ++n)
        drive_attitude_update(&a, acc, gyro, now += 10);
    assert(a.roll_udeg > 29900000 && a.roll_udeg < 30100000);
    acc[0] = 8192; acc[1] = 0;
    for (unsigned n = 0; n < 400; ++n)
        drive_attitude_update(&a, acc, gyro, now += 10);
    assert(a.pitch_udeg < -29900000 && a.pitch_udeg > -30100000);
    int16_t zero[3] = {0, 0, 0};
    drive_attitude_update(&a, zero, zero, now += 10);
    assert(!a.count && !a.yaw_udeg && !a.rate[2]);
    for (unsigned n = 0; n < IMU_CAL_SAMPLES; ++n)
        drive_attitude_update(&a, acc, gyro, now += 10);
    assert(a.count == IMU_CAL_SAMPLES);
    acc[0] = -32768;
    drive_attitude_update(&a, acc, gyro, now += 10);
    assert(!a.count);
    acc[0] = 0; acc[2] = 16384;
    drive_attitude_update(&a, acc, gyro, now += 10);
    acc[1] = 1800;
    drive_attitude_update(&a, acc, gyro, now += 10);
    assert(!a.count);
}

static void check_vin(void)
{
    static struct h60_vin vin;
    uint32_t clocks = RCC->APB2ENR;
    GPIOC->MODER = 1u << 24;
    h60_vin_init();
    assert((RCC->APB2ENR & clocks) == clocks && (RCC->APB2ENR & RCC_APB2ENR_ADC1EN));
    assert(GPIOC->MODER == ((1u << 24) | 3u) && ADC1->SQR3 == 10);
    assert((ADC1->SMPR1 & ADC_SMPR1_SMP10) == ADC_SMPR1_SMP10);
    assert((ADC1->CR2 & ADC_CR2_ADON) && !(ADC1->CR2 & ADC_CR2_SWSTART));
    h60_vin_poll(&vin);
    assert(vin.status == H60_VIN_START && (ADC1->CR2 & ADC_CR2_SWSTART));
    ADC1->SR = ADC_SR_EOC;
    ADC1->DR = 1354;
    h60_vin_poll(&vin);
    assert(vin.status == H60_VIN_OK && vin.mv == 12002);
    ADC1->SR = 0;
    h60_vin_poll(&vin);
    assert(vin.status == H60_VIN_ERROR && !vin.mv && vin.errors == 1);
    ADC1->SR = ADC_SR_EOC | ADC_SR_OVR;
    h60_vin_poll(&vin);
    assert(vin.status == H60_VIN_ERROR && vin.errors == 2);
    ADC1->SR = ADC_SR_EOC;
    ADC1->DR = 4095;
    h60_vin_poll(&vin);
    assert(vin.status == H60_VIN_CLIP && !vin.mv);
    ADC1->SR = ADC_SR_EOC;
    ADC1->DR = 0;
    h60_vin_poll(&vin);
    assert(vin.status == H60_VIN_ZERO && !vin.mv);
    for (unsigned i = 0; i < 16; ++i)
    {
        ADC1->SR = ADC_SR_EOC;
        ADC1->DR = 1353 + 2 * (i & 1u);
        h60_vin_poll(&vin);
    }
    assert(vin.status == H60_VIN_OK && vin.mv == 12002 && h60_locked());
}

static void check_panel(void)
{
    static struct h60_panel panel;
    uint32_t mask_b = ~15u, mask_e = ~15u, mask_d = ~(15u << 6);
    uint32_t b = GPIOB->MODER, e = GPIOE->MODER, d = GPIOD->MODER;
    h60_panel_init();
    assert(GPIOB->MODER == (b & mask_b) && (GPIOB->PUPDR & 15u) == 5u);
    assert(GPIOE->MODER == ((e & mask_e) | 4u) && (GPIOE->PUPDR & 3u) == 1u);
    assert(GPIOD->MODER == ((d & mask_d) | (5u << 6)));
    assert(GPIOE->BSRR == (1u << 17));
    GPIOB->IDR = 3;
    GPIOE->IDR = 1;
    for (int i = 0; i < 5; ++i) h60_panel_poll(&panel, 0, i * 10);
    assert(!panel.service && !panel.sound && !panel.stop && !panel.buzzer);
    assert(GPIOD->BSRR == ((1u << 3) | (1u << 4)));
    h60_panel_poll(&panel, H60_FAULT_ADC, 500);
    assert(GPIOD->BSRR == ((1u << 19) | (1u << 20)) && !panel.buzzer);
    GPIOB->IDR = 0;
    h60_panel_poll(&panel, 0, 510);
    GPIOB->IDR = 3;
    h60_panel_poll(&panel, 0, 520);
    assert(!panel.service && !panel.sound);
    GPIOB->IDR = 1; /* DIP2 alone must stay quiet. */
    for (int i = 0; i < 5; ++i) h60_panel_poll(&panel, 0, 530 + 10 * i);
    GPIOE->IDR = 0;
    for (int i = 0; i < 5; ++i) h60_panel_poll(&panel, 0, 580 + 10 * i);
    assert(panel.stop && panel.pressed && !panel.buzzer && panel.sound && !panel.service);
    GPIOE->IDR = 1;
    GPIOB->IDR = 0;
    for (int i = 0; i < 5; ++i) h60_panel_poll(&panel, 0, 630 + 10 * i);
    assert(!panel.pressed && panel.stop && panel.service && panel.sound && !panel.buzzer);
    GPIOE->IDR = 0;
    for (int i = 0; i < 4; ++i) h60_panel_poll(&panel, 0, 680 + 10 * i);
    assert(panel.pressed && panel.buzzer && GPIOE->BSRR == 2u);
    for (int i = 0; i < 20; ++i) h60_panel_poll(&panel, 0, 720 + 10 * i);
    assert(!panel.buzzer && panel.stop && GPIOE->BSRR == (1u << 17));
    assert(h60_locked());
    /* Never sound at boot or when the switches close during a held key. */
    static struct h60_panel boot;
    for (unsigned i = 0; i < 10; ++i) h60_panel_poll(&boot, 0, i * 10);
    assert(boot.stop && !boot.buzzer);
    GPIOE->IDR = 1;
    for (unsigned i = 0; i < 5; ++i) h60_panel_poll(&boot, 0, UINT32_MAX - 100 + i * 10);
    GPIOE->IDR = 0;
    for (unsigned i = 0; i < 4; ++i) h60_panel_poll(&boot, 0, UINT32_MAX - 50 + i * 10);
    assert(boot.buzzer);
    h60_panel_poll(&boot, 0, 49);
    assert(!boot.buzzer && boot.stop);
    /* A single raw press should latch stop even before the debounce completes. */
    static struct h60_panel quick;
    h60_panel_poll(&quick, 0, 0);
    assert(quick.stop && !quick.pressed && !quick.buzzer);
    assert((GPIOC->MODER & (3u << 24)) == (1u << 24));
    assert((GPIOE->MODER & (15u << 4)) == (e & (15u << 4)));
    assert((GPIOD->MODER & (15u << 16)) == (d & (15u << 16)));
    assert(h60_locked());
}

static void check_scale(void)
{
    /* Hand counts are totals, never individual 10 ms samples. */
    const int64_t nominal = 5LL * drive_trial_scale.counts_per_rev;
    assert((736602LL - 121505) - nominal == 697); /* FR */
    assert(618075LL - nominal == 3675);           /* RR */
    int speed;
    assert(drive_speed(&drive_trial_scale, 0, H60_SAMPLE_MS, &speed) && speed == 0);
    assert(drive_speed(&drive_trial_scale, 2048, 10, &speed) && speed == 508);
    assert(drive_speed(&drive_trial_scale, -2048, 10, &speed) && speed == -508);
    assert(drive_speed(&drive_trial_scale, 4096, 20, &speed) && speed == 508);
    assert(drive_speed(&drive_trial_scale, 7373, 10, &speed) && speed == 1828);
    assert(drive_speed(&drive_trial_scale, -7782, 10, &speed) && speed == -1930);
    assert(!drive_speed(&drive_trial_scale, -32768, 10, &speed) && !speed);
    assert(!drive_speed(&drive_trial_scale, 32768, 10, &speed) && !speed);
    assert(!drive_speed(&drive_trial_scale, 100, 0, &speed) && !speed);
    const struct drive_scale invalid = {0, 304734};
    assert(!drive_speed(&invalid, 100, 10, &speed) && !speed);
}

static void check_control(void)
{
    /* Synthetic gains and first-order wheel model, never hardware tuning. */
    const struct drive_gains gains = {500, 100, 100, 250};
    static struct drive_pid loop[DRIVE_WHEELS];
    static int step[DRIVE_WHEELS];
    int goal[DRIVE_WHEELS], effort[DRIVE_WHEELS];
    drive_mix(0, 100, 0, 1000, goal);
    assert(drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
    assert(effort[0] == -60 && effort[1] == 60 && effort[2] == 60 && effort[3] == -60);
    step[DRIVE_RL] = 202; /* 50 mm/s, D on measurement */
    assert(drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
    assert(effort[DRIVE_RL] == 35 && effort[DRIVE_FR] == 70);
    step[DRIVE_RL] = 0;
    drive_mix(0, -100, 0, 1000, goal);
    assert(drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
        assert(!effort[i] && !loop[i].integral);
    drive_mix(0, 0, 1000, 1000, goal);
    for (unsigned n = 0; n < 200; ++n)
        assert(drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
    assert(effort[0] == -250 && effort[1] == -250 && effort[2] == 250 && effort[3] == 250);
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i) assert(!loop[i].integral);

    /* Any unreliable wheel or missed period invalidates the entire frame. */
    step[DRIVE_RR] = -32768;
    assert(!drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
    step[DRIVE_RR] = 0;
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i) assert(!effort[i] && !loop[i].direction);
    assert(drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
    assert(!drive_preview(loop, &gains, goal, step, 2 * H60_SAMPLE_MS, effort));
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i) assert(!effort[i] && !loop[i].direction);

    drive_mix(100, 150, 50, 1000, goal); /* -100, 200, 300, 0 mm/s */
    for (unsigned n = 0; n < 120; ++n)
    {
        assert(drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
        for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
            step[i] += (8 * effort[i] - step[i]) / 4;
    }
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        int speed;
        assert(drive_speed(&drive_trial_scale, step[i], H60_SAMPLE_MS, &speed));
        assert(speed >= goal[i] - 2 && speed <= goal[i] + 2);
    }
    drive_mix(0, 0, 0, 1000, goal);
    assert(drive_preview(loop, &gains, goal, step, H60_SAMPLE_MS, effort));
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i) assert(!effort[i] && !loop[i].integral);
}

static void check_heading(void)
{
    struct drive_heading hold = {0};
    const struct drive_heading_gains gains = {10, 1, 40, 0};
    int goal[DRIVE_WHEELS];
    /* +2 degrees left in 100 ms, then stationary. Correct to the right. */
    assert(drive_hold(&hold, &gains, 200, 0, 0, 1000, 0, 10, goal));
    for (unsigned n = 0; n < 10; ++n)
        assert(drive_hold(&hold, &gains, 200, 0, 0, 1000, 20000, 10, goal));
    assert(goal[0] == 240 && goal[1] == 240 && goal[2] == 160 && goal[3] == 160);
    assert(drive_hold(&hold, &gains, 200, 0, 0, 1000, 0, 10, goal));
    assert(goal[0] == 220 && goal[1] == 220 && goal[2] == 180 && goal[3] == 180);
    /* Stop resets the reference. A right disturbance while strafing is bounded. */
    assert(drive_hold(&hold, &gains, 0, 0, 0, 1000, 5000, 10, goal));
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i) assert(!goal[i]);
    assert(drive_hold(&hold, &gains, 0, 200, 0, 1000, 0, 10, goal));
    assert(drive_hold(&hold, &gains, 0, 200, 0, 1000, -90000, 10, goal));
    assert(goal[0] == -240 && goal[1] == 160 && goal[2] == 240 && goal[3] == -160);
    assert(drive_hold(&hold, &gains, 200, 0, 50, 1000, 90000, 10, goal));
    assert(goal[0] == 150 && goal[2] == 250);
    assert(drive_hold(&hold, &gains, 200, 0, 0, 1000, 0, 10, goal));
    assert(goal[0] == 200 && goal[2] == 200);
    assert(!drive_hold(&hold, &gains, 200, 0, 0, 1000, 90000, 20, goal));
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i) assert(!goal[i]);
    assert(!drive_hold(&hold, &gains, 200, 0, 0, 1000, 0, 0, goal));
    assert(!hold.tracking);
    /* Simulate a yaw disturbance followed by a chassis that turns in
     * proportion to the wheel speed differential. */
    assert(drive_hold(&hold, &gains, 200, 0, 0, 1000, 0, 10, goal));
    int rate = 100000;
    for (unsigned n = 0; n < 150; ++n)
    {
        assert(drive_hold(&hold, &gains, 200, 0, 0, 1000, rate, 10, goal));
        rate = (goal[DRIVE_FR] - goal[DRIVE_FL]) * 150;
    }
    assert(hold.offset_udeg >= -100000 && hold.offset_udeg <= 100000);
    hold.offset_udeg = 179990000;
    assert(drive_hold(&hold, &gains, 200, 0, 0, 1000, 2000, 10, goal));
    assert(hold.offset_udeg == -179990000 && goal[DRIVE_FR] > goal[DRIVE_FL]);
}

/* Independent timing expectations for the 4 kHz jog profile. Exercise the
 * real interrupt handler with only the RT-Thread tick hooks stubbed out. */
enum {
    TEST_TICKS_PER_MS = 4, TEST_SAMPLE_TICKS = 10 * TEST_TICKS_PER_MS,
    TEST_WATCHDOG_TICKS = 20 * TEST_TICKS_PER_MS,
    TEST_WINDOW_TICKS = 15000 * TEST_TICKS_PER_MS, TEST_PULSES = 30 * TEST_TICKS_PER_MS
};
void SysTick_Handler(void);
void h60_test_turn_coast_disable(int disabled);
static unsigned kernel_ticks, irq_depth;
void rt_interrupt_enter(void) { assert(!irq_depth); ++irq_depth; }
void rt_interrupt_leave(void) { assert(irq_depth == 1); --irq_depth; }
void rt_tick_increase(void) { assert(irq_depth == 1); ++kernel_ticks; }

static void check_jog_timebase(void)
{
    for (unsigned n = 1; n <= 8000; ++n)
    {
        SysTick_Handler();
        assert(!irq_depth && kernel_ticks == n / (2 * TEST_TICKS_PER_MS));
        assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
    }
}

static struct h60_panel bench_panel = {.released = 1, .service = 1};
static struct h60_vin bench_vin = {
    .status = H60_VIN_OK, .count = H60_VIN_WINDOW, .mv = 12002, .raw = 1354
};

static void sample_bench(void)
{
    h60_bench_sample(&bench_panel, &bench_vin, H60_BENCH_BATTERY, 1);
}

static int start_sampled(unsigned socket, unsigned input, unsigned permille, unsigned ms)
{
    sample_bench();
    return h60_bench_start(socket, input, permille, ms);
}

static void check_routes(void)
{
    static const unsigned pins[] = {9, 11, 13, 14, 5, 6, 14, 15};
    TIM_TypeDef *timers[] = {TIM1, TIM1, TIM9, TIM12};
    const unsigned af[] = {1, 1, 3, 9};
    const uint32_t encoder_clocks = RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN |
                                    RCC_APB1ENR_TIM4EN | RCC_APB1ENR_TIM5EN;
    RCC->APB1ENR = encoder_clocks;
    RCC->APB2ENR = RCC_APB2ENR_USART1EN;
    for (unsigned i = 0; i < 8; ++i)
    {
        unsigned socket = i / 2;
        TIM_TypeDef *tim = timers[socket];
        unsigned ch = i < 4 ? i : i % 2;
        unsigned pin = pins[i];
        GPIO_TypeDef *port = i < 6 ? GPIOE : GPIOB;
        assert(start_sampled(socket, i % 2 + 1, 100, 100));
        assert(tim->PSC == (tim == TIM12 ? 20u : 41u) && tim->ARR == 699);
        assert(tim->CCER == (1u << (ch * 4)));
        uint32_t mode = ch < 2 ? tim->CCMR1 : tim->CCMR2;
        assert(mode == (7u << (4 + (ch % 2) * 8)));
        unsigned compare[] = {tim->CCR1, tim->CCR2, 0, 0};
        if (tim == TIM1)
        {
            compare[2] = tim->CCR3;
            compare[3] = tim->CCR4;
        }
        assert(compare[ch] == 600);
        unsigned counter_hz = (tim == TIM12 ? 84000000u : 168000000u) / (tim->PSC + 1);
        unsigned high_counts = tim->ARR + 1 - compare[ch];
        assert(counter_hz == 4000000u && high_counts == 25 * (counter_hz / 1000000u));
        assert(counter_hz / 4000u - high_counts == 225 * (counter_hz / 1000000u));
        assert(((port->AFR[pin / 8] >> (4 * (pin % 8))) & 15u) == af[socket]);
        for (unsigned j = 0; j < 8; j++)
        {
            GPIO_TypeDef *gpio = j < 6 ? GPIOE : GPIOB;
            assert(((gpio->MODER >> (2 * pins[j])) & 3u) == (i == j ? 2u : 1u));
            assert(((gpio->PUPDR >> (2 * pins[j])) & 3u) == 2u);
        }
        for (unsigned n = 0; n < 100 * TEST_TICKS_PER_MS; ++n)
        {
            if (n && n % TEST_SAMPLE_TICKS == 0) sample_bench();
            h60_bench_tick();
            assert(tim->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN));
            tim->CR1 &= ~TIM_CR1_CEN;
        }
        h60_bench_tick();
        assert(h60_locked() && tim->CCER == 0 && tim->CR1 == 0);
        assert(RCC->APB1ENR == encoder_clocks && RCC->APB2ENR == RCC_APB2ENR_USART1EN);
    }
}

/* A bad frame must stop a running timer and also deny a fresh request. */
static void reject_frame(const struct h60_panel *panel, const struct h60_vin *vin,
                         unsigned supplies, int imu_ready)
{
    assert(start_sampled(DRIVE_MB, 1, 50, 100));
    h60_bench_tick();
    assert(TIM1->CR1 & TIM_CR1_CEN);
    h60_bench_sample(panel, vin, supplies, imu_ready);
    assert(h60_locked() && !TIM1->CR1 && !TIM1->CCER && !TIM1->BDTR);
    assert(!h60_bench_start(DRIVE_MB, 1, 50, 100));
    sample_bench();
    h60_bench_tick();
    assert(h60_locked()); /* No resumption on recovery. */
}

static void check_interlocks(void)
{
    const unsigned battery = H60_BENCH_BATTERY;
    reject_frame(0, &bench_vin, battery, 1);
    reject_frame(&bench_panel, 0, battery, 1);
    reject_frame(&bench_panel, &bench_vin, 0, 1);
    reject_frame(&bench_panel, &bench_vin, H60_BENCH_DAP_5V, 1);
    reject_frame(&bench_panel, &bench_vin, battery | H60_BENCH_DAP_5V, 1);
    reject_frame(&bench_panel, &bench_vin, battery, 0);
    struct h60_panel p = bench_panel;
    p.service = 0;
    reject_frame(&p, &bench_vin, battery, 1);
    p = bench_panel;
    p.released = 0;
    reject_frame(&p, &bench_vin, battery, 1);
    p = bench_panel;
    for (unsigned fault = H60_FAULT_LOCK; fault <= H60_FAULT_IMU; fault <<= 1)
    {
        p.faults = fault;
        reject_frame(&p, &bench_vin, battery, 1);
    }
    struct h60_vin v = bench_vin;
    v.count--;
    reject_frame(&bench_panel, &v, battery, 1);
    v = bench_vin;
    v.status = H60_VIN_ERROR;
    reject_frame(&bench_panel, &v, battery, 1);
    v = bench_vin;
    v.mv = 4444;
    reject_frame(&bench_panel, &v, battery, 1);
    v.mv = 13000;
    reject_frame(&bench_panel, &v, battery, 1);
    v = bench_vin;
    v.raw = 502; /* 4.45 V while the old average still looks good. */
    reject_frame(&bench_panel, &v, battery, 1);
    v.raw = 1500;
    reject_frame(&bench_panel, &v, battery, 1);

    sample_bench();
    for (unsigned i = 0; i < TEST_WATCHDOG_TICKS; ++i) h60_bench_tick();
    assert(!h60_bench_start(DRIVE_MC, 1, 50, 100));
    assert(start_sampled(DRIVE_MC, 1, 50, 100));
    for (unsigned i = 1; i < TEST_WATCHDOG_TICKS; ++i)
    {
        h60_bench_tick();
        assert(TIM9->CR1 & TIM_CR1_CEN);
        TIM9->CR1 &= ~TIM_CR1_CEN;
    }
    h60_bench_tick();
    assert(h60_locked() && !TIM9->CR1 && !TIM9->CCER);
    assert(!h60_bench_start(DRIVE_MC, 1, 50, 100));

    /* Raw DIP changes take priority over a stale debounced service flag. */
    sample_bench();
    GPIOB->IDR |= 1;
    assert(!h60_bench_start(DRIVE_MD, 2, 50, 20));
    GPIOB->IDR &= ~1u;
    assert(start_sampled(DRIVE_MD, 2, 50, 20));
    h60_bench_tick();
    TIM12->CR1 &= ~TIM_CR1_CEN;
    GPIOB->IDR |= 1;
    h60_bench_tick();
    assert(h60_locked() && !TIM12->CCER);
    GPIOB->IDR &= ~1u;
    assert(!h60_bench_start(DRIVE_MD, 2, 50, 20));
}

static void jog_frame(unsigned service, unsigned moving)
{
    bench_panel.service = service;
    GPIOB->IDR = service ? 0 : 1;
    h60_jog_sample(&bench_panel, &bench_vin, 1, moving);
}

static void prepare_jog(char **prepare)
{
    jog_frame(1, 0);
    assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
    assert(h60_jog_command(5, prepare));
    assert(h60_locked() && h60_jog_phase() == JOG_READY);
}

static void expect_jog_report(enum h60_jog_result result, unsigned starts, unsigned confirmed)
{
    struct h60_jog_report report = h60_jog_report();
    assert(report.result == result && report.starts == starts && report.confirmed == confirmed);
}

/* Model the pin levels and counter at the second interrupt of one PWM slot.
 * Do not derive expected pin assignments from the production route table. */
static void jog_midpoint(TIM_TypeDef *tim, unsigned count, unsigned pe, unsigned pb)
{
    tim->CNT = count;
    GPIOE->IDR |= pe;
    GPIOB->IDR |= pb;
    SysTick_Handler();
    GPIOE->IDR &= ~pe;
    GPIOB->IDR &= ~pb;
    tim->CNT = 0;
    tim->CR1 &= ~TIM_CR1_CEN;
}

static void check_jog(void)
{
    char *prepare[] = {"h60_jog", "prepare", "FL", "IN1", "BATTERY_ONLY"};
    char *fire[] = {"h60_jog", "fire", "FL", "IN1"};
    expect_jog_report(JOG_NONE, 0, 0);
    /* ON alone never grants a shot, even when ON at boot. */
    GPIOB->IDR = 0;
    assert(!h60_jog_command(5, prepare)); /* No sample yet. */
    jog_frame(1, 0);
    h60_bench_tick();
    assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
    assert(!h60_jog_command(4, fire));
    prepare_jog(prepare);
    assert(!h60_jog_command(5, prepare)); /* Cannot extend the window. */
    assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
    jog_frame(0, 0);
    assert(!h60_jog_command(5, prepare));
    jog_frame(1, 0);
    assert(!h60_jog_command(4, prepare)); /* No battery acknowledgement. */
    jog_frame(1, 1);
    assert(!h60_jog_command(5, prepare)); /* Already moving. */
    bench_panel.debounce[0] = 1;
    jog_frame(1, 0);
    assert(!h60_jog_command(5, prepare));
    bench_panel.debounce[0] = 0;
    jog_frame(1, 0);
    GPIOB->IDR = 1;
    assert(!h60_jog_command(5, prepare)); /* Raw OFF before the next tick. */
    jog_frame(1, 0);
    GPIOB->IDR = 1;
    h60_bench_tick();
    GPIOB->IDR = 0;
    assert(!h60_jog_command(5, prepare)); /* OFF invalidated the last ON frame. */
    prepare_jog(prepare);
    GPIOB->IDR = 1;
    h60_bench_tick();
    assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
    jog_frame(1, 0);
    assert(!h60_jog_command(4, fire)); /* Returning to ON cannot restore READY. */
    prepare_jog(prepare);
    GPIOB->IDR = 1;
    assert(!h60_jog_command(4, fire) && h60_locked());

    /* Neither command may restart the watchdog on an ageing sample. */
    jog_frame(1, 0);
    for (unsigned n = 1; n < TEST_WATCHDOG_TICKS; ++n) h60_bench_tick();
    assert(h60_jog_command(5, prepare));
    assert(h60_jog_command(4, fire));
    h60_bench_tick();
    assert(h60_locked() && !TIM1->CR1 && h60_jog_phase() == JOG_IDLE);
    expect_jog_report(JOG_WATCHDOG, 0, 0);
    prepare_jog(prepare);
    for (unsigned n = 0; n < TEST_WATCHDOG_TICKS; ++n) h60_bench_tick();
    assert(h60_jog_phase() == JOG_IDLE && !h60_jog_command(4, fire));
    prepare_jog(prepare);
    fire[2] = "FR";
    assert(!h60_jog_command(4, fire));
    fire[2] = "FL";
    assert(!h60_jog_command(4, fire)); /* Old permission is gone. */
    prepare_jog(prepare);
    fire[3] = "IN2";
    assert(!h60_jog_command(4, fire));
    fire[3] = "IN1";
    prepare_jog(prepare);
    for (unsigned n = 0; n < TEST_WINDOW_TICKS; ++n)
    {
        if (!(n % TEST_SAMPLE_TICKS)) jog_frame(1, 0);
        assert(h60_jog_phase() == JOG_READY && h60_locked());
        h60_bench_tick();
    }
    assert(h60_jog_phase() == JOG_IDLE && !h60_jog_command(4, fire));
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    assert(!h60_jog_command(4, fire) && h60_locked());
    expect_jog_report(JOG_CANCELLED, 0, 0);
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    jog_frame(1, 1u << DRIVE_RR);
    expect_jog_report(JOG_SAMPLE, 0, 0);
    assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    h60_jog_sample(&bench_panel, &bench_vin, 0, 0);
    assert(h60_locked());
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    GPIOB->IDR = 1; /* Raw switch off before debounce or a first pulse. */
    h60_bench_tick();
    assert(h60_locked() && !TIM1->CCER);
    expect_jog_report(JOG_SWITCH, 0, 0);
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    TIM1->CCR3 = 0;
    h60_bench_tick();
    expect_jog_report(JOG_ROUTE, 0, 0);
    /* Missing high, wrong pin, two active pins, or an invalid sample time. */
    const unsigned fl = 1u << 13;
    const unsigned pe[] = {0, 1u << 14, fl, fl, fl};
    const unsigned cnt[] = {500, 500, 500, 299, 0};
    for (unsigned i = 0; i < 5; ++i)
    {
        prepare_jog(prepare);
        assert(h60_jog_command(4, fire));
        SysTick_Handler();
        jog_midpoint(TIM1, cnt[i], pe[i], i == 2 ? 1u << 15 : 0);
        assert(h60_locked() && !TIM1->CCER && !TIM1->BDTR);
        expect_jog_report(i < 3 ? JOG_PIN : JOG_TIMING, 1, 0);
        assert(!h60_jog_report().pin_high && !h60_jog_command(4, fire));
    }
    /* A fire between interrupts must skip the midpoint before the first start. */
    prepare_jog(prepare);
    SysTick_Handler();
    assert(h60_jog_command(4, fire));
    SysTick_Handler();
    expect_jog_report(JOG_ACTIVE, 0, 0);
    SysTick_Handler();
    GPIOB->IDR = 1;
    jog_midpoint(TIM1, 500, fl, 0);
    assert(h60_locked() && !TIM1->CCER && !TIM1->BDTR);
    expect_jog_report(JOG_SWITCH, 1, 0);

    /* A valid high must return low before the next slot. */
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    SysTick_Handler();
    jog_midpoint(TIM1, 500, fl, 0);
    TIM1->SR = TIM_SR_UIF | TIM_SR_CC3IF;
    GPIOE->IDR |= fl;
    SysTick_Handler();
    GPIOE->IDR &= ~fl;
    SysTick_Handler();
    assert(h60_locked() && h60_jog_report().pin_high == 1);
    expect_jog_report(JOG_ROUTE, 1, 0);

    /* Even both timer flags cannot replace a missing midpoint. */
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    h60_bench_tick();
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->SR = TIM_SR_UIF | TIM_SR_CC3IF;
    h60_bench_tick();
    assert(h60_locked());
    expect_jog_report(JOG_TIMING, 1, 0);

    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    for (unsigned n = 0; n < TEST_WATCHDOG_TICKS; ++n)
    {
        assert(h60_jog_phase() == JOG_RUNNING);
        SysTick_Handler();
        jog_midpoint(TIM1, 500, fl, 0);
        TIM1->SR = TIM_SR_UIF | TIM_SR_CC3IF;
    }
    assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
    expect_jog_report(JOG_WATCHDOG, TEST_WATCHDOG_TICKS - 1, TEST_WATCHDOG_TICKS - 2);
    prepare_jog(prepare);
    assert(h60_jog_command(4, fire));
    struct h60_vin lost = bench_vin;
    lost.raw = 502;
    h60_jog_sample(&bench_panel, &lost, 1, 0);
    assert(h60_locked() && h60_jog_phase() == JOG_IDLE);

    /* No stale, wrong-channel or compare-only flag may count as a full cycle. */
    const unsigned invalid_flags[] = {0, TIM_SR_UIF | TIM_SR_CC4IF, TIM_SR_CC3IF};
    for (unsigned i = 0; i < 3; ++i)
    {
        prepare_jog(prepare);
        assert(h60_jog_command(4, fire));
        TIM1->SR = TIM_SR_UIF | TIM_SR_CC3IF;
        SysTick_Handler();
        assert(!(TIM1->SR & (TIM_SR_UIF | TIM_SR_CC3IF)));
        jog_midpoint(TIM1, 500, fl, 0);
        TIM1->SR = invalid_flags[i];
        SysTick_Handler();
        SysTick_Handler();
        assert(h60_locked() && h60_jog_report().pin_high == 1);
        expect_jog_report(JOG_UNVERIFIED, 1, 0);
    }

    /* Keep ON across all eight independent shots. Check each physical channel. */
    assert(H60_JOG_PERMILLE == 400 && H60_BENCH_MAX_PERMILLE == 400u);
    assert(H60_JOG_MS == 30 && H60_JOG_WINDOW_MS == 15000);
    char *names[] = {"FL", "RL", "FR", "RR"};
    const unsigned pins[][2] = {{13, 14}, {14, 15}, {9, 11}, {5, 6}};
    TIM_TypeDef *timers[] = {TIM1, TIM12, TIM1, TIM9};
    for (unsigned wheel = 0; wheel < DRIVE_WHEELS; ++wheel)
    {
        TIM_TypeDef *tim = timers[wheel];
        prepare[2] = fire[2] = names[wheel];
        for (unsigned side = 0; side < 2; ++side)
        {
            prepare[3] = fire[3] = side ? "IN2" : "IN1";
            prepare_jog(prepare);
            assert(h60_jog_command(4, fire));
            assert(h60_jog_phase() == JOG_RUNNING);
            expect_jog_report(JOG_ACTIVE, 0, 0);
            unsigned channel = (wheel == DRIVE_FL ? 2u : 0u) + side;
            assert(tim->CCER == (1u << (4 * channel)));
            unsigned compare = channel == 0 ? tim->CCR1 : channel == 1 ? tim->CCR2 :
                               channel == 2 ? tim->CCR3 : tim->CCR4;
            assert(compare == 300 && tim->ARR == 699 && compare + H60_JOG_PERMILLE == tim->ARR + 1);
            unsigned mask = 1u << pins[wheel][side];
            assert(!h60_jog_report().pin_high);
            unsigned before = kernel_ticks;
            for (unsigned n = 0; n < TEST_PULSES; ++n)
            {
                if (!(n % TEST_SAMPLE_TICKS)) jog_frame(1, 1u << wheel);
                SysTick_Handler();
                assert(tim->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN));
                expect_jog_report(JOG_ACTIVE, n + 1, n);
                jog_midpoint(tim, 500, wheel == DRIVE_RL ? 0 : mask, wheel == DRIVE_RL ? mask : 0);
                assert(h60_jog_report().pin_high == n + 1);
                tim->SR = TIM_SR_UIF | (TIM_SR_CC1IF << channel);
            }
            assert(kernel_ticks - before == 30 && !irq_depth);
            SysTick_Handler();
            SysTick_Handler();
            expect_jog_report(JOG_DONE, TEST_PULSES, TEST_PULSES);
            assert(h60_jog_report().pin_high == TEST_PULSES);
            assert(h60_locked() && h60_jog_phase() == JOG_IDLE);
            assert(!(GPIOB->IDR & 1u));
            jog_frame(1, 0);
            assert(!h60_jog_command(4, fire)); /* Even a fresh sample needs a new prepare. */
            expect_jog_report(JOG_DONE, TEST_PULSES, TEST_PULSES);
        }
    }
    jog_frame(1, 0);
}

static void check_stop_latch(void)
{
    /* Build a complete frame through the regular simulated ADC and panel. */
    static struct h60_panel panel;
    static struct h60_vin vin;
    h60_panel_init();
    h60_vin_init();
    h60_vin_poll(&vin);
    for (unsigned i = 0; i < H60_VIN_WINDOW; ++i)
    {
        ADC1->SR = ADC_SR_EOC;
        ADC1->DR = 1354;
        h60_vin_poll(&vin);
        h60_panel_poll(&panel, 0, i * H60_SAMPLE_MS);
        h60_bench_sample(&panel, &vin, H60_BENCH_BATTERY, 1);
        if (i + 1 < H60_VIN_WINDOW) assert(!h60_bench_start(DRIVE_MA, 1, 80, 100));
    }
    char *prepare[] = {"h60_jog", "prepare", "FR", "IN1", "BATTERY_ONLY"};
    char *fire[] = {"h60_jog", "fire", "FR", "IN1"};
    for (unsigned i = 0; i < 6; ++i)
    {
        GPIOB->IDR = i < 3 ? 1 : 0;
        for (unsigned n = 0; n < TEST_SAMPLE_TICKS; ++n) h60_bench_tick();
        ADC1->SR = ADC_SR_EOC;
        ADC1->DR = 1354;
        h60_vin_poll(&vin);
        h60_panel_poll(&panel, 0, (H60_VIN_WINDOW + i) * H60_SAMPLE_MS);
        h60_jog_sample(&panel, &vin, 1, 0);
        assert(h60_jog_phase() == JOG_IDLE);
        if (i < 5) assert(!h60_jog_command(5, prepare)); /* OFF or still debouncing. */
        else assert(h60_jog_command(5, prepare));
        assert(h60_locked());
    }
    assert(h60_jog_phase() == JOG_READY && h60_jog_command(4, fire));
    h60_bench_tick();
    assert(TIM1->CR1 & TIM_CR1_CEN);
    TIM1->CR1 &= ~TIM_CR1_CEN;
    GPIOE->IDR &= ~1u; /* Stop for one tick, between two panel polls. */
    h60_bench_tick();
    assert(h60_locked() && !TIM1->CCER && !TIM1->BDTR);
    GPIOE->IDR |= 1;
    h60_bench_stop();
    assert(h60_jog_phase() == JOG_STOPPED);
    expect_jog_report(JOG_ESTOP, 1, 0);
    h60_jog_sample(&panel, &vin, 1, 0);
    assert(panel.stop && h60_jog_phase() == JOG_STOPPED);
    jog_frame(1, 0);
    assert(!h60_jog_command(5, prepare));
    jog_frame(1, 0);
    assert(!h60_jog_command(4, fire));
    assert(!start_sampled(DRIVE_MA, 1, 80, 100));
    assert(!start_sampled(DRIVE_MC, 2, 80, 100));
    assert(h60_locked());
}

static void check_bench(void)
{
    SystemCoreClock = 168000000u;
    RCC->CFGR = RCC_CFGR_SWS_PLL | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->AHB1ENR = RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN;
    h60_bench_stop();
    assert(h60_locked());
    /* A valid pulse request alone must not arm an unsampled bench. */
    GPIOE->IDR = 1;
    GPIOB->IDR = 0;
    check_jog_timebase();
    assert(!h60_bench_start(DRIVE_MB, 1, 80, 2));
    assert(h60_locked());
    assert(!start_sampled(DRIVE_MA, 1, 0, 10));
    assert(!start_sampled(DRIVE_MA, 1, 401, 10));
    assert(!start_sampled(DRIVE_MA, 1, 80, 0));
    assert(!start_sampled(DRIVE_MA, 1, 80, 101));
    assert(!start_sampled(DRIVE_SOCKETS, 1, 80, 10));
    assert(!start_sampled(DRIVE_MA, 0, 80, 10));
    assert(!start_sampled(DRIVE_MA, 3, 80, 10));
    assert(h60_locked());

    assert(start_sampled(DRIVE_MB, 1, 80, 2));
    assert(!h60_locked());
    assert(TIM1->PSC == 41 && TIM1->CCR3 == TIM1->ARR + 1 - 80);
    assert(TIM1->CCER == TIM_CCER_CC3E && (TIM1->BDTR & TIM_BDTR_MOE));
    assert((TIM1->CR1 & (TIM_CR1_OPM | TIM_CR1_CEN)) == TIM_CR1_OPM);
    for (unsigned i = 0; i < 2 * TEST_TICKS_PER_MS; ++i)
    {
        h60_bench_tick();
        assert(TIM1->CR1 & TIM_CR1_CEN);
        TIM1->CR1 &= ~TIM_CR1_CEN; /* Model completion of one hardware pulse. */
    }
    h60_bench_tick();
    assert(h60_locked() && TIM1->CCER == 0);
    h60_bench_tick();
    assert(h60_locked());
    check_routes();
    check_interlocks();

    /* A second command cancels the request. No pulse is queued. */
    assert(start_sampled(DRIVE_MC, 2, 1, 1));
    assert(!h60_bench_start(DRIVE_MD, 1, 50, 20));
    h60_bench_tick();
    assert(h60_locked() && !TIM9->CCER && !TIM12->CCER);
    assert(start_sampled(DRIVE_MA, 1, 50, 20));
    h60_bench_tick();
    h60_bench_stop();
    h60_bench_stop();
    assert(h60_locked() && TIM1->BDTR == 0);
    assert(start_sampled(DRIVE_MD, 2, 50, 20));
    h60_bench_tick();
    h60_bench_tick(); /* The previous shot never finished. */
    assert(h60_locked() && TIM12->CCER == 0);
    assert(start_sampled(DRIVE_MA, 2, 50, 10));
    TIM1->CR1 &= ~TIM_CR1_OPM;
    h60_bench_tick();
    assert(h60_locked());
    /* Recheck the route before each shot, including the inactive inputs. */
    assert(start_sampled(DRIVE_MB, 1, 50, 10));
    TIM1->CCR3 = 0;
    h60_bench_tick();
    assert(h60_locked() && !TIM1->CCER);
    assert(start_sampled(DRIVE_MC, 2, 50, 10));
    TIM9->CCER |= TIM_CCER_CC1E;
    h60_bench_tick();
    assert(h60_locked() && !TIM9->CCER);
    assert(start_sampled(DRIVE_MD, 1, 50, 10));
    GPIOE->MODER &= ~(3u << (2 * 11));
    h60_bench_tick();
    assert(h60_locked() && !TIM12->CCER);
    assert(start_sampled(DRIVE_MA, 1, 50, 10));
    h60_bench_tick();
    TIM1->CR1 &= ~TIM_CR1_CEN;
    GPIOE->AFR[1] ^= 1u << 4;
    h60_bench_tick();
    assert(h60_locked() && !TIM1->CCER);
    assert(start_sampled(DRIVE_MC, 1, 50, 10));
    SystemCoreClock = 16000000u;
    h60_bench_tick();
    assert(h60_locked());
    assert(!start_sampled(DRIVE_MA, 1, 50, 10));
    SystemCoreClock = 168000000u;
    assert(start_sampled(DRIVE_MD, 1, 50, 10));
    RCC->CFGR |= RCC_CFGR_HPRE_DIV2;
    h60_bench_tick();
    assert(h60_locked());
    RCC->CFGR = 0;
    assert(!start_sampled(DRIVE_MB, 2, 50, 10));
    assert(h60_locked());
    RCC->CFGR = RCC_CFGR_SWS_PLL | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    check_jog();
    check_stop_latch();
}

/* Exercise the same turn controller against simulated timer registers only. */
static uint32_t turn_now, turn_sequence;
uint32_t rt_tick_get(void) { return turn_now; }

static int turn_prepare(char *wheel, char *dir, char *angle)
{
    char *args[] = {"h60_turn", "prepare", wheel, dir, angle, "BATTERY_ONLY"};
    return h60_turn_command(6, args);
}

static int turn_fire(char *wheel, char *dir, char *angle)
{
    char *args[] = {"h60_turn", "fire", wheel, dir, angle};
    return h60_turn_command(5, args);
}

static int turn_arm_wheel(char *wheel) { return turn_prepare(wheel, "FWD", "360"); }
static int turn_go_wheel(char *wheel) { return turn_fire(wheel, "FWD", "360"); }

static int turn_arm(void) { return turn_arm_wheel("FR"); }
static int turn_go(void) { return turn_go_wheel("FR"); }

/* Independent expectations for the actual sockets, signs, pins and clocks. */
struct turn_fixture
{
    char *name;
    enum drive_socket socket;
    TIM_TypeDef *encoder, *pwm;
    GPIO_TypeDef *port;
    unsigned pin, af, prescaler;
    int sign;
};
static const struct turn_fixture turn_cases[DRIVE_WHEELS] = {
    [DRIVE_FL] = {"FL", DRIVE_MB, TIM3, TIM1,  GPIOE, 13, 1, 41, -1},
    [DRIVE_RL] = {"RL", DRIVE_MD, TIM4, TIM12, GPIOB, 14, 9, 20, -1},
    [DRIVE_FR] = {"FR", DRIVE_MA, TIM2, TIM1,  GPIOE,  9, 1, 41,  1},
    [DRIVE_RR] = {"RR", DRIVE_MC, TIM5, TIM9,  GPIOE,  5, 3, 41,  1},
};

static void move_counter(const struct turn_fixture *c, int step)
{
    c->encoder->CNT = (uint16_t)(c->encoder->CNT + c->sign * step);
}

static void wheel_frame(const struct turn_fixture *c, int step)
{
    move_counter(c, step);
    turn_now += H60_SAMPLE_MS;
    h60_turn_update(&bench_panel, &bench_vin, 1, ++turn_sequence, turn_now);
}

static void turn_frame(int step) { wheel_frame(&turn_cases[DRIVE_FR], step); }

static void turn_boot(void)
{
    SystemCoreClock = 168000000u;
    RCC->CFGR = RCC_CFGR_SWS_PLL | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    GPIOE->IDR = 1;
    GPIOB->IDR = 2;
    TIM1->CNT = TIM9->CNT = TIM12->CNT = 0;
    h60_test_turn_reset();
    assert(h60_turn_report().wheel == DRIVE_WHEELS);
    h60_enc_init();
    TIM2->CNT = 65000;
    turn_now = UINT32_MAX - 99u;
    turn_sequence = UINT32_MAX - 4u;
    bench_panel.stop = 0;
    assert(h60_locked() && !turn_go() && !turn_arm());
    turn_frame(0);
    turn_frame(0);
}

static unsigned fixture_pin(const struct turn_fixture *c, int reverse)
{
    return !reverse ? c->pin : c->socket == DRIVE_MA ? 11u : c->pin + 1;
}

static void turn_to_midpoint(void)
{
    h60_test_turn_tick(0);
    if (h60_locked()) return;
    struct h60_turn_report report = h60_turn_report();
    assert(report.wheel < DRIVE_WHEELS);
    const struct turn_fixture *c = &turn_cases[report.wheel];
    TIM_TypeDef *tim = c->pwm;
    int ch3 = c->socket == DRIVE_MB;
    int rev = report.reverse;
    assert(tim->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN));
    unsigned enable = ch3 ? (rev ? TIM_CCER_CC4E : TIM_CCER_CC3E) :
                            (rev ? TIM_CCER_CC2E : TIM_CCER_CC1E);
    assert(tim->CCER == enable);
    assert(tim->CCMR1 == (ch3 ? 0u : rev ? TIM_CCMR1_OC2M : TIM_CCMR1_OC1M));
    if (tim == TIM1)
    {
        assert(tim->BDTR == TIM_BDTR_MOE);
        assert(tim->CCMR2 == (ch3 ? (rev ? TIM_CCMR2_OC4M : TIM_CCMR2_OC3M) : 0u));
    }
    unsigned compare = ch3 ? (rev ? tim->CCR4 : tim->CCR3) : (rev ? tim->CCR2 : tim->CCR1);
    unsigned width = tim->ARR + 1u - compare;
    assert(tim->PSC == c->prescaler && width >= 300u && width <= 400u);
    assert(width == report.duty_permille);
    assert(compare < 500 && tim->ARR > 500);
    assert((tim->ARR + 1 + compare) / 2 == 500);
    tim->CNT = 500;
    c->port->IDR |= 1u << fixture_pin(c, rev);
    h60_test_turn_tick(1);
}

static void turn_finish_pulse(void)
{
    unsigned wheel = h60_turn_report().wheel;
    assert(wheel < DRIVE_WHEELS);
    const struct turn_fixture *c = &turn_cases[wheel];
    int rev = h60_turn_report().reverse;
    c->port->IDR &= ~(1u << fixture_pin(c, rev));
    c->pwm->CNT = 0;
    c->pwm->CR1 &= ~TIM_CR1_CEN;
    c->pwm->SR = TIM_SR_UIF | (c->socket == DRIVE_MB ?
        (rev ? TIM_SR_CC4IF : TIM_SR_CC3IF) : (rev ? TIM_SR_CC2IF : TIM_SR_CC1IF));
}

static void turn_slot(void)
{
    turn_to_midpoint();
    if (!h60_locked()) turn_finish_pulse();
}

static void turn_start_test(void)
{
    turn_boot();
    assert(turn_arm() && turn_go());
    /* These legacy guard tests use a synthetic high speed. Keep them focused
     * on interlocks while calibrated coast behavior has dedicated tests. */
    h60_test_turn_coast_disable(1);
    turn_slot();
    assert(h60_turn_phase() == TURN_RUNNING);
}

static void turn_expect_off(enum h60_turn_result result)
{
    struct h60_turn_report r = h60_turn_report();
    assert(r.result == result && !r.duty_permille && h60_locked());
    assert(!TIM1->CCER && !TIM1->BDTR && !TIM1->CR1);
    assert(!TIM9->CCER && !TIM9->CR1 && !TIM12->CCER && !TIM12->CR1);
    GPIOE->IDR = 1;
    GPIOB->IDR = 2;
    turn_frame(0);
    assert(!turn_arm() && !turn_go());
    h60_test_turn_tick(0);
    assert(h60_locked() && h60_turn_report().starts == r.starts);
    assert(h60_turn_report().result == result);
}

/* Leave two 1024-count steps to target, one to the coast threshold. */
static void turn_approach(void)
{
    turn_start_test();
    for (unsigned n = 0; n < 118; ++n)
    {
        turn_slot();
        turn_frame(1024);
        assert(h60_turn_phase() == TURN_RUNNING);
    }
    assert(h60_turn_report().progress == 120832);
}

/* TURN/3 latched STALL at 120085. Replay that position, then inject
 * either further encoder feedback or a real loss of movement. */
static void check_turn_final_approach(void)
{
    const int observed_stop = 120085;
    for (int stalled = 0; stalled <= 1; ++stalled)
    {
        turn_start_test();
        for (int position = 0; position < observed_stop; position += 1024)
        {
            int gap = observed_stop - position;
            turn_slot();
            turn_frame(gap > 1024 ? 1024 : gap);
            assert(h60_turn_phase() == TURN_RUNNING);
        }
        struct h60_turn_report r = h60_turn_report();
        assert(r.progress == observed_stop && r.error == -2795);
        assert(r.duty_permille == 309u);
        turn_slot();
        assert(TIM1->ARR + 1u - TIM1->CCR1 == 309u);
        if (stalled)
        {
            for (unsigned ms = 0; ms < H60_TURN_STALL_MS; ms += H60_SAMPLE_MS)
            {
                assert(h60_turn_phase() == TURN_RUNNING);
                turn_slot();
                turn_frame(0);
            }
            turn_expect_off(TURN_STALL);
            continue;
        }
        /* Synthetic 100-count steps, then 95 counts of coast. */
        for (unsigned n = 0; n < 26; ++n)
        {
            turn_slot();
            turn_frame(100);
            r = h60_turn_report();
            assert(r.phase == TURN_RUNNING && r.duty_permille >= 300u);
        }
        assert(r.error == -195 && r.duty_permille == 300u);
        turn_slot();
        assert(TIM1->ARR + 1u - TIM1->CCR1 == 300u);
        turn_frame(100);
        assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
        turn_frame(95);
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
        assert(h60_turn_report().progress == 122880 && !h60_turn_report().error);
        turn_expect_off(TURN_DONE_RESULT);
    }
}

static void check_turn_single_count(void)
{
    /* Replay the FR test: FL moved by -1 logical count during the run. */
    turn_start_test();
    turn_frame(1791);
    ++TIM3->CNT; /* MB has inverted encoder polarity. */
    turn_slot();
    assert(h60_turn_phase() == TURN_RUNNING);
    turn_frame(2357 - 1791);
    assert(h60_turn_phase() == TURN_RUNNING && h60_turn_report().progress == 2357);
    /* A separate one-count change sampled first by the main loop. */
    ++TIM5->CNT;
    turn_frame(30);
    assert(h60_turn_phase() == TURN_RUNNING);
    struct h60_turn_report r = h60_turn_report();
    assert(r.other[DRIVE_MB].offset == 1 && r.other[DRIVE_MB].travel == 1);
    assert(r.other[DRIVE_MC].offset == 1 && r.other[DRIVE_MC].travel == 1);
    assert(!r.other[DRIVE_MD].travel && !r.other[DRIVE_MA].travel);
}

static void check_turn_other_limits(void)
{
    assert(H60_TURN_OTHER_MAX_OFFSET == 40 && H60_TURN_OTHER_MAX_TRAVEL == 400u);
    TIM_TypeDef *timers[] = {TIM2, TIM3, TIM5, TIM4};
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
    {
        if (i == DRIVE_MA) continue;
        TIM_TypeDef *tim = timers[i];
        for (int direction = -1; direction <= 1; direction += 2)
        {
            /* Cross zero in both directions. Neither the IRQ nor a frame
             * may count an unchanged observation twice or forget slow drift. */
            turn_boot();
            tim->CNT = direction > 0 ? UINT16_MAX : 0;
            turn_frame(0);
            turn_frame(0);
            assert(turn_arm() && turn_go());
            turn_slot();
            for (int n = 1; n <= H60_TURN_OTHER_MAX_OFFSET; ++n)
            {
                tim->CNT = (uint16_t)(tim->CNT + direction);
                if (n & 1) turn_slot();
                turn_frame(50);
                turn_slot();
                struct h60_turn_report r = h60_turn_report();
                assert(r.phase == TURN_RUNNING && r.progress == n * 50);
                assert(r.other[i].offset == n * direction && r.other[i].travel == (unsigned)n);
            }
            unsigned starts = h60_turn_report().starts;
            tim->CNT = (uint16_t)(tim->CNT + direction);
            if (direction > 0) h60_test_turn_tick(0);
            else turn_frame(50);
            assert(h60_turn_report().starts == starts);
            turn_expect_off(TURN_OTHER_WHEEL);
            assert(h60_turn_report().other[i].offset == direction * (H60_TURN_OTHER_MAX_OFFSET + 1));
        }
    }

    /* Changes that cancel before a frame still spend the travel allowance.
     * Check both trip paths and independent limits for all locked wheels. */
    for (unsigned irq = 0; irq < 2; ++irq)
    {
        turn_start_test();
        const unsigned slots = H60_TURN_TICKS_PER_MS * H60_SAMPLE_MS;
        for (unsigned n = 1; n <= H60_TURN_OTHER_MAX_TRAVEL; ++n)
        {
            TIM3->CNT = TIM4->CNT = TIM5->CNT = n & 1u;
            turn_slot();
            if (!(n % slots)) turn_frame(100);
            struct h60_turn_report r = h60_turn_report();
            assert(r.phase == TURN_RUNNING && r.other[DRIVE_MB].offset == (int)(n & 1u));
            assert(r.other[DRIVE_MB].travel == n && r.other[DRIVE_MC].travel == n &&
                   r.other[DRIVE_MD].travel == n);
        }
        unsigned starts = h60_turn_report().starts;
        TIM3->CNT ^= 1u;
        if (irq) h60_test_turn_tick(0);
        else turn_frame(100);
        assert(h60_turn_report().starts == starts);
        turn_expect_off(TURN_OTHER_WHEEL);
        struct h60_turn_report r = h60_turn_report();
        assert(r.other[DRIVE_MB].travel == 401u && r.other[DRIVE_MB].offset == 1);
    }

    turn_start_test();
    TIM5->CNT = 0x8000u;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_OTHER_WHEEL);
    assert(h60_turn_report().other[DRIVE_MC].travel == 32768u);

    /* No allowance before the first pulse, even between command and ISR. */
    turn_boot();
    assert(turn_arm());
    ++TIM3->CNT;
    turn_frame(0);
    turn_expect_off(TURN_OTHER_WHEEL);
    turn_boot();
    assert(turn_arm() && turn_go());
    turn_frame(1);
    assert(!h60_turn_report().starts);
    turn_expect_off(TURN_SAMPLE);
}

static void check_turn_cutoff(void)
{
    /* Feedback can run between the pin observation and OPM completion.
     * Permit the current hardware-bounded pulse only. Never skip its proof. */
    for (unsigned damaged = 0; damaged < 2; ++damaged)
    {
        turn_approach();
        turn_to_midpoint();
        unsigned starts = h60_turn_report().starts;
        turn_frame(1024);
        assert(TIM1->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN));
        turn_finish_pulse();
        if (damaged) TIM1->SR = TIM_SR_UIF;
        h60_test_turn_tick(0);
        assert(h60_locked() && h60_turn_report().starts == starts);
        if (damaged)
        {
            turn_expect_off(TURN_SAMPLE);
            continue;
        }
        assert(h60_turn_phase() == TURN_SETTLING);
        assert(h60_turn_report().confirmed == starts && h60_turn_report().pin_high == starts);
        turn_frame(1024);
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
        assert(h60_turn_report().progress == 122880 && !h60_turn_report().error);
        turn_expect_off(TURN_DONE_RESULT);
    }
    turn_approach();
    turn_frame(1024);
    turn_frame(1024 + H60_TURN_TOLERANCE + 1);
    for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
    turn_expect_off(TURN_RANGE);
    turn_approach();
    TIM4->CNT = H60_TURN_OTHER_MAX_OFFSET - 1;
    turn_frame(1024);
    ++TIM4->CNT;
    turn_frame(0);
    assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
    ++TIM4->CNT;
    turn_frame(0);
    turn_expect_off(TURN_OTHER_WHEEL);
    /* The output is already off during coast. Keep counting reversals
     * between the last two control frames, without starting another pulse. */
    turn_approach();
    for (unsigned n = 0; n < 9; ++n)
    {
        TIM3->CNT = n % 2u ? 0u : H60_TURN_OTHER_MAX_OFFSET;
        turn_slot();
    }
    turn_frame(1024);
    assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
    unsigned starts = h60_turn_report().starts;
    TIM3->CNT = 0;
    h60_test_turn_tick(0);
    assert(h60_turn_report().other[DRIVE_MB].travel == 400u);
    ++TIM3->CNT;
    h60_test_turn_tick(0);
    assert(h60_turn_report().starts == starts);
    turn_expect_off(TURN_OTHER_WHEEL);

    turn_approach();
    turn_frame(1024);
    turn_frame(-40);
    assert(h60_turn_phase() == TURN_SETTLING && h60_turn_report().rollback == 40u);
    turn_frame(-24);
    assert(h60_turn_phase() == TURN_SETTLING && h60_turn_report().max_retreat == 64);
    turn_frame(-1);
    turn_expect_off(TURN_REVERSE);

    /* Opposite edges inside a single frame cannot cancel each other. */
    turn_approach();
    turn_frame(1024);
    for (int n = 0; n < 4; ++n)
    {
        TIM2->CNT += 10;
        h60_test_turn_tick(0);
        TIM2->CNT -= 10;
        h60_test_turn_tick(0);
    }
    assert(h60_turn_report().rollback == 40u && h60_turn_phase() == TURN_SETTLING);
    for (int n = 0; n < 8; ++n)
    {
        TIM2->CNT += 11;
        h60_test_turn_tick(0);
        TIM2->CNT -= 11;
        h60_test_turn_tick(0);
    }
    assert(h60_turn_report().rollback == 128u && h60_turn_phase() == TURN_SETTLING);
    assert(h60_turn_report().max_retreat == 11u);
    --TIM2->CNT;
    h60_test_turn_tick(0);
    assert(h60_turn_report().rollback == 129u);
    turn_expect_off(TURN_REVERSE);
}

static void check_turn_interlocks(void)
{
    /* Power-on lock and terminal lock also supervise unexpected outputs. */
    turn_boot();
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN;
    TIM9->CCER = TIM_CCER_CC1E;
    turn_frame(0);
    assert(!TIM9->CCER);
    turn_expect_off(TURN_ROUTE);
    turn_start_test();
    RCC->AHB1ENR &= ~RCC_AHB1ENR_GPIOEEN;
    h60_test_turn_tick(0);
    assert(RCC->AHB1ENR & RCC_AHB1ENR_GPIOEEN);
    assert(((GPIOE->MODER >> 18) & 3u) == 1u);
    turn_expect_off(TURN_SWITCH);

    volatile uint32_t *unsafe[] = {&TIM1->RCR, &TIM1->SMCR, &TIM1->CR2, &TIM1->DIER};
    for (unsigned i = 0; i < sizeof(unsafe) / sizeof(unsafe[0]); ++i)
    {
        turn_start_test();
        *unsafe[i] = 1;
        h60_test_turn_tick(0);
        *unsafe[i] = 0;
        turn_expect_off(TURN_SAMPLE);
    }
    turn_start_test();
    TIM1->CCER |= TIM_CCER_CC2E;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_SAMPLE);
    turn_start_test();
    TIM5->CR1 = 0;
    turn_frame(25);
    turn_expect_off(TURN_ROUTE);
    turn_boot();
    TIM2->SMCR = 0;
    assert(!turn_arm() && h60_locked());
    turn_boot();
    assert(turn_arm());
    RCC->APB1ENR &= ~RCC_APB1ENR_TIM3EN;
    assert(!turn_go() && h60_locked());
    turn_boot();
    assert(turn_arm());
    ++TIM3->CNT;
    assert(!turn_go() && h60_locked());
    turn_boot();
    assert(turn_arm() && turn_go());
    ++TIM4->CNT;
    h60_test_turn_tick(0);
    assert(!h60_turn_report().starts);
    turn_expect_off(TURN_OTHER_WHEEL);
    turn_start_test();
    TIM2->CNT += 30;
    turn_slot();
    --TIM2->CNT;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_REVERSE);
    turn_start_test();
    TIM2->CNT += H60_TURN_MAX_STEP + 1;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_STEP);
    turn_start_test();
    GPIOB->IDR |= 1u << 14;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_SAMPLE);
    turn_start_test();
    h60_test_turn_tick(0);
    TIM1->CNT = 500;
    h60_test_turn_tick(1); /* MA output did not go high. */
    turn_expect_off(TURN_ROUTE);
}

static void check_turn_timing(void)
{
    /* Expired safety snapshots and a stale authorization cannot be reused. */
    turn_boot();
    turn_now += 2 * H60_SAMPLE_MS;
    assert(!turn_arm() && h60_locked());
    turn_boot();
    assert(turn_arm());
    turn_now += H60_TURN_WINDOW_MS;
    assert(!turn_go() && h60_locked());
    turn_boot();
    ++TIM2->CNT;
    assert(!turn_arm() && !turn_arm());
    turn_start_test();
    h60_turn_update(&bench_panel, &bench_vin, 1, ++turn_sequence, turn_now);
    turn_expect_off(TURN_SAMPLE);

    /* Stop at the target between 10 ms frames, with a non-zero origin. */
    turn_approach();
    TIM2->CNT = (uint16_t)(TIM2->CNT + 2048);
    unsigned starts = h60_turn_report().starts;
    h60_test_turn_tick(0);
    assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
    assert(h60_turn_report().starts == starts);
    turn_frame(0);
    assert(h60_turn_report().progress == 122880 && !h60_turn_report().error);
    /* Counting 15 samples alone is insufficient if the thread runs early. */
    for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n)
    {
        turn_now += H60_SAMPLE_MS - 1u;
        h60_turn_update(&bench_panel, &bench_vin, 1, ++turn_sequence, turn_now);
    }
    assert(h60_turn_phase() == TURN_SETTLING);
    turn_frame(0);
    turn_frame(0);
    turn_expect_off(TURN_DONE_RESULT);

    turn_approach();
    turn_to_midpoint();
    turn_frame(1024);
    GPIOE->IDR = 0;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_SWITCH);
    turn_boot();
    assert(turn_arm());
    char *wrong[] = {"h60_turn", "fire", "RR"};
    assert(!h60_turn_command(3, wrong));
    turn_expect_off(TURN_CANCELLED);
    turn_start_test();
    assert(!turn_go());
    turn_expect_off(TURN_CANCELLED);
}

static void check_turn_faults(void)
{
    turn_start_test();
    turn_frame(-1);
    turn_expect_off(TURN_REVERSE);
    turn_start_test();
    turn_frame(H60_TURN_MAX_STEP + 1);
    turn_expect_off(TURN_STEP);
    TIM_TypeDef *other[] = {TIM3, TIM4, TIM5};
    for (unsigned i = 0; i < 3; ++i)
    {
        turn_start_test();
        other[i]->CNT += H60_TURN_OTHER_MAX_OFFSET + 1;
        turn_frame(10);
        turn_expect_off(TURN_OTHER_WHEEL);
    }
    for (int step = 0; step <= 1; ++step)
    {
        turn_start_test();
        turn_frame(step * H60_TURN_MIN_PROGRESS);
        for (unsigned n = 0; n < H60_TURN_STALL_MS / H60_SAMPLE_MS; ++n) turn_frame(0);
        turn_expect_off(TURN_STALL);
    }
    turn_start_test();
    ++turn_sequence;
    turn_frame(10);
    turn_expect_off(TURN_SAMPLE);
    turn_start_test();
    struct h60_vin undervoltage = bench_vin;
    undervoltage.raw = 100;
    h60_turn_update(&bench_panel, &undervoltage, 1, ++turn_sequence, turn_now);
    turn_expect_off(TURN_ADC);
    turn_start_test();
    h60_turn_update(&bench_panel, &bench_vin, 0, ++turn_sequence, turn_now);
    turn_expect_off(TURN_IMU);
    for (unsigned pin = 0; pin < 3; ++pin)
    {
        turn_start_test();
        if (!pin) GPIOE->IDR = 0;
        else GPIOB->IDR ^= 1u << (pin - 1);
        h60_test_turn_tick(1);
        turn_expect_off(TURN_SWITCH);
    }
    turn_start_test();
    for (unsigned i = 1; i < H60_TURN_WATCHDOG_TICKS; ++i) turn_slot();
    turn_expect_off(TURN_WATCHDOG);
    turn_start_test();
    turn_now += H60_TURN_TIMEOUT_MS;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_TIMEOUT);
    turn_start_test();
    TIM1->SR = 0;
    h60_test_turn_tick(0);
    turn_expect_off(TURN_SAMPLE);
    turn_start_test();
    char *stop[] = {"h60_turn", "stop"};
    assert(h60_turn_command(2, stop));
    turn_expect_off(TURN_CANCELLED);
    turn_boot();
    assert(turn_arm());
    for (unsigned n = 0; n < H60_TURN_WINDOW_MS / H60_SAMPLE_MS; ++n)
    {
        turn_frame(0);
        for (unsigned k = 0; k < TEST_SAMPLE_TICKS; ++k) h60_test_turn_tick(0);
    }
    turn_expect_off(TURN_EXPIRED);

    /* A delayed feedback frame cannot be hidden by consecutive sequence IDs. */
    turn_start_test();
    turn_now += 2 * H60_SAMPLE_MS;
    turn_frame(10);
    turn_expect_off(TURN_SAMPLE);
}

static void check_turn_selection(void)
{
    char *invalid[] = {"", "MA", "FRR", "fr", "ALL", "FR FL", 0};
    turn_boot();
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
        assert(!turn_arm_wheel(invalid[i]) && h60_locked());
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        turn_boot();
        char *bad[] = {"h60_turn", "prepare", turn_cases[i].name, "DAP_5V"};
        assert(!h60_turn_command(3, bad) && !h60_turn_command(4, bad));
        assert(h60_turn_report().wheel == DRIVE_WHEELS && h60_locked());
        assert(turn_arm_wheel(turn_cases[i].name));
        assert(!turn_arm_wheel(turn_cases[(i + 1) % DRIVE_WHEELS].name));
        turn_expect_off(TURN_CANCELLED);
        for (unsigned j = 0; j < DRIVE_WHEELS; ++j)
        {
            turn_boot();
            char *name = turn_cases[i].name;
            assert(!turn_go_wheel(name) && h60_locked());
            assert(turn_arm_wheel(name) && h60_locked());
            assert(h60_turn_phase() == TURN_READY && h60_turn_report().wheel == i);
            if (i != j)
            {
                assert(!turn_go_wheel(turn_cases[j].name));
                assert(!turn_go_wheel(name) && !turn_arm_wheel(turn_cases[j].name));
                turn_expect_off(TURN_CANCELLED);
            }
            else
            {
                assert(turn_go_wheel(name) && h60_turn_phase() == TURN_RUNNING);
                assert(!turn_go_wheel(name));
                turn_expect_off(TURN_CANCELLED);
            }
        }
    }
}

static void start_wheel(unsigned wheel)
{
    const struct turn_fixture *c = &turn_cases[wheel];
    turn_boot();
    c->encoder->CNT = c->sign < 0 ? 500 : 65000;
    wheel_frame(c, 0);
    wheel_frame(c, 0);
    assert(turn_arm_wheel(c->name) && h60_locked());
    assert(h60_turn_report().wheel == wheel);
    assert(turn_go_wheel(c->name) && h60_turn_phase() == TURN_RUNNING);
    assert(h60_turn_report().starts == 0 && h60_turn_report().progress == 0);
    assert(!!(RCC->APB1ENR & RCC_APB1ENR_TIM12EN) == (c->pwm == TIM12));
    assert(!!(RCC->APB2ENR & RCC_APB2ENR_TIM9EN) == (c->pwm == TIM9));
    assert(!!(RCC->APB2ENR & RCC_APB2ENR_TIM1EN) == (c->pwm == TIM1));
    assert(((c->port->AFR[c->pin / 8] >> (4 * (c->pin % 8))) & 15u) == c->af);
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        const struct turn_fixture *p = &turn_cases[i];
        unsigned in2 = p->socket == DRIVE_MA ? 11 : p->pin + 1;
        assert(((p->port->MODER >> (2 * p->pin)) & 3u) == (wheel == i ? 2u : 1u));
        assert(((p->port->MODER >> (2 * in2)) & 3u) == 1u);
    }
}

/* TURN/7 FL. Only the logged cutoff, rollback and final positions are
 * measured. Reconstruct the missing frames and the second rollback. */
static void check_turn7_replay(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    start_wheel(DRIVE_FL);
    for (int n = 0; n < 109; ++n)
    {
        turn_slot();
        wheel_frame(c, 1000);
    }
    wheel_frame(c, 233);
    wheel_frame(c, 908);
    wheel_frame(c, 909);
    move_counter(c, 36);
    h60_test_turn_tick(0);
    struct h60_turn_report r = h60_turn_report();
    assert(r.phase == TURN_SETTLING && r.cutoff == 111086 && r.lead == 11810);
    assert(r.speed_counts_10ms == 908 && h60_locked());
    for (int i = 0; i < 12; ++i) wheel_frame(c, 1000);
    wheel_frame(c, 855);
    wheel_frame(c, -8);
    assert(h60_turn_report().progress == 123933);
    assert(h60_turn_phase() == TURN_SETTLING && h60_locked());
    wheel_frame(c, -10);
    for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
    struct h60_turn_report final = h60_turn_report();
    assert(final.starts == r.starts && final.settled && final.coast == 12837);
    assert(final.progress == 123923 && final.error == 1043 && final.rollback == 18u);
    turn_expect_off(TURN_DONE_RESULT);
}

/* TURN/6 logged lead 5001 at 833 counts/10 ms, cutoff 117881, final
 * 128750. Only the endpoints are measured. Interpolate the intervening
 * samples, then apply the same net coast at the new cutoff. */
static void check_turn_fl_measured_coast(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    const int coast = 128750 - 117881;
    for (int rollback = 0; rollback <= 1; ++rollback)
    {
        start_wheel(DRIVE_FL);
        for (int n = 0; n < 134; ++n)
        {
            for (unsigned tick = 0; tick < TEST_SAMPLE_TICKS; ++tick) turn_slot();
            wheel_frame(c, 833 + (n & 1));
            assert(h60_turn_phase() == TURN_RUNNING);
        }
        struct h60_turn_report r = h60_turn_report();
        assert(r.progress == 111689 && r.speed_counts_10ms == 833);
        move_counter(c, 355);
        turn_slot();
        assert(h60_turn_phase() == TURN_RUNNING);
        unsigned pulses = h60_turn_report().starts;
        move_counter(c, 1);
        h60_test_turn_tick(0);
        r = h60_turn_report();
        assert(h60_locked() && r.phase == TURN_SETTLING && r.cutoff == 112045);
        assert(r.lead == 10835 && r.confirmed == pulses && r.pin_high == pulses);
        wheel_frame(c, 0);
        int left = coast + 2 * rollback;
        for (int step = 833; left > 0; step -= 30)
        {
            assert(step > 0);
            int delta = step < left ? step : left;
            wheel_frame(c, delta);
            left -= delta;
        }
        if (rollback)
        {
            wheel_frame(c, -1);
            assert(h60_turn_phase() == TURN_SETTLING && h60_locked());
            wheel_frame(c, -1);
        }
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
        r = h60_turn_report();
        assert(r.settled && r.coast == coast && r.starts == pulses && !r.duty_permille);
        assert(r.cutoff + r.coast - r.target == 34 && r.reverse_step == -rollback);
        assert(r.rollback == 2u * (unsigned)rollback);
        turn_expect_off(TURN_DONE_RESULT);
    }
}

/* Synthetic speeds, not measured FL coast times. The prediction should
 * scale with speed, including for a crossing between two control frames. */
static void check_turn_fl_prediction(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    for (int speed = 512; speed <= 2048; speed *= 2)
    {
        int lead = speed == 512 ? 6656 : 12288;
        int stop = 122880 - lead;
        start_wheel(DRIVE_FL);
        for (int position = speed; position < stop; position += speed)
        {
            turn_slot();
            wheel_frame(c, speed);
            assert(h60_turn_phase() == TURN_RUNNING);
        }
        move_counter(c, speed - 1);
        turn_slot();
        assert(h60_turn_phase() == TURN_RUNNING);
        unsigned starts = h60_turn_report().starts;
        move_counter(c, 1);
        h60_test_turn_tick(0);
        assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
        struct h60_turn_report r = h60_turn_report();
        assert(r.starts == starts && r.confirmed == starts && r.pin_high == starts);
        assert(r.cutoff == stop && !r.coast && !r.settled);
        assert(r.speed_counts_10ms == (unsigned)speed && r.lead == (unsigned)lead);
        wheel_frame(c, 0);
        assert(h60_turn_report().progress == stop);
        wheel_frame(c, lead / 2);
        wheel_frame(c, lead / 2);
        for (unsigned i = 0; i < H60_TURN_SETTLE_SAMPLES; ++i) wheel_frame(c, 0);
        r = h60_turn_report();
        assert(r.progress == 122880 && !r.error && r.coast == lead && r.settled);
        assert(!r.reverse_step && r.starts == starts);
        turn_expect_off(TURN_DONE_RESULT);
    }
}

static void check_turn_wheels(void)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        const struct turn_fixture *c = &turn_cases[w];
        start_wheel(w);
        if (w == DRIVE_FR) h60_test_turn_coast_disable(1);
        /* Two wraps in either direction. Interleave the 4 kHz IRQ with the
         * 10 ms frames so a second integration of an IRQ step is visible. */
        int last = w == DRIVE_FL ? 108 : 119;
        for (int frame = 1; frame <= last; ++frame)
        {
            for (unsigned tick = 0; tick < TEST_SAMPLE_TICKS; ++tick)
            {
                if (tick == 1 || tick == 20) move_counter(c, 256);
                turn_slot();
            }
            wheel_frame(c, 512);
            struct h60_turn_report r = h60_turn_report();
            assert(r.wheel == w && r.target == 122880 && r.progress == 1024 * frame);
            assert(r.other[c->socket].offset == 0 && r.other[c->socket].travel == 0);
            if (frame <= 90) assert(r.duty_permille == 400);
            if (frame == 105) assert(r.duty_permille == 350);
            if (frame < last) assert(r.phase == TURN_RUNNING);
        }
        assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
        assert(h60_turn_report().cutoff == last * 1024);
        for (int i = last; i < 119; ++i) wheel_frame(c, 1024);
        wheel_frame(c, 1024 + 874);
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
        struct h60_turn_report r = h60_turn_report();
        assert(r.wheel == w && r.progress == 123754 && r.error == 874);
        assert(r.starts == (unsigned)last * TEST_SAMPLE_TICKS && r.starts == r.pin_high && r.starts == r.confirmed);
        assert(r.phase == TURN_DONE && r.result == TURN_DONE_RESULT && !r.duty_permille);
        for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
            assert(!turn_arm_wheel(turn_cases[i].name) && !turn_go_wheel(turn_cases[i].name));
        turn_expect_off(TURN_DONE_RESULT);
    }
}

static void check_turn_wheel_cutoff(void)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        const struct turn_fixture *c = &turn_cases[w];
        start_wheel(w);
        if (w == DRIVE_FR) h60_test_turn_coast_disable(1);
        unsigned last = w == DRIVE_FL ? 108u : 119u;
        for (unsigned frame = 1; frame < last; ++frame)
        {
            turn_slot();
            wheel_frame(c, 1024);
        }
        /* The last pulse is in flight on the selected timer when the frame
         * requests cutoff. Confirm it once without issuing another pulse. */
        turn_to_midpoint();
        wheel_frame(c, 1024);
        assert(c->pwm->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN));
        turn_finish_pulse();
        h60_test_turn_tick(0);
        struct h60_turn_report r = h60_turn_report();
        assert(h60_locked() && r.phase == TURN_SETTLING && r.starts == last);
        assert(r.confirmed == r.starts && r.pin_high == r.starts);
        for (unsigned i = last; i < 120; ++i) wheel_frame(c, 1024);
        assert(h60_turn_report().progress == 122880 && !h60_turn_report().error);
        move_counter(&turn_cases[(w + 1) % DRIVE_WHEELS], 41);
        h60_test_turn_tick(0);
        turn_expect_off(TURN_OTHER_WHEEL);
    }
}

/* TURN/5 FL measured +128384 at REVERSE and +128381 once still.
 * Only the endpoints were logged. Use synthetic forward steps and coast
 * to distinguish deceleration, rollback after cutoff and excessive travel. */
static void check_turn_fl_settling(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    const int fault_position = 128384, settled_position = 128381;
    for (int rollback = 0; rollback <= 1; ++rollback)
    {
        start_wheel(DRIVE_FL);
        for (unsigned frame = 0; frame < 104; ++frame)
        {
            turn_slot();
            wheel_frame(c, 1024);
        }
        /* Slower forward motion between IRQs and across frame boundaries. */
        move_counter(c, 10);
        turn_slot();
        move_counter(c, 1);
        turn_slot();
        wheel_frame(c, 809);
        assert(h60_turn_phase() == TURN_RUNNING);
        turn_slot();
        wheel_frame(c, 680);
        assert(h60_turn_phase() == TURN_RUNNING);
        /* Reach 110592 with a pair of full-speed samples at cutoff. */
        turn_slot();
        wheel_frame(c, 548);
        for (int i = 0; i < 2; ++i)
        {
            turn_slot();
            wheel_frame(c, 1024);
        }
        struct h60_turn_report cutoff = h60_turn_report();
        assert(cutoff.phase == TURN_SETTLING && h60_locked() && !cutoff.duty_permille);
        assert(cutoff.cutoff == 110592 && cutoff.lead == 12288);
        assert(cutoff.starts == cutoff.confirmed && cutoff.starts == cutoff.pin_high);
        /* Deliberately long coast, reaching the recorded failure endpoints. */
        for (int step = 1050; step >= 150; step -= 32)
        {
            h60_test_turn_tick(0);
            wheel_frame(c, step);
            assert(h60_turn_phase() == TURN_SETTLING && h60_locked());
        }
        int end = rollback ? fault_position + 1 : settled_position;
        assert(end > h60_turn_report().progress);
        wheel_frame(c, end - (int)h60_turn_report().progress);
        assert(h60_turn_phase() == TURN_SETTLING && h60_locked());
        if (rollback)
        {
            wheel_frame(c, -1);
            assert(h60_turn_report().progress == fault_position);
            assert(h60_turn_report().error == fault_position - 122880);
            assert(h60_turn_report().reverse_step == -1 && !h60_turn_report().settled);
            wheel_frame(c, settled_position - fault_position);
            assert(h60_turn_report().progress == settled_position);
            for (unsigned i = 1; i < H60_TURN_SETTLE_SAMPLES; ++i) wheel_frame(c, 0);
            assert(!h60_turn_report().settled && h60_locked());
            wheel_frame(c, 0);
            struct h60_turn_report r = h60_turn_report();
            assert(r.phase == TURN_FAULT && r.result == TURN_RANGE && r.settled);
            assert(r.cutoff + r.coast == settled_position && r.rollback == 4u);
            assert(r.progress == settled_position && r.error == settled_position - 122880);
            wheel_frame(c, 5);
            assert(h60_turn_report().coast == r.coast);
            turn_expect_off(TURN_RANGE);
        }
        else
        {
            for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
            assert(h60_turn_report().progress == settled_position);
            assert(h60_turn_report().error == settled_position - 122880);
            assert(h60_turn_report().settled && h60_turn_report().coast == 17789);
            turn_expect_off(TURN_RANGE);
        }
        assert(h60_turn_report().starts == cutoff.starts);
    }
}

/* A variable frame duration must not be mistaken for extra velocity. */
static void check_turn_fl_gaps(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    start_wheel(DRIVE_FL);
    for (int i = 0; i < 6; ++i)
    {
        turn_slot();
        int gap = i % 2 ? 6 : 14;
        turn_now += gap - H60_SAMPLE_MS;
        wheel_frame(c, gap * 60);
        struct h60_turn_report r = h60_turn_report();
        assert(r.phase == TURN_RUNNING && r.speed_counts_10ms == 600);
        assert(r.lead == 7800 && !r.cutoff);
    }
    turn_slot();
    wheel_frame(c, -1);
    assert(h60_turn_report().reverse_step == -1 && !h60_turn_report().cutoff);
    turn_expect_off(TURN_REVERSE);
}

static void check_turn_fl_coast(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    /* Independent coast distances, including the old synthetic 6049-count
     * coast, both tolerance boundaries and an early stop. No correction pulse. */
    static const int distances[] = {0, 1898, 5501, 6049, 6729, 9830, 9831, 10869, 14745, 14746};
    for (unsigned i = 0; i < sizeof(distances) / sizeof(distances[0]); ++i)
    {
        start_wheel(DRIVE_FL);
        for (unsigned n = 0; n < 108; ++n)
        {
            turn_slot();
            wheel_frame(c, 1024);
        }
        unsigned starts = h60_turn_report().starts;
        assert(h60_locked() && h60_turn_report().cutoff == 110592);
        int left = distances[i];
        for (int step = 1000; left > 0; step -= 30)
        {
            assert(step > 0);
            int delta = step < left ? step : left;
            h60_test_turn_tick(0);
            wheel_frame(c, delta);
            left -= delta;
            assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
        }
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
        struct h60_turn_report r = h60_turn_report();
        assert(r.settled && r.starts == starts && r.coast == distances[i]);
        assert(r.error == distances[i] - 12288 && r.progress == 110592 + distances[i]);
        turn_expect_off(r.error < -2457 || r.error > 2457 ? TURN_RANGE : TURN_DONE_RESULT);
    }
}

static void check_turn_fl_cutoff_faults(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    for (unsigned fault = 0; fault < 5; ++fault)
    {
        start_wheel(DRIVE_FL);
        for (int n = 0; n < 107; ++n)
        {
            turn_slot();
            wheel_frame(c, 1024);
        }
        turn_to_midpoint();
        wheel_frame(c, 1024);
        assert(c->pwm->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN));
        turn_finish_pulse();
        if (!fault) c->pwm->SR = TIM_SR_UIF;
        move_counter(c, 7);
        h60_test_turn_tick(0);
        struct h60_turn_report r = h60_turn_report();
        assert(r.starts == 108 && h60_locked());
        if (!fault)
        {
            assert(!r.cutoff && !r.settled);
            turn_expect_off(TURN_SAMPLE);
            continue;
        }
        assert(r.cutoff == 110599 && r.starts == r.confirmed);
        /* A net positive frame still backed up from the IRQ cutoff. */
        wheel_frame(c, -1);
        r = h60_turn_report();
        assert(r.phase == TURN_SETTLING && r.reverse_step == -1 && r.coast == -1);
        wheel_frame(c, -64);
        assert(h60_turn_report().result == TURN_REVERSE);
        if (fault == 1) ++turn_sequence;
        if (fault == 2) turn_now += H60_SAMPLE_MS;
        if (fault == 3) move_counter(c, H60_TURN_MAX_STEP + 1);
        if (fault == 4) move_counter(c, -H60_TURN_MAX_STEP - 1);
        for (unsigned n = 0; n <= H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
        assert(!h60_turn_report().settled && h60_turn_report().starts == 108);
        turn_expect_off(TURN_REVERSE);
    }
}

static void check_turn_wheel_faults(void)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        const struct turn_fixture *c = &turn_cases[w];
        start_wheel(w);
        move_counter(c, 1);
        h60_test_turn_tick(0);
        assert(!h60_turn_report().starts);
        turn_expect_off(TURN_SAMPLE);
        start_wheel(w);
        turn_slot();
        move_counter(c, 30);
        turn_slot();
        move_counter(c, -1);
        h60_test_turn_tick(0);
        turn_expect_off(TURN_REVERSE);
        start_wheel(w);
        turn_slot();
        wheel_frame(c, -1);
        turn_expect_off(TURN_REVERSE);
        start_wheel(w);
        turn_slot();
        move_counter(c, H60_TURN_MAX_STEP + 1);
        h60_test_turn_tick(0);
        turn_expect_off(TURN_STEP);
        start_wheel(w);
        turn_slot();
        c->pwm->SR = TIM_SR_UIF | (w == DRIVE_FL ? TIM_SR_CC1IF : TIM_SR_CC3IF);
        h60_test_turn_tick(0);
        turn_expect_off(TURN_SAMPLE);
        start_wheel(w);
        h60_test_turn_tick(0);
        c->pwm->CNT = 500;
        /* PE14 and PB14 have the same bit number but different bridges. */
        c->port->IDR |= 1u << c->pin;
        if (c->port == GPIOB) GPIOE->IDR |= 1u << 14;
        else GPIOB->IDR |= 1u << 14;
        h60_test_turn_tick(1);
        turn_expect_off(TURN_ROUTE);
        start_wheel(w);
        turn_slot();
        c->pwm->CCER |= TIM_CCER_CC2E;
        h60_test_turn_tick(0);
        turn_expect_off(TURN_SAMPLE);
        start_wheel(w);
        turn_slot();
        GPIOE->IDR &= ~1u;
        h60_test_turn_tick(1);
        turn_expect_off(TURN_SWITCH);
        start_wheel(w);
        for (unsigned n = 0; n < H60_TURN_WATCHDOG_TICKS; ++n) turn_slot();
        turn_expect_off(TURN_WATCHDOG);
        start_wheel(w);
        turn_slot();
        for (unsigned n = 0; n < H60_TURN_STALL_MS / H60_SAMPLE_MS; ++n) wheel_frame(c, 0);
        turn_expect_off(TURN_STALL);
        for (unsigned j = 0; j < DRIVE_WHEELS; ++j)
        {
            if (j == w) continue;
            const struct turn_fixture *other = &turn_cases[j];
            start_wheel(w);
            turn_slot();
            move_counter(other, 40);
            wheel_frame(c, 100);
            assert(h60_turn_phase() == TURN_RUNNING);
            assert(h60_turn_report().other[other->socket].offset == 40 * other->sign);
            move_counter(other, 1);
            h60_test_turn_tick(0);
            turn_expect_off(TURN_OTHER_WHEEL);
            start_wheel(w);
            turn_slot();
            for (unsigned n = 0; n < 10; ++n)
            {
                move_counter(other, n & 1u ? -40 : 40);
                turn_slot();
            }
            assert(h60_turn_phase() == TURN_RUNNING);
            assert(h60_turn_report().other[other->socket].travel == 400);
            move_counter(other, 1);
            wheel_frame(c, 10);
            turn_expect_off(TURN_OTHER_WHEEL);
        }
    }
}

/* Measured TURN/8 endpoints. Missing samples and the distribution of the
 * 41 reverse counts are synthetic. Test the worst monotone case too. */
static void check_turn9_replay(void)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    for (int wiggle = 0; wiggle <= 1; ++wiggle)
    {
        start_wheel(DRIVE_FL);
        for (int n = 0; n < 109; ++n)
        {
            turn_slot();
            wheel_frame(c, 1000);
        }
        wheel_frame(c, 739);
        wheel_frame(c, 875);
        wheel_frame(c, 876);
        move_counter(c, 19);
        h60_test_turn_tick(0);
        struct h60_turn_report r = h60_turn_report();
        assert(r.phase == TURN_SETTLING && r.cutoff == 111509 && r.lead == 11381);
        assert(r.speed_counts_10ms == 875 && h60_locked());
        for (int i = 0; i < 11; ++i) wheel_frame(c, 1000);
        wheel_frame(c, 833 - wiggle * 40);
        for (int i = 0; i < 41; ++i)
        {
            if (wiggle && i < 40) move_counter(c, 1);
            h60_test_turn_tick(0);
            move_counter(c, -1);
            h60_test_turn_tick(0);
            if (i % 10 == 9) wheel_frame(c, 0);
        }
        wheel_frame(c, 0);
        assert(h60_turn_report().progress == 123301 && h60_turn_report().rollback == 41);
        assert(h60_turn_phase() == TURN_SETTLING && h60_locked());
        wheel_frame(c, -5);
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
        struct h60_turn_report final = h60_turn_report();
        assert(final.starts == r.starts && final.settled && final.coast == 11787);
        assert(final.progress == 123296 && final.error == 416 && final.rollback == 46);
        /* The last +1 peak precedes two -1 edges and the final -5. */
        assert(final.max_retreat == (wiggle ? 7u : 46u));
        turn_expect_off(TURN_DONE_RESULT);
    }
}

static void check_turn9_sequence(void)
{
    static const unsigned order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    turn_boot();
    assert(!turn_prepare("SEQ4", "REV", "360") && !turn_prepare("SEQ4", "FWD", "180"));
    assert(!turn_go_wheel("SEQ4") && h60_locked());
    assert(turn_arm_wheel("SEQ4") && h60_locked() && turn_go_wheel("SEQ4"));
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        const struct turn_fixture *c = &turn_cases[order[i]];
        struct h60_turn_report r = h60_turn_report();
        assert(r.phase == TURN_RUNNING && r.wheel == order[i] && !r.reverse);
        assert(!r.starts && !r.progress && !r.rollback && r.target == 122880);
        assert(r.sequence == i + 1 && !h60_turn_completed(i, &r));
        const unsigned expected_pulses = order[i] == DRIVE_FR ? 113u : 108u;
        const int expected_cutoff = order[i] == DRIVE_FR ? 115712 : 110592;
        const unsigned coast_steps = order[i] == DRIVE_FR ? 7u : 12u;
        for (unsigned n = 0; n < expected_pulses; ++n)
        {
            turn_slot();
            wheel_frame(c, 1024);
        }
        r = h60_turn_report();
        assert(r.phase == TURN_SETTLING && r.cutoff == expected_cutoff && h60_locked());
        assert(r.starts == expected_pulses && r.confirmed == r.starts && r.pin_high == r.starts);
        for (unsigned n = 0; n < coast_steps; ++n) wheel_frame(c, 1024);
        wheel_frame(c, -(int)(i + 1));
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
        assert(h60_locked() && h60_turn_report().settled);
        if (i + 1 == DRIVE_WHEELS) break;
        assert(H60_TURN_GAP_MS == 500u);
        for (unsigned n = 0; n < H60_TURN_GAP_MS / H60_SAMPLE_MS; ++n)
        {
            assert(h60_turn_phase() == TURN_GAP);
            assert(h60_locked() && h60_turn_report().wheel == order[i]);
            h60_test_turn_tick(0);
            wheel_frame(c, 0);
        }
    }
    assert(h60_turn_phase() == TURN_DONE && !turn_go_wheel("SEQ4"));
    struct h60_turn_report history;
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        assert(h60_turn_completed(i, &history) && history.wheel == order[i]);
        assert(history.phase == TURN_DONE && history.result == TURN_DONE_RESULT);
        assert(history.sequence == i + 1 && history.rollback == i + 1);
        assert(i != 0 || history.error == -1);
        assert(i != 1 || history.error == -2);
        assert(i != 2 || history.error == -3);
        assert(i != 3 || history.error == -4);
        assert(history.progress == 122880 + history.error);
        unsigned expected_pulses = order[i] == DRIVE_FR ? 113u : 108u;
        assert(history.starts == expected_pulses && history.confirmed == expected_pulses &&
               history.pin_high == expected_pulses);
    }
    assert(!h60_turn_completed(4, &history) && !h60_turn_completed(0, 0));
    turn_expect_off(TURN_DONE_RESULT);
}

/* Inject one fault at a time while all bridge inputs must remain low. */
static void sequence_first(int overshoot)
{
    const struct turn_fixture *c = &turn_cases[DRIVE_FL];
    turn_boot();
    assert(turn_arm_wheel("SEQ4") && turn_go_wheel("SEQ4"));
    for (int n = 0; n < 108; ++n)
    {
        turn_slot();
        wheel_frame(c, 1024);
    }
    for (int n = 0; n < 12; ++n) wheel_frame(c, 1024);
    if (overshoot) wheel_frame(c, overshoot);
    for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
    assert(h60_locked());
}

static void check_turn9_abort(void)
{
    struct h60_turn_report history;
    char *stop[] = {"h60_turn", "stop"};
    char *bad[] = {"h60_turn", "prepare", "SEQ4", "FWD", "360", "DAP_5V"};
    turn_boot();
    assert(!h60_turn_command(6, bad) && !turn_arm_wheel("ALL"));
    assert(!turn_arm_wheel("seq4") && !turn_arm_wheel("SEQ4X"));
    assert(!h60_turn_completed(0, &history));
    assert(turn_arm_wheel("SEQ4") && !turn_go_wheel("FL"));
    turn_expect_off(TURN_CANCELLED);
    turn_boot();
    assert(turn_arm_wheel("FL") && !turn_go_wheel("SEQ4"));
    turn_expect_off(TURN_CANCELLED);
    turn_boot();
    assert(turn_arm_wheel("SEQ4"));
    turn_now += H60_TURN_WINDOW_MS;
    assert(!turn_go_wheel("SEQ4"));
    turn_expect_off(TURN_EXPIRED);
    sequence_first(H60_TURN_TOLERANCE + 1);
    assert(!h60_turn_completed(0, &history));
    turn_expect_off(TURN_RANGE);

    const enum h60_turn_result expected[] = {
        TURN_SWITCH, TURN_SWITCH, TURN_SWITCH, TURN_ADC, TURN_IMU, TURN_SAMPLE,
        TURN_WATCHDOG, TURN_CANCELLED, TURN_CANCELLED, TURN_OTHER_WHEEL,
        TURN_OTHER_WHEEL, TURN_ROUTE, TURN_ROUTE, TURN_TIMEOUT
    };
    for (unsigned i = 0; i < sizeof(expected) / sizeof(*expected); ++i)
    {
        sequence_first(0);
        struct h60_vin low = bench_vin;
        low.mv = 10000;
        for (unsigned n = 1; n < H60_TURN_GAP_MS / H60_SAMPLE_MS; ++n)
            turn_frame(0);
        assert(h60_locked() && h60_turn_phase() == TURN_GAP);
        assert(h60_turn_report().result != TURN_DONE_RESULT);
        switch (i)
        {
        case 0: GPIOE->IDR = 0; h60_test_turn_tick(1); break;
        case 1: GPIOB->IDR ^= 1; h60_test_turn_tick(0); break;
        case 2: GPIOB->IDR ^= 2; turn_frame(0); break;
        case 3: case 4:
            turn_now += H60_SAMPLE_MS;
            h60_turn_update(&bench_panel, i == 3 ? &low : &bench_vin, i != 4,
                            ++turn_sequence, turn_now);
            break;
        case 5: ++turn_sequence; turn_frame(0); break;
        case 6:
            for (unsigned n = 0; n < H60_TURN_WATCHDOG_TICKS; ++n) h60_test_turn_tick(0);
            break;
        case 7: assert(h60_turn_command(2, stop)); break;
        case 8: assert(!turn_go_wheel("SEQ4")); break;
        case 9: ++TIM3->CNT; h60_test_turn_tick(0); --TIM3->CNT; break;
        case 10: turn_frame(1); break;
        case 11: TIM5->CR1 = 0; h60_test_turn_tick(0); break;
        case 12: RCC->APB2ENR |= RCC_APB2ENR_TIM9EN; turn_frame(0); break;
        case 13: turn_now += H60_TURN_TIMEOUT_MS; h60_test_turn_tick(0); break;
        }
        assert(h60_turn_report().wheel == DRIVE_FL && h60_turn_report().starts == 108);
        assert(h60_turn_completed(0, &history) && history.phase == TURN_DONE);
        assert(!h60_turn_completed(1, &history) && history.progress == 122880);
        turn_expect_off(expected[i]);
        for (int n = 0; n < 55; ++n) turn_frame(0);
        assert(h60_locked() && !turn_arm_wheel("SEQ4") && !turn_go_wheel("SEQ4"));
    }

    for (int i = 0; i < 6; ++i)
    {
        sequence_first(0);
        for (unsigned n = 0; n < H60_TURN_GAP_MS / H60_SAMPLE_MS; ++n) turn_frame(0);
        assert(h60_turn_report().wheel == DRIVE_FR && !h60_turn_report().starts);
        turn_slot();
        assert(h60_turn_report().starts == 1);
        if (!i) turn_frame(-1);
        if (i == 1) { TIM3->CNT += 41; h60_test_turn_tick(0); }
        if (i == 2) { TIM1->SR = 0; h60_test_turn_tick(0); }
        if (i == 3)
            for (int n = 0; n < 20; ++n) turn_frame(0);
        if (i == 4)
        {
            /* Less than 30 s since FR started, but the group has timed out. */
            turn_now += H60_TURN_TIMEOUT_MS - 1000;
            h60_test_turn_tick(0);
        }
        if (i == 5) { GPIOE->IDR = 0; h60_test_turn_tick(1); }
        assert(h60_turn_completed(0, &history) && !h60_turn_completed(1, &history));
        turn_expect_off(!i ? TURN_REVERSE : i == 1 ? TURN_OTHER_WHEEL : i == 2 ? TURN_SAMPLE :
                        i == 3 ? TURN_STALL : i == 4 ? TURN_TIMEOUT : TURN_SWITCH);
    }
}

static void check_turn8_selection(void)
{
    char *old[] = {"h60_turn", "prepare", "FR", "BATTERY_ONLY"};
    char *bad[] = {"h60_turn", "prepare", "FR", "FWD", "180", "DAP_5V"};
    turn_boot();
    assert(!h60_turn_command(4, old) && !h60_turn_command(6, bad));
    assert(!turn_prepare("FR", "REV", "90") && !turn_prepare("FL", "FWD", "0360"));
    assert(!turn_prepare("FR", "rev", "180") && !turn_prepare("FR", 0, "360"));
    assert(!turn_prepare("FR", "FWD", 0) && h60_locked());
    for (int mismatch = 0; mismatch < 2; ++mismatch)
    {
        turn_boot();
        assert(turn_prepare("FL", "REV", "180"));
        assert(!turn_fire("FL", mismatch ? "REV" : "FWD", mismatch ? "360" : "180"));
        turn_expect_off(TURN_CANCELLED);
    }
}

static void check_turn8_matrix(void)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    for (int rev = 0; rev <= 1; ++rev)
    for (int half = 0; half <= 1; ++half)
    {
        const struct turn_fixture *c = &turn_cases[w];
        char *dir = rev ? "REV" : "FWD", *angle = half ? "180" : "360";
        int sign = rev ? -1 : 1, target = half ? 61440 : 122880;
        const int simulated_step = 1024;
        int lead = simulated_step;
        if (!rev && w == DRIVE_FL)
            lead = (int)H60_TURN_FL_MAX_LEAD;
        else if (!rev && w == DRIVE_FR)
            lead = (int)H60_TURN_FR_COAST_MS * simulated_step / (int)H60_SAMPLE_MS;
        turn_boot();
        c->encoder->CNT = c->sign * sign < 0 ? 500 : 65000;
        wheel_frame(c, 0);
        wheel_frame(c, 0);
        assert(turn_prepare(c->name, dir, angle) && h60_locked());
        struct h60_turn_report r = h60_turn_report();
        assert(r.wheel == w && r.reverse == rev && r.target == target && !r.starts);
        assert(turn_fire(c->name, dir, angle));
        for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
        for (int side = 0; side <= 1; ++side)
        {
            const struct turn_fixture *p = &turn_cases[i];
            unsigned pin = fixture_pin(p, side);
            unsigned mode = (p->port->MODER >> (2u * pin)) & 3u;
            assert(mode == (i == w && side == rev ? 2u : 1u));
        }
        for (int pos = 0; pos < target - lead; pos += 1024)
        {
            turn_slot();
            move_counter(c, 512 * sign);
            turn_slot();
            wheel_frame(c, 512 * sign);
            assert(h60_turn_report().progress == pos + 1024);
        }
        r = h60_turn_report();
        assert(h60_locked() && r.phase == TURN_SETTLING && r.cutoff == target - lead);
        assert(r.starts && r.starts == r.confirmed && r.starts == r.pin_high);
        for (int left = lead; left; left -= 1024) wheel_frame(c, 1024 * sign);
        wheel_frame(c, -sign);
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) wheel_frame(c, 0);
        assert(h60_turn_report().error == -1 && h60_turn_report().starts == r.starts);
        turn_expect_off(TURN_DONE_RESULT);

        turn_boot();
        assert(turn_prepare(c->name, dir, angle) && turn_fire(c->name, dir, angle));
        turn_slot();
        move_counter(c, -sign);
        h60_test_turn_tick(0);
        turn_expect_off(TURN_REVERSE);
    }
}

static void check_turn8_faults(void)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    for (int fault = 0; fault < 5; ++fault)
    {
        const struct turn_fixture *c = &turn_cases[w];
        turn_boot();
        assert(turn_prepare(c->name, "REV", "180") && turn_fire(c->name, "REV", "180"));
        turn_slot();
        if (!fault)
            c->pwm->SR = TIM_SR_UIF | (w == DRIVE_FL ? TIM_SR_CC3IF : TIM_SR_CC1IF);
        if (fault == 1) c->pwm->CCER |= TIM_CCER_CC1E;
        if (fault == 2) move_counter(&turn_cases[(w + 1) % DRIVE_WHEELS], -41);
        if (fault == 3) GPIOE->IDR &= ~1u;
        if (fault == 4) move_counter(c, -(H60_TURN_MAX_STEP + 1));
        h60_test_turn_tick(0);
        assert(h60_turn_report().starts == 1u);
        turn_expect_off(fault < 2 ? TURN_SAMPLE : fault == 2 ? TURN_OTHER_WHEEL :
                        fault == 3 ? TURN_SWITCH : TURN_STEP);
    }

    turn_approach();
    turn_frame(1024);
    for (unsigned n = 1; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
    ++TIM2->CNT;
    h60_test_turn_tick(0);
    --TIM2->CNT;
    h60_test_turn_tick(0);
    turn_frame(0);
    for (unsigned n = 1; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
    assert(h60_turn_phase() == TURN_SETTLING && h60_turn_report().rollback == 1u);
    turn_frame(0);
    turn_expect_off(TURN_DONE_RESULT);

    turn_approach();
    turn_frame(1024);
    TIM2->CNT -= 65;
    h60_test_turn_tick(0);
    struct h60_turn_report trip = h60_turn_report();
    assert(trip.result == TURN_REVERSE && trip.progress == 121791 && trip.coast == -65);
    turn_frame(-2);
    for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
    assert(h60_turn_report().settled && h60_turn_report().coast == -67);
    assert(h60_turn_report().progress == trip.progress);
    turn_expect_off(TURN_REVERSE);
}

static void check_wheel_rpm(void)
{
    struct drive_feedback f = {0};
    uint16_t raw[] = {0, 0, 0, 0};
    drive_sample_timed(&f, raw, UINT32_MAX - 4u);
    assert(!f.rpm_valid);
    raw[DRIVE_MA] = 1024;
    raw[DRIVE_MB] = (uint16_t)-2048;
    raw[DRIVE_MC] = (uint16_t)-1024;
    raw[DRIVE_MD] = 2048;
    drive_sample_timed(&f, raw, 5);
    assert(f.rpm_valid && f.dt_ms == 10);
    assert(f.rpm_x100[DRIVE_FL] == 10000 && f.rpm_x100[DRIVE_RL] == -10000);
    assert(f.rpm_x100[DRIVE_FR] == 5000 && f.rpm_x100[DRIVE_RR] == -5000);
    raw[DRIVE_MA] += 512;
    drive_sample_timed(&f, raw, 10);
    assert(f.rpm_valid && f.rpm_x100[DRIVE_FR] == 5000);
    drive_sample_timed(&f, raw, 10);
    assert(!f.rpm_valid && !f.rpm_x100[DRIVE_FR]);
    drive_sample_timed(&f, raw, 30);
    assert(!f.rpm_valid);
    raw[DRIVE_MB] += 32768u;
    drive_sample_timed(&f, raw, 40);
    assert(!f.rpm_valid);
    drive_sample_timed(&f, raw, 50);
    assert(f.rpm_valid && !f.rpm_x100[DRIVE_FL]);
    raw[DRIVE_MA] += H60_TURN_MAX_STEP + 1;
    drive_sample_timed(&f, raw, 60);
    assert(!f.rpm_valid && !f.rpm_x100[DRIVE_FR]);
}

static void check_half_range(void)
{
    for (int error = 1228; error <= 1229; ++error)
    {
        turn_boot();
        assert(turn_prepare("FR", "REV", "180") && turn_fire("FR", "REV", "180"));
        for (int n = 0; n < 59; ++n)
        {
            turn_slot();
            turn_frame(-1024);
        }
        assert(h60_turn_phase() == TURN_SETTLING && h60_locked());
        turn_frame(-1024 - error);
        for (unsigned n = 0; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
        assert(h60_turn_report().error == error);
        turn_expect_off(error == 1228 ? TURN_DONE_RESULT : TURN_RANGE);
    }
}

static char *ticket_text(unsigned n);

/* Replay the first reverse edge on RL in TURN/10, without suppressing
 * persistent reverse motion on any of the four independent channels. */
static void check_move_start(void)
{
    struct drive_guard guard = {0};
    assert(drive_guard_step(&guard, -1, 4));
    assert(guard.reverse == 1 && guard.position == -1);
    assert(drive_guard_step(&guard, 38, 9));
    assert(!drive_guard_step(&guard, -1, 10));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 1));
    assert(drive_guard_step(&guard, -1, 2));
    assert(!drive_guard_step(&guard, -1, 3));
    guard = (struct drive_guard){0};
    assert(!drive_guard_step(&guard, -9, 2));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 4));
    assert(!drive_guard_step(&guard, 0, 60));
    guard = (struct drive_guard){0};
    for (int n = 0; n < 8; ++n)
    {
        assert(drive_guard_step(&guard, -1, n));
        assert(drive_guard_step(&guard, 1, n));
    }
    assert(!drive_guard_step(&guard, -1, 9));
    /* With no prior edges the PWM ramp can outlast the early window.
     * Bound total reverse travel and the recovery deadline separately. */
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 60));
    assert(drive_guard_step(&guard, 0, 199));
    assert(!drive_guard_step(&guard, 0, 200));
    assert(guard.fault == DRIVE_GUARD_RECOVERY_TIME);
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 111));
    assert(drive_guard_step(&guard, 1, 112));
    assert(!drive_guard_step(&guard, -1, 113));
    guard = (struct drive_guard){0};
    /* MOVE/2 ended with RR -2 at 117 ms, then coasted one more count.
     * Exercise both a single sample and a train of small encoder edges. */
    assert(drive_guard_step(&guard, -2, 117));
    assert(drive_guard_step(&guard, -1, 118));
    assert(drive_guard_step(&guard, 20, 123));
    assert(!drive_guard_step(&guard, -1, 124));
    guard = (struct drive_guard){0};
    for (unsigned i = 0; i < DRIVE_START_BACK; ++i)
        assert(drive_guard_step(&guard, -1, 111 + i));
    assert(!drive_guard_step(&guard, -1, 111 + DRIVE_START_BACK));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 111));
    assert(drive_guard_step(&guard, -1, 117));
    assert(drive_guard_step(&guard, -1, 130));
    assert(drive_guard_step(&guard, 0, 199));
    assert(!drive_guard_step(&guard, 0, 200));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 179));
    assert(!drive_guard_step(&guard, -1, 180));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, 1, 75));
    assert(!drive_guard_step(&guard, -1, 111));
    guard = (struct drive_guard){0};
    assert(!drive_guard_step(&guard, -1, 180));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 179));
    assert(drive_guard_step(&guard, 1, 199)); /* exactly at the deadline */
    assert(drive_guard_step(&guard, 4, 200));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 111));
    assert(drive_guard_step(&guard, 20, 132));
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 111));
    assert(!drive_guard_step(&guard, 20, 201)); /* missed absolute deadline */
    /* Desired MOVE/5 behavior. Preserve the 8-count excursion bound while
     * allowing the existing 200 ms startup budget to cover slow ramp-up. */
    guard = (struct drive_guard){0};
    assert(drive_guard_step(&guard, -1, 129));
    assert(drive_guard_step(&guard, -1, 139));
    assert(drive_guard_step(&guard, 0, 149));
    assert(guard.first_reverse_ms == 129 && guard.recover_until == 200);
    assert(drive_guard_step(&guard, 0, 199));
    assert(drive_guard_step(&guard, 2, 200));
    assert(drive_guard_step(&guard, 16, 201));
    assert(!drive_guard_step(&guard, -1, 202));
    assert(guard.fault == DRIVE_GUARD_AFTER_FORWARD);
    assert(!drive_guard_step(&guard, 100, 203)); /* failure is latched */
    for (unsigned reason = 1; reason <= DRIVE_GUARD_EARLY_TIME; ++reason)
    {
        guard = (struct drive_guard){0};
        switch ((enum drive_guard_fault)reason)
        {
        case DRIVE_GUARD_RECOVERY_TIME:
            assert(drive_guard_step(&guard, -1, 129));
            assert(!drive_guard_step(&guard, 0, 200));
            break;
        case DRIVE_GUARD_REVERSE_LIMIT:
            assert(drive_guard_step(&guard, -8, 129));
            assert(!drive_guard_step(&guard, -1, 139));
            break;
        case DRIVE_GUARD_AFTER_FORWARD:
            assert(drive_guard_step(&guard, 1, 129));
            assert(!drive_guard_step(&guard, -1, 139));
            break;
        case DRIVE_GUARD_LATE_REVERSE:
            assert(!drive_guard_step(&guard, -1, 180));
            break;
        case DRIVE_GUARD_EARLY_EDGES:
            assert(drive_guard_step(&guard, -1, 1));
            assert(drive_guard_step(&guard, -1, 2));
            assert(!drive_guard_step(&guard, -1, 3));
            break;
        case DRIVE_GUARD_EARLY_TIME:
            assert(drive_guard_step(&guard, -1, 4));
            assert(!drive_guard_step(&guard, 0, 60));
            break;
        default: assert(0);
        }
        assert((unsigned)guard.fault == reason);
        assert(!drive_guard_step(&guard, 100, 201) && (unsigned)guard.fault == reason);
    }
    unsigned cases = 0;
    for (unsigned first = DRIVE_START_MS; first < DRIVE_FIRST_EDGE_MS; ++first)
        for (unsigned back = 1; back <= DRIVE_START_BACK; ++back)
        {
            guard = (struct drive_guard){0};
            assert(drive_guard_step(&guard, -(int)back, first));
            assert(guard.first_reverse_ms == first && guard.recover_until == DRIVE_RECOVER_DEADLINE_MS);
            assert(drive_guard_step(&guard, 0, DRIVE_RECOVER_DEADLINE_MS - 1));
            assert(drive_guard_step(&guard, back, DRIVE_RECOVER_DEADLINE_MS));
            assert(!guard.fault && !guard.position);
            ++cases;
            guard = (struct drive_guard){0};
            assert(drive_guard_step(&guard, -(int)back, first));
            assert(!drive_guard_step(&guard, 0, DRIVE_RECOVER_DEADLINE_MS));
            assert(guard.fault == DRIVE_GUARD_RECOVERY_TIME);
            assert(!drive_guard_step(&guard, back, DRIVE_RECOVER_DEADLINE_MS + 1));
            ++cases;
            guard = (struct drive_guard){0};
            assert(drive_guard_step(&guard, -(int)back, first));
            assert(!drive_guard_step(&guard, back, DRIVE_RECOVER_DEADLINE_MS + 1));
            assert(guard.fault == DRIVE_GUARD_RECOVERY_TIME && guard.position == -(int)back);
            ++cases;
            guard = (struct drive_guard){0};
            assert(drive_guard_step(&guard, -(int)back, first));
            assert(!drive_guard_step(&guard, -(int)(DRIVE_START_BACK + 1 - back), first + 1));
            assert(guard.fault == DRIVE_GUARD_REVERSE_LIMIT);
            ++cases;
        }
    assert(cases == (DRIVE_FIRST_EDGE_MS - DRIVE_START_MS) * DRIVE_START_BACK * 4);
    test_write("SIM startup boundary trajectories="); test_write(ticket_text(cases));
    test_write(" deadline=200 back_limit=8 PASS\n");
}

static void check_move_control(void)
{
    struct drive_motion m;
    assert(!drive_plan(&m, 0, 0, 0) && !drive_plan(&m, 81, 0, 0));
    assert(!drive_plan(&m, 40, 1, 0)); /* no accidental near-zero channels */
    assert(drive_plan(&m, 60, 0, 20));
    assert(m.target[0] == 40 && m.target[1] == 40 && m.target[2] == 80 && m.target[3] == 80);
    int step[4] = {0};
    for (unsigned n = 0; n < 160; ++n)
    {
        int previous = m.duty[0];
        assert(drive_regulate(&m, step, 10, 0));
        assert(m.duty[0] <= previous + DRIVE_DUTY_STEP);
        assert(m.goal[2] == (n < 16 ? (int)(n+1) * 5 : 80));
        for (unsigned w = 0; w < 4; ++w)
        {
            assert(m.duty[w] >= 0 && m.duty[w] <= 400);
            /* Four distinct static friction thresholds and motor gains. */
            int drive = m.duty[w] - 160 - 15 * (int)w;
            step[w] += ((drive > 0 ? drive * (3 + (int)w) : 0) - step[w]) / 4;
        }
    }
    for (unsigned w = 0; w < 4; ++w)
        assert(m.speed[w] >= m.target[w]-3 && m.speed[w] <= m.target[w]+3);
    assert(m.duty[0] != m.duty[1] && m.duty[2] != m.duty[3]);
    for (unsigned n = 0; n < 16; ++n)
    {
        int previous = m.duty[2];
        assert(drive_regulate(&m, step, 10, 1));
        assert(m.duty[2] <= previous);
    }
    for (unsigned w = 0; w < 4; ++w)
        assert(!m.duty[w] && !m.goal[w] && !m.pid[w].integral);
    assert(drive_plan(&m, -60, 0, 0));
    assert(drive_regulate(&m, step, 10, 0) && m.duty[1] < 0);
    assert(drive_regulate(&m, step, 10, 1));
    assert(!m.goal[1] && !m.duty[1] && !m.pid[1].direction);
    assert(!drive_regulate(&m, step, 20, 0));
    assert(!m.duty[1] && !m.peak);
    assert(drive_plan(&m, 60, 60, 0));
    assert(drive_regulate(&m, (int[4]){0}, 10, 0));
    assert(!m.duty[0] && !m.duty[3] && m.goal[1] == 5 && m.goal[2] == 5);
}

static struct drive_feedback chassis;
static unsigned move_sample;

static void chassis_frame(int ready)
{
    uint16_t raw[4];
    for (unsigned i = 0; i < 4; ++i) raw[i] = h60_counter(i);
    turn_now += H60_SAMPLE_MS;
    drive_sample_timed(&chassis, raw, turn_now);
    h60_move_update(&bench_panel, &bench_vin, ready, &chassis, ++move_sample);
}

static char *ticket_text(unsigned n)
{
    static char buffer[12];
    char *p = buffer + sizeof(buffer) - 1;
    *p = 0;
    do { *--p = '0' + n % 10; n /= 10; } while (n);
    return p;
}

static void chassis_boot_trace(const struct move_trace_row *first)
{
    turn_boot();
    if (first)
    {
        TIM2->CNT = first->fr_counter;
        TIM3->CNT = first->fl_counter;
    }
    h60_test_move_reset();
    chassis = (struct drive_feedback){0};
    move_sample = UINT32_MAX - 3;
    chassis_frame(1);
    chassis_frame(1);
    chassis_frame(1);
    assert(h60_locked() && h60_move_report().phase == MOVE_IDLE);
}

static void chassis_boot(void)
{
    chassis_boot_trace(0);
}

static void chassis_fire_body(char *x, char *y, char *t)
{
    char *prep[] = {"h60_move", "prepare", x, y, t, "BATTERY_ONLY"};
    assert(h60_move_command(6, prep) && h60_locked());
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_READY && r.ticket && !r.pulses);
    char *fire[] = {"h60_move", "fire", ticket_text(r.ticket), x, y, t};
    assert(h60_move_command(6, fire));
    assert(h60_move_running() && !h60_move_report().pulses);
    chassis_frame(1);
    assert(h60_move_running());
}

static void chassis_start(char *x, char *y, char *t)
{
    chassis_boot();
    chassis_fire_body(x, y, t);
}

static void chassis_fault(enum move_reason why)
{
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == why && h60_locked());
    for (unsigned i = 0; i < 4; ++i) assert(!r.duty[i]);
    char *prep[] = {"h60_move", "prepare", "60", "0", "0", "BATTERY_ONLY"};
    assert(!h60_move_command(6, prep));
    assert(h60_move_report().reason == why);
}

/* Recreate the timer flags and pad levels from the selected registers,
 * never from the firmware's own expected-high mask. */
static int chassis_slot_at(const int signs[4], unsigned observed_cnt)
{
    h60_test_move_tick(0);
    if (!h60_move_running()) return 0;
    TIM_TypeDef *timers[] = {TIM1, TIM9, TIM12};
    unsigned flags[3] = {0};
    int active = 0;
    for (unsigned w = 0; w < 4; ++w)
    {
        const struct turn_fixture *c = &turn_cases[w];
        TIM_TypeDef *t = c->pwm;
        unsigned index = t == TIM1 ? 0 : t == TIM9 ? 1 : 2;
        int second = c->socket == DRIVE_MB;
        unsigned shift = second ? 8 : 0;
        unsigned en = (t->CCER >> shift) & 255u;
        /* NULL identifies the isolated QUAD test. The enabled mask can
         * only shrink. Individual cutoffs are checked by the caller. */
        int sign = signs ? signs[w] : !!en;
        int physical = (c->socket == DRIVE_MC || c->socket == DRIVE_MD) ? -sign : sign;
        assert(en == (physical > 0 ? 1u : physical < 0 ? 16u : 0u));
        assert(t->PSC == c->prescaler && t->ARR == (signs ? 599u : 699u) && (t->CR1 & TIM_CR1_OPM));
        if (!en) continue;
        int rev = physical < 0;
        unsigned compare = second ? (rev ? t->CCR4 : t->CCR3) : (rev ? t->CCR2 : t->CCR1);
        if (signs && compare == 600) continue;
        assert(compare >= (signs ? 200u : 300u) && compare <= 400 && (t->CR1 & TIM_CR1_CEN));
        c->port->IDR |= 1u << fixture_pin(c, rev);
        t->CNT = observed_cnt;
        flags[index] |= TIM_SR_UIF | (TIM_SR_CC1IF << (2 * second + rev));
        active |= 1 << w;
    }
    h60_test_move_tick(1);
    GPIOE->IDR = 1;
    GPIOB->IDR = 2;
    if ((RCC->APB1ENR & RCC_APB1ENR_TIM6EN) && (TIM6->CR1 & TIM_CR1_CEN))
    {
        TIM6->CNT += 1000000u / MOVE_PWM_HZ;
        if (TIM6->CNT > TIM6->ARR)
        {
            TIM6->SR = TIM_SR_UIF;
            TIM6->CR1 &= ~TIM_CR1_CEN;
            TIM6->CNT = 0;
        }
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        TIM_TypeDef *t = timers[i];
        t->SR = flags[i];
        t->CR1 &= ~TIM_CR1_CEN;
        t->CNT = 0;
    }
    return active;
}

static int chassis_slot(const int signs[4])
{
    return chassis_slot_at(signs, 500);
}

static int chassis_keep(char *seq)
{
    char *args[] = {"h60_move", "keep", ticket_text(h60_move_report().ticket), seq};
    return h60_move_command(4, args);
}

static const int forward[4] = {1,1,1,1};
static void check_move_vectors(void)
{
    static const struct { char *x, *y, *t; int sign[4]; } cases[] = {
        {"60","0","0",   {1,1,1,1}},  {"-60","0","0", {-1,-1,-1,-1}},
        {"0","60","0",   {-1,1,1,-1}}, {"0","-60","0", {1,-1,-1,1}},
        {"0","0","60",   {-1,-1,1,1}}, {"0","0","-60", {1,1,-1,-1}},
        {"60","60","0",  {0,1,1,0}},   {"60","0","20", {1,1,1,1}}
    };
    for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i)
    {
        const int *sign = cases[i].sign;
        chassis_start(cases[i].x, cases[i].y, cases[i].t);
        unsigned seen = 0;
        for (unsigned n = 0; n < 40; ++n)
        {
            int mask = chassis_slot(sign);
            seen |= mask;
            if (!i && n == 14) move_counter(&turn_cases[DRIVE_RL], -1);
            if (n > 16)
                for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], sign[w]);
        }
        assert(seen == (i == 6 ? 6u : 15u));
        chassis_frame(1);
        assert(h60_move_running());
        if (!i) assert(h60_move_report().reverse[DRIVE_RL] == 1);
        for (unsigned n = 0; n < 4; ++n)
        {
            for (unsigned j = 0; j < 40; ++j) chassis_slot(sign);
            for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], 20 * sign[w]);
            chassis_frame(1);
        }
        assert(chassis_keep("1"));
        char *slow[] = {"h60_move", "slow", ticket_text(h60_move_report().ticket)};
        assert(h60_move_command(3, slow));
        for (unsigned n = 0; h60_move_running() && n < 16; ++n)
        {
            for (unsigned j = 0; j < 40; ++j) chassis_slot(sign);
            chassis_frame(1);
        }
        struct move_report r = h60_move_report();
        assert(r.phase == MOVE_DONE && h60_locked() && r.confirmed > 0);
        assert(!chassis_keep("2") && h60_move_report().phase == MOVE_DONE);
    }
}

static void chassis_forward(void)
{
    chassis_start("60", "0", "0");
    for (unsigned j = 0; j < 16; ++j) chassis_slot(forward);
    assert(h60_move_report().pulses == 2);
}

/* MOVE/1 on the bench: all four targets +40, no initial progress,
 * first RR edge -1 at 111 ms after 282 pulses. Simulate the 4 kHz
 * boundaries across tick wrap. One possible first-frame delay is 6 ms. */
static void chassis_late_edge(void)
{
    chassis_boot();
    char *prep[] = {"h60_move","prepare4","40","40","40","40","BATTERY_ONLY"};
    assert(h60_move_command(7, prep));
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),"40","40","40","40"};
    turn_now += 4;
    uint32_t baseline = turn_now;
    assert(h60_move_command(7, fire));
    for (unsigned frame = 1; frame <= 11; ++frame)
    {
        turn_now = baseline - 4 + (frame - 1) * H60_SAMPLE_MS;
        chassis_frame(1);
        for (unsigned j = 0; j < (frame == 11 ? 22u : 40u); ++j)
        {
            turn_now = baseline - 4 + frame * H60_SAMPLE_MS + j / MOVE_TICKS_MS;
            if (frame == 11 && j == 8) assert(chassis_keep("1")); /* 108 ms */
            chassis_slot(forward);
        }
    }
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_RUN && r.pulses == 282 && r.confirmed == 281);
    for (unsigned w = 0; w < 4; ++w)
    {
        assert(r.sent[w] == 282 && !r.count[w] && r.duty[w] == 273);
        assert(!r.first_forward_ms[w] && r.peak_duty[w] == 273);
    }
    assert(turn_now - baseline == 111);
    move_counter(&turn_cases[DRIVE_RR], -1);
    chassis_slot(forward);
    r = h60_move_report();
    test_write("RR replay at 111 ms: pulses="); test_write(ticket_text(r.pulses));
    test_write(r.reason == MOVE_REVERSE ? " REVERSE\n" : " no REVERSE\n");
    assert(r.elapsed == 111 && r.count[DRIVE_RR] == -1 && r.reverse[DRIVE_RR] == 1);
    assert(r.phase == MOVE_RUN);
}

static void check_move_late_edge(void)
{
    chassis_late_edge();
    /* First negative edge at 111 ms, second at 117 ms. This is one
     * possible reconstruction. Only the totals were observed on MOVE/2. */
    uint32_t first = turn_now;
    for (unsigned j = 0; j < 21; ++j)
    {
        turn_now = first + (j + 3) / MOVE_TICKS_MS;
        if (j == 17)
        {
            turn_now = first + 5 - H60_SAMPLE_MS;
            chassis_frame(1);
        }
        chassis_slot(forward);
    }
    struct move_report replay = h60_move_report();
    assert(replay.pulses == 304 && replay.peak_duty[DRIVE_RR] == 278);
    turn_now = first + 6;
    move_counter(&turn_cases[DRIVE_RR], -1);
    chassis_slot(forward);
    replay = h60_move_report();
    assert(replay.elapsed == 117 && replay.reverse[DRIVE_RR] == 2);
    assert(replay.phase == MOVE_RUN);
    move_counter(&turn_cases[DRIVE_RR], -7);
    chassis_slot(forward);
    chassis_fault(MOVE_REVERSE);
    assert(h60_move_report().wheel == DRIVE_RR);
    chassis_late_edge();
    for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], 20);
    chassis_slot(forward);
    struct move_report started = h60_move_report();
    assert(h60_move_running() && started.along[DRIVE_RR] == 19);
    assert(started.first_forward_ms[DRIVE_RR] == 111);
    assert(started.peak_duty[DRIVE_RR] == 273);
    move_counter(&turn_cases[DRIVE_RR], -1);
    chassis_slot(forward);
    chassis_fault(MOVE_REVERSE);
    chassis_late_edge();
    /* Keep advancing pulse boundaries between the 116 and 126 ms samples. */
    uint32_t edge_tick = turn_now;
    for (unsigned ms = 1; ms <= DRIVE_RECOVER_DEADLINE_MS - 111; ++ms)
    {
        if (ms % H60_SAMPLE_MS == 5)
        {
            turn_now = edge_tick + ms - H60_SAMPLE_MS;
            chassis_frame(1);
        }
        turn_now = edge_tick + ms;
        for (unsigned j = 0; j < MOVE_TICKS_MS; ++j) chassis_slot(forward);
        if (111 + ms < DRIVE_RECOVER_DEADLINE_MS) assert(h60_move_running());
    }
    chassis_fault(MOVE_REVERSE);
    struct move_report halted = h60_move_report();
    assert(halted.elapsed == 200 && !halted.first_forward_ms[DRIVE_RR]);
    assert(halted.reverse_cause == DRIVE_GUARD_RECOVERY_TIME &&
           halted.first_reverse_ms == 111 && halted.recover_until_ms == 200);
    assert(halted.peak_duty[DRIVE_RR] > 273 && !halted.duty[DRIVE_RR]);
}

/* MOVE/3, ticket 45242: RR only, +40. The recorded totals fit a 2 ms
 * first frame delay. Edge times within a frame were not recorded; this
 * replay is one consistent sequence, not a measured waveform. */
static void check_move_rr_trip(void)
{
    const unsigned rr = DRIVE_RR;
    const int signs[DRIVE_WHEELS] = {[DRIVE_RR] = 1};
    char *prep[] = {"h60_move","prepare4","0","0","0","40","BATTERY_ONLY"};
    chassis_boot();
    assert(h60_move_command(7, prep) && h60_locked());
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),"0","0","0","40"};
    uint32_t last = turn_now;
    turn_now += 8;
    uint32_t start = turn_now;
    assert(h60_move_command(7, fire));
    for (unsigned frame = 1; frame <= 15; ++frame)
    {
        turn_now = last;
        chassis_frame(1);
        last = turn_now;
        for (unsigned j = 0; j < (frame == 15 ? 33u : H60_SAMPLE_MS * MOVE_TICKS_MS); ++j)
        {
            turn_now = last + j / MOVE_TICKS_MS;
            if (frame == 11 && j == 32)
                assert(turn_now - start == 110 && chassis_keep("1"));
            if (frame == 15 && j % MOVE_TICKS_MS == 1)
                move_counter(&turn_cases[rr], -1);
            assert(!(chassis_slot(signs) & ~(1 << rr)) && h60_move_running());
        }
    }
    struct move_report r = h60_move_report();
    assert(turn_now - start == 150 && r.reverse[rr] == 8 && r.along[rr] == -8);
    assert(r.sent[rr] == 453 && r.verified[rr] == 452);
    assert(r.peak_duty[rr] == 293);
    move_counter(&turn_cases[rr], -1);
    assert(!chassis_slot(signs));
    chassis_fault(MOVE_REVERSE);
    r = h60_move_report();
    assert(r.wheel == rr && r.elapsed == 150 && r.sequence == 1 && r.cruise_frames == 7);
    assert(r.off[rr] == -9 && r.reverse[rr] == 9 && !r.first_forward_ms[rr]);
    assert(!chassis_keep("2"));
    char *stop[] = {"h60_move","stop"};
    assert(h60_move_command(2, stop));
    turn_now = last;
    chassis_frame(1);
    move_counter(&turn_cases[rr], -6);
    for (unsigned i = 0; i <= MOVE_STILL_MS / H60_SAMPLE_MS; ++i) chassis_frame(1);
    r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == MOVE_REVERSE && r.settle == MOVE_STILL);
    assert(r.count[rr] == -15 && r.off[rr] == -9 && r.peak_rpm_x100[rr] == -43);
    assert(r.sent[rr] == 453 && r.verified[rr] == 452);
    assert(r.peak_duty[rr] == 293);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(!r.duty[w] && !r.speed[w]);
        if (w != rr) assert(!r.sent[w] && !r.verified[w] && !r.count[w] && !r.peak_duty[w]);
    }
    assert(h60_locked() && !h60_move_command(7, prep));
    test_write("RR replay at 150 ms: REVERSE off=-9 final=-15 pulses=453 verified=452 LOCKED\n");
}

/* MOVE/4 RR-only, ticket 87837. Place the second count in the following
 * frame to reproduce the observed 0.04 rpm peak. Compare the first 200 ms
 * at other legal setpoints with zero feedback, never extending the stall
 * deadline. Only the +40 case has a matching bench measurement. */
static void check_move_rr_stall(void)
{
    const unsigned rr = DRIVE_RR;
    const int signs[DRIVE_WHEELS] = {[DRIVE_RR] = 1};
    char *targets[] = {"40","60","70","80"};
    for (unsigned k = 0; k < sizeof(targets) / sizeof(targets[0]); ++k)
    {
        chassis_boot();
        char *prep[] = {"h60_move","prepare4","0","0","0",targets[k],"BATTERY_ONLY"};
        assert(h60_move_command(7, prep) && h60_locked());
        char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                        "0","0","0",targets[k]};
        uint32_t last = turn_now;
        turn_now += 4;
        uint32_t start = turn_now;
        assert(h60_move_command(7, fire));
        unsigned at_limit = 0, peak = 0, high_ticks = 0;
        for (unsigned frame = 1; frame <= MOVE_STALL_MS / H60_SAMPLE_MS; ++frame)
        {
            turn_now = last;
            chassis_frame(1);
            last = turn_now;
            assert(TIM9->CCER == TIM_CCER_CC2E && !TIM1->CCER && !TIM12->CCER);
            assert(((GPIOE->MODER >> 10) & 15u) == 9u); /* PE5 low, PE6 alternate */
            for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
            {
                turn_now = last + j / MOVE_TICKS_MS;
                unsigned ms = turn_now - start;
                if (ms == 100 && j % MOVE_TICKS_MS == 0) assert(chassis_keep("1"));
                if (ms == 191 && j % MOVE_TICKS_MS == 0) assert(chassis_keep("2"));
                if (k == 0 && (ms == 193 || ms == 203) && j % MOVE_TICKS_MS == 0)
                    move_counter(&turn_cases[rr], 1);
                int mask = chassis_slot(signs);
                assert(h60_move_running() && (!mask || mask == (1 << rr)));
                if (mask)
                {
                    unsigned width = TIM9->ARR + 1u - TIM9->CCR2;
                    if (width > peak) peak = width;
                    if (width == DRIVE_MAX_DUTY) ++at_limit;
                    high_ticks += width;
                    assert(width <= DRIVE_MAX_DUTY);
                }
            }
        }
        turn_now = last;
        chassis_frame(1);
        chassis_fault(MOVE_STALL);
        struct move_report r = h60_move_report();
        assert(r.wheel == rr && r.elapsed == 206 && r.sequence == 2 && r.cruise_frames == 12 - (unsigned)(r.target[rr] - 40) / DRIVE_RAMP_STEP);
        assert(r.off[rr] == (k ? 0 : 2) && !r.reverse[rr]);
        assert(r.first_forward_ms[rr] == (k ? 0 : 193) && r.peak_rpm_x100[rr] == (k ? 0 : 4));
        assert(r.sent[rr] == 660 && r.verified[rr] == 659 && r.peak_duty[rr] == peak);
        const unsigned old_peak[] = {318,372,395,400};
        const unsigned old_area[] = {173200,188560,194200,198320};
        if (h60_test_move_legacy_waveform || r.target[rr] != 80)
        {
            assert(peak == old_peak[k] && high_ticks == old_area[k]);
            assert(at_limit == (k == 3 ? 120u : 0u));
        }
        else
        {
            assert(peak == 400 && at_limit == 200 && high_ticks == 200000);
        }
        assert(!chassis_keep("3"));
        char *stop[] = {"h60_move","stop"};
        assert(h60_move_command(2, stop));
        for (unsigned i = 0; i <= MOVE_STILL_MS / H60_SAMPLE_MS; ++i) chassis_frame(1);
        r = h60_move_report();
        assert(r.phase == MOVE_FAULT && r.reason == MOVE_STALL && r.settle == MOVE_STILL);
        assert(r.count[rr] == r.off[rr] && r.peak_rpm_x100[rr] == (k ? 0 : 4));
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            assert(!r.duty[w] && !r.speed[w]);
            if (w != rr) assert(!r.sent[w] && !r.verified[w] && !r.count[w] && !r.peak_duty[w]);
        }
        assert(h60_locked() && !h60_move_command(7, prep));
        test_write("SIM RR STALL ms="); test_write(ticket_text(r.elapsed));
        test_write(" target="); test_write(targets[k]);
        test_write(" peak_permille="); test_write(ticket_text(peak));
        test_write(" limit_slots="); test_write(ticket_text(at_limit));
        test_write(" high_ticks="); test_write(ticket_text(high_ticks));
        test_write(" count="); test_write(ticket_text(r.count[rr]));
        test_write(" LOCKED\n");
    }
}

/* MOVE/4 ticket 68914 ended at 149 ms with RL -2, RR +5 and 432/431
 * pulses. A synthetic sequence reproduced all measured cutoff statistics
 * before the policy change. These cases keep its unmeasured edge times
 * explicit and test recovery, deadline, budget and repeated reversal. */
static void check_move_all_trip(void)
{
    static const char *const names[] = {"RECOVER", "DEADLINE", "BUDGET", "EPISODE", "ESTABLISHED"};
    for (unsigned mode = 0; mode < sizeof(names) / sizeof(names[0]); ++mode)
    {
        chassis_boot();
        char *prep[] = {"h60_move","prepare4","80","80","80","80","BATTERY_ONLY"};
        assert(h60_move_command(7, prep) && h60_locked());
        char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                        "80","80","80","80"};
        uint32_t last = turn_now;
        turn_now += 4;
        uint32_t start = turn_now;
        assert(h60_move_command(7, fire));
        for (unsigned frame = 1; h60_move_running() && frame <= 60; ++frame)
        {
            turn_now = last;
            chassis_frame(1);
            last = turn_now;
            for (unsigned j = 0; h60_move_running() && j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
            {
                turn_now = last + j / MOVE_TICKS_MS;
                unsigned ms = turn_now - start;
                if (j % MOVE_TICKS_MS == 0)
                {
                    if (ms == 101) assert(chassis_keep("1"));
                    if (ms == 192) assert(chassis_keep("2"));
                    if (ms == 284) assert(chassis_keep("3"));
                    if (ms == 124) move_counter(&turn_cases[DRIVE_RR], 1);
                    if (ms == 134 || ms == 144) move_counter(&turn_cases[DRIVE_RR], 2);
                    if (ms == 129 || ms == 139) move_counter(&turn_cases[DRIVE_RL], -1);
                    if (ms == 149)
                    {
                        struct move_report before = h60_move_report();
                        assert(before.pulses == 432 && before.confirmed == 431);
                        assert(before.along[DRIVE_RL] == -2 && before.reverse[DRIVE_RL] == 2);
                        assert(before.peak_duty[DRIVE_RL] == 363);
                        assert(before.first_forward_ms[DRIVE_RR] == 124);
                        assert(before.peak_rpm_x100[DRIVE_RL] == -4);
                        assert(before.peak_rpm_x100[DRIVE_RR] == 9);
                    }
                    if (!mode && ms >= 159 && ms <= 209 && ms % H60_SAMPLE_MS == 9)
                        for (unsigned w = 0; w < DRIVE_WHEELS; ++w) move_counter(&turn_cases[w], 20);
                    if (!mode && ms == 211)
                    {
                        char *slow[] = {"h60_move","slow",ticket_text(h60_move_report().ticket)};
                        assert(h60_move_command(3, slow));
                    }
                    if (mode == 2 && ms == 150) move_counter(&turn_cases[DRIVE_RL], -7);
                    if ((mode == 3 || mode == 4) && ms == 150)
                        move_counter(&turn_cases[DRIVE_RL], mode == 3 ? 2 : 18);
                    if ((mode == 3 || mode == 4) && ms == 151)
                        move_counter(&turn_cases[DRIVE_RL], -1);
                }
                chassis_slot(forward);
                if (ms == 149) assert(h60_move_running());
            }
        }
        struct move_report r = h60_move_report();
        if (!mode)
        {
            assert(r.phase == MOVE_DONE && r.reason == MOVE_OK && h60_locked());
            assert(r.first_forward_ms[DRIVE_RL] == 159 && r.reverse[DRIVE_RL] == 2);
            assert(!r.reverse_cause && r.pulses == r.confirmed);
        }
        else
        {
            chassis_fault(MOVE_REVERSE);
            assert(r.wheel == DRIVE_RL && r.first_reverse_ms == 129 && r.recover_until_ms == 200);
            unsigned cause = mode == 1 ? DRIVE_GUARD_RECOVERY_TIME :
                             mode == 2 ? DRIVE_GUARD_REVERSE_LIMIT : DRIVE_GUARD_AFTER_FORWARD;
            assert(r.reverse_cause == cause && r.elapsed == (mode == 1 ? 200 : mode == 2 ? 150 : 151));
            assert(!chassis_keep("4"));
            char *stop[] = {"h60_move","stop"};
            assert(h60_move_command(2, stop));
            if (mode == 1)
            {
                move_counter(&turn_cases[DRIVE_RL], 2);
                move_counter(&turn_cases[DRIVE_RR], 1);
            }
        }
        turn_now = last;
        for (unsigned i = 0; i <= MOVE_STILL_MS / H60_SAMPLE_MS; ++i) chassis_frame(1);
        r = h60_move_report();
        assert(r.settle == MOVE_STILL && h60_locked());
        if (mode == 1) assert(!r.count[DRIVE_RL] && r.count[DRIVE_RR] == 6);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            assert(!r.duty[w] && !r.speed[w] && r.peak_duty[w] <= DRIVE_MAX_DUTY);
        assert(!h60_move_command(7, prep));
        test_write("SIM all +80 "); test_write(names[mode]);
        test_write(" elapsed_ms="); test_write(ticket_text(r.elapsed));
        test_write(" reverse_cause="); test_write(ticket_text(r.reverse_cause));
        test_write(" first_reverse_ms="); test_write(ticket_text(r.first_reverse_ms));
        test_write(" LOCKED\n");
    }
}

/* MOVE/5 ticket 203145. Replay measured endpoints and first-event times.
 * The control-frame phase, intra-frame edges and coast split are synthetic.
 * This exercises the feedback path, not a model of actual motor polarity. */
static void check_move_rl_trip(void)
{
    const unsigned rl = DRIVE_RL, rr = DRIVE_RR;
    chassis_boot();
    char *prep[] = {"h60_move","prepare4","80","80","80","80","BATTERY_ONLY"};
    assert(h60_move_command(7, prep) && h60_locked());
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                    "80","80","80","80"};
    uint32_t last = turn_now;
    turn_now += 4;
    uint32_t start = turn_now;
    assert(h60_move_command(7, fire));
    for (unsigned frame = 1; frame <= 17; ++frame)
    {
        turn_now = last;
        chassis_frame(1);
        last = turn_now;
        for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
        {
            turn_now = last + j / MOVE_TICKS_MS;
            unsigned ms = turn_now - start;
            if (j % MOVE_TICKS_MS == 0)
            {
                if (ms == 101) assert(chassis_keep("1"));
                if (ms == 126) move_counter(&turn_cases[rl], -1);
                if (ms == 141) move_counter(&turn_cases[rr], 2);
                if (ms == 151) move_counter(&turn_cases[rr], 8);
                if (ms == 161) move_counter(&turn_cases[rr], 16);
                if (ms == 169) move_counter(&turn_cases[rr], 14);
                if (ms == 170) move_counter(&turn_cases[rl], -7);
            }
            if (ms == 170 && j % MOVE_TICKS_MS == 3) break;
            chassis_slot(forward);
            assert(h60_move_running());
        }
    }
    struct move_report r = h60_move_report();
    assert(turn_now - start == 170 && r.reverse[rl] == 8 && r.along[rl] == -8);
    assert(r.pulses == 519 && r.confirmed == 518);
    move_counter(&turn_cases[rl], -1);
    assert(!chassis_slot(forward));
    chassis_fault(MOVE_REVERSE);
    r = h60_move_report();
    assert(r.wheel == rl && r.elapsed == 170 && r.sequence == 1);
    assert(r.reverse_cause == DRIVE_GUARD_REVERSE_LIMIT && r.first_reverse_ms == 126);
    assert(r.recover_until_ms == 200 && r.elapsed < r.recover_until_ms);
    assert(r.off[rl] == -9 && r.reverse[rl] == 9 && !r.first_forward_ms[rl]);
    assert(r.off[rr] == 40 && !r.reverse[rr] && r.first_forward_ms[rr] == 141);
    assert(r.cruise_frames == 1 && r.cruise_sum[rr] == 4);
    assert(!chassis_keep("2"));
    char *stop[] = {"h60_move","stop"};
    assert(h60_move_command(2, stop));
    turn_now = last;
    move_counter(&turn_cases[rr], 18);
    chassis_frame(1);
    move_counter(&turn_cases[rr], 27);
    move_counter(&turn_cases[rl], 1);
    for (unsigned i = 0; i <= MOVE_STILL_MS / H60_SAMPLE_MS; ++i) chassis_frame(1);
    r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == MOVE_REVERSE && r.settle == MOVE_STILL);
    assert(r.count[rl] == -8 && r.peak_rpm_x100[rl] == -39);
    assert(r.count[rr] == 85 && r.peak_rpm_x100[rr] == 156);
    assert(r.pulses == 519 && r.confirmed == 518);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(r.target[w] == 80 && !r.duty[w] && !r.goal[w] && !r.speed[w]);
        assert(r.sent[w] == 519 && r.verified[w] == 518);
        int front = w == DRIVE_FL || w == DRIVE_FR;
        assert(r.peak_duty[w] == (w == rr ? 388 : front && !h60_test_move_legacy_waveform ? 400 : 394));
        if (w != rr) assert(!r.cruise_sum[w]);
        if (w != rl && w != rr) assert(!r.count[w] && !r.off[w] && !r.peak_rpm_x100[w]);
    }
    assert(h60_locked() && !h60_move_command(7, prep) && !h60_move_command(7, fire));
    test_write("SIM 203145: 170 ms RL REVERSE cause=2 first=126 limit=200 "
               "off=-9/+40 final=-8/+85 pulses=519/518 LOCKED\n");
}

/* First edges, cutoffs, totals, peaks and means are measured.
 * Intermediate edge locations are synthetic. Arrays use FL RL FR RR. */
struct move_edge { unsigned ms, wheel, step; };
struct move_stall_case {
    const struct move_edge *edges;
    unsigned n, keep1, keep2;
    int off[DRIVE_WHEELS], final[DRIVE_WHEELS];
    unsigned first[DRIVE_WHEELS], peak[DRIVE_WHEELS];
    int rpm[DRIVE_WHEELS], mean[DRIVE_WHEELS];
    const char *summary;
};

/* Test-only observation of successful MOVE/7 commits. The replay feeds the
 * unmodified regulator the same input and the previous committed duties.
 * The report is authoritative for output. A veto is inferred from the
 * live inputs, not from a change in duty (the two may coincide at 400). */
enum launch_veto { ELIGIBLE, PARKED, FIRST_FORWARD, BACK_EDGE, STEP_ONLY, WINDOW_END };
struct launch_trace {
    struct drive_motion shadow;
    unsigned first[DRIVE_WHEELS], exit_ms[DRIVE_WHEELS], last_change[DRIVE_WHEELS];
    enum launch_veto veto[DRIVE_WHEELS];
    unsigned rows;
};

static enum launch_veto launch_veto_for(const struct move_report *r, unsigned w)
{
    if (!r->target[w]) return PARKED;
    assert(r->target[w] == MOVE_BREAKAWAY_SPEED);
    if (r->reverse[w]) return BACK_EDGE;
    if (r->first_forward_ms[w]) return FIRST_FORWARD;
    if (chassis.step[w]) return STEP_ONLY;
    return ELIGIBLE;
}

static void print_launch_row(const int value[DRIVE_WHEELS])
{
    const unsigned order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        if (i) test_write("/");
        test_write(ticket_text(value[order[i]]));
    }
}

static void trace_launch_commit(struct launch_trace *t, unsigned id, unsigned elapsed)
{
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_RUN && r.elapsed == elapsed && elapsed < MOVE_STALL_MS);
    if (!t->shadow.peak) assert(drive_plan_wheels(&t->shadow, r.target));
    int previous[DRIVE_WHEELS];
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) previous[w] = t->shadow.duty[w];
    assert(drive_regulate(&t->shadow, chassis.step, chassis.dt_ms, 0));
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int expected = t->shadow.duty[w];
        assert(r.goal[w] == t->shadow.goal[w] && r.speed[w] == t->shadow.speed[w]);
        if (elapsed >= MOVE_BREAKAWAY_MS)
        {
            enum launch_veto cause = launch_veto_for(&r, w);
            if (cause == ELIGIBLE)
            {
                assert(!t->exit_ms[w]);
                if (!t->first[w]) t->first[w] = elapsed;
                expected = previous[w] + DRIVE_DUTY_STEP;
                if (expected > DRIVE_MAX_DUTY) expected = DRIVE_MAX_DUTY;
            }
            else if (!t->exit_ms[w])
            {
                t->veto[w] = cause;
                t->exit_ms[w] = elapsed;
            }
        }
        assert(r.duty[w] == expected && expected >= 0 && expected <= DRIVE_MAX_DUTY);
        if (r.duty[w] != t->shadow.duty[w]) t->last_change[w] = elapsed;
    }

    /* Grid times sample the last commit at or before the requested time. */
    unsigned at = ((elapsed + H60_SAMPLE_MS - 1) / H60_SAMPLE_MS) * H60_SAMPLE_MS;
    if (at >= MOVE_BREAKAWAY_MS && at <= MOVE_STALL_MS)
    {
        assert(at == MOVE_BREAKAWAY_MS + t->rows * H60_SAMPLE_MS);
        assert(at - elapsed < H60_SAMPLE_MS);
        ++t->rows;
        test_write("SIM submit "); test_write(ticket_text(id));
        test_write(" at="); test_write(ticket_text(at));
        test_write(" commit="); test_write(ticket_text(elapsed));
        test_write(" FL/FR/RL/RR="); print_launch_row(r.duty);
        test_write(" base="); print_launch_row(t->shadow.duty); test_write("\n");
    }
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) t->shadow.duty[w] = r.duty[w];
}

static void finish_launch_trace(const struct launch_trace *t, unsigned id,
                                const struct move_report *r)
{
    const unsigned order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    const char *names[] = {"ELIGIBLE","PARKED","FIRST_FORWARD","REVERSE","STEP","WINDOW_END"};
    assert(t->rows == 1u + (MOVE_STALL_MS - MOVE_BREAKAWAY_MS) / H60_SAMPLE_MS);
    assert(r->phase == MOVE_FAULT && r->elapsed >= MOVE_STALL_MS);
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        unsigned w = order[i];
        enum launch_veto reason = t->veto[w];
        unsigned end = t->exit_ms[w];
        if (!r->target[w])
        {
            assert(reason == PARKED && !t->first[w] && !t->last_change[w]);
            end = 0; /* Never eligible. */
        }
        else
        {
            assert(t->first[w] == 126);
            if (!r->first_forward_ms[w])
            {
                assert(!end && reason == ELIGIBLE);
                end = MOVE_STALL_MS; /* Window boundary, not a new commit. */
                reason = WINDOW_END;
            }
            else
            {
                assert(reason == FIRST_FORWARD && end >= r->first_forward_ms[w]);
                assert(end - r->first_forward_ms[w] < H60_SAMPLE_MS);
            }
            if (w == DRIVE_FL || w == DRIVE_FR) assert(t->last_change[w] == 166);
        }
        test_write("SIM veto "); test_write(ticket_text(id));
        test_write(" "); test_write(drive_encoders[w].wheel);
        test_write(" enter="); test_write(ticket_text(t->first[w]));
        test_write(" edge="); test_write(ticket_text(r->first_forward_ms[w]));
        test_write(" exit="); test_write(ticket_text(end));
        test_write(" reason="); test_write(names[reason]);
        test_write(" last_delta="); test_write(ticket_text(t->last_change[w])); test_write("\n");
    }
}

static void check_move_front_stall(const struct move_stall_case *c, int fl_only, unsigned trace_id)
{
    const struct move_edge *edges = c->edges;
    const int left[DRIVE_WHEELS] = {[DRIVE_FL] = 1};
    const int *selected = fl_only ? left : forward;
    char *other = fl_only ? "0" : "80";
    unsigned first30 = 0;
    struct launch_trace trace = {0};
    unsigned full[DRIVE_WHEELS] = {0}, area[DRIVE_WHEELS] = {0};
    chassis_boot();
    char *prep[] = {"h60_move","prepare4","80",other,other,other,"BATTERY_ONLY"};
    assert(h60_move_command(7, prep));
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                    "80",other,other,other};
    uint32_t last = turn_now;
    turn_now += 4;
    uint32_t start = turn_now;
    assert(h60_move_command(7, fire));
    unsigned pos = 0;
    for (unsigned frame = 0; frame < MOVE_STALL_MS / H60_SAMPLE_MS; ++frame)
    {
        turn_now = last;
        chassis_frame(1);
        last = turn_now;
        if (trace_id) trace_launch_commit(&trace, trace_id, last - start);
        for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
        {
            turn_now = last + j / MOVE_TICKS_MS;
            unsigned ms = turn_now - start;
            if (j % MOVE_TICKS_MS == 0)
            {
                if (ms == c->keep1) assert(chassis_keep("1"));
                if (ms == c->keep2) assert(chassis_keep("2"));
                while (pos < c->n && ms == edges[pos].ms)
                {
                    move_counter(&turn_cases[edges[pos].wheel], edges[pos].step);
                    ++pos;
                }
            }
            int mask = chassis_slot(selected);
            assert(h60_move_running() && (!mask || mask == (fl_only ? (1 << DRIVE_FL) : 15)));
            if (!mask) continue;
            unsigned ccr[] = {TIM1->CCR3, TIM12->CCR2, TIM1->CCR1, TIM9->CCR2};
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                if (!selected[w]) continue;
                unsigned width = 600u - ccr[w];
                if (w == DRIVE_FL && ms < H60_JOG_MS) first30 += width;
                assert(width >= 200 && width <= DRIVE_MAX_DUTY);
                if (width == DRIVE_MAX_DUTY) ++full[w];
                area[w] += width;
            }
        }
    }
    assert(pos == c->n);
    turn_now = last;
    chassis_frame(1);
    chassis_fault(MOVE_STALL);
    struct move_report r = h60_move_report();
    if (trace_id) finish_launch_trace(&trace, trace_id, &r);
    assert(r.elapsed == 206 && r.wheel == DRIVE_FL && r.sequence == 2);
    assert(r.pulses == 660 && r.confirmed == 659 && r.cruise_frames == 4);
    char *slow[] = {"h60_move","slow",ticket_text(r.ticket)};
    char *stop[] = {"h60_move","stop"};
    assert(!h60_move_command(3, slow) && h60_move_command(2, stop));
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        move_counter(&turn_cases[w], c->final[w] - c->off[w]);
    for (unsigned k = 0; k <= MOVE_STILL_MS / H60_SAMPLE_MS; ++k) chassis_frame(1);
    r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == MOVE_STALL && r.settle == MOVE_STILL);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(r.off[w] == c->off[w] && r.along[w] == c->off[w] && r.count[w] == c->final[w]);
        assert(r.first_forward_ms[w] == c->first[w] && !r.reverse[w]);
        assert(r.peak_duty[w] == c->peak[w]);
        assert(r.target[w] == (selected[w] ? 80 : 0));
        assert(r.sent[w] == (selected[w] ? 660u : 0u));
        assert(r.verified[w] == (selected[w] ? 659u : 0u));
        assert(r.peak_rpm_x100[w] == c->rpm[w] && r.cruise_sum[w] * 10 / 4 == c->mean[w]);
        assert(!r.duty[w] && !r.speed[w] && !r.goal[w]);
    }
    assert(h60_locked() && !chassis_keep("3") && !h60_move_command(7, prep));
    assert(!h60_move_command(7, fire));
    test_write(c->summary);
    test_write(" pulses=660/659 LOCKED FL full_slots=");
    test_write(ticket_text(full[DRIVE_FL]));
    test_write(" high_ticks="); test_write(ticket_text(area[DRIVE_FL]));
    if (fl_only)
    {
        /* Compare the first 30 ms from fire with the later 40% plateau.
         * These are simulated register widths, not measured motor current. */
        assert(first30 == 4200u && H60_JOG_MS == 30);
        assert(!r.count[DRIVE_FL] && !r.first_forward_ms[DRIVE_FL]);
        test_write(" first30_ticks="); test_write(ticket_text(first30));
    }
    else
    {
        test_write(" FR full_slots="); test_write(ticket_text(full[DRIVE_FR]));
        test_write(" high_ticks="); test_write(ticket_text(area[DRIVE_FR]));
    }
    test_write("\n");
    /* Same 206 ms trip and +25 permille/frame maximum rise. With no
     * feedback, reach the cap for 50 ms, up from 30 ms on MOVE/6. */
    unsigned expected_ms = h60_test_move_legacy_waveform ? 30 : 50;
    unsigned high = h60_test_move_legacy_waveform ? 198320 : 200000;
    assert(full[DRIVE_FL] == expected_ms * MOVE_TICKS_MS && area[DRIVE_FL] == high);
    assert(full[DRIVE_FR] == (fl_only ? 0u : full[DRIVE_FL]));
    assert(area[DRIVE_FR] == (fl_only ? 0u : high));
}

/* FR alone, forward. Check the pad mux and the unused half of MA as
 * well as the timer. Other channels may have modes but must be gated. */
static void check_fr_output_path(void)
{
    assert(TIM1->PSC == 41 && (TIM1->CR1 & TIM_CR1_OPM));
    assert((TIM1->CCMR1 & 0xffu) == TIM_CCMR1_OC1M);
    assert(TIM1->BDTR == TIM_BDTR_MOE && TIM1->CCER == TIM_CCER_CC1E);
    assert(!TIM9->CCER && !TIM12->CCER);
    assert(((GPIOE->AFR[1] >> 4) & 15u) == 1u);
    assert(((GPIOE->MODER >> (2 * 9)) & 3u) == 2u);
    assert(((GPIOE->MODER >> (2 * 11)) & 3u) == 1u);
    assert(!((GPIOE->ODR | GPIOE->IDR) & (1u << 11)));
}

/* QEMU only. Keep the gate mask separate from the raw compare registers:
 * both the empty slots and the active widths must line up. */
enum { FRONT_FL = 1 << DRIVE_FL, FRONT_FR = 1 << DRIVE_FR, FRONT_ALL = 15 };
struct front_slot { uint16_t ccr3, ccr1; uint8_t active; };
struct front_output {
    unsigned frames, slots, fr_end;
    int front_duty[MOVE_STALL_MS / H60_SAMPLE_MS];
    struct front_slot slot[MOVE_STALL_MS * MOVE_TICKS_MS];
};

static void capture_front_trace(const struct move_stall_case *c, unsigned selected,
                                unsigned delay, struct front_output *out,
                                const struct move_trace_row *inputs)
{
    int signs[] = {!!(selected & FRONT_FL), selected == FRONT_ALL,
                   !!(selected & FRONT_FR), selected == FRONT_ALL};
    char *left = selected & FRONT_FL ? "80" : "0", *right = selected & FRONT_FR ? "80" : "0";
    char *rear = selected == FRONT_ALL ? "80" : "0";
    unsigned raw = bench_vin.raw, sr2 = TIM2->SR, sr3 = TIM3->SR;
    chassis_boot_trace(inputs);
    char *prep[] = {"h60_move","prepare4",left,right,rear,rear,"BATTERY_ONLY"};
    assert(h60_move_command(7, prep));
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),left,right,rear,rear};
    uint32_t last = turn_now;
    turn_now += H60_SAMPLE_MS - delay;
    uint32_t start = turn_now;
    assert(h60_move_command(7, fire));
    unsigned pos = 0, slot = 0;
    out->frames = 0;
    for (unsigned frame = 0; frame <= MOVE_STALL_MS / H60_SAMPLE_MS; ++frame)
    {
        if (inputs)
        {
            /* The held duties are outputs under test. Do not inject them. */
            const struct move_trace_row *row = &inputs[frame];
            bench_vin.raw = row->raw;
            TIM2->CNT = row->fr_counter;
            TIM2->SR = row->fr_status;
            TIM3->CNT = row->fl_counter;
            TIM3->SR = row->fl_status;
        }
        turn_now = last;
        chassis_frame(1);
        last = turn_now;
        if (!h60_move_running()) break;
        struct move_report live = h60_move_report();
        assert(live.phase == MOVE_RUN && live.elapsed == delay + frame * H60_SAMPLE_MS);
        assert(frame < MOVE_STALL_MS / H60_SAMPLE_MS);
        out->front_duty[out->frames++] = live.duty[selected == FRONT_FR ? DRIVE_FR : DRIVE_FL];
        for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j, ++slot)
        {
            turn_now = last + j / MOVE_TICKS_MS;
            unsigned ms = turn_now - start;
            if (j % MOVE_TICKS_MS == 0)
            {
                if (ms == c->keep1) assert(chassis_keep("1"));
                if (ms == c->keep2) assert(chassis_keep("2"));
                while (pos < c->n && c->edges[pos].ms == ms)
                {
                    const struct move_edge *edge = &c->edges[pos++];
                    if (signs[edge->wheel]) move_counter(&turn_cases[edge->wheel], edge->step);
                }
            }
            unsigned mask = chassis_slot(signs);
            assert(h60_move_running() && !(mask & ~selected));
            assert(slot < MOVE_STALL_MS * MOVE_TICKS_MS);
            if (selected == FRONT_FR)
            {
                check_fr_output_path();
                if (!slot) out->fr_end = TIM1->ARR + 1u;
                assert(out->fr_end == TIM1->ARR + 1u);
            }
            out->slot[slot] = (struct front_slot){TIM1->CCR3, TIM1->CCR1, mask};
        }
    }
    chassis_fault(MOVE_STALL);
    struct move_report r = h60_move_report();
    assert(r.elapsed == MOVE_STALL_MS + delay % H60_SAMPLE_MS);
    assert(r.wheel == (selected & FRONT_FL ? DRIVE_FL : DRIVE_FR));
    assert(slot == (r.elapsed - delay) * MOVE_TICKS_MS);
    assert(slot == out->frames * H60_SAMPLE_MS * MOVE_TICKS_MS);
    out->slots = slot;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        if (!signs[w]) assert(!r.sent[w] && !r.verified[w] && !r.target[w] && !r.off[w]);
    if (inputs)
    {
        bench_vin.raw = raw;
        TIM2->SR = sr2;
        TIM3->SR = sr3;
    }
}

static void capture_front_output(const struct move_stall_case *c, unsigned selected,
                                 unsigned delay, struct front_output *out)
{
    capture_front_trace(c, selected, delay, out, 0);
}

/* Same front inputs with the other bridges active or parked. */
static void check_move_front_outputs(const struct move_stall_case *c)
{
    const unsigned selections[] = {FRONT_FL | FRONT_FR, FRONT_FL, FRONT_FR};
    struct front_output all, subset;
    unsigned comparisons = 0;
    for (unsigned delay = 1; delay <= H60_SAMPLE_MS; ++delay)
    {
        capture_front_output(c, FRONT_ALL, delay, &all);
        for (unsigned run = 0; run < sizeof(selections) / sizeof(selections[0]); ++run)
        {
            unsigned selected = selections[run];
            capture_front_output(c, selected, delay, &subset);
            assert(subset.slots == all.slots);
            for (unsigned j = 0; j < all.slots; ++j)
            {
                assert((all.slot[j].active & selected) == subset.slot[j].active);
                if (selected & FRONT_FL)
                {
                    assert(subset.slot[j].ccr3 == all.slot[j].ccr3);
                    ++comparisons;
                }
                if (selected & FRONT_FR)
                {
                    assert(subset.slot[j].ccr1 == all.slot[j].ccr1);
                    ++comparisons;
                }
            }
        }
    }
    assert(comparisons == 31840);
    test_write("SIM front isolation: 10 phases, 31840 TIM1 slots match solo/pair/all, parked outputs zero\n");
}

/* Use the FL-only 294245 timing for BOTH runs. Inject the single +1 seen
 * on FL in 70925 just before the first PWM slot at 183 ms, after any
 * same-ms control commit. Neither input reaches the progress threshold. */
static void check_move_fl183(const struct move_stall_case *solo)
{
    const struct move_edge edge = {183, DRIVE_FL, 1};
    const struct move_stall_case one = {
        .edges = &edge, .n = 1, .keep1 = solo->keep1, .keep2 = solo->keep2
    };
    struct front_output zero, plus;
    unsigned frames = 0, slots = 0, after_frames = 0, after_slots = 0;
    assert(!solo->n);
    for (unsigned delay = 1; delay <= H60_SAMPLE_MS; ++delay)
    {
        capture_front_output(solo, FRONT_FL, delay, &zero);
        struct move_report r = h60_move_report();
        assert(r.sequence == 2 && !r.first_forward_ms[DRIVE_FL] && !r.off[DRIVE_FL]);
        capture_front_output(&one, FRONT_FL, delay, &plus);
        r = h60_move_report();
        assert(r.sequence == 2 && r.first_forward_ms[DRIVE_FL] == edge.ms && r.off[DRIVE_FL] == 1);
        assert(plus.frames == zero.frames && plus.slots == zero.slots);
        for (unsigned f = 0; f < zero.frames; ++f)
        {
            assert(plus.front_duty[f] == zero.front_duty[f]);
            ++frames;
            if (delay + f * H60_SAMPLE_MS > edge.ms)
            {
                assert(plus.front_duty[f] == DRIVE_MAX_DUTY);
                ++after_frames;
            }
        }
        for (unsigned j = 0; j < zero.slots; ++j)
        {
            assert(plus.slot[j].active == zero.slot[j].active);
            assert(plus.slot[j].ccr3 == zero.slot[j].ccr3);
            ++slots;
            if (delay + j / MOVE_TICKS_MS >= edge.ms)
            {
                assert(plus.slot[j].active == FRONT_FL);
                assert(600u - plus.slot[j].ccr3 == DRIVE_MAX_DUTY);
                ++after_slots;
            }
        }

        /* Sensitivity check at the 6 ms phase of the two field replays.
         * Moving the same edge to 130 ms must shorten the 136 ms pulses. */
        if (delay == 6)
        {
            const struct move_edge early = {130, DRIVE_FL, 1};
            struct move_stall_case control = one;
            control.edges = &early;
            capture_front_output(&control, FRONT_FL, delay, &plus);
            assert(h60_move_report().first_forward_ms[DRIVE_FL] == early.ms);
            unsigned f = (early.ms - delay) / H60_SAMPLE_MS + 1;
            assert(delay + f * H60_SAMPLE_MS == 136);
            assert(plus.front_duty[f] == 342 && zero.front_duty[f] == 350);
            unsigned stride = H60_SAMPLE_MS * MOVE_TICKS_MS;
            for (unsigned j = f * stride; j < (f + 1) * stride; ++j)
            {
                assert(plus.slot[j].active == FRONT_FL && zero.slot[j].active == FRONT_FL);
                assert(600u - plus.slot[j].ccr3 == 342 && 600u - zero.slot[j].ccr3 == 350);
            }
            test_write("SIM FL130 +1 vs 0: commit=136 duty=342/350, 40 shorter CH3 pulses\n");
        }
    }
    assert(frames == 199 && slots == 7960 && after_frames == 16 && after_slots == 860);
    test_write("SIM FL183 +1 vs 0: 10 phases, 199 frames, 7960 TIM1 CH3 slots match,"
               " post-edge 16 commits/860 slots at 400 permille, both STALL LOCKED\n");
}

static void check_move_front_stall_replays(void)
{
    static const struct move_edge edges6[] = {
        {110,DRIVE_RR,2}, {120,DRIVE_RR,9}, {130,DRIVE_RR,19}, {140,DRIVE_RR,36},
        {146,DRIVE_RL,1}, {150,DRIVE_RR,60}, {151,DRIVE_RL,4},
        {160,DRIVE_RR,70}, {161,DRIVE_RL,5}, {170,DRIVE_RR,72}, {171,DRIVE_RL,1},
        {180,DRIVE_FL,1}, {180,DRIVE_RR,73}, {181,DRIVE_RL,1},
        {190,DRIVE_FL,1}, {190,DRIVE_RR,75}, {191,DRIVE_RL,1},
        {200,DRIVE_RR,73}, {201,DRIVE_RL,6}, {204,DRIVE_FR,1}
    };
    static const struct move_edge edges7[] = {
        {145,DRIVE_RL,1}, {151,DRIVE_RR,1}, {152,DRIVE_RL,3},
        {160,DRIVE_RR,9}, {161,DRIVE_RL,4}, {170,DRIVE_RR,16}, {171,DRIVE_RL,4},
        {180,DRIVE_RR,17}, {181,DRIVE_RL,4}, {183,DRIVE_FL,1},
        {190,DRIVE_RR,24}, {191,DRIVE_RL,4}, {200,DRIVE_RR,24}, {201,DRIVE_RL,19}
    };
    static const struct move_stall_case replay6 = {
        edges6, sizeof(edges6)/sizeof(edges6[0]), 108, 200,
        {2,19,1,489}, {2,22,1,501}, {180,146,204,110}, {400,400,400,388},
        {4,24,0,366}, {0,2,0,180},
        "SIM 62355: 206 ms FL STALL first=180/204/146/110 final=2/1/22/501"
    };
    static const struct move_stall_case replay7 = {
        edges7, sizeof(edges7)/sizeof(edges7[0]), 110, 201,
        {1,39,0,91}, {1,52,0,104}, {183,145,0,151}, {400,400,400,400},
        {4,63,0,117}, {0,10,0,40},
        "SIM 70925: 206 ms FL STALL first=183/0/145/151 final=1/0/52/104"
    };
    /* MOVE/7, manually triggered FL only. Both live readings and the
     * frozen report were zero. No encoder edges are injected. */
    static const struct move_stall_case solo7 = {
        .keep1 = 104, .keep2 = 199, .peak = {[DRIVE_FL] = 400},
        .summary = "SIM 294245: 206 ms FL solo STALL first=0 final=0 parked=0"
    };
    check_move_front_stall(&replay6, 0, 0);
    check_move_front_stall(&replay7, 0, h60_test_move_legacy_waveform ? 0 : 70925);
    if (!h60_test_move_legacy_waveform)
    {
        check_move_front_stall(&solo7, 1, 294245);
        check_move_front_outputs(&replay7);
        check_move_fl183(&solo7);
    }
}

/* Same four 80 mm/s wheel commands. Each synthetic motor needs an
 * uninterrupted plateau before the first eight counts. This is a sensitivity
 * test, not a measurement of breakaway torque or a decoded bench trace. */
static void check_move_delayed_start(void)
{
    const unsigned delay_ms[] = {40,25,38,15}; /* FL RL FR RR */
    unsigned run[DRIVE_WHEELS] = {0};
    int active[DRIVE_WHEELS] = {0}, prior[DRIVE_WHEELS] = {0};
    chassis_boot();
    char *prep[] = {"h60_move","prepare4","80","80","80","80","BATTERY_ONLY"};
    assert(h60_move_command(7, prep));
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                    "80","80","80","80"};
    uint32_t last = turn_now;
    turn_now += 4;
    uint32_t start = turn_now;
    assert(h60_move_command(7, fire));
    for (unsigned f = 0; f < 45 && h60_move_running(); ++f)
    {
        turn_now = last;
        chassis_frame(1);
        last = turn_now;
        struct move_report r = h60_move_report();
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            assert(r.duty[w] >= 0 && r.duty[w] <= DRIVE_MAX_DUTY);
            assert(r.duty[w] <= prior[w] + (r.phase == MOVE_SLOW ? 0 : DRIVE_DUTY_STEP));
            prior[w] = r.duty[w];
        }
        for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS && h60_move_running(); ++j)
        {
            turn_now = last + j / MOVE_TICKS_MS;
            unsigned ms = turn_now - start;
            if (j % MOVE_TICKS_MS == 0)
            {
                if (ms == 108) assert(chassis_keep("1"));
                if (ms == 200) assert(chassis_keep("2"));
                if (ms == 290) assert(chassis_keep("3"));
                if (ms == 220)
                {
                    char *slow[] = {"h60_move","slow",ticket_text(r.ticket)};
                    assert(h60_move_command(3, slow));
                }
            }
            int mask = chassis_slot(forward);
            unsigned ccr[] = {TIM1->CCR3, TIM12->CCR2, TIM1->CCR1, TIM9->CCR2};
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                if (!active[w])
                {
                    int full = (mask & (1 << w)) && 600u - ccr[w] == DRIVE_MAX_DUTY;
                    run[w] = full ? run[w] + 1 : 0;
                    if (run[w] >= delay_ms[w] * MOVE_TICKS_MS)
                    {
                        active[w] = 1;
                        move_counter(&turn_cases[w], MOVE_PROGRESS);
                    }
                }
                else if ((mask & (1 << w)) && j % MOVE_TICKS_MS == 0)
                    move_counter(&turn_cases[w], 4);
            }
        }
    }
    turn_now = last;
    for (unsigned k = 0; k <= MOVE_STILL_MS / H60_SAMPLE_MS + 1; ++k) chassis_frame(1);
    struct move_report r = h60_move_report();
    assert(r.settle == MOVE_STILL && h60_locked() && !h60_move_command(7, prep));
    if (h60_test_move_legacy_waveform)
    {
        assert(!active[DRIVE_FL] && !active[DRIVE_FR]);
        assert(r.phase == MOVE_FAULT && r.reason == MOVE_STALL && r.wheel == DRIVE_FL);
        assert(r.elapsed == 206);
    }
    else
    {
        assert(r.phase == MOVE_DONE && r.reason == MOVE_OK && r.sequence == 3);
        assert(r.pulses == r.confirmed && r.elapsed == 376);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            assert(active[w] && r.first_forward_ms[w] <= MOVE_STALL_MS);
            assert(r.count[w] >= MOVE_PROGRESS && !r.reverse[w] && !r.duty[w]);
            assert(r.sent[w] == r.verified[w] && r.sent[w] > 0);
        }
    }
    test_write(h60_test_move_legacy_waveform ? "SIM launch delayed MOVE/6 STALL 206 ms LOCKED\n" :
                                         "SIM launch delayed MOVE/7 DONE 376 ms STILL LOCKED\n");
}

/* A single edge in either direction vetoes the start assist for this run.
 * A wheel at rest must not borrow the assist from an active neighbour. */
static void check_move_breakaway_edges(void)
{
    const int signs[] = {1,1,1,0};
    const int original[] = {342,363,384,394};
    chassis_boot();
    char *prep[] = {"h60_move","prepare4","80","80","80","0","BATTERY_ONLY"};
    assert(h60_move_command(7, prep));
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                    "80","80","80","0"};
    assert(h60_move_command(7, fire));
    for (unsigned frame = 1; frame <= 17; ++frame)
    {
        chassis_frame(1);
        struct move_report r = h60_move_report();
        assert(r.phase == MOVE_RUN && !r.duty[DRIVE_RR] && !r.sent[DRIVE_RR]);
        if (frame == 10) assert(chassis_keep("1"));
        if (frame == 13)
        {
            assert(r.duty[DRIVE_FL] == 325 && r.duty[DRIVE_FR] == 325);
            move_counter(&turn_cases[DRIVE_FL], 1);
            move_counter(&turn_cases[DRIVE_RL], -1);
        }
        if (frame >= 14)
        {
            int normal = original[frame - 14];
            assert(r.duty[DRIVE_FL] == normal && r.duty[DRIVE_RL] == normal);
            assert(r.reverse[DRIVE_RL] == 1 && r.first_forward_ms[DRIVE_FL] == 130);
            assert(launch_veto_for(&r, DRIVE_FL) == FIRST_FORWARD);
            assert(launch_veto_for(&r, DRIVE_RL) == BACK_EDGE);
            assert(launch_veto_for(&r, DRIVE_RR) == PARKED);
            assert(r.duty[DRIVE_FR] == (frame <= 15 ? (int)frame * DRIVE_DUTY_STEP : normal));
            if (frame == 14) move_counter(&turn_cases[DRIVE_RL], 1);
            if (frame == 15) move_counter(&turn_cases[DRIVE_FR], 1);
        }
        for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
            assert(!(chassis_slot(signs) & (1 << DRIVE_RR)));
    }
    char *stop[] = {"h60_move","stop"};
    assert(h60_move_command(2, stop));
    chassis_fault(MOVE_CANCEL);
    test_write("SIM launch veto: first positive, reverse, stopped wheel and no rearm PASS\n");
}

/* Compare each legal signed target against the unchanged controller.
 * Only +80 can use the higher initial duty. No feedback must always trip. */
static void check_move_breakaway_targets(void)
{
    unsigned cases = 0;
    const int step[DRIVE_WHEELS] = {0};
    for (int sign = -1; sign <= 1; sign += 2)
    for (int speed = DRIVE_MIN_SPEED; speed <= DRIVE_MAX_SPEED; ++speed)
    {
        char value[] = {'-', '0' + speed / 10, '0' + speed % 10, 0};
        int signs[] = {sign, sign, sign, sign};
        struct drive_motion normal;
        int target = sign * speed;
        assert(drive_plan(&normal, target, 0, 0));
        chassis_start(value + (sign > 0), "0", "0");
        for (int frame = 1; frame * H60_SAMPLE_MS < MOVE_STALL_MS; ++frame)
        {
            assert(drive_regulate(&normal, step, H60_SAMPLE_MS, 0));
            struct move_report r = h60_move_report();
            assert(r.phase == MOVE_RUN);
            if (frame == 10) assert(chassis_keep("1"));
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                int expected = normal.duty[w];
                if (target == 80)
                {
                    expected = frame * DRIVE_DUTY_STEP;
                    if (expected > DRIVE_MAX_DUTY) expected = DRIVE_MAX_DUTY;
                }
                assert(r.duty[w] == expected && r.goal[w] == normal.goal[w]);
                assert(!r.first_forward_ms[w] && !r.reverse[w]);
            }
            for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
                chassis_slot(signs);
            chassis_frame(1);
        }
        chassis_fault(MOVE_STALL);
        assert(h60_move_report().elapsed == MOVE_STALL_MS);
        ++cases;
    }
    assert(cases == 82);
    test_write("SIM launch targets: 82 signed speeds, only +80 assisted, STALL 200 ms LOCKED\n");
}

/* Exercise the actual protection paths while the +80 request is elevated. */
static void check_move_breakaway_stops(void)
{
    const enum move_reason faults[] = {MOVE_ESTOP, MOVE_SWITCH, MOVE_LINK, MOVE_WATCHDOG,
                                       MOVE_STALL, MOVE_REVERSE};
    for (unsigned mode = 0; mode < sizeof(faults) / sizeof(faults[0]); ++mode)
    {
        chassis_start("80", "0", "0");
        for (unsigned frame = 1; frame <= 16; ++frame)
        {
            if (frame == 10 && faults[mode] != MOVE_LINK) assert(chassis_keep("1"));
            for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
                chassis_slot(forward);
            if (frame < 16) chassis_frame(1);
        }
        struct move_report r = h60_move_report();
        assert(r.phase == MOVE_RUN && r.elapsed == 160);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w) assert(r.duty[w] == 400);
        if (faults[mode] == MOVE_ESTOP) GPIOE->IDR = 0;
        if (faults[mode] == MOVE_SWITCH) GPIOB->IDR = 3;
        if (faults[mode] == MOVE_REVERSE)
            move_counter(&turn_cases[DRIVE_FL], -DRIVE_START_BACK - 1);
        if (faults[mode] == MOVE_WATCHDOG)
        {
            for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
                chassis_slot(forward);
        }
        else if (faults[mode] == MOVE_LINK || faults[mode] == MOVE_STALL)
        {
            if (faults[mode] == MOVE_STALL)
            {
                char *slow[] = {"h60_move","slow",ticket_text(r.ticket)};
                assert(h60_move_command(3, slow));
            }
            for (unsigned frame = 17; frame <= 20; ++frame)
            {
                chassis_frame(1);
                struct move_report next = h60_move_report();
                if (faults[mode] == MOVE_STALL)
                    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                        assert(next.duty[w] < r.duty[w]);
                r = next;
                if (frame < 20)
                    for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
                        chassis_slot(forward);
            }
            assert(r.elapsed == MOVE_STALL_MS);
        }
        else h60_test_move_tick(0);
        chassis_fault(faults[mode]);
        assert(!chassis_keep("2"));
    }
    test_write("SIM launch protection: ESTOP switch link watchdog slow+stall reverse LOCKED\n");
}

/* Independent physical expectations for the MOVE/6 rear-left trial.
 * Drive selected logical signs with synthetic encoder travel in both
 * directions. Deliberately corrupt the channel and the sampled pad too. */
static void check_move_rl_route(void)
{
    const unsigned rl = DRIVE_RL;
    assert(drive_encoders[rl].socket == DRIVE_MD && drive_encoders[rl].sign == -1);
    for (int dir = 1; dir >= -1; dir -= 2)
    {
        const int signs[DRIVE_WHEELS] = {[DRIVE_RL] = dir};
        char *target = dir > 0 ? "80" : "-80";
        unsigned channel = dir > 0 ? TIM_CCER_CC2E : TIM_CCER_CC1E;
        unsigned pin = dir > 0 ? 15u : 14u;
        for (unsigned bad = 0; bad <= 3; ++bad)
        {
            chassis_boot();
            char *prep[] = {"h60_move","prepare4","0","0",target,"0","BATTERY_ONLY"};
            assert(h60_move_command(7, prep) && h60_locked());
            char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                            "0","0",target,"0"};
            assert(h60_move_command(7, fire));
            chassis_frame(1);
            assert(TIM12->CCER == channel && !TIM1->CCER && !TIM9->CCER);
            assert(((GPIOB->MODER >> 28) & 15u) == (dir > 0 ? 9u : 6u));
            assert(((GPIOB->AFR[1] >> (4 * (pin - 8))) & 15u) == 9u);
            assert(!(GPIOB->ODR & (3u << 14)));
            for (unsigned j = 0; j < 7; ++j) assert(!chassis_slot(signs));
            if (bad == 1)
            {
                TIM12->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
                h60_test_move_tick(0);
                chassis_fault(MOVE_ROUTE);
            }
            else if (bad == 2)
            {
                h60_test_move_tick(0);
                assert(TIM12->CR1 & TIM_CR1_CEN);
                TIM12->CNT = 500;
                GPIOB->IDR |= 1u << (pin ^ 1u);
                h60_test_move_tick(1);
                GPIOB->IDR = 2;
                chassis_fault(MOVE_ROUTE);
            }
            else
            {
                assert(chassis_slot(signs) == (1 << rl));
                assert((dir > 0 ? TIM12->CCR2 : TIM12->CCR1) == 400);
                move_counter(&turn_cases[rl], bad ? -dir * 9 : dir * 20);
                if (bad)
                {
                    assert(!chassis_slot(signs));
                    chassis_fault(MOVE_REVERSE);
                    assert(h60_move_report().reverse_cause == DRIVE_GUARD_REVERSE_LIMIT);
                }
                else
                {
                    for (unsigned j = 8; j < 40; ++j) chassis_slot(signs);
                    chassis_frame(1);
                    struct move_report r = h60_move_report();
                    assert(r.count[rl] == dir * 20 && r.along[rl] == 20 && !r.reverse[rl]);
                    assert(r.target[rl] == dir * 80 && r.speed[rl] * dir > 0);
                    char *slow[] = {"h60_move","slow",ticket_text(r.ticket)};
                    assert(h60_move_command(3, slow));
                    for (unsigned n = 0; n < 4 && h60_move_running(); ++n)
                    {
                        for (unsigned j = 0; j < 40 && h60_move_running(); ++j)
                            assert(!(chassis_slot(signs) & ~(1 << rl)));
                        chassis_frame(1);
                    }
                    for (unsigned n = 0; n <= MOVE_STILL_MS / H60_SAMPLE_MS; ++n) chassis_frame(1);
                    r = h60_move_report();
                    assert(r.phase == MOVE_DONE && r.reason == MOVE_OK && r.settle == MOVE_STILL);
                    assert(r.count[rl] == dir * 20 && r.sent[rl] && r.verified[rl] == r.sent[rl]);
                }
            }
            struct move_report r = h60_move_report();
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                assert(!r.duty[w] && r.peak_duty[w] <= DRIVE_MAX_DUTY);
                if (w != rl) assert(!r.target[w] && !r.sent[w] && !r.count[w] && !r.verified[w]);
            }
            assert(h60_locked() && !TIM12->CCER && !TIM12->CR1);
            assert(((GPIOB->MODER >> 28) & 15u) == 5u);
            assert(!h60_move_command(7, prep));
        }
    }
    test_write("SIM RL only: +80 PB15/CH2, -80 PB14/CH1, bad channel/pad/feedback LOCKED\n");
}

/* FR-only 319191 and FL-only 294245. Align at the first control commit,
 * not at fire: the first frames fell in different 10 ms sample phases. */
static void check_move_fr_stall(void)
{
    const struct move_stall_case left = {.keep1 = 104, .keep2 = 199};
    const struct move_stall_case right = {.keep1 = 107, .keep2 = 198};
    struct front_output fl, fr;
    capture_front_output(&left, FRONT_FL, 6, &fl);
    capture_front_output(&right, FRONT_FR, 2, &fr);
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == MOVE_STALL && r.wheel == DRIVE_FR);
    assert(r.elapsed == 202 && r.sequence == 2 && r.cruise_frames == 4);
    assert(r.pulses == 660 && r.confirmed == 659);
    assert(fr.frames == 20 && fl.frames == fr.frames && fr.slots == 800 && fl.slots == fr.slots);
    unsigned pulses = 0, full = 0, area = 0;
    for (unsigned f = 0; f < fr.frames; ++f)
        assert(fl.front_duty[f] == fr.front_duty[f]);
    for (unsigned i = 0; i < fr.slots; ++i)
    {
        assert((fl.slot[i].active ? FRONT_FR : 0) == fr.slot[i].active);
        assert(fl.slot[i].ccr3 == fr.slot[i].ccr1);
        if (!fr.slot[i].active) continue;
        unsigned width = 600u - fr.slot[i].ccr1;
        assert(width >= 200 && width <= DRIVE_MAX_DUTY);
        if (width == DRIVE_MAX_DUTY) ++full;
        area += width;
        ++pulses;
    }
    assert(pulses == r.pulses && full == 200 && area == 200000);
    assert(fr.slot[fr.slots - 1].active == FRONT_FR && fr.slot[fr.slots - 1].ccr1 == 200);
    char *slow[] = {"h60_move","slow",ticket_text(r.ticket)};
    char *stop[] = {"h60_move","stop"};
    assert(!h60_move_command(3, slow) && h60_move_command(2, stop));
    for (unsigned i = 0; i <= MOVE_STILL_MS / H60_SAMPLE_MS; ++i) chassis_frame(1);
    r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == MOVE_STALL && r.settle == MOVE_STILL);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(r.target[w] == (w == DRIVE_FR ? 80 : 0));
        assert(r.peak_duty[w] == (w == DRIVE_FR ? 400 : 0));
        assert(r.sent[w] == (w == DRIVE_FR ? 660u : 0u));
        assert(r.verified[w] == (w == DRIVE_FR ? 659u : 0u));
        assert(!r.first_forward_ms[w] && !r.off[w] && !r.count[w] && !r.reverse[w]);
        assert(!r.along[w] && !r.duty[w] && !r.goal[w] && !r.speed[w]);
        assert(!r.peak_rpm_x100[w] && !r.cruise_sum[w]);
    }
    assert(!chassis_keep("3") && h60_locked());
    test_write("SIM 319191: 202 ms FR solo STALL first=0 final=0 pulses=660/659 STILL LOCKED"
               " matched FL 294245 after first commit: 20 frames 800 slots 200 full 200000 ticks\n");
}

/* Inject front output faults at the first nonempty slot. Do not conflate
 * a failed GPIO/timer observation (ROUTE) with lack of motion (STALL). */
static void check_move_front_observation(void)
{
    enum { NO_MOE, BAD_CHANNEL, NO_HIGH, WRONG_PIN, BAD_TIME, STUCK_HIGH, NO_CC, NO_UPDATE, CASES };
    for (unsigned side = 0; side < 2; ++side)
    for (unsigned fault = 0; fault < CASES; ++fault)
    {
        unsigned w = side ? DRIVE_FR : DRIVE_FL;
        int signs[DRIVE_WHEELS] = {0};
        signs[w] = 1;
        char *l = side ? "0" : "80", *r = side ? "80" : "0";
        char *prep[] = {"h60_move","prepare4",l,r,"0","0","BATTERY_ONLY"};
        chassis_boot();
        assert(h60_move_command(7, prep));
        char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),l,r,"0","0"};
        assert(h60_move_command(7, fire));
        chassis_frame(1);
        for (unsigned i = 0; i < 7; ++i) assert(!chassis_slot(signs));
        assert(h60_move_running() && !h60_move_report().pulses);
        unsigned pin = side ? 9 : 13, other = side ? 13 : 9;
        if (fault <= BAD_CHANNEL)
        {
            if (fault == NO_MOE) TIM1->BDTR = 0;
            else TIM1->CCER = side ? TIM_CCER_CC3E : TIM_CCER_CC1E;
            h60_test_move_tick(0);
        }
        else if (fault <= BAD_TIME)
        {
            h60_test_move_tick(0);
            assert((TIM1->CR1 & TIM_CR1_CEN) && (side ? TIM1->CCR1 : TIM1->CCR3) == 400);
            TIM1->CNT = fault == BAD_TIME ? 399 : 500;
            if (fault != NO_HIGH) GPIOE->IDR |= 1u << (fault == WRONG_PIN ? other : pin);
            h60_test_move_tick(1);
        }
        else
        {
            assert(chassis_slot(signs) == (1 << w));
            if (fault == STUCK_HIGH) GPIOE->IDR |= 1u << pin;
            if (fault == NO_CC) TIM1->SR &= ~(side ? TIM_SR_CC1IF : TIM_SR_CC3IF);
            if (fault == NO_UPDATE) TIM1->SR &= ~TIM_SR_UIF;
            h60_test_move_tick(0);
        }
        chassis_fault(MOVE_ROUTE);
        assert(!TIM1->CCER && !TIM1->BDTR && !h60_move_report().confirmed);
        assert(!h60_move_command(7, prep));
    }
    test_write("SIM TIM1 FL/FR: MOE channel pad-low wrong-pin timing stuck-high CC UIF"
               " 16 ROUTE trips LOCKED\n");
}

/* Replay the retained FR timestamps, including the last keep stored by
 * the board (197 ms). The serial reply was formatted at 198 ms. Only the
 * ordering of the final hardware observation and control frame is varied. */
static void check_move_fr_terminal_slot(void)
{
    enum { COMPLETE, LOW_PE9, MISSING_CC_AT_CUTOFF, MISSING_CC_AT_TICK, CASES };
    enum { PREPARED = 319190, STARTED = 319207, KEPT = 319404, ENDED = 319409 };
    const int signs[DRIVE_WHEELS] = {[DRIVE_FR] = 1};
    for (unsigned mode = 0; mode < CASES; ++mode)
    {
        turn_boot();
        h60_test_move_reset();
        TIM2->CNT = 0; /* turn_boot normally exercises the wrap boundary */
        chassis = (struct drive_feedback){0};
        move_sample = 0;
        turn_now = PREPARED - 1 - 3 * H60_SAMPLE_MS;
        for (unsigned i = 0; i < 3; ++i) chassis_frame(1);
        char *prep[] = {"h60_move","prepare4","0","80","0","0","BATTERY_ONLY"};
        turn_now = PREPARED;
        assert(h60_move_command(7, prep) && h60_move_report().ticket == 319191);
        turn_now = PREPARED - 1;
        chassis_frame(1);
        char *fire[] = {"h60_move","fire4","319191","0","80","0","0"};
        turn_now = STARTED;
        assert(h60_move_command(7, fire));
        unsigned slots = 0;
        for (unsigned frame = STARTED + 2; frame < ENDED; frame += H60_SAMPLE_MS)
        {
            turn_now = frame - H60_SAMPLE_MS;
            chassis_frame(1);
            for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
            {
                turn_now = frame + j / MOVE_TICKS_MS;
                if (j % MOVE_TICKS_MS == 0)
                {
                    if (turn_now == STARTED + 107) assert(chassis_keep("1"));
                    if (turn_now == KEPT) assert(chassis_keep("2"));
                }
                if (++slots == (ENDED - STARTED - 2) * MOVE_TICKS_MS) break;
                assert(!(chassis_slot(signs) & ~FRONT_FR) && h60_move_running());
            }
        }
        assert(slots == 800 && turn_now == ENDED - 1);
        h60_test_move_tick(0);
        struct move_report r = h60_move_report();
        assert(r.sent[DRIVE_FR] == 660 && r.verified[DRIVE_FR] == 659 && r.sequence == 2);
        assert(r.duty[DRIVE_FR] == 400 && TIM1->CCR1 == 200 && TIM1->ARR == 599);
        assert(TIM1->CCER == TIM_CCER_CC1E && (TIM1->CR1 & TIM_CR1_CEN));
        TIM1->CNT = 500;
        if (mode != LOW_PE9) GPIOE->IDR |= 1u << 9;
        h60_test_move_tick(1);
        if (mode == LOW_PE9) chassis_fault(MOVE_ROUTE);
        else
        {
            assert(h60_move_running());
            GPIOE->IDR &= ~(1u << 9);
            TIM1->CNT = 0;
            TIM1->CR1 &= ~TIM_CR1_CEN;
            TIM1->SR = TIM_SR_UIF | (mode == COMPLETE ? TIM_SR_CC1IF : 0);
            if (mode == MISSING_CC_AT_TICK)
            {
                turn_now = ENDED;
                h60_test_move_tick(0);
                chassis_fault(MOVE_ROUTE);
            }
            else
            {
                turn_now = ENDED - H60_SAMPLE_MS;
                chassis_frame(1);
                chassis_fault(MOVE_STALL);
                assert(h60_move_report().wheel == DRIVE_FR && h60_move_report().elapsed == 202);
            }
        }
        r = h60_move_report();
        assert(r.pulses == 660 && r.confirmed == 659 && !r.count[DRIVE_FR]);
        assert(!TIM1->CCER && !TIM1->BDTR && !chassis_keep("3") && h60_locked());
        if (r.reason == MOVE_STALL)
        {
            char *stop[] = {"h60_move","stop"};
            assert(h60_move_command(2, stop));
            for (unsigned ms = 0; ms < MOVE_STILL_MS; ms += H60_SAMPLE_MS) chassis_frame(1);
            r = h60_move_report();
            assert(r.settle == MOVE_STILL && r.phase == MOVE_FAULT && r.reason == MOVE_STALL);
            assert(r.elapsed == 202 && !r.off[DRIVE_FR] && !r.count[DRIVE_FR] && h60_locked());
        }
    }
    test_write("SIM FR terminal: keep=197 ms 800 slots 660/659 PE9-low=ROUTE "
               "missing-CC-checked=ROUTE frame-first=STALL with/without CC STILL LOCKED\n");
}

/* Controller-side timing only. In PWM2 each pulse ends at count 600.
 * Compare gaps against AT8236-S409-V1.1 tSLEEP, not a simulated bridge. */
static void check_move_fr_spacing(void)
{
    enum { TICKS_US = 4, SLOT_TICKS = 1000, FIRST_MS = 2, EARLY_MS = 30 };
    const struct move_stall_case right = {.keep1 = 107, .keep2 = 197};
    struct front_output fr;
    capture_front_output(&right, FRONT_FR, FIRST_MS, &fr);
    unsigned previous = 0, active = 0, early = 0, gaps_1950 = 0, gaps_950 = 0, gaps_700 = 0;
    for (unsigned i = 0; i < fr.slots; ++i)
    {
        int full_window = i >= fr.slots - 50 * MOVE_TICKS_MS;
        if (full_window) assert(fr.slot[i].active == FRONT_FR && fr.slot[i].ccr1 == 200);
        if (!fr.slot[i].active) continue;
        unsigned width = 600u - fr.slot[i].ccr1;
        if (i < (EARLY_MS - FIRST_MS) * MOVE_TICKS_MS) early += width;
        if (active)
        {
            unsigned gap = (i - previous) * SLOT_TICKS - width;
            if (gap == 1950 * TICKS_US) ++gaps_1950;
            else if (gap == 950 * TICKS_US) ++gaps_950;
            else if (gap == 700 * TICKS_US) ++gaps_700;
            else assert(gap <= 450 * TICKS_US);
            if (i >= EARLY_MS * MOVE_TICKS_MS) assert(gap <= 450 * TICKS_US);
            if (full_window) assert(gap == 150 * TICKS_US);
        }
        previous = i;
        ++active;
    }
    assert(active == 660 && early == 1350 * TICKS_US);
    assert(gaps_1950 == 4 && gaps_950 == 10 && gaps_700 == 10);
    test_write("SIM FR gaps: 1950us x4 950us x10 700us x10 first30_high_us=1350 "
               "last50_gap_us=150 (timer model only)\n");
}

/* MOVE/8: sample the previously committed request before the VIN decision.
 * The two status registers are observations, never edge counters. */
static void check_move_start_trace(void)
{
    static const unsigned raw[] = {1184,1100,1422,1185,1200,1421,1367,0,4095};
    const int signs[DRIVE_WHEELS] = {[DRIVE_FR] = 1};
    unsigned saved = bench_vin.raw, frames = 0, trips = 0, stalls = 0;
    for (unsigned delay = 1; delay <= H60_SAMPLE_MS; ++delay)
    for (unsigned n = 0; n < sizeof(raw)/sizeof(raw[0]); ++n)
    {
        int bad = raw[n] < 1185 || raw[n] > 1421;
        bench_vin.raw = 1367;
        chassis_boot();
        TIM2->SR = 1;
        TIM3->SR = 4;
        char *p[] = {"h60_move","prepare4","0","80","0","0","BATTERY_ONLY"};
        assert(h60_move_command(7, p));
        chassis_frame(1);
        char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),"0","80","0","0"};
        uint32_t last = turn_now, start = last + H60_SAMPLE_MS - delay;
        turn_now = start;
        assert(h60_move_command(7, fire) && !h60_test_move_trace(0, 0));
        unsigned frame = 0;
        struct move_trace_row row;
        while (h60_move_running())
        {
            turn_now = last;
            unsigned elapsed = delay + H60_SAMPLE_MS * frame;
            assert(frame < MOVE_TRACE_ROWS);
            bench_vin.raw = frame == 12 ? raw[n] : 1367;
            TIM2->SR = frame >= 12 ? 3 : 1;
            TIM3->SR = frame >= 12 ? 5 : 4;
            int prior = h60_move_report().duty[DRIVE_FR];
            chassis_frame(1);
            last = turn_now;
            ++frames;
            assert(h60_test_move_trace(frame, &row) == frame + 1);
            assert(row.ms == elapsed && row.raw == bench_vin.raw && row.fr_duty == prior);
            assert(row.fr_counter == TIM2->CNT && row.fr_status == TIM2->SR);
            assert(!row.fl_duty && row.fl_counter == TIM3->CNT && row.fl_status == TIM3->SR);
            if (frame == 12 && delay == 2) assert(prior == 300);
            ++frame;
            if (!h60_move_running()) break;
            for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
            {
                turn_now = last + j / MOVE_TICKS_MS;
                unsigned ms = turn_now - start;
                if (!(j % MOVE_TICKS_MS))
                {
                    if (ms == 107) assert(chassis_keep("1"));
                    if (ms == 197) assert(chassis_keep("2"));
                }
                assert(!(chassis_slot(signs) & ~FRONT_FR));
            }
            assert(h60_move_running() && elapsed < MOVE_STALL_MS);
        }
        chassis_fault(bad ? MOVE_VIN : MOVE_STALL);
        struct move_report r = h60_move_report();
        assert(r.elapsed == (bad ? 120 + delay : MOVE_STALL_MS + delay % H60_SAMPLE_MS));
        assert(!TIM1->CCER && !TIM1->BDTR && !r.count[DRIVE_FR]);
        if (bad) { assert(frame == 13); ++trips; }
        else { assert(frame == (delay == H60_SAMPLE_MS ? 20u : 21u)); ++stalls; }
        if (!bad && delay == 2) assert(r.pulses == 660 && r.confirmed == 659);
        bench_vin.raw = 1367;
        for (unsigned k = 0; k < 22; ++k) chassis_frame(1);
        assert(h60_locked() && h60_move_report().settle == MOVE_STILL);
        assert(h60_test_move_trace(12, &row) == frame);
        assert(row.ms == delay + 120 && row.raw == raw[n] && row.fr_status == 3 && row.fl_status == 5);
    }
    bench_vin.raw = saved;
    TIM2->SR = TIM3->SR = 0;
    assert(trips == 50 && stalls == 40 && frames == 1486);
    test_write("SIM MOVE/8 trace: 90 cases, 50 VIN frames, 40 STALL, 1486 rows LOCKED\n");
}

/* Compare the actual timer requests on a common fire-to-trip clock.
 * Only MOVE has a measured startup trace. TURN is a no-motion control,
 * with the same frame phase, not a reconstruction of its successful run.
 * Both simulations neglect ISR latency and the downstream power stage. */
static void check_fr_start_pwm(const struct front_output *fr, unsigned delay_ms)
{
    enum { COUNTS_US = 4, SLOT = 1000, FULL = 400, FIRST_WINDOW = 30 };
    const unsigned delay = delay_ms * MOVE_TICKS_MS;
    const unsigned stop = delay + fr->slots;
    assert(delay_ms == 7 && stop == 207 * TEST_TICKS_PER_MS);
    assert(H60_TURN_PWM_HZ == MOVE_PWM_HZ && MOVE_PWM_HZ == 4000);
    assert(H60_TURN_STALL_MS == MOVE_STALL_MS && H60_TURN_MIN_PROGRESS == MOVE_PROGRESS);
    unsigned turn_high = 0, move_high = 0, first = 0, full = 0, active = 0;
    unsigned last_end = 0, turn_first = 0, move_first = 0;
    turn_boot();
    assert(turn_arm());
    turn_now += H60_SAMPLE_MS - delay_ms;
    const uint32_t fire = turn_now;
    assert(turn_go());
    for (unsigned i = 0; i <= stop; ++i)
    {
        turn_now = fire + i / TEST_TICKS_PER_MS;
        if (i >= delay && (i - delay) % TEST_SAMPLE_TICKS == 0)
            h60_turn_update(&bench_panel, &bench_vin, 1, ++turn_sequence, turn_now);
        if (i == stop) break;
        turn_to_midpoint();
        assert(h60_turn_phase() == TURN_RUNNING);
        check_fr_output_path();
        unsigned rise = TIM1->CCR1, end = TIM1->ARR + 1u;
        assert(rise == 300 && end == 700 && end - rise == FULL);
        turn_finish_pulse();
        turn_high += end - rise;
        if (i < FIRST_WINDOW * TEST_TICKS_PER_MS) turn_first += end - rise;
        if (i < delay) continue;
        const struct front_slot *p = &fr->slot[i - delay];
        if (!p->active) { assert(p->ccr1 == fr->fr_end && !full); continue; }
        assert(p->active == FRONT_FR && p->ccr1 < fr->fr_end);
        unsigned width = fr->fr_end - p->ccr1;
        if (!active) first = i * SLOT + p->ccr1;
        ++active;
        if (i < FIRST_WINDOW * TEST_TICKS_PER_MS) move_first += width;
        move_high += width;
        if (width == end - rise)
        {
            /* The 25 us advance moves both edges; it does not shorten the pulse. */
            const unsigned advance = 25u * COUNTS_US;
            assert(rise == p->ccr1 + advance && end == fr->fr_end + advance);
            assert(i * SLOT + p->ccr1 - last_end == SLOT - FULL);
            ++full;
        }
        else assert(!full && width < FULL);
        last_end = i * SLOT + fr->fr_end;
    }
    struct h60_turn_report t = h60_turn_report();
    assert(t.starts == stop && t.pin_high == stop && t.elapsed_ms == 207);
    assert(t.result == TURN_STALL && !t.progress && h60_locked());
    assert(first == 8850 * COUNTS_US && active == 660 && full == 200);
    assert(turn_first == 12000 * COUNTS_US && move_first == 950 * COUNTS_US);
    assert(turn_high == 82800 * COUNTS_US && move_high == 50000 * COUNTS_US);
    test_write("SIM FR PWM: TURN/MOVE no edges 207ms, first30_us=12000/950 "
               "total_us=82800/50000 last200=100us+150us phase=-25us STALL LOCKED\n");
}

/* MOVE/8 FR 39204. Only the first keep uses the UART report time.
 * Feed raw inputs, then check independently computed requests after stop.
 * A timestamp labels the END of the preceding duty interval. */
static void check_move_fr_39204(void)
{
    static const struct move_trace_row measured[] = {
        /* ms, ADC, FR, MA, TIM2_SR, FL, MB, TIM3_SR */
        {  7, 1358,   0, 0, 0x01, 0, 0, 0x01},
        { 17, 1369,  25, 0, 0x41, 0, 0, 0x41},
        { 27, 1363,  50, 0, 0x41, 0, 0, 0x41},
        { 37, 1363,  75, 0, 0x41, 0, 0, 0x41},
        { 47, 1363, 100, 0, 0x41, 0, 0, 0x41},
        { 57, 1363, 125, 0, 0x41, 0, 0, 0x41},
        { 67, 1363, 150, 0, 0x41, 0, 0, 0x41},
        { 77, 1361, 175, 0, 0x41, 0, 0, 0x41},
        { 87, 1361, 200, 0, 0x41, 0, 0, 0x41},
        { 97, 1361, 225, 0, 0x41, 0, 0, 0x41},
        {107, 1361, 250, 0, 0x41, 0, 0, 0x41},
        {117, 1361, 275, 0, 0x41, 0, 0, 0x41},
        {127, 1361, 300, 0, 0x41, 0, 0, 0x41},
        {137, 1361, 325, 0, 0x41, 0, 0, 0x41},
        {147, 1361, 350, 0, 0x41, 0, 0, 0x41},
        {157, 1361, 375, 0, 0x41, 0, 0, 0x41},
        {167, 1361, 400, 0, 0x41, 0, 0, 0x41},
        {177, 1361, 400, 0, 0x41, 0, 0, 0x41},
        {187, 1361, 400, 0, 0x41, 0, 0, 0x41},
        {197, 1360, 400, 0, 0x41, 0, 0, 0x41},
        {207, 1361, 400, 0, 0x41, 0, 0, 0x41},
    };
    _Static_assert(sizeof(measured)/sizeof(measured[0]) == MOVE_TRACE_ROWS,
                   "39204 must include the trip frame");
    const struct move_stall_case right = {.keep1 = 89, .keep2 = 180};
    const struct move_stall_case prior = {.keep1 = 107, .keep2 = 197};
    struct front_output out, baseline;
    capture_front_output(&prior, FRONT_FR, 2, &baseline); /* 319191 timing */
    capture_front_trace(&right, FRONT_FR, measured[0].ms, &out, measured);
    struct move_report r = h60_move_report();
    assert(r.wheel == DRIVE_FR && r.elapsed == 207 && r.sequence == 2);
    assert(r.pulses == 660 && r.confirmed == 659 && r.peak_duty[DRIVE_FR] == 400);
    assert(!r.off[DRIVE_FR] && !r.first_forward_ms[DRIVE_FR] && !r.reverse[DRIVE_FR]);
    assert(out.slots == 800 && out.frames + 1 == MOVE_TRACE_ROWS);
    assert(baseline.slots == out.slots);
    assert(measured[0].ms < H60_JOG_MS);
    const unsigned early_slots = (H60_JOG_MS - measured[0].ms) * MOVE_TICKS_MS;
    unsigned high = 0, first30 = 0, full = 0;
    for (unsigned i = 0; i < out.slots; ++i)
    {
        /* Compare by slot after the first update. Fire-to-update differs by 5 ms. */
        assert(out.slot[i].active == baseline.slot[i].active);
        assert(out.slot[i].ccr1 == baseline.slot[i].ccr1);
        if (!out.slot[i].active) continue;
        unsigned width = 600u - out.slot[i].ccr1;
        high += width;
        if (i < early_slots) first30 += width;
        if (width == DRIVE_MAX_DUTY) ++full;
    }
    assert(H60_JOG_MS == 30 && high == 200000 && first30 == 3800 && full == 200);
    char *slow[] = {"h60_move","slow",ticket_text(r.ticket)};
    char *stop[] = {"h60_move","stop"};
    assert(!h60_move_command(3, slow) && h60_move_command(2, stop));
    for (unsigned k = 0; k <= MOVE_STILL_MS / H60_SAMPLE_MS; ++k) chassis_frame(1);
    r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == MOVE_STALL && r.settle == MOVE_STILL);
    assert(!r.count[DRIVE_FR] && !chassis_keep("3") && h60_locked());
    for (unsigned i = 0; i < MOVE_TRACE_ROWS; ++i)
    {
        struct move_trace_row got;
        const struct move_trace_row *want = &measured[i];
        assert(h60_test_move_trace(i, &got) == MOVE_TRACE_ROWS);
        assert(got.ms == want->ms && got.raw == want->raw);
        assert(got.fr_duty == want->fr_duty && got.fl_duty == want->fl_duty);
        assert(got.fr_counter == want->fr_counter && got.fr_status == want->fr_status);
        assert(got.fl_counter == want->fl_counter && got.fl_status == want->fl_status);
        if (i) assert(out.front_duty[i - 1] == want->fr_duty);
    }
    test_write("SIM 39204: 21 rows FR STALL 207 ms keep=180 ms 660/659 STILL LOCKED "
               "319191 aligned=800 first30_high_us=950 full_slots=200\n");
    check_fr_start_pwm(&out, measured[0].ms);
}

static void check_trace_interlocks(void)
{
    const enum move_reason reason[] = {
        MOVE_ESTOP, MOVE_SWITCH, MOVE_SAMPLE, MOVE_VIN, MOVE_VIN, MOVE_IMU
    };
    for (unsigned mode = 0; mode < sizeof(reason)/sizeof(reason[0]); ++mode)
    {
        chassis_forward();
        assert(h60_test_move_trace(0, 0) == 1);
        if (mode == 0) bench_panel.pressed = 1;
        if (mode == 1) bench_panel.sound = 1;
        if (mode == 2) ++move_sample;
        if (mode == 3) bench_panel.faults |= H60_FAULT_ADC;
        if (mode == 4)
        {
            turn_now += H60_SAMPLE_MS;
            uint16_t raw[DRIVE_SOCKETS];
            for (unsigned i = 0; i < DRIVE_SOCKETS; ++i) raw[i] = h60_counter(i);
            drive_sample_timed(&chassis, raw, turn_now);
            h60_move_update(&bench_panel, 0, 1, &chassis, ++move_sample);
        }
        else chassis_frame(mode != 5);
        chassis_fault(reason[mode]);
        struct move_trace_row last = {0};
        assert(h60_test_move_trace(1, &last) == (mode < 3 ? 1u : 2u));
        if (mode == 4) assert(!last.raw);
        assert(!TIM1->CCER && !TIM1->BDTR);
        bench_panel.pressed = bench_panel.sound = 0;
        bench_panel.faults = 0;
    }
    test_write("SIM MOVE/8 interlocks: ESTOP SWITCH SAMPLE ADC NULL_VIN IMU LOCKED\n");
}

static void check_move_faults(void)
{
    for (unsigned w = 0; w < 4; ++w)
    {
        chassis_forward();
        for (unsigned j = 0; j < 3; ++j)
        {
            move_counter(&turn_cases[w], -1);
            chassis_slot(forward);
        }
        chassis_fault(MOVE_REVERSE);
        assert(h60_move_report().wheel == w);
        assert(h60_move_report().reverse_cause == DRIVE_GUARD_EARLY_EDGES);
        assert(!h60_move_report().recover_until_ms);
        chassis_forward();
        move_counter(&turn_cases[w], MOVE_SLOT_LIMIT + 1);
        h60_test_move_tick(0);
        chassis_fault(MOVE_STEP);
        chassis_forward();
        for (int j = 0; j < 19; ++j)
        {
            for (unsigned k = 0; k < 4; ++k)
                if (k != w) move_counter(&turn_cases[k], 20);
            chassis_slot(forward);
            chassis_frame(1);
            if (j == 8) assert(chassis_keep("1"));
        }
        chassis_fault(MOVE_STALL);
        assert(h60_move_report().wheel == w);
    }
    chassis_forward();
    TIM1->CCR3 = 1;
    h60_test_move_tick(0);
    chassis_fault(MOVE_ROUTE);
    chassis_forward();
    TIM12->SR = 0;
    h60_test_move_tick(0);
    chassis_fault(MOVE_ROUTE);
    chassis_forward();
    TIM3->SMCR = 0;
    h60_test_move_tick(0);
    chassis_fault(MOVE_ROUTE);
    chassis_forward();
    for (int j = 0; j < 80; ++j) chassis_slot(forward);
    chassis_fault(MOVE_WATCHDOG);
    chassis_forward();
    ++move_sample;
    chassis_frame(1);
    chassis_fault(MOVE_SAMPLE);
    chassis_forward();
    bench_vin.raw = 0;
    chassis_frame(1);
    bench_vin.raw = 1354;
    chassis_fault(MOVE_VIN);
    chassis_forward();
    for (unsigned j = 0; j < 10; ++j)
    {
        move_counter(&turn_cases[DRIVE_FR], 100);
        chassis_slot(forward);
    }
    chassis_frame(1);
    chassis_fault(MOVE_SPEED);
    chassis_forward();
    for (unsigned j = 0; j < 19; ++j)
    {
        for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], 10);
        chassis_slot(forward);
        chassis_frame(1);
    }
    chassis_fault(MOVE_LINK);
    assert(!chassis_keep("1"));
    chassis_forward();
    for (unsigned j = 0; j < 4; ++j) chassis_frame(1);
    assert(!chassis_keep("2"));
    chassis_fault(MOVE_COMMAND);
    chassis_forward();
    for (unsigned j = 0; j < 4; ++j) chassis_frame(1);
    assert(chassis_keep("1") && !chassis_keep("1"));
    chassis_fault(MOVE_COMMAND);
    chassis_forward();
    char *stop[] = {"h60_move", "stop"};
    assert(h60_move_command(2, stop));
    chassis_fault(MOVE_CANCEL);
    chassis_start("60", "60", "0");
    const int diagonal[] = {0,1,1,0};
    for (unsigned j = 0; j < 16; ++j) chassis_slot(diagonal);
    for (unsigned j = 0; j < 10; ++j)
    {
        move_counter(&turn_cases[DRIVE_FL], j % 2 ? -40 : 40);
        chassis_slot(diagonal);
        assert(h60_move_running());
    }
    move_counter(&turn_cases[DRIVE_FL], 1);
    chassis_slot(diagonal);
    chassis_fault(MOVE_OTHER);
}

static void check_move_authorization(void)
{
    chassis_boot();
    char *fire[] = {"h60_move","fire","1","60","0","0"};
    char *prep[] = {"h60_move","prepare","60","0","0","BATTERY_ONLY"};
    assert(!h60_move_command(6, fire));
    prep[5] = "USB";
    assert(!h60_move_command(6, prep));
    prep[5] = "BATTERY_ONLY";
    char *invalid[] = {"0","-0","060","81","-81","1.0","999999999999",0};
    for (unsigned i = 0; i < sizeof(invalid)/sizeof(invalid[0]); ++i)
    {
        prep[2] = invalid[i];
        assert(!h60_move_command(6, prep) && h60_locked());
    }
    prep[2] = "60";
    assert(h60_move_command(6, prep));
    fire[2] = ticket_text(h60_move_report().ticket);
    fire[3] = "-60";
    assert(!h60_move_command(6, fire));
    chassis_fault(MOVE_COMMAND);
    chassis_boot();
    assert(h60_move_command(6, prep));
    fire[2] = "0";
    fire[3] = "60";
    assert(!h60_move_command(6, fire));
    chassis_fault(MOVE_COMMAND);
    chassis_boot();
    assert(h60_move_command(6, prep));
    for (unsigned j = 0; j < 300; ++j) chassis_frame(1);
    chassis_fault(MOVE_TIMEOUT);
    chassis_boot();
    assert(h60_move_command(6, prep));
    ++TIM2->CNT;
    h60_test_move_tick(0);
    chassis_fault(MOVE_OTHER);
    chassis_forward();
    h60_test_move_tick(0);
    h60_test_move_tick(1);
    assert(h60_move_running());
    for (unsigned j = 0; j < 6; ++j) chassis_slot(forward);
    h60_test_move_tick(0);
    assert(TIM1->CR1 & TIM_CR1_CEN);
    h60_test_move_tick(1); /* no pad or CNT echo */
    chassis_fault(MOVE_ROUTE);
}

static void check_move_duration(void)
{
    char *seq[] = {"1","2","3","4","5","6","7","8","9","10","11"};
    chassis_start("80", "0", "0");
    for (unsigned n = 1; n <= 115; ++n)
    {
        if (n % 10 == 0) assert(chassis_keep(seq[n/10 - 1]));
        for (unsigned j = 0; j < 40; ++j)
        {
            chassis_slot(forward);
            if (n > 1)
                for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], 6);
        }
        chassis_frame(1);
        struct move_report r = h60_move_report();
        if (n < 99) assert(r.phase == MOVE_RUN);
        else if (n < 114) assert(r.phase == MOVE_SLOW);
        else break;
    }
    h60_test_move_tick(0);
    struct move_report r = h60_move_report();
    assert(h60_locked() && r.phase == MOVE_DONE && r.elapsed <= 1200);
    assert(r.pulses > 1000);
    assert(r.pulses == r.confirmed && r.sequence == 11);
    assert(r.cruise_frames == 83);
    for (unsigned w = 0; w < 4; ++w)
        assert(r.along[w] > 26000 && !r.duty[w]);
}

static void check_move_independent(void)
{
    /* Arguments are FL FR RL RR. The controller uses FL RL FR RR. */
    char *prep[] = {"h60_move","prepare4","40","-50","60","-80","BATTERY_ONLY"};
    char *fire[] = {"h60_move","fire4","1","40","-50","60","-80"};
    chassis_boot();
    assert(h60_move_command(7, prep) && h60_locked());
    fire[2] = ticket_text(h60_move_report().ticket);
    assert(h60_move_command(7, fire));
    chassis_frame(1);
    const int signs[] = {1,1,-1,-1};
    const int target[] = {40,60,-50,-80};
    int all_on = 0;
    unsigned sent[4] = {0};
    for (unsigned n = 0; n < 16; ++n)
    {
        for (unsigned j = 0; j < 40; ++j)
        {
            int mask = chassis_slot(signs);
            if (!all_on && mask) assert(mask == 15); /* shared first pulse */
            if (mask == 15) all_on = 1;
            for (unsigned w = 0; w < 4; ++w)
            {
                if (mask & (1 << w)) ++sent[w];
                if (n) move_counter(&turn_cases[w], signs[w] * (int)(w + 1));
            }
        }
        chassis_frame(1);
        if (n == 9) assert(chassis_keep("1"));
    }
    struct move_report r = h60_move_report();
    assert(all_on && r.phase == MOVE_RUN);
    for (unsigned w = 0; w < 4; ++w)
    {
        assert(r.goal[w] == target[w]);
        assert(r.speed[w] == signs[w] * (int)(w + 1) * 10);
        assert(r.duty[w] * signs[w] > 0 && sent[w]);
        assert(r.first_forward_ms[w] == 2 * H60_SAMPLE_MS);
        assert(r.peak_duty[w] > 0 && r.peak_duty[w] <= DRIVE_MAX_DUTY);
    }
    char *slow[] = {"h60_move", "slow", ticket_text(r.ticket)};
    assert(h60_move_command(3, slow));
    for (unsigned n = 0; n < 16; ++n)
    {
        for (unsigned j = 0; j < 40; ++j)
        {
            int mask = chassis_slot(signs);
            for (unsigned w = 0; w < 4; ++w)
                if (mask & (1 << w)) ++sent[w];
        }
        chassis_frame(1);
        if (n == 4) assert(chassis_keep("2"));
        if (n == 12) assert(chassis_keep("3"));
    }
    h60_test_move_tick(0);
    r = h60_move_report();
    assert(h60_locked() && r.phase == MOVE_DONE);
    assert(r.settle == MOVE_COAST);
    assert(r.cruise_frames == 1);
    for (unsigned w = 0; w < 4; ++w)
    {
        int step = signs[w] * (int)(w + 1) * 40;
        assert(r.target[w] == target[w]);
        assert(r.cruise_sum[w] == signs[w] * (int)(w + 1) * 10);
        assert(r.count[w] == step * 15 && r.off[w] == r.count[w]);
        assert(r.peak_rpm_x100[w] == step * 3125 / 640);
        assert(r.sent[w] == sent[w] && r.verified[w] == sent[w]);
        move_counter(&turn_cases[w], 3 * signs[w]);
    }
    assert(r.sent[DRIVE_FL] != r.sent[DRIVE_RR]);
    struct move_report at_cutoff = r;
    chassis_frame(1);
    for (unsigned j = 0; j < 14; ++j) chassis_frame(1);
    assert(h60_move_report().settle == MOVE_COAST);
    move_counter(&turn_cases[DRIVE_FR], 1); /* late rebound resets quiet time */
    chassis_frame(1);
    for (unsigned j = 0; j < 15; ++j) chassis_frame(1);
    r = h60_move_report();
    assert(r.phase == MOVE_DONE && r.settle == MOVE_STILL && h60_locked());
    for (unsigned w = 0; w < 4; ++w)
    {
        assert(r.count[w] == r.off[w] + 3 * signs[w] + (w == DRIVE_FR));
        assert(r.sent[w] == sent[w] && r.speed[w] == 0);
        assert(r.first_forward_ms[w] == at_cutoff.first_forward_ms[w]);
        assert(r.peak_duty[w] == at_cutoff.peak_duty[w]);
    }
    /* The completed report is a frozen experiment snapshot. Live wheel
     * totals still observe a later edge, including a one-count rebound. */
    int64_t rr_total_before = chassis.total[DRIVE_RR];
    move_counter(&turn_cases[DRIVE_RR], -1);
    chassis_frame(1);
    struct move_report after_still = h60_move_report();
    assert(chassis.total[DRIVE_RR] == rr_total_before - 1);
    assert(after_still.count[DRIVE_RR] == r.count[DRIVE_RR]);
    assert(after_still.off[DRIVE_RR] == r.off[DRIVE_RR]);
    assert(after_still.sent[DRIVE_RR] == r.sent[DRIVE_RR]);
    assert(after_still.verified[DRIVE_RR] == r.verified[DRIVE_RR]);
    assert(after_still.phase == MOVE_DONE && after_still.settle == MOVE_STILL);
    assert(h60_locked() && !after_still.duty[DRIVE_RR]);
    test_write("SIM MOVE after STILL: report frozen, live RR delta=-1, outputs LOCKED\n");
    move_counter(&turn_cases[DRIVE_FL], 50);
    chassis_frame(1);
    assert(r.count[DRIVE_FL] == h60_move_report().count[DRIVE_FL]);
    assert(!h60_move_command(7, prep));
    assert(drive_turn_units(122880, 36000) == 36000);
    assert(drive_turn_units(-61440, 10000) == -5000);
    assert(drive_turn_units(-30720, 36000) == -9000);
    assert(drive_turn_units(3 * 122880, 36000) == 108000);
}

static void check_move_isolation(void)
{
    /* A single measured disturbance must only change its own regulator. */
    for (unsigned k = 0; k < DRIVE_WHEELS; ++k)
    {
        struct drive_motion ref, disturbed;
        assert(drive_plan(&ref, 60, 0, 0));
        int steps[4] = {240,240,240,240};
        for (unsigned n = 0; n < 25; ++n) assert(drive_regulate(&ref, steps, 10, 0));
        disturbed = ref;
        assert(drive_regulate(&ref, steps, 10, 0));
        steps[k] = 120;
        assert(drive_regulate(&disturbed, steps, 10, 0));
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            if (w == k) assert(disturbed.duty[w] > ref.duty[w]);
            else assert(disturbed.duty[w] == ref.duty[w] &&
                        disturbed.pid[w].integral == ref.pid[w].integral);
        }
        /* Select exactly one negative wheel through the user-facing order. */
        const unsigned index[] = {0,2,1,3};
        char *prep[] = {"h60_move","prepare4","0","0","0","0","BATTERY_ONLY"};
        char *fire[] = {"h60_move","fire4","1","0","0","0","0"};
        prep[2 + index[k]] = fire[3 + index[k]] = "-40";
        chassis_boot();
        assert(h60_move_command(7, prep));
        fire[2] = ticket_text(h60_move_report().ticket);
        assert(h60_move_command(7, fire));
        chassis_frame(1);
        int sign[4] = {0};
        sign[k] = -1;
        int active = 0;
        for (unsigned j = 0; j < 40; ++j) active |= chassis_slot(sign);
        assert(active == 1 << k);
        move_counter(&turn_cases[k], -80);
        chassis_frame(1);
        struct move_report r = h60_move_report();
        assert(r.count[k] == -80 && r.along[k] == 80 && r.speed[k] < 0);
        for (unsigned w = 0; w < 4; ++w)
        {
            assert(r.first_forward_ms[w] == (w == k ? 2 * H60_SAMPLE_MS : 0));
            assert(r.peak_duty[w] == (w == k ? DRIVE_DUTY_STEP : 0));
        }
        char *stop[] = {"h60_move","stop"};
        assert(h60_move_command(2, stop));
        move_counter(&turn_cases[k], -40);
        chassis_frame(1);
        r = h60_move_report();
        assert(r.settle == MOVE_COAST && r.speed[k] == -10);
        for (unsigned j = 0; j < 15; ++j) chassis_frame(1);
        r = h60_move_report();
        assert(r.settle == MOVE_STILL && r.count[k] == -120 && r.off[k] == -80);
        assert(r.peak_duty[k] == DRIVE_DUTY_STEP && r.first_forward_ms[k] == 2 * H60_SAMPLE_MS);
        chassis_fault(MOVE_CANCEL);
    }
}

static void check_move_rollovers(void)
{
    /* Force a wrap immediately, then a second one in both directions.
     * Inject bounded encoder edges independently of the velocity model. */
    chassis_boot();
    TIM2->CNT = TIM3->CNT = 65530;
    TIM4->CNT = TIM5->CNT = 5;
    for (unsigned n = 0; n < 3; ++n) chassis_frame(1);
    char *prep[] = {"h60_move","prepare","0","60","0","BATTERY_ONLY"};
    assert(h60_move_command(6, prep));
    char *fire[] = {"h60_move","fire",ticket_text(h60_move_report().ticket),"0","60","0"};
    assert(h60_move_command(6, fire));
    chassis_frame(1);
    const int signs[] = {-1,1,1,-1};
    char *seq[] = {"1","2","3","4","5","6","7","8","9"};
    for (unsigned n = 1; n <= 95; ++n)
    {
        if (n % 10 == 0) assert(chassis_keep(seq[n/10 - 1]));
        for (unsigned j = 0; j < 40; ++j)
        {
            chassis_slot(signs);
            if (n > 1)
                for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], signs[w] * 18);
        }
        chassis_frame(1);
    }
    char *stop[] = {"h60_move","stop"};
    assert(h60_move_command(2, stop));
    for (unsigned n = 0; n < 16; ++n) chassis_frame(1);
    struct move_report r = h60_move_report();
    assert(r.settle == MOVE_STILL && r.reason == MOVE_CANCEL && h60_locked());
    for (unsigned w = 0; w < 4; ++w)
        assert(r.count[w] == signs[w] * 67680 && r.count[w] == r.off[w]);
}

static void check_move_statistics(void)
{
    const int diag[] = {0,1,1,0};
    chassis_start("60","60","0");
    for (unsigned j = 0; j < 16; ++j) chassis_slot(diag);
    for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], 4 + (int)w);
    char *stop[] = {"h60_move","stop"};
    assert(h60_move_command(2, stop));
    chassis_fault(MOVE_CANCEL);
    struct move_report r = h60_move_report();
    for (unsigned w = 0; w < 4; ++w)
    {
        assert(r.sent[w] == 2u * diag[w] && r.verified[w] == (unsigned)diag[w]);
        assert(r.off[w] == 4 + (int)w);
    }
    move_counter(&turn_cases[DRIVE_FR], 10);
    for (unsigned j = 0; j < 16; ++j) chassis_frame(1);
    r = h60_move_report();
    assert(r.count[DRIVE_FR] == r.off[DRIVE_FR] + 10 && r.settle == MOVE_STILL);
    assert(r.peak_rpm_x100[DRIVE_FR] == 16 * 3125 / 640);
    chassis_fault(MOVE_CANCEL);
    chassis_forward();
    assert(h60_move_command(2, stop));
    for (unsigned j = 0; j < MOVE_COAST_MS / H60_SAMPLE_MS; ++j)
    {
        move_counter(&turn_cases[DRIVE_RR], -1);
        chassis_frame(1);
    }
    assert(h60_move_report().settle == MOVE_UNSTABLE);
    chassis_fault(MOVE_CANCEL);
    chassis_forward();
    assert(h60_move_command(2, stop));
    ++move_sample;
    chassis_frame(1);
    assert(h60_move_report().settle == MOVE_INVALID);
    chassis_fault(MOVE_CANCEL);
    chassis_forward();
    move_counter(&turn_cases[DRIVE_FL], MOVE_SLOT_LIMIT + 1);
    h60_test_move_tick(0);
    assert(h60_move_report().settle == MOVE_INVALID);
    chassis_fault(MOVE_STEP);
    chassis_forward();
    move_counter(&turn_cases[DRIVE_FR], 100);
    chassis_frame(1);
    assert(h60_move_report().speed[DRIVE_FR] > 0);
    assert(h60_move_command(2, stop));
    for (unsigned j = 0; j < 16; ++j) chassis_frame(1);
    assert(h60_move_report().speed[DRIVE_FR] == 0);
    chassis_fault(MOVE_CANCEL);
    chassis_forward();
    assert(h60_move_command(2, stop));
    GPIOE->IDR |= 1u << 9;
    chassis_frame(1);
    GPIOE->IDR = 1;
    assert(h60_move_report().settle == MOVE_INVALID);
    chassis_fault(MOVE_CANCEL);
}

static void check_move_bad_targets(void)
{
    char *prep[] = {"h60_move","prepare4","0","0","0","0","BATTERY_ONLY"};
    chassis_boot();
    assert(!h60_move_command(7, prep));
    prep[2] = "40";
    prep[5] = "-39";
    assert(!h60_move_command(7, prep));
    prep[5] = "81";
    assert(!h60_move_command(7, prep));
    prep[5] = "-80";
    assert(h60_move_command(7, prep));
    char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),"40","0","0","80"};
    assert(!h60_move_command(7, fire));
    chassis_fault(MOVE_COMMAND);
    chassis_boot();
    prep[5] = "0";
    assert(h60_move_command(7, prep));
    char *body[] = {"h60_move","fire",ticket_text(h60_move_report().ticket),"40","0","0"};
    assert(!h60_move_command(6, body));
    chassis_fault(MOVE_COMMAND);
}

/* Synthetic encoder counts per 10 ms, with wheel-specific losses and gains.
 * Input is the PWM magnitude in permille. */
static int model_wheel_step(unsigned wheel, int input, int previous, int sign)
{
    int force = input - 160 - 15 * (int)wheel;
    int next = force > 0 ? force * (3 + (int)wheel) : 0;
    return (3 * previous + sign * next) / 4;
}

/* Derive the simulated input from measured timer widths. */
static void move_plant_case(char *const request[4], const int goal[DRIVE_WHEELS], int verbose)
{
    if (request[3])
    {
        chassis_boot();
        char *prep[] = {"h60_move","prepare4",request[0],request[1],request[2],request[3],"BATTERY_ONLY"};
        assert(h60_move_command(7, prep));
        char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),
                        request[0],request[1],request[2],request[3]};
        assert(h60_move_command(7, fire));
        chassis_frame(1);
    }
    else chassis_start(request[0],request[1],request[2]);
    int signs[DRIVE_WHEELS];
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(goal[w] && h60_move_report().target[w] == goal[w]);
        signs[w] = goal[w] < 0 ? -1 : 1;
    }
    unsigned pulses[4] = {0};
    int velocity[4] = {0}, total[4] = {0}, measured[4] = {0};
    char *seq[] = {"1","2","3","4","5","6","7","8","9","10","11"};
    struct move_trace_row frozen = {0};
    int running = 1, slowing = 0, last_duty[DRIVE_WHEELS] = {0};
    for (unsigned n = 1; n <= 190; ++n)
    {
        unsigned area[4] = {0};
        if (running && n % 10 == 0 && n <= 110) assert(chassis_keep(seq[n/10 - 1]));
        for (unsigned j = 0; j < 40; ++j)
        {
            if (running)
            {
                int mask = chassis_slot(signs);
                running = h60_move_running();
                if (mask)
                {
                    /* Read the actual selected CCR for each electrical input. */
                    unsigned ccr[] = {
                        (TIM1->CCER & TIM_CCER_CC3E) ? TIM1->CCR3 : TIM1->CCR4,
                        (TIM12->CCER & TIM_CCER_CC2E) ? TIM12->CCR2 : TIM12->CCR1,
                        (TIM1->CCER & TIM_CCER_CC1E) ? TIM1->CCR1 : TIM1->CCR2,
                        (TIM9->CCER & TIM_CCER_CC2E) ? TIM9->CCR2 : TIM9->CCR1
                    };
                    for (unsigned w = 0; w < 4; ++w)
                        if (mask & (1 << w))
                        {
                            area[w] += 600u - ccr[w];
                            ++pulses[w];
                        }
                }
            }
            for (unsigned w = 0; w < 4; ++w)
            {
                int d = velocity[w] / 40 + (j < (unsigned)velocity[w] % 40);
                d *= signs[w];
                move_counter(&turn_cases[w], d);
                total[w] += d;
            }
        }
        struct move_report before = h60_move_report();
        unsigned index = n < MOVE_TRACE_ROWS ? n : MOVE_TRACE_ROWS - 1;
        if (n < MOVE_TRACE_ROWS)
            frozen = (struct move_trace_row){
                .ms = (n + 1) * H60_SAMPLE_MS, .raw = bench_vin.raw,
                .fr_duty = before.duty[DRIVE_FR], .fr_counter = TIM2->CNT, .fr_status = TIM2->SR,
                .fl_duty = before.duty[DRIVE_FL], .fl_counter = TIM3->CNT, .fl_status = TIM3->SR
            };
        chassis_frame(1);
        struct move_trace_row row;
        assert(h60_test_move_trace(index, &row) == index + 1);
        assert(row.ms == frozen.ms && row.raw == frozen.raw);
        assert(row.fr_duty == frozen.fr_duty && row.fl_duty == frozen.fl_duty);
        assert(row.fr_counter == frozen.fr_counter && row.fl_counter == frozen.fl_counter);
        assert(row.fr_status == frozen.fr_status && row.fl_status == frozen.fl_status);
        struct move_report r = h60_move_report();
        assert(r.phase != MOVE_FAULT);
        for (unsigned w = 0; w < 4; ++w)
        {
            int demand = r.duty[w] * signs[w];
            assert(demand >= 0 && demand <= DRIVE_MAX_DUTY);
            if (r.phase == MOVE_SLOW)
            {
                assert(demand <= last_duty[w]);
                slowing = 1;
            }
            last_duty[w] = demand;
            velocity[w] = model_wheel_step(w, (int)(area[w] / 40), velocity[w], 1);
            if (r.elapsed == 900 && r.phase == MOVE_RUN)
            {
                measured[w] = r.speed[w];
                assert(r.goal[w] == goal[w]);
                assert(r.speed[w] >= goal[w] - 3 && r.speed[w] <= goal[w] + 3);
            }
        }
    }
    struct move_report r = h60_move_report();
    assert(slowing && r.phase == MOVE_DONE && r.reason == MOVE_OK && r.settle == MOVE_STILL);
    assert(h60_locked() && r.confirmed == r.pulses && r.cruise_frames == 83);
    const unsigned order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    for (unsigned i = 0; i < 4; ++i)
    {
        unsigned w = order[i];
        assert(measured[w] && pulses[w] && pulses[w] == r.sent[w] && r.verified[w] == pulses[w]);
        assert(r.count[w] == total[w] && (r.count[w] - r.off[w]) * signs[w] > 0);
        assert(!r.duty[w] && !r.speed[w] && !r.goal[w] && !r.reverse[w]);
        assert(r.along[w] == signs[w] * r.off[w] && r.along[w] > 0);
        assert(r.peak_rpm_x100[w] * signs[w] > 0 && r.cruise_sum[w] * signs[w] > 0);
        assert(r.first_forward_ms[w] && r.first_forward_ms[w] < MOVE_STALL_MS);
        if (!verbose) continue;
        test_write("SIM ");
        test_write(turn_cases[w].name);
        test_write(" target="); test_write(ticket_text(goal[w]));
        test_write(" at_900ms="); test_write(ticket_text(measured[w]));
        test_write(" mean_x10="); test_write(ticket_text(r.cruise_sum[w] * 10 / (int)r.cruise_frames));
        test_write(" off="); test_write(ticket_text(r.off[w]));
        test_write(" final="); test_write(ticket_text(total[w]));
        test_write(" deg_x100="); test_write(ticket_text(drive_turn_units(total[w], 36000)));
        test_write(" peak_rpm_x100="); test_write(ticket_text(r.peak_rpm_x100[w]));
        test_write(" pulses_verified="); test_write(ticket_text(pulses[w]));
        test_write(" first_ms="); test_write(ticket_text(r.first_forward_ms[w]));
        test_write(" peak_duty="); test_write(ticket_text(r.peak_duty[w]));
        test_write("\n");
    }
}

static void check_move_plant(void)
{
    /* Direct input is FL FR RL RR. Independent expected values use FL RL FR RR. */
    static const struct { char *request[4]; int goal[4]; } cases[] = {
        {{"40","50","60","80"},       { 40, 60, 50, 80}},
        {{"-40","-50","-60","-80"},   {-40,-60,-50,-80}},
        {{"-40","50","60","-80"},     {-40, 60, 50,-80}},
        {{"40","-50","-60","80"},     { 40,-60,-50, 80}},
        {{"80","0","0",0},            { 80, 80, 80, 80}},
        {{"-80","0","0",0},           {-80,-80,-80,-80}},
        {{"0","80","0",0},            {-80, 80, 80,-80}},
        {{"0","-80","0",0},           { 80,-80,-80, 80}},
        {{"0","0","80",0},            {-80,-80, 80, 80}},
        {{"0","0","-80",0},           { 80, 80,-80,-80}}
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i)
        move_plant_case(cases[i].request, cases[i].goal, i == 0);
    test_write("SIM signed closed loop: 4 direct sets + 6 body axes, slew, coast, STILL LOCKED\n");
}

static void check_move_deadlines(void)
{
    chassis_forward();
    /* Deliberately advance slot time faster than the kernel clock.
     * Keeps must not override the absolute pulse budget. */
    char *seq[] = {"1","2","3","4","5","6","7","8","9"};
    for (unsigned n = 1; n <= 96 && h60_move_running(); ++n)
    {
        if (n % 10 == 0) assert(chassis_keep(seq[n / 10 - 1]));
        for (unsigned j = 0; j < 50 && h60_move_running(); ++j)
        {
            chassis_slot(forward);
            for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], 3);
        }
        if (h60_move_running()) chassis_frame(1);
    }
    chassis_fault(MOVE_TIMEOUT);
    chassis_forward();
    ++turn_now;
    chassis_frame(1);
    chassis_fault(MOVE_SAMPLE);
    chassis_forward();
    for (unsigned j = 0; j < 7; ++j) chassis_slot(forward);
    h60_test_move_tick(0);
    assert(TIM1->CR1 & TIM_CR1_CEN);
    GPIOE->IDR = 0;
    h60_test_move_tick(1);
    chassis_fault(MOVE_ESTOP);
    chassis_forward();
    for (unsigned j = 0; j < 13; ++j)
    {
        for (unsigned k = 0; k < 40; ++k) chassis_slot(forward);
        if (j == 2) move_counter(&turn_cases[DRIVE_RL], -1);
        if (j == 3) move_counter(&turn_cases[DRIVE_RL], 24);
        chassis_frame(1);
        if (j == 8) assert(chassis_keep("1"));
    }
    assert(h60_move_running() && h60_move_report().reverse[DRIVE_RL] == 1);
    move_counter(&turn_cases[DRIVE_RL], -1);
    chassis_slot(forward);
    chassis_fault(MOVE_REVERSE);
    chassis_start("60","0","20");
    int unequal = 0;
    for (unsigned j = 0; j < 15; ++j)
    {
        for (unsigned k = 0; k < 40; ++k)
        {
            int mask = chassis_slot(forward);
            if ((mask & 5) == 5 && TIM1->CCR3 != TIM1->CCR1) unequal = 1;
        }
        chassis_frame(1);
        if (j == 8) assert(chassis_keep("1"));
    }
    assert(unequal && h60_move_running());
    char *stop[] = {"h60_move","stop"};
    assert(h60_move_command(2, stop));
    chassis_fault(MOVE_CANCEL);
}

static void check_move_last_pulse(void)
{
    chassis_start("60","0","0");
    char *slow[] = {"h60_move", "slow", ticket_text(h60_move_report().ticket)};
    for (unsigned j = 0; j < 8; ++j) chassis_slot(forward);
    assert(h60_move_command(3, slow));
    chassis_frame(1);
    h60_test_move_tick(0);
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_DONE && h60_locked() && r.pulses == 1);
    assert(!r.cruise_frames);
    assert(r.confirmed == r.pulses);
}

/* Check heading correction in simulation only. Use MOVE speed units,
 * keep the direction fixed and apply distinct gains to the wheel model. */
static void check_move_heading_limits(void)
{
    const struct drive_heading_gains gains = {4, 1, 15, DRIVE_MIN_SPEED};
    struct drive_heading hold = {0};
    struct drive_motion plan;
    int goal[DRIVE_WHEELS];
    /* A correction near the 40 mm/s floor must still be a valid MOVE plan. */
    assert(drive_hold(&hold, &gains, DRIVE_MIN_SPEED, 0, 0, DRIVE_MAX_SPEED,
                      20000, H60_SAMPLE_MS, goal));
    assert(drive_plan_wheels(&plan, goal));
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) assert(goal[w] == DRIVE_MIN_SPEED);

    /* Never apply the old correction to an explicit turn. Reject a sub-floor
     * wheel request and clear all targets and heading state. */
    assert(drive_hold(&hold, &gains, 0, 0, -60, DRIVE_MAX_SPEED,
                      20000, H60_SAMPLE_MS, goal));
    assert(!hold.tracking && goal[DRIVE_FL] == 60 && goal[DRIVE_RL] == 60);
    assert(goal[DRIVE_FR] == -60 && goal[DRIVE_RR] == -60);
    assert(drive_hold(&hold, &gains, 60, 0, 0, DRIVE_MAX_SPEED,
                      -20000, H60_SAMPLE_MS, goal));
    assert(hold.tracking);
    assert(!drive_hold(&hold, &gains, 50, 15, 0, DRIVE_MAX_SPEED,
                       0, H60_SAMPLE_MS, goal));
    assert(!hold.tracking);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) assert(!goal[w]);

    /* Sweep every integer body translation and both signs of a large yaw
     * error. A valid plan may neither reverse nor wake up an idle wheel. */
    unsigned checked = 0, valid = 0, corrected = 0;
    for (int x = -DRIVE_MAX_SPEED; x <= DRIVE_MAX_SPEED; ++x)
        for (int y = -DRIVE_MAX_SPEED; y <= DRIVE_MAX_SPEED; ++y)
            for (int sign = -1; sign <= 1; sign += 2)
            {
                int allowed = drive_plan(&plan, x, y, 0);
                hold = (struct drive_heading){0};
                int ok = drive_hold(&hold, &gains, x, y, 0, DRIVE_MAX_SPEED,
                                    sign * 20000, H60_SAMPLE_MS, goal);
                ++checked;
                assert(ok == (allowed || (!x && !y)));
                if (!allowed)
                {
                    assert(!hold.tracking);
                    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) assert(!goal[w]);
                    continue;
                }
                ++valid;
                struct drive_motion trimmed;
                assert(drive_plan_wheels(&trimmed, goal));
                int trim = goal[DRIVE_FR] - plan.target[DRIVE_FR];
                if (trim) ++corrected;
                assert(sign * trim <= 0 && sign * trim >= -gains.max_turn_mm_s);
                assert(goal[DRIVE_RR] - plan.target[DRIVE_RR] == trim);
                assert(goal[DRIVE_FL] - plan.target[DRIVE_FL] == -trim);
                assert(goal[DRIVE_RL] - plan.target[DRIVE_RL] == -trim);
                for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                    assert(plan.target[w] ? goal[w] * plan.target[w] > 0 : !goal[w]);
                if ((x == 60 && !y) || (y == -60 && !x)) assert(trim == -sign * 15);
            }
    /* Independent enumeration using |x|+|y| and ||x|-|y|| at an 80 mm/s limit. */
    assert(checked == 51842 && valid == 12224 && corrected == 6088);
    test_write("SIM heading bounds: cases="); test_write(ticket_text(checked));
    test_write(" valid="); test_write(ticket_text(valid));
    test_write(" corrected="); test_write(ticket_text(corrected));
    test_write(" signs, zero wheels and speed limits PASS\n");
}

static void check_move_heading(void)
{
    const struct drive_heading_gains gains = {4, 1, 15, DRIVE_MIN_SPEED};
    struct drive_heading hold = {0};
    struct drive_motion m;
    int step[4] = {0};
    assert(drive_plan(&m, 60, 0, 0));
    for (unsigned n = 0; n < 120; ++n)
    {
        int rate = (n >= 30 && n < 40) ? 20000 : 0;
        assert(drive_hold(&hold, &gains, 60, 0, 0, DRIVE_MAX_SPEED, rate, 10, m.target));
        m.peak = m.target[DRIVE_FL];
        if (m.target[DRIVE_FR] > m.peak) m.peak = m.target[DRIVE_FR];
        assert(drive_regulate(&m, step, 10, 0));
        for (unsigned w = 0; w < 4; ++w)
        {
            assert(m.duty[w] >= 0 && m.duty[w] <= DRIVE_MAX_DUTY);
            step[w] = model_wheel_step(w, m.duty[w], step[w], 1);
        }
    }
    assert(hold.offset_udeg == 2000000);
    assert(m.goal[DRIVE_FL] == 68 && m.goal[DRIVE_FR] == 52);
    assert(m.speed[DRIVE_FL] > m.speed[DRIVE_FR] && m.speed[DRIVE_RL] > m.speed[DRIVE_RR]);
    assert(!drive_hold(&hold, &gains, 60, 0, 0, DRIVE_MAX_SPEED, 0, 0, m.target));
    assert(!hold.tracking);
}

/* Compare the same synthetic chassis with and without yaw feedback. Use
 * quantized gyro samples, a biased sensor, four encoders and the speed PID.
 * The wheel-to-yaw coefficient is a model, not a measured chassis size. */
static int move_yaw_trial(int x, int y, int direction, int correct)
{
    enum { BIAS = 131, GYRO_LSB_DPS = 131, TURN_GAIN_MDPS = 300,
           REFERENCE_MS = 200, PUSH_MS = 300, RELEASE_MS = 400 };
    const struct drive_heading_gains gains = {4, 1, correct ? 15 : 0, DRIVE_MIN_SPEED};
    struct drive_motion m, base;
    struct drive_heading hold = {0};
    struct drive_attitude a = {0};
    const int16_t gravity[3] = {0, 0, IMU_ONE_G};
    int16_t gyro[3] = {0, 0, BIAS};
    int step[DRIVE_WHEELS] = {0}, speed[DRIVE_WHEELS];
    uint32_t now = UINT32_MAX - (IMU_CAL_SAMPLES * H60_SAMPLE_MS + PUSH_MS);
    for (unsigned n = 0; n < IMU_CAL_SAMPLES; ++n)
        drive_attitude_update(&a, gravity, gyro, now += H60_SAMPLE_MS);
    assert(a.count == IMU_CAL_SAMPLES && a.bias[2] == 1000);
    assert(drive_plan(&base, x, y, 0));
    m = base;
    int reference = 0, error = 0;
    for (unsigned ms = 0; ms < MOVE_MAX_MS; ms += H60_SAMPLE_MS)
    {
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            assert(drive_speed(&drive_trial_scale, step[w], H60_SAMPLE_MS, &speed[w]));
        int yaw_rate = (speed[DRIVE_FR] + speed[DRIVE_RR] -
                        speed[DRIVE_FL] - speed[DRIVE_RL]) * TURN_GAIN_MDPS / 4;
        if (ms >= PUSH_MS && ms < RELEASE_MS) yaw_rate += direction * 20000;
        gyro[2] = BIAS + yaw_rate * GYRO_LSB_DPS / 1000;
        drive_attitude_update(&a, gravity, gyro, now += H60_SAMPLE_MS);
        assert(a.count == IMU_CAL_SAMPLES);
        if (ms == REFERENCE_MS) reference = a.yaw_udeg;
        int stopping = ms >= MOVE_BRAKE_MS;
        if (ms >= REFERENCE_MS && !stopping)
        {
            int target[DRIVE_WHEELS];
            assert(drive_hold(&hold, &gains, x, y, 0, DRIVE_MAX_SPEED,
                              a.rate[2], H60_SAMPLE_MS, target));
            struct drive_motion next;
            assert(drive_plan_wheels(&next, target));
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                assert(target[w] * base.target[w] > 0);
                m.target[w] = target[w];
            }
            m.peak = next.peak;
            assert(hold.offset_udeg == a.yaw_udeg - reference);
        }
        if (ms == MOVE_BRAKE_MS)
        {
            error = direction * (a.yaw_udeg - reference);
            assert(drive_hold(&hold, &gains, 0, 0, 0, DRIVE_MAX_SPEED,
                              a.rate[2], H60_SAMPLE_MS, speed));
            assert(!hold.tracking);
        }
        int prior[DRIVE_WHEELS];
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w) prior[w] = m.duty[w];
        assert(drive_regulate(&m, step, H60_SAMPLE_MS, stopping));
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            int sign = base.target[w] < 0 ? -1 : 1;
            int duty = sign * m.duty[w];
            assert(duty >= 0 && duty <= DRIVE_MAX_DUTY);
            assert(duty <= sign * prior[w] + (stopping ? 0 : DRIVE_DUTY_STEP));
            step[w] = model_wheel_step(w, duty, step[w], sign);
        }
    }
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) assert(!m.goal[w] && !m.duty[w]);
    return error;
}

static void check_move_yaw_feedback(void)
{
    static const struct { int x, y; const char *name; } translation[] = {
        {60,0,"forward"}, {-60,0,"backward"}, {0,60,"left"}, {0,-60,"right"}
    };
    for (unsigned k = 0; k < sizeof(translation)/sizeof(translation[0]); ++k)
        for (int sign = -1; sign <= 1; sign += 2)
        {
            int x = translation[k].x, y = translation[k].y;
            int open = move_yaw_trial(x, y, sign, 0);
            int closed = move_yaw_trial(x, y, sign, 1);
            test_write("SIM yaw axis="); test_write(translation[k].name);
            test_write(sign > 0 ? " CCW" : " CW");
            assert(open > 0 && closed >= 0);
            test_write(" open_udeg="); test_write(ticket_text(open));
            test_write(" corrected_udeg="); test_write(ticket_text(closed)); test_write("\n");
            /* Check a meaningful improvement over the uncorrected control,
             * only for this fixed model and disturbance. */
            assert(open > 1800000 && open < 2200000 && closed * 2 < open);
        }
}

/* The simulated chassis is first armed via its existing bench handshake.
 * X5 has no arm/keep command. Only the QEMU build can apply ramped targets
 * to an already running, direction-fixed MOVE trial. */
extern void x5_packet(uint8_t *wire, unsigned op, unsigned seq, int x, int y, int turn);

static void check_x5_chassis(void)
{
    static const char *const heartbeat[] = {
        "1","2","3","4","5","6","7","8","9","10","11","12","13","14","15","16","17"
    };
    unsigned changed = 0;
    for (unsigned axis = 0; axis < 3; ++axis)
        for (int sign = -1; sign <= 1; sign += 2)
        {
            struct h60_x5 s = {0};
            uint8_t frame[X5_FRAME], ack[X5_REPLY];
            struct x5_sample a = {.still = 1, .imu_ok = 1};
            x5_packet(frame, X5_SYNC, 0, 0, 0, 0);
            assert(h60_x5_receive(&s, frame, sizeof(frame), &a, ack) == X5_REPLY);
            int axes[3] = {0};
            axes[axis] = sign * 60;
            x5_packet(frame, X5_SET, 1, axes[0], axes[1], axes[2]);
            a.ms = 10;
            assert(h60_x5_receive(&s, frame, sizeof(frame), &a, ack) == X5_REPLY);
            assert(s.phase == X5_TRACK);
            char *cmd[] = {"0","0","0"};
            cmd[axis] = sign > 0 ? "60" : "-60";
            chassis_start(cmd[0], cmd[1], cmd[2]);
            int dir[4], velocity[4] = {0};
            for (unsigned w = 0; w < 4; ++w)
            {
                assert(h60_move_report().target[w] == s.target[w]);
                dir[w] = s.target[w] < 0 ? -1 : 1;
            }
            for (unsigned n = 2; n <= 170; ++n)
            {
                unsigned area[4] = {0};
                for (unsigned slot = 0; slot < 40; ++slot)
                {
                    int mask = h60_move_running() ? chassis_slot(dir) : 0;
                    for (unsigned w = 0; w < 4; ++w)
                    {
                        const struct turn_fixture *c = &turn_cases[w];
                        if (mask & (1 << w))
                        {
                            int rev = (w == DRIVE_RR || w == DRIVE_RL) ? dir[w] > 0 : dir[w] < 0;
                            TIM_TypeDef *tim = c->pwm;
                            unsigned ccr = w == DRIVE_FL ? (rev ? tim->CCR4 : tim->CCR3)
                                                        : (rev ? tim->CCR2 : tim->CCR1);
                            area[w] += 600u - ccr;
                        }
                        int count = velocity[w] / 40 + (slot < (unsigned)velocity[w] % 40);
                        move_counter(c, dir[w] * count);
                    }
                }
                a.ms = n * H60_SAMPLE_MS;
                a.still = !(velocity[0] || velocity[1] || velocity[2] || velocity[3]);
                int adjust = n < 21 ? 0 : n < 51 ? 1 : n < 76 ? -1 : 0;
                axes[(axis+1)%3] = adjust * 10;
                axes[(axis+2)%3] = adjust * 5;
                if (n == 91) axes[axis] = sign > 0 ? -60 : 0;
                unsigned len = 0;
                if (n % 5 == 1 && n <= 91)
                {
                    x5_packet(frame, X5_SET, 1 + n/5, axes[0], axes[1], axes[2]);
                    len = X5_FRAME;
                }
                unsigned reply = h60_x5_receive(&s, frame, len, &a, ack);
                if (len)
                {
                    assert(reply == X5_REPLY && ack[3] == 0x80);
                    if (n < 91) assert(chassis_keep((char *)heartbeat[n/5-1]));
                    else
                    {
                        assert(s.phase == X5_BRAKE && s.reason == (sign > 0 ? X5_REVERSAL : X5_ZERO));
                        char *slow[] = {"h60_move","slow",ticket_text(h60_move_report().ticket)};
                        assert(h60_move_command(3, slow));
                    }
                }
                struct move_report old = h60_move_report();
                int updated = 0;
                for (unsigned w = 0; w < 4; ++w)
                    if (s.goal[w] != old.target[w]) updated = 1;
                if (n >= 21 && n < 91 && updated)
                {
                    assert(h60_test_move_retarget(s.goal));
                    ++changed;
                }
                chassis_frame(1);
                struct move_report r = h60_move_report();
                assert(r.phase != MOVE_FAULT);
                for (unsigned w = 0; w < 4; ++w)
                {
                    int duty = dir[w] * r.duty[w];
                    assert(duty >= 0 && duty <= DRIVE_MAX_DUTY);
                    assert(duty <= dir[w] * old.duty[w] + DRIVE_DUTY_STEP);
                    assert(r.goal[w] == s.goal[w]);
                    if (n >= 91) assert(duty <= dir[w] * old.duty[w]);
                    if (n == 50 || n == 75)
                    {
                        assert(dir[w] * r.speed[w] > 0);
                        assert(r.target[w] == s.target[w] && s.goal[w] == s.target[w]);
                    }
                    velocity[w] = model_wheel_step(w, (int)(area[w] / 40), velocity[w], 1);
                }
            }
            struct move_report r = h60_move_report();
            assert(r.phase == MOVE_DONE && r.settle == MOVE_STILL && r.pulses == r.confirmed);
            assert(r.sequence == 17 && s.phase == X5_WAIT && h60_locked());
            for (unsigned w = 0; w < 4; ++w)
                assert(dir[w] * r.off[w] > 0 && r.sent[w] == r.verified[w] && !r.duty[w]);
        }
    assert(changed > 60);
    test_write("SIM X5 to MOVE (bench only): 6 axes, signed CCR and feedback, PID updates=");
    test_write(ticket_text(changed));
    test_write(" zero/reversal brake, verified coast, STILL LOCKED\n");

    /* The simulation adapter cannot arm a motor, bypass a lease, change
     * a pin, restart a parked channel or introduce a sub-floor setpoint. */
    static const int rejected[][4] = {
        {-60,60,60,60},{0,60,60,60},{39,60,60,60},{66,60,60,60},{81,60,60,60}
    };
    chassis_boot();
    assert(!h60_test_move_retarget((int[]){60,60,60,60}) && h60_locked());
    for (unsigned i = 0; i < sizeof(rejected)/sizeof(rejected[0]); ++i)
    {
        chassis_start("60","0","0");
        for (int n = 1; n < 12; ++n)
        {
            for (int j = 0; j < 40; ++j) chassis_slot(forward);
            chassis_frame(1);
        }
        assert(!h60_test_move_retarget(rejected[i]));
        chassis_fault(MOVE_COMMAND);
    }
    chassis_start("60","0","0");
    for (int n = 1; n < 20; ++n)
    {
        for (int j = 0; j < 40; ++j) chassis_slot(forward);
        if (n >= 12) assert(h60_test_move_retarget((int[]){60,60,60,60}));
        chassis_frame(1);
    }
    chassis_fault(MOVE_LINK);
    test_write("SIM X5 bench guard: idle, sign, zero, low, jump, limit, lease expire LOCKED\n");
}

/* End-to-end LINK trials use the hardware entry points. UART1 may only arm
 * a session. UART3 cannot arm, resume or send text to the shell. */
static uint8_t live_ack[X5_REPLY];
static unsigned live_pass(const uint8_t *data, unsigned n, int rate, int imu, int serial)
{
    uint16_t raw[DRIVE_SOCKETS];
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i) raw[i] = h60_counter(i);
    turn_now += H60_SAMPLE_MS;
    drive_sample_timed(&chassis, raw, turn_now);
    struct x5_sample a = {
        .ms = turn_now, .imu_ok = imu, .rate_mdps = rate, .still = 1,
        .fault = serial ? X5_SERIAL : X5_NONE
    };
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        if (chassis.step[w]) a.still = 0;
    h60_link_receive(data, n, &a);
    h60_move_update(&bench_panel, &bench_vin, imu, &chassis, ++move_sample);
    unsigned answer = h60_link_feedback(live_ack);
    if (answer)
    {
        struct move_report r = h60_move_report();
        assert(answer == X5_REPLY && live_ack[0] == 0x5a && live_ack[1] == 0xa5 && live_ack[2] == 1);
        assert((live_ack[3] & 0xe0) == 0x20);
        assert(live_ack[6] == r.phase && live_ack[7] == r.reason);
        unsigned crc = 0xffff;
        for (unsigned i = 0; i < X5_REPLY-2; ++i)
        {
            unsigned b = live_ack[i] ^ (crc >> 8);
            b ^= b >> 4;
            crc = ((crc << 8) ^ (b << 12) ^ (b << 5) ^ b) & 0xffff;
        }
        assert(live_ack[24] == (uint8_t)crc && live_ack[25] == (crc >> 8));
        static const int order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
        for (unsigned i = 0; i < 4; ++i)
        {
            unsigned j = 2*i;
            assert((int16_t)(live_ack[8+j] | live_ack[9+j] << 8) == r.goal[order[i]]);
            assert((int16_t)(live_ack[16+j] | live_ack[17+j] << 8) == r.speed[order[i]]);
        }
    }
    return answer;
}

static unsigned live_packet(unsigned op, unsigned seq, int x, int y, int turn, int rate)
{
    uint8_t packet[X5_FRAME];
    x5_packet(packet, op, seq, x, y, turn);
    return live_pass(packet, sizeof(packet), rate, 1, 0);
}

static int live_prepare(void)
{
    char *p[] = {"h60_link","prepare","BATTERY_ONLY"};
    return h60_link_command(3, p);
}

static unsigned live_arm(void)
{
    chassis_boot();
    assert(!live_packet(X5_SET, 111, 60, 0, 0, 0));
    assert(!live_packet(X5_SYNC, 112, 0, 0, 0, 0));
    assert(!live_packet(X5_SET, 113, 60, 0, 0, 0));
    assert(h60_locked() && h60_move_report().phase == MOVE_IDLE);
    live_pass(0, 0, 0, 1, 0);
    assert(live_prepare());
    unsigned ticket = h60_move_report().ticket;
    char *arm[] = {"h60_link","arm",ticket_text(ticket)};
    assert(ticket && h60_link_command(3, arm) && h60_locked());
    return ticket;
}

static unsigned live_sync(void)
{
    unsigned key = live_arm();
    live_pass(0, 0, 0, 1, 0);
    assert(live_packet(X5_SYNC, key, 0, 0, 0, 0) == X5_REPLY);
    assert(live_ack[3] == 0x20 && (live_ack[4] | (unsigned)live_ack[5] << 8) == key);
    assert(h60_locked() && h60_move_report().phase == MOVE_READY);
    return key;
}

static void check_link_permission(void)
{
    chassis_boot();
    char *wrong[] = {"h60_link","prepare","EXTERNAL"};
    char *bad[] = {"h60_link","arm","0"};
    assert(!h60_link_command(3, wrong) && !h60_link_command(3, bad));
    assert(!h60_link_command(0, 0) && h60_locked());
    live_pass(0, 0, 0, 1, 0);
    assert(live_prepare() && !h60_link_command(3, bad));
    chassis_fault(MOVE_COMMAND);
    unsigned key = live_arm();
    live_packet(X5_SYNC, key, 0, 0, 0, 0); /* data in flush interval */
    chassis_fault(MOVE_LINK);
    key = live_arm();
    live_pass(0, 0, 0, 1, 0);
    live_packet(X5_SYNC, key-1, 0, 0, 0, 0);
    chassis_fault(MOVE_COMMAND);
    key = live_arm();
    live_pass(0, 0, 0, 1, 0);
    uint8_t stale[X5_FRAME*2];
    x5_packet(stale, X5_SYNC, key, 0, 0, 0);
    x5_packet(stale+X5_FRAME, X5_SET, key+1, 60, 0, 0);
    live_pass(stale, sizeof(stale), 0, 1, 0);
    chassis_fault(MOVE_COMMAND);
    key = live_sync();
    live_packet(X5_SET, key+2, 60, 0, 0, 0);
    chassis_fault(MOVE_COMMAND);
    key = live_sync();
    live_packet(X5_SET, key+1, 39, 0, 0, 0);
    chassis_fault(MOVE_COMMAND);
    key = live_sync();
    live_packet(X5_SET, key+1, 60, 0, 0, 0);
    assert(h60_move_running() && !h60_move_report().pulses);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        assert(h60_move_report().goal[w] == 5 && h60_move_report().duty[w] == 25);
    for (int i = 0; i < 40; ++i) chassis_slot(forward);
    assert(h60_move_report().pulses == 5);
    assert(live_packet(X5_STOP, 0, 0, 0, 0, 0) == X5_REPLY);
    chassis_fault(MOVE_CANCEL);
    assert(!live_prepare());
    live_packet(X5_SET, key+2, 60, 0, 0, 0);
    chassis_fault(MOVE_CANCEL);
    test_write("SIM LINK/1: local arm, flush, ticket sync, separate SET, floor, 5/25 ramp, STOP dominates, no restart LOCKED\n");
}

/* Close the loop from the actual selected CCRs, through four different
 * friction models and the raw 16-bit counters, back to the UART3 ACK. */
struct link_plant {
    int sign[4], velocity[4], total[4];
    unsigned pulses[4];
    int timed_slots;
};

static void live_slots(struct link_plant *p)
{
    uint32_t frame = turn_now;
    unsigned area[4] = {0};
    for (unsigned j = 0; j < 40; ++j)
    {
        /* Use FR 19770's observed range as a synthetic stress input for
         * every channel. The other timers have not been measured. */
        if (p->timed_slots) turn_now = frame + j / MOVE_TICKS_MS;
        int mask = 0;
        if (h60_move_running()) mask = chassis_slot_at(p->sign, p->timed_slots ? 430+j%5 : 500);
        else if (p->timed_slots) h60_test_move_tick(0);
        for (unsigned w = 0; w < 4; ++w)
        {
            const struct turn_fixture *c = &turn_cases[w];
            TIM_TypeDef *t = c->pwm;
            if (mask & (1 << w))
            {
                unsigned ccr = w == DRIVE_FL ? (t->CCER & TIM_CCER_CC3E ? t->CCR3 : t->CCR4)
                                             : (t->CCER & TIM_CCER_CC1E ? t->CCR1 : t->CCR2);
                assert(ccr >= 200 && ccr <= 400);
                area[w] += 600u - ccr;
                ++p->pulses[w];
            }
            int step = p->velocity[w] / 40 + (j < (unsigned)p->velocity[w] % 40);
            move_counter(c, p->sign[w] * step);
            p->total[w] += p->sign[w] * step;
        }
    }
    turn_now = frame;
    for (unsigned w = 0; w < 4; ++w)
        p->velocity[w] = model_wheel_step(w, area[w] / 40, p->velocity[w], 1);
}

static void live_limits(const struct move_report *old, const struct move_report *r,
                        const struct link_plant *p)
{
    assert(r->phase != MOVE_FAULT && r->elapsed < MOVE_MAX_MS);
    for (unsigned w = 0; w < 4; ++w)
    {
        int d = p->sign[w] * r->duty[w], g = p->sign[w] * r->goal[w];
        int jump = g - p->sign[w] * old->goal[w];
        assert(g >= 0 && g <= DRIVE_MAX_SPEED && d >= 0 && d <= DRIVE_MAX_DUTY);
        if (jump < -DRIVE_RAMP_STEP || jump > DRIVE_RAMP_STEP)
        {
            test_write("LINK slew ms="); test_write(ticket_text(r->elapsed));
            test_write(" wheel="); test_write(turn_cases[w].name);
            test_write(" old="); test_write(ticket_text(p->sign[w] * old->goal[w]));
            test_write(" new="); test_write(ticket_text(g)); test_write("\n");
        }
        assert(jump >= -DRIVE_RAMP_STEP && jump <= DRIVE_RAMP_STEP);
        assert(d <= p->sign[w] * old->duty[w] + (r->phase == MOVE_SLOW ? 0 : DRIVE_DUTY_STEP));
        if (!p->sign[w]) assert(!r->duty[w] && !r->goal[w] && !r->count[w] && !r->sent[w]);
    }
}

static void live_result(const struct link_plant *p)
{
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_DONE && r.settle == MOVE_STILL && r.reason == MOVE_OK);
    assert(r.pulses && r.pulses == r.confirmed && h60_locked() && !live_prepare());
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(r.sent[w] == r.verified[w] && r.sent[w] == p->pulses[w]);
        assert(!r.goal[w] && !r.duty[w] && !r.speed[w] && !r.reverse[w]);
        assert(r.count[w] == p->total[w]);
        if (p->sign[w]) assert(p->sign[w] * r.off[w] > 0 && r.first_forward_ms[w] < MOVE_STALL_MS);
    }
}

static void check_link_dynamic(void)
{
    unsigned trials = 0, changes = 0, readings = 0;
    for (unsigned axis = 0; axis < 3; ++axis)
    for (int dir = -1; dir <= 1; dir += 2)
    {
        struct link_plant p = {0};
        static const int polarity[3][4] = {{1,1,1,1},{-1,1,1,-1},{-1,-1,1,1}};
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w) p.sign[w] = dir * polarity[axis][w];
        unsigned seq = live_sync();
        int axes[3] = {0};
        axes[axis] = dir * 60;
        for (unsigned n = 0; n < 170; ++n)
        {
            if (n) live_slots(&p);
            struct move_report old = h60_move_report();
            int mix = n < 5 ? 0 : n < 30 ? 1 : n < 60 ? -1 : 0;
            axes[(axis+1)%3] = 10 * mix;
            axes[(axis+2)%3] = 5 * mix;
            if (n == 90) axes[axis] = dir == 1 ? -60 : 0;
            if (n <= 90 && n % 5 == 0)
            {
                assert(live_packet(X5_SET, ++seq, axes[0], axes[1], axes[2], 0) == X5_REPLY);
                assert(live_ack[3] == (n < 90 ? 0x20 : 0x20 | X5_BUSY));
                assert((uint16_t)seq == (live_ack[4] | live_ack[5] << 8));
                ++readings;
            }
            else live_pass(0, 0, 0, 1, 0);
            struct move_report r = h60_move_report();
            live_limits(&old, &r, &p);
            if (n < 90)
            {
                int x = axes[0], y = axes[1], t = axes[2];
                int expected[] = {x-y-t, x+y-t, x+y+t, x-y+t};
                assert(r.phase == MOVE_RUN);
                for (unsigned w = 0; w < 4; ++w)
                {
                    assert(r.target[w] == expected[w]);
                    if (n && r.target[w] != old.target[w]) ++changes;
                    if (n == 29 || n == 59 || n == 89)
                    {
                        assert(r.goal[w] == expected[w] && r.speed[w] * p.sign[w] > 0);
                        if (n == 89) assert(r.speed[w] >= expected[w]-3 && r.speed[w] <= expected[w]+3);
                    }
                }
            }
            if (n == 90) assert(r.phase == MOVE_SLOW);
        }
        live_result(&p);
        ++trials;
    }
    assert(trials == 6 && changes == 72 && readings == 114);
    test_write("SIM LINK/1: 6 signed axes, 72 wheel target changes incl. ramp, 114 ACKs with measured speeds/CRC, 5 mm/s slew, 25 permille, zero/reversal STILL LOCKED\n");
}

static void check_link_hold(void)
{
    unsigned reduced = 0;
    for (unsigned axis = 0; axis < 2; ++axis)
    for (int dir = -1; dir <= 1; dir += 2)
    for (int disturbance = -1; disturbance <= 1; disturbance += 2)
    {
        int error[2] = {0};
        for (int hold = 0; hold < 2; ++hold)
        {
            struct link_plant p = {0};
            unsigned seq = live_sync();
            int x = axis ? 0 : dir * 60, y = axis ? dir * 60 : 0;
            p.sign[0] = p.sign[3] = axis ? -dir : dir;
            p.sign[1] = p.sign[2] = dir;
            for (unsigned n = 0; n < 180; ++n)
            {
                if (n) live_slots(&p);
                struct move_report old = h60_move_report();
                int rate = (old.speed[DRIVE_FR] + old.speed[DRIVE_RR] -
                            old.speed[DRIVE_FL] - old.speed[DRIVE_RL]) * 300 / 4;
                if (n >= 30 && n < 40) rate += disturbance * 20000;
                if (n > 20 && n <= 100) error[hold] += disturbance * rate * H60_SAMPLE_MS;
                if (!(n % 5) && n < 100)
                    assert(live_packet(hold && n >= 20 ? X5_HOLD : X5_SET, ++seq, x, y, 0, rate));
                else live_pass(0, 0, rate, 1, 0);
                struct move_report r = h60_move_report();
                live_limits(&old, &r, &p);
                if (n == 30 && hold)
                {
                    assert(h60_link_stats().heading && r.target[DRIVE_FL] == x-y + disturbance*15);
                    assert(r.target[DRIVE_FR] == x+y - disturbance*15);
                }
                if (n == 100) assert(r.phase == MOVE_SLOW);
            }
            live_result(&p);
        }
        assert(error[0] > 1700000 && error[0] < 2300000);
        assert(error[1] >= 0 && error[1]*2 < error[0]);
        ++reduced;
    }
    assert(reduced == 8);
    test_write("SIM LINK/1: 8 yaw disturbances SET vs HOLD, residual under half (model), 1 s auto-brake STILL LOCKED\n");
}

static void live_idle_slots(const int sign[4])
{
    for (int i = 0; i < 40 && h60_move_running(); ++i) chassis_slot(sign);
}

static unsigned live_forward(void)
{
    unsigned seq = live_sync() + 1;
    assert(live_packet(X5_SET, seq, 80, 0, 0, 0) && h60_move_running());
    live_idle_slots(forward);
    return seq;
}

static void check_link_deadlines(void)
{
    unsigned seq = live_arm();
    for (int n = 1; n <= MOVE_READY_MS / H60_SAMPLE_MS; ++n)
        live_pass(0, 0, 0, 1, 0);
    chassis_fault(MOVE_TIMEOUT);
    seq = live_sync();
    for (int n = 1; n < X5_TIMEOUT_MS/H60_SAMPLE_MS; ++n)
        live_pass(0, 0, 0, 1, 0);
    live_packet(X5_SET, seq+1, 80, 0, 0, 0);
    chassis_fault(MOVE_LINK);
    assert(!h60_move_report().pulses);
    for (int mode = 0; mode < 6; ++mode)
    {
        seq = live_forward();
        uint8_t bad[X5_FRAME];
        x5_packet(bad, X5_SET, seq+1, 80, 0, 0);
        for (int n = 1; n <= MOVE_LEASE_MS / H60_SAMPLE_MS; ++n)
        {
            if (n > 1) live_idle_slots(forward);
            if (mode == 1) live_packet(X5_SET, seq, 40, 0, 0, 0);
            else if (mode == 2) live_packet(X5_SET, seq-1, 40, 0, 0, 0);
            else if (mode == 3)
            {
                bad[13] ^= 1;
                live_pass(bad, X5_FRAME, 0, 1, 0);
                bad[13] ^= 1;
            }
            else if (mode == 4 && n == 1) live_pass(bad, 4, 0, 1, 0);
            else if (mode == 4 && n == 4) live_pass(bad+4, X5_FRAME-4, 0, 1, 0);
            else if (mode == 5 && n == 20) live_packet(X5_SET, seq+1, 80, 0, 0, 0);
            else live_pass(0, 0, 0, 1, 0);
            if (n < 20) assert(h60_move_running() && h60_move_report().sequence == seq);
        }
        chassis_fault(MOVE_LINK);
        assert(h60_move_report().elapsed == 200 && h60_move_report().sequence == seq);
        if (mode == 3) assert(h60_link_stats().bad_crc == 20);
        if (mode == 4) assert(h60_link_stats().truncated == 1);
        live_packet(X5_SYNC, seq, 0, 0, 0, 0);
        live_packet(X5_SET, seq+1, 80, 0, 0, 0);
        chassis_fault(MOVE_LINK);
    }
    /* A valid stream of new targets may renew a lease, never progress. */
    for (unsigned stalled = 0; stalled < DRIVE_WHEELS; ++stalled)
    {
        seq = live_forward();
        for (int n = 1; n <= 20; ++n)
        {
            if (n > 1) live_idle_slots(forward);
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                if (w != stalled) move_counter(&turn_cases[w], 10);
            assert(live_packet(X5_SET, ++seq, n % 2 ? 80 : 60, 0, 0, 0));
            if (n != 20) assert(h60_move_running());
        }
        chassis_fault(MOVE_STALL);
        struct move_report r = h60_move_report();
        assert(r.elapsed == MOVE_STALL_MS && r.wheel == stalled && !r.off[stalled]);
        assert(r.peak_duty[stalled] <= DRIVE_MAX_DUTY);
        assert(live_ack[6] == MOVE_FAULT && live_ack[7] == MOVE_STALL);
    }
    test_write("SIM LINK/1: 3 s arm, 200 ms SYNC/lease, 6 stale/CRC/partial cases, 4 independent stalls despite retarget LOCKED\n");
}

static void check_link_faults(void)
{
    static const enum move_reason why[] = {MOVE_LINK,MOVE_LINK,MOVE_LINK,MOVE_IMU,
        MOVE_VIN,MOVE_ESTOP,MOVE_SWITCH,MOVE_WATCHDOG,MOVE_ROUTE,MOVE_STEP,
        MOVE_REVERSE,MOVE_SPEED,MOVE_SAMPLE,MOVE_CANCEL,MOVE_COMMAND,MOVE_CANCEL};
    for (unsigned i = 0; i < sizeof(why)/sizeof(why[0]); ++i)
    {
        unsigned seq = live_forward();
        uint8_t b[X5_RX_LIMIT] = {0};
        x5_packet(b, X5_SET, seq+1, 80, 0, 0);
        if (i == 0) live_pass(b, sizeof(b), 0, 1, 0);
        if (i == 1) live_pass(0, 1, 0, 1, 0);
        if (i == 2) live_pass(b, X5_FRAME, 0, 1, 1);
        if (i == 3) live_pass(b, X5_FRAME, 0, 0, 0);
        if (i == 4) { bench_vin.raw = 0; live_pass(b, X5_FRAME, 0, 1, 0); bench_vin.raw = 1354; }
        if (i == 5) { GPIOE->IDR = 0; h60_test_move_tick(1); }
        if (i == 6) { GPIOB->IDR = 3; h60_test_move_tick(0); }
        if (i == 7) { turn_now += MOVE_FRAME_MS; h60_test_move_tick(0); }
        if (i == 8) { TIM1->BDTR = 0; h60_test_move_tick(0); }
        if (i == 9) { move_counter(&turn_cases[DRIVE_FL], MOVE_SLOT_LIMIT+1); h60_test_move_tick(0); }
        if (i == 10) { move_counter(&turn_cases[DRIVE_RL], -9); h60_test_move_tick(0); }
        if (i == 11)
        {
            for (int j = 0; j < 10; ++j)
            {
                move_counter(&turn_cases[DRIVE_FR], 100);
                chassis_slot(forward);
            }
            live_pass(0, 0, 0, 1, 0);
        }
        if (i == 12) { ++move_sample; live_pass(b, X5_FRAME, 0, 1, 0); }
        if (i == 13)
        {
            x5_packet(b+X5_FRAME, X5_STOP, 0, 0, 0, 0);
            x5_packet(b+2*X5_FRAME, X5_SET, seq+2, 80, 0, 0);
            live_pass(b, 3*X5_FRAME, 0, 1, 0);
        }
        if (i == 14) live_packet(X5_HOLD, seq+1, 60, 0, 1, 0);
        if (i == 15)
        {
            char *cancel[] = {"h60_link","stop"};
            assert(h60_link_command(2, cancel));
        }
        chassis_fault(why[i]);
        assert(!live_prepare() && h60_locked());
    }
    test_write("SIM LINK/1: 16 trips incl. backlog UART IMU ADC ESTOP DIP watchdog TIM1 encoder overspeed sample STOP priority LOCKED\n");
}

static void check_link_mask(void)
{
    for (int mode = 0; mode < 4; ++mode)
    {
        struct link_plant p = {.sign = {0,1,1,0}};
        unsigned seq = live_sync();
        for (unsigned n = 0; n < 150; ++n)
        {
            if (n) live_slots(&p);
            if (n < 50 && !(n % 5)) live_packet(X5_SET, ++seq, 60, 60, 0, 0);
            else if (n == 50) live_packet(X5_SET, ++seq, 60, 0, 0, 0);
            else if (n == 51) live_packet(X5_SET, ++seq, 60, 60, 0, 0);
            else live_pass(0, 0, 0, 1, 0);
            struct move_report r = h60_move_report();
            if (n == 50 || n == 51) assert(r.phase == MOVE_SLOW);
            if (n == 30 && mode == 1) move_counter(&turn_cases[DRIVE_FL], 41);
            if (r.settle == MOVE_COAST && mode == 2)
            {
                move_counter(&turn_cases[DRIVE_FL], -41);
            }
            if (r.settle == MOVE_COAST && mode == 3) move_counter(&turn_cases[DRIVE_FR], -1);
            if (r.phase == MOVE_FAULT) break;
        }
        if (!mode)
        {
            live_result(&p);
            assert(!h60_link_stats().stage && !h60_link_stats().heading);
            assert(live_ack[3] == 0x30 && live_ack[6] == MOVE_DONE);
        }
        else chassis_fault(mode == 3 ? MOVE_REVERSE : MOVE_OTHER);
    }
    test_write("SIM LINK/1: parked wheels stay off, mask change brakes, coast motion checked, final STILL ACK LOCKED\n");
}

static void check_link_last_edge(void)
{
    for (int age = 199; age <= 201; ++age)
    {
        unsigned seq = live_forward();
        for (unsigned i = 1; i <= 19; ++i)
        {
            if (i > 1) live_idle_slots(forward);
            live_packet(X5_SET, ++seq, 80, 0, 0, 0);
        }
        turn_now += age - 190;
        for (int i = 0; i < 4; ++i) move_counter(&turn_cases[i], 8);
        h60_test_move_tick(0);
        if (age > 200) chassis_fault(MOVE_STALL);
        else
        {
            assert(h60_move_running() && h60_move_report().along[DRIVE_FR] == 8);
            char *cancel[] = {"h60_link","stop"};
            assert(h60_link_command(2, cancel) && h60_locked());
        }
    }
    test_write("SIM LINK/1: eighth count at 199/200 ms passes, 201 ms too late, no retroactive STALL clearance LOCKED\n");
}

extern void USART3_IRQHandler(void);
static void check_link_uart_irq(void)
{
    for (int mode = 0; mode < 5; ++mode)
    {
        live_forward();
        assert(!h60_x5_uart_errors());
        uint8_t response[X5_REPLY] = {0};
        if (!mode)
        {
            assert(h60_x5_transmit(response));
            assert(!h60_x5_transmit(response));
        }
        else
        {
            USART3->SR = USART_SR_PE << (mode-1);
            USART3_IRQHandler();
        }
        assert(h60_x5_uart_errors() == 1);
        h60_test_move_tick(1); /* no new 10 ms sample */
        chassis_fault(MOVE_LINK);
    }
    test_write("SIM LINK/1: TX busy and UART3 PE FE NE ORE trip on motor IRQ before next sample LOCKED\n");
}

static void check_link_grid(void)
{
    static const int v[] = {-80,-79,-60,-41,-40,-39,-20,-1,0,1,20,39,40,41,60,79,80};
    enum { N = sizeof(v) / sizeof(v[0]) };
    unsigned allowed = 0, refused = 0;
    for (unsigned i = 0; i < N; ++i)
    for (unsigned j = 0; j < N; ++j)
    for (unsigned k = 0; k < N; ++k)
    {
        int x = v[i], y = v[j], t = v[k];
        int peak = (x < 0 ? -x : x) + (y < 0 ? -y : y) + (t < 0 ? -t : t);
        int target[] = {x-y-t, x+y-t, x+y+t, x-y+t};
        int valid = peak > 0;
        for (unsigned w = 0; w < 4; ++w)
        {
            if (peak > 80) target[w] = target[w]*80/peak;
            if (target[w] && target[w] > -40 && target[w] < 40) valid = 0;
        }
        if (peak > 80) peak = 80;
        unsigned seq = live_sync() + 1;
        assert(live_packet(X5_SET, seq, x, y, t, 0) == X5_REPLY);
        struct move_report r = h60_move_report();
        assert(!r.pulses);
        if (!valid)
        {
            assert(h60_locked() && r.phase == MOVE_FAULT && r.reason == MOVE_COMMAND);
            ++refused;
            continue;
        }
        assert(r.phase == MOVE_RUN && live_ack[3] == 0x20);
        for (unsigned w = 0; w < 4; ++w)
        {
            assert(r.target[w] == target[w] && r.goal[w] == target[w]*5/peak);
            assert(r.duty[w] >= -25 && r.duty[w] <= 25);
            assert(target[w] ? target[w]*r.duty[w] > 0 : r.duty[w] == 0);
        }
        char *cancel[] = {"h60_link","stop"};
        assert(h60_link_command(2, cancel) && h60_locked());
        ++allowed;
    }
    assert(allowed == 714 && refused == 4199);
    test_write("SIM LINK/1: 4913 first vectors, 714 signed ramps and 4199 rejects before PWM LOCKED\n");
}

static void check_link_chunks(void)
{
    for (unsigned split = 1; split < X5_FRAME; ++split)
    {
        unsigned key = live_arm();
        uint8_t b[X5_FRAME];
        live_pass(0, 0, 0, 1, 0);
        x5_packet(b, X5_SYNC, key, 0, 0, 0);
        assert(!live_pass(b, split, 0, 1, 0));
        assert(live_pass(b+split, X5_FRAME-split, 0, 1, 0));
        assert(h60_locked() && h60_move_report().phase == MOVE_READY);
        x5_packet(b, X5_SET, key+1, 60, 12, 3);
        assert(!live_pass(b, split, 0, 1, 0) && h60_locked());
        assert(live_pass(b+split, X5_FRAME-split, 0, 1, 0));
        assert(live_ack[3] == 0x20 && live_ack[8] == 3 && live_ack[10] == 5 &&
               live_ack[12] == 4 && live_ack[14] == 3);
        live_idle_slots(forward);
        x5_packet(b, X5_STOP, 0, 0, 0, 0);
        assert(!live_pass(b, split, 0, 1, 0));
        live_idle_slots(forward);
        assert(live_pass(b+split, X5_FRAME-split, 0, 1, 0));
        chassis_fault(MOVE_CANCEL);
    }
    /* A completely valid stream, including the auto-brake tick, cannot
     * return to RUN. Confirm the last pulse before reporting DONE. */
    unsigned seq = live_sync();
    struct link_plant p = {.sign = {1,1,1,1}};
    for (unsigned n = 0; n < 180; ++n)
    {
        if (n) live_slots(&p);
        struct move_report old = h60_move_report();
        if (!(n % 5)) live_packet(X5_SET, ++seq, n == 100 ? 40 : 80, 0, 0, 0);
        else live_pass(0, 0, 0, 1, 0);
        struct move_report r = h60_move_report();
        live_limits(&old, &r, &p);
        if (n >= 100 && n <= 115)
            assert(r.phase == MOVE_SLOW && r.goal[0] == 75-5*(int)(n-100));
        if (n > 115) assert(r.phase == MOVE_DONE && h60_locked());
    }
    live_result(&p);
    test_write("SIM LINK/1: 13 SYNC/SET/STOP split points, continuous stream through 80 to 40 auto-brake, no restart LOCKED\n");
}

/* START/1 uses the real MOVE pulse engine, never the jog/turn entry point. */
static int prepare_start(void)
{
    char *cmd[] = {"h60_start", "prepare", "FR", "BATTERY_ONLY"};
    return h60_start_command(4, cmd);
}

static void start_once(void)
{
    chassis_boot();
    assert(prepare_start() && h60_locked());
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_READY && r.ticket && !r.pulses);
    char *cmd[] = {"h60_start", "fire", ticket_text(r.ticket), "FR"};
    assert(h60_start_command(4, cmd) && h60_move_running() && h60_locked());
    chassis_frame(1);
    assert(h60_move_running() && !h60_move_report().pulses);
}

static const int fr_positive[4] = {[DRIVE_FR] = 1};

static void check_start_only(void)
{
    char *wrong[] = {"h60_start", "prepare", "FL", "BATTERY_ONLY"};
    char *power[] = {"h60_start", "prepare", "FR", "EXTERNAL"};
    char *key[] = {"h60_start", "fire", "0", "FR"};
    chassis_boot();
    assert(!h60_start_command(4, wrong) && !h60_start_command(4, power));
    assert(!h60_start_command(4, key) && !h60_start_command(0, 0) && h60_locked());
    assert(prepare_start() && !h60_start_command(4, key));
    chassis_fault(MOVE_COMMAND);

    for (unsigned trial = 0; trial < 4; ++trial)
    {
        start_once();
        for (unsigned slot = 0; slot < 120; ++slot)
        {
            if (slot && slot % 40 == 0) chassis_frame(1);
            assert(chassis_slot(fr_positive) == (1 << DRIVE_FR));
            assert(TIM1->CCR1 == 200 && TIM1->CCER == TIM_CCER_CC1E);
            assert(!TIM9->CCER && !TIM12->CCER);
            if (trial == 1 && slot < 100) move_counter(&turn_cases[DRIVE_FR], 1);
            if (trial == 2 && slot == 10) move_counter(&turn_cases[DRIVE_FR], 7);
            if (trial == 3 && slot == 100) move_counter(&turn_cases[DRIVE_FR], 8);
        }
        if (trial == 3) TIM1->SR &= ~TIM_SR_CC1IF;
        h60_test_move_tick(0);
        struct move_report r = h60_move_report();
        assert(h60_locked() && !h60_move_running() && r.pulses == 120);
        assert(r.confirmed == (trial == 3 ? 119u : 120u));
        assert(r.sent[DRIVE_FR] == 120 && r.peak_duty[DRIVE_FR] == 400);
        struct h60_start_timing t = h60_start_timing();
        assert(t.observed == START_PULSES && t.min_cnt == 500 && t.max_cnt == 500);
        assert(t.delay_ms == 10 && t.last_us == 29750 && !t.max_error_us);
        assert(!r.sent[DRIVE_FL] && !r.sent[DRIVE_RL] && !r.sent[DRIVE_RR]);
        if (trial == 1) move_counter(&turn_cases[DRIVE_FR], 13);
        for (int j = 0; j < 20; ++j) chassis_frame(1);
        r = h60_move_report();
        assert(r.settle == MOVE_STILL && !prepare_start() && h60_locked());
        if (trial == 1)
        {
            assert(r.phase == MOVE_DONE && r.off[DRIVE_FR] == 100 && r.count[DRIVE_FR] == 113);
            assert(r.first_forward_ms[DRIVE_FR] && !r.duty[DRIVE_FR]);
        }
        else chassis_fault(trial == 3 ? MOVE_ROUTE : MOVE_STALL);
    }
    start_once();
    assert(chassis_slot(fr_positive));
    move_counter(&turn_cases[DRIVE_FR], -9);
    h60_test_move_tick(0);
    chassis_fault(MOVE_REVERSE);
    start_once();
    assert(chassis_slot(fr_positive));
    move_counter(&turn_cases[DRIVE_RL], 41);
    h60_test_move_tick(0);
    chassis_fault(MOVE_OTHER);
    start_once();
    GPIOE->IDR = 0;
    h60_test_move_tick(1);
    chassis_fault(MOVE_ESTOP);
    start_once();
    GPIOB->IDR = 3;
    h60_test_move_tick(0);
    chassis_fault(MOVE_SWITCH);
    start_once();
    chassis_frame(0);
    chassis_fault(MOVE_IMU);
    start_once();
    bench_vin.raw = 0;
    chassis_frame(1);
    bench_vin.raw = 1354;
    chassis_fault(MOVE_VIN);
    start_once();
    turn_now += MOVE_FRAME_MS;
    h60_test_move_tick(0);
    chassis_fault(MOVE_WATCHDOG);
    start_once();
    char *cancel[] = {"h60_start", "stop"};
    assert(h60_start_command(2, cancel));
    chassis_fault(MOVE_CANCEL);
    /* A delayed interrupt cannot restart or lengthen the 30 ms window. */
    for (int mode = 0; mode < 4; ++mode)
    {
        start_once();
        assert(chassis_slot(fr_positive));
        assert(TIM6->PSC == 83 && TIM6->ARR == 29999 && TIM6->CNT == 250);
        if (!mode) TIM6->CNT = 29900;
        if (mode == 1) TIM6->CR1 &= ~TIM_CR1_CEN;
        if (mode == 2) TIM6->SR = TIM_SR_UIF;
        if (mode == 3) TIM6->CNT = 0;
        h60_test_move_tick(0);
        chassis_fault(MOVE_TIMEOUT);
        assert(h60_move_report().sent[DRIVE_FR] == 1 && !prepare_start());
        struct h60_start_timing t = h60_start_timing();
        assert(t.observed == 1 && (mode || t.max_error_us == 29650));
        assert(!(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
    }
    static const enum move_reason why[] = {
        MOVE_SAMPLE, MOVE_STEP, MOVE_IMU, MOVE_REVERSE, MOVE_OTHER, MOVE_TIMEOUT,
        MOVE_STALL, MOVE_ESTOP, MOVE_SWITCH, MOVE_VIN, MOVE_ROUTE
    };
    for (unsigned mode = 0; mode < sizeof(why)/sizeof(why[0]); ++mode)
    {
        start_once();
        for (unsigned slot = 0; slot < START_PULSES; ++slot)
        {
            if (slot && !(slot % 40)) chassis_frame(1);
            assert(chassis_slot(fr_positive));
            if (slot == 10 && mode != 6) move_counter(&turn_cases[DRIVE_FR], 20);
        }
        h60_test_move_tick(0);
        assert(h60_locked() && h60_move_report().settle == MOVE_COAST);
        if (!mode) ++move_sample;
        if (mode == 1) move_counter(&turn_cases[DRIVE_FR], MOVE_STEP_LIMIT + 1);
        if (mode == 3) move_counter(&turn_cases[DRIVE_FR], -1);
        if (mode == 4) move_counter(&turn_cases[DRIVE_RR], -41);
        if (mode == 6) move_counter(&turn_cases[DRIVE_FR], 30); /* coast only */
        if (mode == 7) bench_panel.stop = 1;
        if (mode == 8) bench_panel.service = 0;
        if (mode == 9) bench_vin.raw = 0;
        if (mode == 10) GPIOE->MODER ^= 1u << (2 * 9);
        for (int i = 0; i <= MOVE_COAST_MS / H60_SAMPLE_MS; ++i)
        {
            if (mode == 5) move_counter(&turn_cases[DRIVE_FR], 1);
            chassis_frame(mode != 2);
        }
        chassis_fault(why[mode]);
        if (mode == 3) assert(h60_move_report().reverse_cause == DRIVE_GUARD_AFTER_FORWARD);
        if (mode == 5) assert(h60_move_report().settle == MOVE_UNSTABLE);
        if (mode == 6) assert(!h60_move_report().off[DRIVE_FR] && h60_move_report().count[DRIVE_FR] == 30);
        bench_vin.raw = 1354;
        bench_panel.service = 1;
        assert(!prepare_start() && h60_locked());
    }
    test_write("SIM START/1: FR only 120x100us, off=100 still=113, zero/7/no CC, reverse other VIN IMU ESTOP switch watchdog cancel LOCKED\n");
    test_write("SIM START/1: TIM6 independent cutoff, 11 coast faults, no restart LOCKED\n");
}

static struct move9_report h60_move9_report(void)
{
    struct move_report r;
    struct move9_report m;
    h60_move9_snapshot(&r, &m);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) assert(m.launch[w] <= r.sent[w]);
    return m;
}

static void move9_slow(void)
{
    char *cmd[] = {"h60_move", "slow", ticket_text(h60_move_report().ticket)};
    assert(h60_move_command(3, cmd));
}

static void move_fire_profile(char *fl, char *fr, char *rl, char *rr, unsigned delay, int trace)
{
    chassis_boot();
    if (trace) h60_test_move10_select();
    else h60_test_move9_select();
    char *prep[] = {"h60_move", "prepare4", fl, fr, rl, rr, "BATTERY_ONLY"};
    assert(h60_move_command(7, prep) && h60_locked());
    char *fire[] = {"h60_move", "fire4", ticket_text(h60_move_report().ticket), fl, fr, rl, rr};
    uint32_t frame = turn_now;
    turn_now += H60_SAMPLE_MS - delay;
    assert(h60_move_command(7, fire) && h60_locked());
    turn_now = frame;
    chassis_frame(1);
    assert(h60_move_running() && !h60_move_report().pulses);
}

static void move9_fire(char *fl, char *fr, char *rl, char *rr, unsigned delay)
{
    move_fire_profile(fl, fr, rl, rr, delay, 0);
}

/* Replay 19770's measured frame positions. Intervening edges and the
 * path to the simulated peak of 311 are synthetic in both branches. */
static const int replay_19770_steps[] = {72, 57, 39, 21, 0};
static void replay_19770_prefix(int closed_loop)
{
    if (closed_loop) move9_fire("0", "80", "0", "0", 6);
    else
    {
        chassis_boot();
        assert(prepare_start());
        char *fire[] = {"h60_start", "fire", ticket_text(h60_move_report().ticket), "FR"};
        turn_now += 4;
        assert(h60_start_command(4, fire));
        turn_now -= 4;
        chassis_frame(1);
    }
    const int positions[] = {12, 55, 121};
    const struct turn_fixture *fr = &turn_cases[DRIVE_FR];
    uint32_t first = turn_now;
    int pos = 0;
    for (unsigned j = 0; j < START_PULSES; ++j)
    {
        turn_now = first + j / MOVE_TICKS_MS;
        if (j == 12) { move_counter(fr, 1); ++pos; }
        assert(chassis_slot(fr_positive) == FRONT_FR);
        assert(TIM1->CCR1 == 200 && !TIM9->CCER && !TIM12->CCER);
        if ((j+1) % 40 == 0)
        {
            int next = positions[j/40];
            move_counter(fr, next - pos);
            pos = next;
            turn_now = first + (j/40) * H60_SAMPLE_MS;
            chassis_frame(1);
        }
    }
    move_counter(fr, 1); /* off=122 just before boundary 121 */
}

static void replay_19770_cutoff(int closed_loop)
{
    replay_19770_prefix(closed_loop);
    if (closed_loop) move9_slow();
    h60_test_move_tick(0);
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_DONE && r.settle == MOVE_COAST && h60_locked());
    assert(r.pulses == 120 && r.confirmed == 120 && r.elapsed == 36);
    assert(r.first_forward_ms[DRIVE_FR] == 9 && r.off[DRIVE_FR] == 122);
    assert(!r.sent[DRIVE_FL] && !r.sent[DRIVE_RL] && !r.sent[DRIVE_RR]);
    assert(!(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
}

static void check_move9_replay(void)
{
    const struct turn_fixture *fr = &turn_cases[DRIVE_FR];
    for (int closed = 0; closed <= 1; ++closed)
        for (int back = 0; back <= 2; ++back)
        {
            replay_19770_cutoff(closed);
            for (unsigned n = 0; n < sizeof(replay_19770_steps) / sizeof(int); ++n)
            {
                move_counter(fr, n == 4 ? -back : replay_19770_steps[n]);
                chassis_frame(1);
            }
            for (int n = 0; n < 16; ++n) chassis_frame(1);
            struct move_report r = h60_move_report();
            assert(r.settle == MOVE_STILL && r.count[DRIVE_FR] == 311-back && h60_locked());
            if (!closed && back)
            {
                chassis_fault(MOVE_REVERSE);
                assert(r.reverse_cause == DRIVE_GUARD_AFTER_FORWARD && r.first_reverse_ms == 86);
            }
            else assert(r.phase == MOVE_DONE && r.reason == MOVE_OK);
            if (closed)
            {
                struct move9_report m = h60_move9_report();
                assert(m.delay_ms == 6 && m.last_us == 29750 && !m.max_error_us);
                assert(m.launch[DRIVE_FR] == 120 && !r.reverse[DRIVE_FR]);
                assert(m.retreat[DRIVE_FR] == (unsigned)back && m.rollback[DRIVE_FR] == (unsigned)back);
                assert(m.first_back_ms[DRIVE_FR] == (back ? 86u : 0u));
            }
            int live_before = chassis.total[DRIVE_FR]; /* includes the simulated 65000 boot sample */
            move_counter(fr, -1);
            chassis_frame(1);
            assert(h60_move_report().count[DRIVE_FR] == 311-back && chassis.total[DRIVE_FR] == live_before-1);
        }
    test_write("SIM MOVE/9: 19770 replay, 120 verified, off=122 at 36ms, 0/-1/-2 at 86ms, START/1 contrast, frozen STILL LOCKED\n");
}

static void move9_subset(unsigned mask, unsigned delay, int signs[DRIVE_WHEELS])
{
    char *v[4];
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        signs[w] = !!(mask & (1u << w));
        v[w] = signs[w] ? "80" : "0";
    }
    move9_fire(v[DRIVE_FL], v[DRIVE_FR], v[DRIVE_RL], v[DRIVE_RR], delay);
}

static void check_move9_masks(void)
{
    unsigned cases = 0;
    for (unsigned mask = 1; mask < (1u << DRIVE_WHEELS); ++mask)
        for (unsigned delay = 1; delay <= H60_SAMPLE_MS; ++delay)
        {
            int signs[DRIVE_WHEELS];
            move9_subset(mask, delay, signs);
            uint32_t first = turn_now;
            for (unsigned j = 0; j < START_PULSES; ++j)
            {
                if (j && !(j % 40))
                {
                    turn_now = first + j / MOVE_TICKS_MS - H60_SAMPLE_MS;
                    chassis_frame(1);
                }
                turn_now = first + j / MOVE_TICKS_MS;
                assert(chassis_slot(signs) == (int)mask);
                if (signs[DRIVE_FL]) assert(TIM1->CCR3 == 200);
                if (signs[DRIVE_FR]) assert(TIM1->CCR1 == 200);
                if (signs[DRIVE_RL]) assert(TIM12->CCR2 == 200);
                if (signs[DRIVE_RR]) assert(TIM9->CCR2 == 200);
                for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                    if (signs[w]) move_counter(&turn_cases[w], 1);
            }
            /* Deliberately let IRQ 121 run before the 30 ms task. Neither
             * task ordering may create a 121st forced slot. */
            turn_now = first + START_MS;
            if (delay & 1u) { turn_now -= H60_SAMPLE_MS; chassis_frame(1); }
            chassis_slot(signs);
            struct move_report r = h60_move_report();
            struct move9_report m = h60_move9_report();
            assert(r.phase == MOVE_RUN && r.confirmed == 120 && m.delay_ms == delay);
            assert(m.last_us == 29750 && !m.max_error_us && !(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                assert(m.launch[w] == (signs[w] ? 120u : 0u) && m.launch[w] == r.verified[w]);
                assert(m.exit[w] == (signs[w] ? MOVE9_TIME : MOVE9_NONE));
                assert(m.handoff_count[w] == signs[w] * START_PULSES);
                assert(r.duty[w] == m.handoff[w] && r.duty[w] < START_DUTY);
                assert(signs[w] ? r.duty[w] > 0 : (!r.duty[w] && !r.sent[w]));
                assert(r.peak_duty[w] == (signs[w] ? START_DUTY : 0));
            }
            char *stop[] = {"h60_move", "stop"};
            assert(h60_move_command(2, stop));
            chassis_fault(MOVE_CANCEL);
            ++cases;
        }
    assert(cases == 150);
    test_write("SIM MOVE/9: 15 masks x 10 phases, 18000 shared launch slots, 120/120 per selected wheel, ISR/task handoff orders LOCKED\n");
}

static void check_move9_plant(void)
{
    static char *const seq[] = {"1","2","3","4","5","6","7","8","9","10","11"};
    const unsigned order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    /* A short +80 trial for every subset. Also test a sustained all-wheel
     * run and a mixed signed vector on the original slew-limited path. */
    for (unsigned trial = 1; trial <= 17; ++trial)
    {
        struct link_plant p = {.timed_slots = 1};
        if (trial == 17)
        {
            move9_fire("40", "-50", "60", "-80", H60_SAMPLE_MS);
            p.sign[DRIVE_FL] = p.sign[DRIVE_RL] = 1;
            p.sign[DRIVE_FR] = p.sign[DRIVE_RR] = -1;
        }
        else move9_subset(trial == 16 ? 15 : trial, H60_SAMPLE_MS, p.sign);
        int measured[4] = {0}, peak[4] = {0};
        for (unsigned n = 1; n <= 180; ++n)
        {
            struct move_report old = h60_move_report();
            if (h60_move_running() && !(n % 10) && n <= 110) assert(chassis_keep(seq[n/10-1]));
            if (trial <= 15 && n == 20) move9_slow();
            live_slots(&p);
            chassis_frame(1);
            struct move_report r = h60_move_report();
            live_limits(&old, &r, &p);
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                int speed = r.speed[w] * p.sign[w];
                if (speed > peak[w]) peak[w] = speed;
                if (n == (trial <= 15 ? 19u : 89u))
                {
                    measured[w] = speed;
                    if (p.sign[w]) assert(speed > 0);
                    if (trial >= 16) assert(speed >= p.sign[w]*r.target[w]-3 && speed <= p.sign[w]*r.target[w]+3);
                }
            }
        }
        live_result(&p);
        struct move_report r = h60_move_report();
        struct move9_report m = h60_move9_report();
        assert(r.elapsed <= (trial <= 15 ? 360u : 1160u));
        for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
        {
            unsigned w = order[i];
            if (!p.sign[w] || trial == 17) assert(!m.launch[w] && !m.handoff[w]);
            else
            {
                assert(m.launch[w] > 0 && m.launch[w] <= START_PULSES && r.sent[w] > m.launch[w]);
                assert(r.peak_duty[w] == START_DUTY && m.handoff[w] < START_DUTY);
            }
            /* DONE alone is insufficient: see the 70246 negative controls. */
            if (trial <= 16 && p.sign[w]) assert(peak[w] >= r.target[w]);
            if (trial != 15 && trial != 16) continue;
            assert(peak[w] <= DRIVE_MAX_SPEED + 2 * DRIVE_RAMP_STEP);
            assert(m.launch[w] < START_PULSES);
            test_write("SIM MOVE/9 "); test_write(turn_cases[w].name);
            test_write(trial == 15 ? " at_200ms=" : " at_900ms="); test_write(ticket_text(measured[w]));
            test_write(" peak_mm_s="); test_write(ticket_text(peak[w]));
            test_write(" launch="); test_write(ticket_text(m.launch[w]));
            test_write(" handoff="); test_write(ticket_text(m.handoff[w]));
            test_write(" verified="); test_write(ticket_text(r.verified[w]));
            test_write(" off="); test_write(ticket_text(r.off[w]));
            test_write(" still="); test_write(ticket_text(r.count[w])); test_write("\n");
        }
    }
    test_write("SIM MOVE/9: 15 short +80 trials, +80 automatic braking, mixed signed targets, 4 CCR-driven loads, verified STILL LOCKED\n");
}

/* A faster wheel must leave the fixed launch without affecting its
 * neighbours, including the other channel on TIM1. Never re-enter. */
static void check_move9_takeover(void)
{
    int signs[4];
    move9_subset(15, 6, signs);
    for (unsigned n = 0; n < 4; ++n)
    {
        for (unsigned j = 0; j < 40; ++j)
        {
            int mask = chassis_slot(signs);
            if (n == 0) assert(mask == 15);
            if (n == 1 && j == 0) move_counter(&turn_cases[DRIVE_FR], 127);
            if (n == 1 && j == 1) move_counter(&turn_cases[DRIVE_FR], 1);
            if (n == 1 && j == 10) move_counter(&turn_cases[DRIVE_RR], -1);
            if (n == 1 && j == 12) move_counter(&turn_cases[DRIVE_RR], 10);
            if (n == 2 && j == 5) move_counter(&turn_cases[DRIVE_RL], 128);
            if (n < 3) assert((mask & FRONT_FL) && TIM1->CCR3 == 200);
            if ((n == 1 && j >= 2) || n > 1) assert(TIM1->CCR1 > 200);
        }
        chassis_frame(1);
    }
    struct move9_report m = h60_move9_report();
    assert(m.launch[DRIVE_FR] == 42 && m.launch[DRIVE_RR] == 51);
    assert(m.launch[DRIVE_RL] == 86 && m.launch[DRIVE_FL] == 120);
    assert(m.exit[DRIVE_FR] == MOVE9_COUNTS && m.handoff_count[DRIVE_FR] == 128);
    assert(m.exit[DRIVE_RL] == MOVE9_COUNTS && m.handoff_count[DRIVE_RL] == 128);
    assert(m.exit[DRIVE_RR] == MOVE9_BACK && m.handoff_count[DRIVE_RR] == -1);
    assert(m.exit[DRIVE_FL] == MOVE9_TIME && !m.handoff_count[DRIVE_FL]);
    assert(h60_move_report().phase == MOVE_RUN && !(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
    for (unsigned n = 0; n < 13; ++n)
    {
        if (n == 5) assert(chassis_keep("1"));
        for (unsigned j = 0; j < 40; ++j) chassis_slot(signs);
        chassis_frame(1);
    }
    for (unsigned w = 0; w < 4; ++w) assert(h60_move9_report().launch[w] == m.launch[w]);
    char *stop[] = {"h60_move", "stop"};
    assert(h60_move_command(2, stop));
    chassis_fault(MOVE_CANCEL);
    test_write("SIM MOVE/9: independent launch exits FL=120 FR=42 RL=86 RR=51, no re-entry or cross-channel interruption LOCKED\n");
}

static void move9_coast_edge(unsigned w, int d)
{
    move_counter(&turn_cases[w], d);
    h60_test_move_tick(0);
    assert(h60_locked() && !h60_move_running());
}

static void check_move9_coast(void)
{
    const unsigned fr = DRIVE_FR;
    for (int mode = 0; mode < 6; ++mode)
    {
        replay_19770_cutoff(1);
        /* Keep all pairs inside one task interval. Net displacement alone
         * must not hide excess travel on active OR parked channels. */
        if (mode <= 1)
        {
            move9_coast_edge(fr, 31);
            for (int n = 0; n < 8 + mode; ++n) move9_coast_edge(fr, -1);
        }
        else if (mode <= 3)
        {
            for (int n = 0; n < 16; ++n)
            {
                move9_coast_edge(fr, -1);
                move9_coast_edge(fr, 1);
            }
            if (mode == 3) move9_coast_edge(fr, -1);
        }
        else
        {
            for (int n = 0; n < 5; ++n)
            {
                move9_coast_edge(DRIVE_RL, 40);
                move9_coast_edge(DRIVE_RL, -40);
            }
            if (mode == 5) move9_coast_edge(DRIVE_RL, -1);
        }
        for (unsigned n = 0; n < 16; ++n) chassis_frame(1);
        struct move_report r = h60_move_report();
        struct move9_report m = h60_move9_report();
        assert(r.settle == MOVE_STILL && r.off[fr] == 122 && !r.reverse[fr]);
        if (mode <= 1) assert(m.retreat[fr] == 8u + mode && m.rollback[fr] == 8u + mode);
        if (mode == 2 || mode == 3) assert(m.retreat[fr] == 1 && m.rollback[fr] == 14u + mode);
        if (!(mode % 2)) assert(r.phase == MOVE_DONE && r.reason == MOVE_OK);
        else
        {
            chassis_fault(mode == 5 ? MOVE_OTHER : MOVE_REVERSE);
            assert(r.wheel == (mode == 5 ? DRIVE_RL : fr));
            if (mode == 1) assert(r.reverse_cause == MOVE9_RETREAT_FAULT);
            if (mode == 3) assert(r.reverse_cause == MOVE9_ROLLBACK_FAULT);
        }
    }
    /* Historical TURN cases used a much longer drive. Their 18/46-count
     * rollback is intentionally outside this short trial's 8/16 envelope. */
    for (int alt = 0; alt <= 1; ++alt)
    {
        replay_19770_cutoff(1);
        if (alt)
        {
            for (int i = 0; i < 46 && h60_move_report().phase == MOVE_DONE; ++i)
            {
                move9_coast_edge(fr, -1);
                move9_coast_edge(fr, 1);
                if (i % 8 == 7) chassis_frame(1);
            }
        }
        else { move9_coast_edge(fr, -8); move9_coast_edge(fr, -10); }
        chassis_fault(MOVE_REVERSE);
        assert(h60_move_report().reverse_cause == (alt ? MOVE9_ROLLBACK_FAULT : MOVE9_RETREAT_FAULT));
    }
    /* The 150 ms quiet interval must restart after even a net-zero pair. */
    replay_19770_cutoff(1);
    for (int i = 0; i < 14; ++i) chassis_frame(1);
    move9_coast_edge(fr, 1);
    move9_coast_edge(fr, -1);
    for (int i = 0; i < 14; ++i) chassis_frame(1);
    assert(h60_move_report().settle == MOVE_COAST);
    chassis_frame(1);
    assert(h60_move_report().settle == MOVE_STILL && h60_move_report().phase == MOVE_DONE);
    static const enum move_reason faults[] = {
        MOVE_STEP, MOVE_ROUTE, MOVE_OTHER, MOVE_SAMPLE, MOVE_VIN, MOVE_IMU, MOVE_SWITCH,
        MOVE_ESTOP, MOVE_WATCHDOG, MOVE_TIMEOUT, MOVE_SPEED, MOVE_ROUTE, MOVE_ROUTE
    };
    for (unsigned mode = 0; mode < sizeof(faults)/sizeof(faults[0]); ++mode)
    {
        replay_19770_cutoff(1);
        switch (mode)
        {
        case 0: move9_coast_edge(fr, MOVE_SLOT_LIMIT + 1); break;
        case 1: GPIOE->MODER ^= 1u << (2 * 9); h60_test_move_tick(0); break;
        case 2: move9_coast_edge(DRIVE_FL, -41); break;
        case 3: ++move_sample; chassis_frame(1); break;
        case 4: bench_vin.raw = 0; chassis_frame(1); bench_vin.raw = 1354; break;
        case 5: chassis_frame(0); break;
        case 6: GPIOB->IDR = 3; h60_test_move_tick(0); break;
        case 7: GPIOE->IDR = 0; h60_test_move_tick(1); h60_test_move_tick(0); break;
        case 8: turn_now += MOVE_FRAME_MS; h60_test_move_tick(0); break;
        case 9:
            for (int j = 0; j < MOVE_COAST_MS / H60_SAMPLE_MS; ++j)
            { move9_coast_edge(fr, 1); chassis_frame(1); }
            assert(h60_move_report().settle == MOVE_UNSTABLE);
            break;
        case 10:
            for (int j = 0; j < 10; ++j) move9_coast_edge(fr, 100);
            chassis_frame(1);
            break;
        case 11: TIM2->CR1 = 0; h60_test_move_tick(0); break;
        default: RCC->APB2ENR |= RCC_APB2ENR_TIM1EN; h60_test_move_tick(0); break;
        }
        chassis_fault(faults[mode]);
        assert(h60_move_report().pulses == 120 && h60_move_report().confirmed == 120);
    }
    test_write("SIM MOVE/9: coast retreat 8/9, cumulative 16/17, parked 400/401, long TURN contrasts, quiet reset, 13 faults LOCKED\n");
}

static void check_move9_drive_faults(void)
{
    const unsigned fr = DRIVE_FR;
    const struct turn_fixture *c = &turn_cases[DRIVE_FR];
    /* Both before and after takeover, a single negative count once
     * established is a powered reversal. Stop the whole vector. */
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        for (int released = 0; released <= 1; ++released)
        {
            int signs[4];
            move9_subset(15, 5, signs);
            assert(chassis_slot(signs) == 15);
            move_counter(&turn_cases[w], released ? 128 : DRIVE_START_PROGRESS);
            chassis_slot(signs);
            assert(h60_move9_report().launch[w] == (released ? 1u : 2u));
            move_counter(&turn_cases[w], -1);
            h60_test_move_tick(0);
            chassis_fault(MOVE_REVERSE);
            struct move_report r = h60_move_report();
            assert(r.wheel == w && r.reverse_cause == DRIVE_GUARD_AFTER_FORWARD && r.reverse[w] == 1);
            assert(!h60_move9_report().rollback[w] && !(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
        }
    static const enum move_reason faults[] = {
        MOVE_TIMEOUT, MOVE_TIMEOUT, MOVE_TIMEOUT, MOVE_TIMEOUT, MOVE_TIMEOUT,
        MOVE_ROUTE, MOVE_ROUTE, MOVE_ROUTE, MOVE_ESTOP, MOVE_SWITCH, MOVE_WATCHDOG,
        MOVE_STEP, MOVE_OTHER, MOVE_SAMPLE, MOVE_IMU, MOVE_VIN, MOVE_SPEED, MOVE_COMMAND,
        MOVE_CANCEL, MOVE_STALL, MOVE_TIMEOUT, MOVE_TIMEOUT
    };
    for (unsigned mode = 0; mode < sizeof(faults)/sizeof(faults[0]); ++mode)
    {
        move9_fire("0", "80", "0", "0", 6);
        assert(chassis_slot(fr_positive) == FRONT_FR);
        assert(TIM6->CNT == 250 && TIM6->PSC == 83 && TIM6->ARR == 29999);
        switch (mode)
        {
        case 0: TIM6->CNT += 51; break;
        case 1: TIM6->CNT -= 51; break;
        case 2: TIM6->SR = TIM_SR_UIF; break;
        case 3: TIM6->CR1 &= ~TIM_CR1_CEN; break;
        case 4: TIM6->PSC = 0; break;
        case 5: TIM1->BDTR = 0; break;
        case 6: TIM1->SR &= ~TIM_SR_CC1IF; break;
        case 7: TIM1->CCER |= TIM_CCER_CC2E; break;
        case 8: GPIOE->IDR = 0; h60_test_move_tick(1); break;
        case 9: GPIOB->IDR = 3; break;
        case 10: turn_now += MOVE_FRAME_MS; break;
        case 11: move_counter(c, MOVE_SLOT_LIMIT+1); break;
        case 12: move_counter(&turn_cases[DRIVE_RL], 41); break;
        case 13: ++move_sample; chassis_frame(1); break;
        case 14: chassis_frame(0); break;
        case 15: bench_vin.raw = 0; chassis_frame(1); bench_vin.raw = 1354; break;
        case 16:
            for (unsigned j = 0; j < 10; ++j)
            { move_counter(c, 100); chassis_slot(fr_positive); }
            chassis_frame(1);
            break;
        case 17: assert(!chassis_keep("2")); break;
        case 18: { char *stop[] = {"h60_move", "stop"}; assert(h60_move_command(2, stop)); break; }
        case 19: move_counter(c, 7); move9_slow(); break;
        case 20: TIM6->PSC = 0; move_counter(c, 128); break; /* simultaneous takeover */
        default: TIM6->DIER = TIM_DIER_UIE; break;
        }
        h60_test_move_tick(0);
        struct move_report result = h60_move_report();
        if (result.phase != MOVE_FAULT || result.reason != faults[mode])
        {
            test_write("MOVE/9 fault case="); test_write(ticket_text(mode));
            test_write(" reason="); test_write(ticket_text(result.reason)); test_write("\n");
        }
        chassis_fault(faults[mode]);
        assert(!(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
        assert(h60_move9_report().launch[fr] <= 2);
        if (mode == 19)
        {
            move_counter(c, 100); /* coast cannot rescue inadequate powered travel */
            for (int j = 0; j < 16; ++j) chassis_frame(1);
            chassis_fault(MOVE_STALL);
            assert(h60_move_report().off[fr] == 7 && h60_move_report().count[fr] == 107);
        }
    }
    /* A missing high sample or a missing final compare must prevent a
     * successful coast report, including at exactly the 120th pulse. */
    for (int mode = 0; mode < 3; ++mode)
    {
        move9_fire("0", "80", "0", "0", 6);
        for (unsigned slot = 0; slot < START_PULSES; ++slot)
        {
            if (slot && !(slot % 40)) chassis_frame(1);
            if (slot == 10) move_counter(c, 20);
            if (slot + 1 == START_PULSES && !mode) h60_test_move_tick(0);
            else assert(chassis_slot(fr_positive) == FRONT_FR);
        }
        if (mode == 1) TIM1->SR &= ~TIM_SR_CC1IF;
        if (mode == 2) RCC->APB1ENR &= ~RCC_APB1ENR_TIM6EN;
        if (mode != 2) move9_slow();
        h60_test_move_tick(0);
        chassis_fault(mode == 2 ? MOVE_TIMEOUT : MOVE_ROUTE);
        assert(h60_move_report().pulses == 120 && h60_move_report().confirmed == (mode == 2 ? 120u : 119u));
    }
    test_write("SIM MOVE/9: 8 powered reversals, 22 launch faults, last pad/compare/timebase loss, no coast rescue LOCKED\n");
}

static void move9_edge_during_pid(void)
{
    h60_test_move9_precommit = 0;
    move_counter(&turn_cases[DRIVE_FR], 128);
    assert(chassis_slot(forward) == (15 ^ FRONT_FR));
    assert(h60_move9_report().handoff[DRIVE_FR] == DRIVE_DUTY_STEP);
}

static void move9_stop_during_pid(void)
{
    h60_test_move9_precommit = 0;
    GPIOE->IDR = 0;
    h60_test_move_tick(1);
}

static void check_move9_preemption(void)
{
    int signs[4];
    move9_subset(15, 6, signs);
    for (int i = 0; i < 40; ++i) assert(chassis_slot(signs) == 15);
    h60_test_move9_precommit = move9_edge_during_pid;
    chassis_frame(1);
    struct move_report r = h60_move_report();
    assert(!h60_test_move9_precommit && r.phase == MOVE_RUN);
    assert(r.duty[DRIVE_FR] == 2 * DRIVE_DUTY_STEP && r.duty[DRIVE_FL] == START_DUTY);
    assert(h60_move9_report().launch[DRIVE_FR] == 40);
    h60_test_move9_precommit = move9_stop_during_pid;
    chassis_frame(1);
    chassis_fault(MOVE_ESTOP);
    assert(!h60_test_move9_precommit && h60_move_report().pulses == 41);
    move9_subset(15, 6, signs);
    h60_test_move9_precommit = move9_stop_during_pid;
    chassis_frame(1);
    chassis_fault(MOVE_ESTOP);
    assert(!h60_move_report().pulses && !(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
    test_write("SIM MOVE/9: IRQ inside PID, 25 to 50 permille after handoff, ESTOP defeats pending commit LOCKED\n");
}

static void check_move9_deadlines(void)
{
    /* Exercise every first-frame phase across the 32-bit tick wrap. Each
     * of the four wheels can independently veto the other three. */
    unsigned cases = 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        for (unsigned delay = 1; delay <= H60_SAMPLE_MS; ++delay)
            for (unsigned mode = 0; mode < 5; ++mode)
            {
                int signs[4];
                move9_subset(15, delay, signs);
                uint32_t start = turn_now - delay;
                for (unsigned elapsed = delay; elapsed <= MOVE_STALL_MS; ++elapsed)
                {
                    if (elapsed == delay + 1)
                        for (unsigned i = 0; i < 4; ++i)
                            if (i != w || mode == 4) move_counter(&turn_cases[i], 16);
                    if (elapsed == 199 && mode == 1) move_counter(&turn_cases[w], 7);
                    if (elapsed == 200 && mode == 2) move_counter(&turn_cases[w], 8);
                    if (elapsed != delay && !((elapsed-delay) % H60_SAMPLE_MS))
                    {
                        turn_now = start + elapsed - H60_SAMPLE_MS;
                        chassis_frame(1);
                    }
                    turn_now = start + elapsed;
                    if (elapsed == 100 && mode != 4) assert(chassis_keep("1"));
                    for (unsigned j = 0; j < MOVE_TICKS_MS && h60_move_running(); ++j)
                        chassis_slot(signs);
                    if (elapsed < 200) assert(h60_move_running());
                }
                if (mode == 2)
                {
                    assert(h60_move_running() && h60_move_report().along[w] == 8);
                    char *stop[] = {"h60_move", "stop"};
                    assert(h60_move_command(2, stop));
                    chassis_fault(MOVE_CANCEL);
                }
                else
                {
                    if (mode == 3) { ++turn_now; move_counter(&turn_cases[w], 8); h60_test_move_tick(0); }
                    chassis_fault(mode == 4 ? MOVE_LINK : MOVE_STALL);
                    struct move_report r = h60_move_report();
                    assert(r.elapsed == MOVE_STALL_MS && r.wheel == (mode == 4 ? DRIVE_WHEELS : w));
                    if (mode != 4) assert(r.off[w] == (mode == 1 ? 7 : 0));
                }
                for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
                    assert(h60_move9_report().launch[i] == START_PULSES);
                ++cases;
            }
    assert(cases == 200);
    test_write("SIM MOVE/9: 200 deadline cases, each wheel x 10 phases, 0/7/8 at 200ms, no late restart, LINK_LOST LOCKED\n");
}

static void check_move9_body(void)
{
    /* UART1 vectors, expected wheel order here is FL RL FR RR. */
    static const struct { char *x, *y, *turn; int wheel[4], launch; } cases[] = {
        {"80", "0", "0", {80,80,80,80}, 15}, {"-80", "0", "0", {-80,-80,-80,-80}, 0},
        {"0", "80", "0", {-80,80,80,-80}, 0}, {"0", "-80", "0", {80,-80,-80,80}, 0},
        {"0", "0", "80", {-80,-80,80,80}, 0}, {"0", "0", "-80", {80,80,-80,-80}, 0},
        {"40", "40", "0", {0,80,80,0}, 6}, {"40", "-40", "0", {80,0,0,80}, 9},
        {"79", "0", "0", {79,79,79,79}, 0}, {"60", "0", "20", {40,40,80,80}, 0}
    };
    for (unsigned k = 0; k < sizeof(cases)/sizeof(cases[0]); ++k)
    {
        chassis_boot();
        h60_test_move9_select();
        chassis_fire_body(cases[k].x, cases[k].y, cases[k].turn);
        struct link_plant p = {.timed_slots = 1};
        struct move_report r = h60_move_report();
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            int v = cases[k].wheel[w];
            p.sign[w] = (v > 0) - (v < 0);
            assert(r.target[w] == v);
            if (!cases[k].launch) assert(r.duty[w] * p.sign[w] <= DRIVE_DUTY_STEP);
        }
        for (unsigned n = 1; n < 100; ++n)
        {
            if (n == 10) assert(chassis_keep("1"));
            if (n == 20) { assert(chassis_keep("2")); move9_slow(); }
            if (n == 30) assert(chassis_keep("3"));
            live_slots(&p);
            chassis_frame(1);
            struct move_report next = h60_move_report();
            live_limits(&r, &next, &p);
            r = next;
        }
        live_result(&p);
        struct move9_report m = h60_move9_report();
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            assert(!!m.launch[w] == !!(cases[k].launch & (1 << w)));
    }
    /* Reverse coasting uses signed progress. +1 after a negative drive
     * is a retreat. Further negative motion establishes a new peak. */
    move9_fire("0", "-80", "0", "0", 5);
    const int reverse_fr[] = {[DRIVE_FR] = -1};
    for (unsigned j = 0; j < 40; ++j)
    {
        chassis_slot(reverse_fr);
        if (j == 20) move_counter(&turn_cases[DRIVE_FR], -20);
    }
    move9_slow();
    chassis_frame(1);
    h60_test_move_tick(0);
    assert(h60_move_report().phase == MOVE_DONE && h60_locked());
    move9_coast_edge(DRIVE_FR, -50);
    move9_coast_edge(DRIVE_FR, 8);
    assert(h60_move_report().phase == MOVE_DONE && h60_move9_report().retreat[DRIVE_FR] == 8);
    move9_coast_edge(DRIVE_FR, 1);
    chassis_fault(MOVE_REVERSE);
    assert(h60_move_report().count[DRIVE_FR] == -61 && h60_move9_report().rollback[DRIVE_FR] == 9);
    test_write("SIM MOVE/9: UART1 x/y/turn, 6 axes, two diagonals, +79, mixed, signed coast LOCKED\n");
}

static void check_move9_clock_edges(void)
{
    for (int mode = 0; mode < 4; ++mode)
    {
        move9_fire("0", "80", "0", "0", 6);
        for (unsigned j = 0; j < START_PULSES; ++j)
        {
            if (j && !(j % 40)) chassis_frame(1);
            if (j == 1) TIM6->CNT += mode % 2 ? 50 : -50;
            if (j == 2) TIM6->CNT = 500;
            assert(chassis_slot(fr_positive) == FRONT_FR);
        }
        assert(h60_move9_report().max_error_us == 50);
        TIM6->CNT = mode == 0 ? 29950 : mode == 1 ? 29999 : mode == 2 ? 29949 : 0;
        TIM6->SR = 0;
        TIM6->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
        chassis_slot(fr_positive);
        if (mode < 2)
        {
            assert(h60_move_running() && h60_move9_report().exit[DRIVE_FR] == MOVE9_TIME);
            char *stop[] = {"h60_move", "stop"};
            assert(h60_move_command(2, stop));
            chassis_fault(MOVE_CANCEL);
        }
        else chassis_fault(MOVE_TIMEOUT);
        assert(h60_move9_report().launch[DRIVE_FR] == START_PULSES);
    }
    /* Immediately after one forced slot, hand over a 25 permille
     * request. It earns a 200-tick pulse on the eighth normal slot. */
    for (unsigned cnt = 399; cnt <= 400; ++cnt)
    {
        move9_fire("0", "80", "0", "0", 6);
        assert(chassis_slot_at(fr_positive, 430) == FRONT_FR);
        move_counter(&turn_cases[DRIVE_FR], MOVE9_LAUNCH_COUNTS);
        for (int j = 0; j < 7; ++j) assert(!chassis_slot_at(fr_positive, cnt));
        assert(chassis_slot_at(fr_positive, cnt) == FRONT_FR);
        if (cnt == 399) chassis_fault(MOVE_ROUTE);
        else
        {
            assert(TIM1->CCR1 == 400 && h60_move_running());
            move9_slow();
            chassis_frame(1);
            h60_test_move_tick(0);
            assert(h60_locked() && h60_move_report().confirmed == 2);
        }
    }
    test_write("SIM MOVE/9: TIM6 +/-50us, terminal 29949/29950/29999 and stale zero, CNT 399/400, plant CNT 430..434 LOCKED\n");
}

/* Continue the observed FR start through the real regulator. Everything
 * after the 122nd count is a hypothesis, never a second hardware trace. */
static void check_move9_fr_handoff(void)
{
    enum { TRACK, FROZEN, BACK, LOST };
    const unsigned fr = DRIVE_FR;
    for (int mode = TRACK; mode <= LOST; ++mode)
    {
        replay_19770_prefix(1);
        assert(h60_move_running() && chassis.step[fr] == 66);
        struct link_plant p = {.timed_slots = 1};
        p.sign[fr] = 1;
        p.total[fr] = 122;
        p.pulses[fr] = START_PULSES;
        p.velocity[fr] = chassis.step[fr];
        int before_slow = 0;
        char seq[] = "1";
        for (unsigned ms = 36; ms < MOVE_MAX_MS + MOVE_COAST_MS; ms += H60_SAMPLE_MS)
        {
            struct move_report old = h60_move_report();
            if (mode != LOST && ms % 100 == 96 && h60_move_running())
            {
                assert(chassis_keep(seq));
                ++seq[0];
            }
            if (mode == TRACK && ms == 196)
            {
                before_slow = old.speed[fr];
                assert(before_slow > 0 && old.goal[fr] == MOVE_BREAKAWAY_SPEED);
                move9_slow();
            }
            if (mode == FROZEN) p.velocity[fr] = 0;
            if (mode == BACK)
            {
                /* Same positions as the coast contrast, still powered. */
                unsigned n = (ms - 36) / H60_SAMPLE_MS;
                if (ms == 86)
                {
                    move_counter(&turn_cases[fr], -1);
                    h60_test_move_tick(0);
                    break;
                }
                assert(n < sizeof(replay_19770_steps) / sizeof(int));
                p.velocity[fr] = replay_19770_steps[n];
            }
            live_slots(&p);
            chassis_frame(1);
            struct move_report r = h60_move_report();
            if (r.phase == MOVE_FAULT) break;
            live_limits(&old, &r, &p);
            if (r.settle == MOVE_STILL) break;
        }
        struct move_report r = h60_move_report();
        struct move9_report m = h60_move9_report();
        assert(m.exit[fr] == MOVE9_TIME && m.handoff_count[fr] == 122);
        assert(m.handoff[fr] > 0 && m.handoff[fr] < START_DUTY);
        assert(m.launch[fr] == START_PULSES && r.sent[fr] > START_PULSES);
        assert(!r.sent[DRIVE_FL] && !r.sent[DRIVE_RL] && !r.sent[DRIVE_RR]);
        assert(!m.rollback[fr] && h60_locked());
        if (mode == TRACK)
        {
            live_result(&p);
            assert(r.off[fr] > 122 && r.cruise_frames && r.elapsed <= 360);
            test_write("SIM MOVE/9: FR 19770 to PID, handoff="); test_write(ticket_text(m.handoff[fr]));
            test_write(" at_196ms="); test_write(ticket_text(before_slow));
            test_write(" off_ms="); test_write(ticket_text(r.elapsed));
            test_write(" off="); test_write(ticket_text(r.off[fr]));
            test_write(" still="); test_write(ticket_text(r.count[fr])); test_write(" LOCKED\n");
        }
        else if (mode == BACK)
        {
            chassis_fault(MOVE_REVERSE);
            assert(r.wheel == fr && r.elapsed == 86 && r.off[fr] == 310);
            assert(r.reverse_cause == DRIVE_GUARD_AFTER_FORWARD && r.reverse[fr] == 1);
        }
        else if (mode == FROZEN)
        {
            chassis_fault(MOVE_STALL);
            assert(r.wheel == fr && r.elapsed == 36 + MOVE_STALL_MS && r.off[fr] == 122);
        }
        else
        {
            chassis_fault(MOVE_LINK);
            assert(r.elapsed == MOVE_LEASE_MS && r.off[fr] > 122);
        }
    }
    test_write("SIM MOVE/9: FR 19770 powered -1 at 86ms REVERSE, frozen STALL 236ms, no keep LINK_LOST 200ms LOCKED\n");
}

/* Ticket 70246 saved aggregate counts, not all feedback frames. Two
 * synthetic continuations place the same 14 counts at opposite ends
 * of the run. Neither is claimed to have happened on the real wheel. */
static void check_move9_fr_70246(void)
{
    const unsigned fr = DRIVE_FR;
    enum { SLOTS = H60_SAMPLE_MS * MOVE_TICKS_MS, FRAMES = 35 };
    static uint16_t baseline[FRAMES * SLOTS];
    for (int late = 0; late <= 1; ++late)
    for (int trace = 0; trace <= 1; ++trace)
    {
        move_fire_profile("0", "80", "0", "0", 5, trace);
        assert(!h60_move10_rows() && !h60_move10_row(0));
        uint32_t start = turn_now - 5;
        unsigned pulses = 0, full_after = 0, first_full_ms = 0, area = 0;
        int peak = 0;
        for (unsigned frame = 5; frame < 355; frame += H60_SAMPLE_MS)
        {
            /* First nonzero at 8 ms, 37 at 35 ms. Peak 17 counts/10 ms.
             * Four cruise samples round to 1,1,1,0 or 0,1,1,1 mm/s. */
            int delta = frame == 5 ? 4 : frame == 15 ? 16 : frame == 25 ? 17 : 0;
            if (frame == (late ? 215u : 35u)) delta = 14;
            if (frame >= (late ? 165u : 155u) && frame <= (late ? 185u : 175u)) delta = 4;
            for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
            {
                unsigned ms = frame + j / MOVE_TICKS_MS;
                turn_now = start + ms;
                if (!(j % MOVE_TICKS_MS))
                {
                    if (ms == 90) assert(chassis_keep("1"));
                    if (ms == 171) assert(chassis_keep("2"));
                    if (ms == 200) move9_slow();
                    if (ms == 280) assert(chassis_keep("3"));
                }
                if (frame == 5 && j == 12) move_counter(&turn_cases[fr], 1);
                /* Include a synthetic 2 us deviation, as in the report. */
                if (frame == 5 && j == 2) TIM6->CNT += 2;
                if (frame == 5 && j == 3) TIM6->CNT -= 2;
                int active = chassis_slot(fr_positive);
                assert(h60_move_running() && (!active || active == FRONT_FR));
                unsigned slot = (frame - 5) * MOVE_TICKS_MS + j;
                assert(slot < FRAMES * SLOTS);
                if (trace) assert(baseline[slot] == TIM1->CCR1);
                else baseline[slot] = TIM1->CCR1;
                if (active)
                {
                    ++pulses;
                    if (frame >= 35)
                    {
                        area += 600 - TIM1->CCR1;
                        if (TIM1->CCR1 == 200)
                        {
                            if (!full_after) first_full_ms = ms;
                            ++full_after;
                        }
                    }
                }
            }
            move_counter(&turn_cases[fr], delta - (frame == 5));
            turn_now = start + frame;
            chassis_frame(1);
            struct move_report r = h60_move_report();
            if (r.speed[fr] > peak) peak = r.speed[fr];
        }
        h60_test_move_tick(0);
        assert(h60_locked() && h60_move_report().settle == MOVE_COAST);
        for (unsigned ms = 356; ms <= 625; ++ms)
        {
            turn_now = start + ms;
            if (ms == 461) move_counter(&turn_cases[fr], -1);
            h60_test_move_tick(0);
            if (ms % H60_SAMPLE_MS == 5)
            {
                turn_now -= H60_SAMPLE_MS;
                chassis_frame(1);
            }
        }
        struct move_report r = h60_move_report();
        struct move9_report m = h60_move9_report();
        assert(r.phase == MOVE_DONE && r.reason == MOVE_OK && r.settle == MOVE_STILL && h60_locked());
        assert(r.elapsed == 355 && r.sequence == 3 && r.first_forward_ms[fr] == 8);
        assert(m.delay_ms == 5 && m.last_us == 29750 && m.max_error_us == 2);
        assert(m.launch[fr] == 120 && m.exit[fr] == MOVE9_TIME);
        assert(m.handoff_count[fr] == 37 && m.handoff[fr] == 221);
        assert(r.off[fr] == 63 && r.count[fr] == 62 && r.along[fr] == 63 && !r.reverse[fr]);
        assert(m.retreat[fr] == 1 && m.rollback[fr] == 1 && m.first_back_ms[fr] == 461);
        assert(pulses == 1260 && r.sent[fr] == pulses && r.verified[fr] == pulses);
        assert(r.confirmed == pulses && r.pulses == pulses && r.peak_duty[fr] == 400);
        assert(!r.sent[DRIVE_FL] && !r.sent[DRIVE_RL] && !r.sent[DRIVE_RR]);
        assert(r.cruise_frames == 4 && r.cruise_sum[fr] == 3 && r.peak_rpm_x100[fr] == 83);
        if (trace)
        {
            unsigned n = h60_move10_rows();
            assert(n > FRAMES + 2 && n <= MOVE10_ROWS && !h60_move10_row(n));
            assert(!h60_move10_row(UINT32_MAX));
            const struct move10_row *first = h60_move10_row(0);
            assert(first && first->ms == 5 && first->sample_ms == 5 && first->raw == 65000);
            assert(!first->ticks && !first->sent && !first->verified && first->adc == bench_vin.raw);
            assert(first->stage == MOVE10_LAUNCH && first->goal == 5 && first->target == 80);
            assert(first->error == 5 && first->trim == 6 && first->request == 61);
            assert(first->limited == 25 && first->duty == 400 && !first->integral);
            unsigned ticks = 0, sent = 0, cruises = 0;
            for (unsigned i = 0; i <= FRAMES; ++i)
            {
                const struct move10_row *row = h60_move10_row(i);
                assert(row && row->ms == 5 + i * H60_SAMPLE_MS && row->sample_ms == row->ms);
                assert(row->ticks == ticks && row->sent == sent && row->verified <= row->sent);
                assert(row->sent - row->verified <= 1 && row->error == row->goal - row->speed);
                assert(row->raw == (uint16_t)(65000 + row->count));
                if (i) assert(row->step == row->count - h60_move10_row(i-1)->count);
                if (row->stage == MOVE10_CRUISE) ++cruises;
                if (i < FRAMES)
                    for (unsigned j = 0; j < SLOTS; ++j)
                    {
                        unsigned width = 600 - baseline[i*SLOTS+j];
                        ticks += width;
                        sent += !!width;
                    }
            }
            assert(cruises == 4 && sent == pulses && ticks == START_PULSES*START_DUTY + area);
            const struct move10_row *at35 = h60_move10_row(3), *at45 = h60_move10_row(4);
            assert(at35->count == 37 && at35->limited == 221 && at35->duty == 400);
            assert(at45->handoff_ms == 35 && at45->exit == MOVE9_TIME && at45->stage == MOVE10_PID);
            assert(at45->step == (late ? 0 : 14) && at45->ticks - at35->ticks == SLOTS * 221);
            const struct move10_row *off = h60_move10_row(FRAMES+1), *last = h60_move10_row(n-1);
            assert(off->stage == MOVE10_OFF && off->sent == off->verified && off->ticks == ticks);
            assert(off->ms == 355 && off->count == 63 && off->sample_ms == UINT16_MAX);
            assert(last->stage == MOVE10_COAST && last->settle == MOVE_STILL && last->count == 62);
            assert(!last->duty && last->ticks == ticks && last->verified == 1260);
        }
        else assert(!h60_move10_rows());
        test_write(trace ? "SIM MOVE/10: 70246 FR late=" : "SIM MOVE/9: 70246 FR late=");
        test_write(ticket_text(late));
        test_write(" full_after="); test_write(ticket_text(full_after));
        test_write(" first_full_ms="); test_write(ticket_text(first_full_ms));
        test_write(" post_ticks="); test_write(ticket_text(area));
        test_write(" peak_mm_s="); test_write(ticket_text(peak));
        test_write(" pulses=1260 off=63 still=62 DONE LOCKED\n");
        /* Negative control: both traces finish cleanly while failing
         * the same speed check required of the positive load model. */
        assert(peak == 4 && r.target[fr] == 80 && peak < r.target[fr]);
        assert(first_full_ms == 145 && full_after == 240 && area == (late ? 349480u : 349200u));
        assert(!r.speed[fr] && !r.duty[fr]);
    }
}

static void check_move10_pages(void)
{
    unsigned n = h60_move10_rows();
    assert(n && n < MOVE10_ROWS && !h60_move10_row(n));
    char *query[] = {"h60_status", "fr", "0"};
    assert(h60_move10_page(3, query) == 0);
    for (unsigned i = 0; i < n; i += MOVE10_PAGE)
    {
        query[2] = ticket_text(i);
        assert(h60_move10_page(3, query) == (int)i);
    }
    query[2] = ticket_text(n);
    assert(h60_move10_page(3, query) < 0);
    char *bad[] = {"", "-1", "01", "1x", "224", "9999999999999", 0};
    for (unsigned i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i)
    {
        query[2] = bad[i];
        assert(h60_move10_page(3, query) < 0);
    }
    query[2] = "0";
    assert(h60_move10_page(0, 0) < 0 && h60_move10_page(2, query) < 0);
    query[0] = "h60_move";
    assert(h60_move10_page(3, query) < 0);
    query[0] = "h60_status";
    query[1] = "FR";
    assert(h60_move10_page(3, query) < 0);
    assert(h60_move10_rows() == n && h60_locked());
}

/* Simulate a host reading only the two FR fields added to the normal ACK.
 * No new command, firmware throttle rule, or automatic renewal is implied. */
static void check_move10_visible(void)
{
    enum { NORMAL, WEAK, DROP, LONG_COAST };
    enum { KEEP_PERIOD = 80, FIRST_GATE = 2 * KEEP_PERIOD,
           MIN_COUNTS = DRIVE_COUNTS_PER_REV / 360, MAX_TRACK_SPEED = DRIVE_MAX_SPEED + 20,
           BRAKE_COUNTS = DRIVE_COUNTS_PER_REV / 4 - DRIVE_COUNTS_PER_REV / 48,
           BRAKE_BY_MS = MOVE_BRAKE_MS - KEEP_PERIOD / 2 };
    const unsigned fr = DRIVE_FR;
    static char *const seq[] = {"1","2","3","4","5","6","7","8","9","10","11","12","13","14"};
    for (int mode = NORMAL; mode <= LONG_COAST; ++mode)
    for (unsigned delay = mode == NORMAL ? 1 : H60_SAMPLE_MS; delay <= H60_SAMPLE_MS; ++delay)
    {
        struct link_plant p = {.timed_slots = 1};
        p.sign[fr] = 1;
        move_fire_profile("0", "80", "0", "0", delay, 1);
        unsigned renewals = 0, slow_ms = 0;
        int at_gate = 0, gate_count = 0;
        for (unsigned ms = delay; ms <= MOVE_MAX_MS + MOVE_COAST_MS + MOVE_FRAME_MS; ms += H60_SAMPLE_MS)
        {
            struct move_report old = h60_move_report();
            if (old.phase == MOVE_FAULT || old.settle == MOVE_STILL) break;
            assert(!h60_move10_rows());
            if (h60_move_running() && (ms - delay) % KEEP_PERIOD == 0 && ms > delay && mode != DROP)
            {
                assert(renewals < sizeof(seq)/sizeof(seq[0]) && chassis_keep(seq[renewals++]));
                struct move_report ack = h60_move_report();
                assert(ack.elapsed == ms);
                if (ms == FIRST_GATE + delay) { at_gate = ack.speed[fr]; gate_count = ack.count[fr]; }
                if (ack.phase == MOVE_RUN && ms >= FIRST_GATE + delay && mode != LONG_COAST)
                {
                    /* A weak response is a failed trial even if the eight-count
                     * stall guard passes. Never keep driving to make it visible. */
                    if (ack.count[fr] < MIN_COUNTS || ack.speed[fr] < DRIVE_MIN_SPEED ||
                        ack.speed[fr] > MAX_TRACK_SPEED)
                    {
                        char *stop[] = {"h60_move", "stop"};
                        assert(h60_move_command(2, stop));
                        break;
                    }
                    if (ack.count[fr] >= BRAKE_COUNTS || ms >= BRAKE_BY_MS)
                    {
                        slow_ms = ms;
                        move9_slow();
                    }
                }
            }
            if (mode == WEAK)
                p.velocity[fr] = ms == 10 ? 4 : ms == 20 ? 16 : ms == 30 ? 17 : ms == 40 ? 14 : 0;
            if (mode == LONG_COAST && old.phase == MOVE_DONE) p.velocity[fr] = 1;
            live_slots(&p);
            chassis_frame(1);
        }
        for (int i = 0; i < 18; ++i) chassis_frame(1);
        struct move_report r = h60_move_report();
        assert(!r.sent[DRIVE_FL] && !r.sent[DRIVE_RL] && !r.sent[DRIVE_RR]);
        assert(!r.count[DRIVE_FL] && !r.count[DRIVE_RL] && !r.count[DRIVE_RR]);
        assert(h60_locked() && r.peak_duty[fr] == DRIVE_MAX_DUTY);
        check_move10_pages();
        unsigned n = h60_move10_rows();
        const struct move10_row *last = h60_move10_row(n-1);
        assert(last->sent == r.sent[fr] && last->verified == r.verified[fr]);
        if (mode == NORMAL)
        {
            live_result(&p);
            int angle = drive_turn_units(r.count[fr], 36000);
            assert(angle >= 8000 && angle <= 10000 && slow_ms && slow_ms < MOVE_BRAKE_MS);
            assert(r.elapsed < MOVE_MAX_MS && last->stage == MOVE10_COAST && last->count == r.count[fr]);
            unsigned wraps = 0, stable = 0;
            for (unsigned i = 1; i < n; ++i)
            {
                const struct move10_row *a = h60_move10_row(i-1), *b = h60_move10_row(i);
                assert(b->ms >= a->ms && b->ticks >= a->ticks && b->sent >= a->sent);
                assert(b->verified >= a->verified && b->verified <= b->sent);
                assert(b->raw == (uint16_t)(65000 + b->count));
                if (b->raw < a->raw) ++wraps;
                if (b->stage == MOVE10_CRUISE && b->speed >= 77 && b->speed <= 83) ++stable;
                assert(b->duty >= 0 && b->duty <= DRIVE_MAX_DUTY);
            }
            assert(wraps == 1 && stable >= 40);
            /* Check against an independent slot-by-slot calculation. */
            assert(at_gate == 76 && gate_count == 2859 && slow_ms == 960 + delay);
            assert(last->ticks == 1072400 && r.sent[fr] == 4280 && r.count[fr] == 31696);
            if (delay != H60_SAMPLE_MS) continue;
            test_write("SIM MOVE/10: FR model phases=10 gate170_count="); test_write(ticket_text(gate_count));
            test_write(" speed="); test_write(ticket_text(at_gate));
            test_write(" slow_ms="); test_write(ticket_text(slow_ms));
            test_write(" off_ms="); test_write(ticket_text(r.elapsed));
            test_write(" pulses="); test_write(ticket_text(r.sent[fr]));
            test_write(" still="); test_write(ticket_text(r.count[fr]));
            test_write(" deg_x100="); test_write(ticket_text(angle));
            test_write(" rows="); test_write(ticket_text(n)); test_write(" LOCKED\n");
        }
        else
        {
            assert(last->stage == MOVE10_FAULT && !last->duty);
            if (mode == WEAK)
            {
                chassis_fault(MOVE_CANCEL);
                assert(r.elapsed == 170 && r.off[fr] == 51 && !at_gate && !slow_ms);
            }
            else if (mode == DROP)
            {
                chassis_fault(MOVE_LINK);
                assert(r.elapsed == MOVE_LEASE_MS && !renewals);
            }
            else
            {
                chassis_fault(MOVE_TIMEOUT);
                assert(n > 210 && last->ms >= r.elapsed + MOVE_COAST_MS && r.settle == MOVE_UNSTABLE);
                test_write("SIM MOVE/10: coast timeout rows="); test_write(ticket_text(n));
                test_write(" bounded, pages checked, WEAK cancel at 170, LOST at 200 LOCKED\n");
            }
        }
    }
}

static void check_move10_faults(void)
{
    const unsigned fr = DRIVE_FR;
    enum { LAST_CC, BAD_VIN, COAST_BACK, IRQ_STOP, WATCHDOG, OTHER_ONLY };
    for (int fault = LAST_CC; fault <= OTHER_ONLY; ++fault)
    {
        int all = fault == IRQ_STOP;
        move_fire_profile(all || fault == OTHER_ONLY ? "80" : "0", fault == OTHER_ONLY ? "0" : "80",
                          all ? "80" : "0", all ? "80" : "0", 6, 1);
        char *page[] = {"h60_status", "fr", "0"};
        assert(h60_move10_page(3, page) < 0 && !h60_move10_rows());
        if (fault == LAST_CC)
        {
            for (unsigned k = 0; k < START_PULSES; ++k)
            {
                if (k && !(k % 40)) chassis_frame(1);
                assert(chassis_slot(fr_positive) == FRONT_FR);
            }
            TIM1->SR &= ~TIM_SR_CC1IF;
            move9_slow();
            h60_test_move_tick(0);
            chassis_fault(MOVE_ROUTE);
        }
        else if (fault == BAD_VIN)
        {
            assert(chassis_slot(fr_positive) == FRONT_FR);
            unsigned raw = bench_vin.raw;
            bench_vin.raw = 0;
            chassis_frame(1);
            bench_vin.raw = raw;
            chassis_fault(MOVE_VIN);
        }
        else if (fault == COAST_BACK)
        {
            assert(chassis_slot(fr_positive) == FRONT_FR);
            move_counter(&turn_cases[fr], 30);
            move9_slow();
            h60_test_move_tick(0);
            assert(h60_locked() && !h60_move10_rows() && h60_move_report().phase == MOVE_DONE);
            move9_coast_edge(fr, -9);
            chassis_fault(MOVE_REVERSE);
            assert(h60_move9_report().retreat[fr] == 9);
        }
        else if (all)
        {
            for (int i = 0; i < 40; ++i) assert(chassis_slot(forward) == 15);
            h60_test_move9_precommit = move9_edge_during_pid;
            chassis_frame(1);
            h60_test_move9_precommit = move9_stop_during_pid;
            chassis_frame(1);
            chassis_fault(MOVE_ESTOP);
        }
        else
        {
            turn_now += MOVE_FRAME_MS;
            h60_test_move_tick(0);
            chassis_fault(MOVE_WATCHDOG);
        }
        if (h60_move_report().settle == MOVE_COAST) assert(!h60_move10_rows());
        for (int i = 0; i < 20; ++i) chassis_frame(1);
        if (fault == OTHER_ONLY)
        {
            assert(!h60_move10_rows() && !h60_move10_row(0));
            continue;
        }
        check_move10_pages();
        unsigned n = h60_move10_rows();
        const struct move10_row *last = h60_move10_row(n-1);
        assert(last->stage == MOVE10_FAULT && last->phase == MOVE_FAULT && !last->duty);
        assert(last->sample_ms == UINT16_MAX && last->ticks == last->sent * START_DUTY);
        if (fault == LAST_CC) assert(last->sent == 120 && last->verified == 119);
        if (fault == BAD_VIN) assert(!last->adc && h60_move10_row(0)->adc == bench_vin.raw);
        if (fault == COAST_BACK)
            assert(n == 3 && h60_move10_row(1)->stage == MOVE10_OFF && last->count == 21);
        if (all)
        {
            const struct move10_row *commit = h60_move10_row(1);
            assert(n == 3 && commit->count == 128 && commit->step == 0 && commit->raw == 65000);
            assert(commit->stage == MOVE10_PID && commit->exit == MOVE9_COUNTS);
            assert(commit->limited == 50 && commit->duty == 50 && commit->request == 123);
            assert(!commit->integral && commit->sent == 40 && commit->verified == 40);
        }
        unsigned frozen = last->ticks;
        int count = last->count;
        move_counter(&turn_cases[fr], 1);
        h60_test_move_tick(0);
        chassis_frame(1);
        assert(h60_move10_rows() == n && last->ticks == frozen && last->count == count && h60_locked());
    }
    test_write("SIM MOVE/10: 120/119 final CC, VIN, coast -9, handoff IRQ 123->50, ESTOP, watchdog, inactive FR frozen LOCKED\n");
}

/* QUAD has a single forward revolution, no selectable duty or wheel.
 * All masks below use enum drive_wheel, NOT the display order. */
static int quad_arm(void)
{
    char *a[] = {"h60_quad", "prepare", "FWD", "360", "BATTERY_ONLY"};
    return h60_quad_command(5, a);
}

static int quad_fire(void)
{
    char *a[] = {"h60_quad", "fire", ticket_text(h60_move_report().ticket), "FWD", "360"};
    return h60_quad_command(5, a);
}

static int quad_keep(unsigned seq)
{
    char number[12];
    char *p = number + sizeof(number) - 1;
    *p = 0;
    do { *--p = '0' + seq % 10; seq /= 10; } while (seq);
    char *a[] = {"h60_quad", "keep", ticket_text(h60_move_report().ticket), p};
    return h60_quad_command(4, a);
}

static void quad_boot(void)
{
    chassis_boot();
    assert(!quad_fire() && h60_locked());
    assert(quad_arm() && h60_locked() && h60_move_report().phase == MOVE_READY);
    assert(quad_fire() && h60_locked() && !h60_move_report().pulses);
    chassis_frame(1);
    assert(h60_move_running());
}

static struct quad_report quad_details(void)
{
    struct move_report base;
    struct quad_report q;
    h60_quad_snapshot(&base, &q);
    assert(base.phase == h60_move_report().phase);
    return q;
}

static void quad_expect_fault(enum move_reason reason)
{
    struct move_report r = h60_move_report();
    assert(r.phase == MOVE_FAULT && r.reason == reason && h60_locked());
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) assert(!r.duty[w]);
    assert(!quad_arm() && !quad_fire() && !quad_keep(1));
    assert(h60_locked() && h60_move_report().reason == reason);
}

static void check_quad_stall(void)
{
    /* Replay the four positions at the MOVE/7 shutdown as a synthetic
     * QUAD input. Both fronts must be reported even when FL faults first. */
    const int count[] = {[DRIVE_FL]=1, [DRIVE_FR]=0, [DRIVE_RL]=39, [DRIVE_RR]=91};
    quad_boot();
    for (unsigned ms = H60_SAMPLE_MS; ms < MOVE_STALL_MS; ms += H60_SAMPLE_MS)
    {
        if (ms == 100) assert(quad_keep(1));
        for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
        {
            if (ms == 150 && !j)
                for (unsigned w = 0; w < DRIVE_WHEELS; ++w) move_counter(&turn_cases[w], count[w]);
            assert(chassis_slot(0) == 15);
            assert(TIM1->CCR1 == 300 && TIM1->CCR3 == 300 && TIM9->CCR2 == 300 && TIM12->CCR2 == 300);
        }
        chassis_frame(1);
    }
    quad_expect_fault(MOVE_STALL);
    struct move_report r = h60_move_report();
    struct quad_report q = quad_details();
    assert(r.elapsed == MOVE_STALL_MS && r.wheel == DRIVE_FL);
    assert(q.stalled == ((1u<<DRIVE_FL) | (1u<<DRIVE_FR)) && !q.cut);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(r.off[w] == count[w] && r.count[w] == count[w]);
        assert(r.sent[w] == 760 && r.verified[w] == 759 && q.high[w] == 760);
    }
    for (unsigned i = 0; i < MOVE_STILL_MS / H60_SAMPLE_MS; ++i) chassis_frame(1);
    assert(h60_move_report().settle == MOVE_STILL);
    quad_expect_fault(MOVE_STALL);
    test_write("SIM QUAD/1: FL=1 FR=0 RL=39 RR=91 both fronts STALL 200ms 760/759/760 LOCKED\n");
}

/* Independent loads. Velocity comes from actual CCR area. No load knows
 * the requested angle or cutoff. Constant delays are simulation inputs. */
static void quad_plant(unsigned variant)
{
    enum { SLOTS = H60_SAMPLE_MS * MOVE_TICKS_MS };
    static const int gain[DRIVE_WHEELS] = {
        [DRIVE_FL] = 862, [DRIVE_FR] = 485, [DRIVE_RL] = 631, [DRIVE_RR] = 730
    };
    int velocity[4] = {0}, total[4] = {0};
    unsigned sent[4] = {0}, coast_frames[4] = {0};
    unsigned prior = QUAD_ALL, tapered = 0, only_front = 0, seq = 0;
    quad_boot();
    for (unsigned n = 1; n <= (QUAD_LIMIT_MS + MOVE_COAST_MS) / H60_SAMPLE_MS; ++n)
    {
        if (!(n % 10) && h60_move_running()) assert(quad_keep(++seq));
        uint32_t frame = turn_now;
        unsigned area[4] = {0};
        for (unsigned j = 0; j < SLOTS; ++j)
        {
            turn_now = frame + j / MOVE_TICKS_MS;
            unsigned mask = 0;
            if (h60_move_running()) mask = chassis_slot_at(0, 430 + j % 5);
            else h60_test_move_tick(0);
            if (n == 1 && j == 0) assert(mask == QUAD_ALL);
            assert(!(mask & ~prior)); /* absolutely no PWM after an individual stop */
            prior = mask;
            if (!!(mask & (1u << DRIVE_FL)) != !!(mask & (1u << DRIVE_FR)))
                only_front |= mask & ((1u << DRIVE_FL) | (1u << DRIVE_FR));
            unsigned ccr[] = {[DRIVE_FL]=TIM1->CCR3, [DRIVE_FR]=TIM1->CCR1,
                              [DRIVE_RL]=TIM12->CCR2, [DRIVE_RR]=TIM9->CCR2};
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                if (mask & (1u << w))
                {
                    unsigned width = 700 - ccr[w];
                    assert(width >= 300 && width <= 400);
                    if (width < 400) tapered |= 1u << w;
                    area[w] += width;
                    ++sent[w];
                }
                int d = velocity[w] / SLOTS + (j < (unsigned)velocity[w] % SLOTS);
                move_counter(&turn_cases[w], d);
                total[w] += d;
            }
        }
        turn_now = frame;
        chassis_frame(1);
        struct move_report r = h60_move_report();
        struct quad_report q = quad_details();
        assert(!h60_move_running() || !h60_quad_row(0));
        assert(r.phase != MOVE_FAULT && !q.stalled && !q.outside);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            assert(r.sent[w] == sent[w] && r.count[w] == total[w]);
            if (q.cut & (1u << w))
            {
                assert(!r.duty[w] && q.off_ms[w] && r.off[w] <= r.count[w]);
                assert(q.high[w] == sent[w] && r.verified[w] == sent[w]);
            }
            if (area[w])
            {
                unsigned model = variant == 1 && (w == DRIVE_FL || w == DRIVE_FR) ?
                                 (w == DRIVE_FL ? DRIVE_FR : DRIVE_FL) : w;
                int demand = gain[model] * (int)(area[w] / SLOTS) / 400;
                velocity[w] += (demand - velocity[w]) / 4;
            }
            else
            {
                /* The two front coast constants differ; rear loads deliberately vary. */
                int tau = w == DRIVE_FR ? 7 : w == DRIVE_FL ? 13 : w == DRIVE_RR ? 12 : 14;
                velocity[w] = velocity[w] * (tau - 1) / tau;
                ++coast_frames[w];
            }
        }
        if (r.settle == MOVE_STILL) break;
    }
    struct move_report r = h60_move_report();
    struct quad_report q = quad_details();
    assert(!prior && tapered == QUAD_ALL && r.phase == MOVE_DONE && r.reason == MOVE_OK);
    assert(q.gaps + 1 == r.pulses && q.min_us == 250 && q.max_us == 250);
    assert(!q.bad_clock && !(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
    assert(r.settle == MOVE_STILL && h60_locked() && q.cut == QUAD_ALL);
    assert(only_front == (1u << (variant == 1 ? DRIVE_FL : DRIVE_FR)));
    assert(q.rows == MOVE_STALL_MS / H60_SAMPLE_MS && !h60_quad_row(q.rows));
    assert(h60_quad_row(0) && !h60_quad_row(0)->duty[DRIVE_FL] && h60_quad_row(1)->duty[DRIVE_FR] == 400);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        assert(coast_frames[w] > 0 && r.off[w] > 65536 && r.first_forward_ms[w]);
        assert(r.count[w] >= QUAD_TARGET - (int)H60_TURN_TOLERANCE &&
               r.count[w] <= QUAD_TARGET + (int)H60_TURN_TOLERANCE);
        assert(r.count[w] == total[w] && r.peak_duty[w] == 400);
        assert(r.sent[w] && r.sent[w] == r.verified[w] && r.sent[w] == q.high[w]);
        assert(r.target[w] == QUAD_TARGET && !r.duty[w] && !r.speed[w]);
        test_write("SIM QUAD/1 load="); test_write(ticket_text(variant));
        test_write(" "); test_write(turn_cases[w].name);
        test_write(" off_ms="); test_write(ticket_text(q.off_ms[w]));
        test_write(" off="); test_write(ticket_text(r.off[w]));
        test_write(" count="); test_write(ticket_text(r.count[w]));
        test_write(" deg_x100="); test_write(ticket_text(drive_turn_units(r.count[w], 36000)));
        test_write(" verified="); test_write(ticket_text(r.verified[w])); test_write(" STILL LOCKED\n");
    }
    assert(!quad_arm() && !quad_fire() && !quad_keep(seq + 1) && h60_locked());
    move_counter(&turn_cases[DRIVE_FR], 20);
    chassis_frame(1);
    assert(h60_move_report().count[DRIVE_FR] == total[DRIVE_FR]);
}

static void quad_stop(void)
{
    char *stop[] = {"h60_quad", "stop"};
    assert(h60_quad_command(2, stop));
    assert(h60_locked());
}

/* Change the interval between software requests without advancing the RTOS
 * clock. A complete but late OPM can still have valid CC and pad flags. */
static void check_quad_timing(void)
{
    const unsigned gap[] = {199, 200, 250, 300, 301, 500};
    for (unsigned i = 0; i < sizeof(gap) / sizeof(*gap); ++i)
    {
        quad_boot();
        assert(chassis_slot(0) == QUAD_ALL);
        assert(TIM6->PSC == 83 && TIM6->ARR == UINT16_MAX && TIM6->CNT == 250);
        assert(quad_details().gaps == 0);
        TIM6->CNT = gap[i];
        if (gap[i] < 200 || gap[i] > 300)
        {
            assert(!chassis_slot(0));
            quad_expect_fault(MOVE_TIMING);
            assert(h60_move_report().pulses == 1);
            assert(h60_move_report().confirmed == 1);
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                assert(h60_move_report().sent[w] == 1);
        }
        else
        {
            assert(chassis_slot(0) == QUAD_ALL);
            assert(TIM6->CNT == 250);
            quad_stop();
        }
        struct quad_report q = quad_details();
        assert(q.gaps == 1 && q.min_us == gap[i] && q.max_us == gap[i]);
        assert(!q.bad_clock && q.max_after == 1);
        assert(!(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
    }
    for (unsigned mode = 0; mode < 7; ++mode)
    {
        quad_boot();
        assert(chassis_slot(0) == QUAD_ALL);
        switch (mode)
        {
        case 0: TIM6->PSC = 0; break;
        case 1: TIM6->ARR = 249; break;
        case 2: TIM6->SR = TIM_SR_UIF; break;
        case 3: TIM6->DIER = TIM_DIER_UIE; break;
        case 4: TIM6->CR1 &= ~TIM_CR1_CEN; break;
        case 5: RCC->APB1ENR &= ~RCC_APB1ENR_TIM6EN; break;
        default: TIM6->CR1 &= ~TIM_CR1_OPM; break;
        }
        assert(!chassis_slot(0));
        quad_expect_fault(MOVE_TIMING);
        assert(quad_details().bad_clock && !quad_details().gaps);
        assert(!(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
    }
    quad_boot();
    assert(chassis_slot(0) == QUAD_ALL);
    for (unsigned i = 1; i < 500; ++i)
    {
        TIM6->CNT = i == 33 ? 297 : i == 407 ? 207 : 250;
        assert(chassis_slot(0) == QUAD_ALL);
        if (!(i % 40)) chassis_frame(1);
    }
    quad_stop();
    struct quad_report q = quad_details();
    assert(q.gaps == 499 && q.min_us == 207 && q.max_us == 297 && q.max_after == 33);
    assert(!q.bad_clock && !(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
    test_write("SIM QUAD/1: TIM6 gap 200..300us accepted, 199/301/500 rejected before pulse 2, 7 clock faults LOCKED\n");
}

/* Same four early counts as a possible TURN/10 FR failure, with the other
 * wheels responding. Sweep the delay to the first 10 ms control frame.
 * Positions at cutoff and after settling must remain distinguishable. */
static void check_quad_weak_fr(void)
{
    for (unsigned delay = 1; delay <= H60_SAMPLE_MS; ++delay)
    {
        chassis_boot();
        assert(quad_arm());
        uint32_t frame = turn_now;
        turn_now += H60_SAMPLE_MS - delay;
        uint32_t fired = turn_now;
        assert(quad_fire());
        for (unsigned ms = delay; ms < MOVE_STALL_MS; ++ms)
        {
            turn_now = fired + ms;
            if ((ms - delay) % H60_SAMPLE_MS == 0)
            {
                turn_now = frame;
                chassis_frame(1);
                frame = turn_now;
                assert(turn_now == fired + ms);
            }
            if (ms == 100) assert(quad_keep(1));
            if (ms == 16 || ms == 46 || ms == 86 || ms == 146)
                move_counter(&turn_cases[DRIVE_FR], 1);
            for (unsigned slot = 0; slot < MOVE_TICKS_MS; ++slot)
            {
                assert(chassis_slot(0) == QUAD_ALL);
                for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                    if (w != DRIVE_FR) move_counter(&turn_cases[w], 1);
            }
        }
        turn_now = fired + MOVE_STALL_MS;
        h60_test_move_tick(0);
        quad_expect_fault(MOVE_STALL);
        unsigned pulses = (MOVE_STALL_MS - delay) * MOVE_TICKS_MS;
        struct move_report r = h60_move_report();
        struct quad_report q = quad_details();
        assert(r.wheel == DRIVE_FR && r.elapsed == MOVE_STALL_MS && r.first_forward_ms[DRIVE_FR] == 16);
        assert(!q.cut && q.stalled == (1u << DRIVE_FR) && !q.pin_fault && !q.bad_clock);
        assert(q.gaps + 1 == pulses && q.min_us == 250 && q.max_us == 250);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            assert(r.sent[w] == pulses && r.verified[w] + 1 == pulses && q.high[w] == pulses);
            assert(r.off[w] == (w == DRIVE_FR ? 4 : (int)pulses));
        }
        move_counter(&turn_cases[DRIVE_FR], -1);
        turn_now = frame;
        for (unsigned n = 0; n <= MOVE_STILL_MS / H60_SAMPLE_MS; ++n) chassis_frame(1);
        r = h60_move_report();
        assert(r.settle == MOVE_STILL && r.off[DRIVE_FR] == 4 && r.count[DRIVE_FR] == 3);
        assert(r.pulses == pulses && !(RCC->APB1ENR & RCC_APB1ENR_TIM6EN));
        quad_expect_fault(MOVE_STALL);
    }
    test_write("SIM QUAD/1: FR +4 then +3, peers moving, first frame 1..10ms, STALL mask=4 at 200ms LOCKED\n");
}

static void check_quad_interlocks(void)
{
    chassis_boot();
    char *bad[] = {"h60_quad", "prepare", "REV", "360", "BATTERY_ONLY"};
    assert(!h60_quad_command(5, bad));
    bad[2] = "FWD";
    bad[3] = "180";
    assert(!h60_quad_command(5, bad));
    bad[3] = "360";
    bad[4] = "USB";
    assert(!h60_quad_command(5, bad) && !h60_quad_command(4, bad));
    bad[4] = "BATTERY_ONLY";
    bad[0] = "h60_turn";
    assert(!h60_quad_command(5, bad) && h60_locked());
    GPIOB->IDR = 3;
    assert(!quad_arm() && h60_locked());
    GPIOB->IDR = 2;
    assert(quad_arm());
    char *wrong[] = {"h60_quad", "fire", "0", "FWD", "360"};
    assert(!h60_quad_command(5, wrong));
    quad_expect_fault(MOVE_COMMAND);
    chassis_boot();
    assert(quad_arm());
    move_counter(&turn_cases[DRIVE_FR], 1);
    assert(!quad_fire());
    quad_expect_fault(MOVE_COMMAND);
    chassis_boot();
    assert(quad_arm());
    for (unsigned n = 0; n < MOVE_READY_MS / H60_SAMPLE_MS; ++n) chassis_frame(1);
    quad_expect_fault(MOVE_TIMEOUT);
    quad_boot();
    assert(!quad_fire());
    quad_expect_fault(MOVE_COMMAND);
    quad_boot();
    assert(!quad_keep(1)); /* too early */
    quad_expect_fault(MOVE_COMMAND);
    quad_boot();
    for (unsigned ms = 10; ms < 50; ms += 10) chassis_frame(1);
    assert(quad_keep(1) && !quad_keep(1));
    quad_expect_fault(MOVE_COMMAND);
    quad_boot();
    for (unsigned ms = 10; ms < MOVE_LEASE_MS; ms += 10) chassis_frame(1);
    quad_expect_fault(MOVE_LINK);
    quad_boot();
    for (unsigned ms = 10; ms < QUAD_LIMIT_MS; ms += 10)
    {
        if (!(ms % 100)) assert(quad_keep(ms / 100));
        assert(chassis_slot(0) == 15);
        for (unsigned w = 0; w < 4; ++w) move_counter(&turn_cases[w], MOVE_PROGRESS);
        chassis_frame(1);
    }
    quad_expect_fault(MOVE_TIMEOUT);
    assert(h60_move_report().elapsed == QUAD_LIMIT_MS);

    static const enum move_reason expected[] = {
        MOVE_ESTOP, MOVE_SWITCH, MOVE_VIN, MOVE_IMU, MOVE_ROUTE, MOVE_ROUTE,
        MOVE_WATCHDOG, MOVE_CANCEL, MOVE_SAMPLE, MOVE_SPEED, MOVE_ROUTE, MOVE_VIN
    };
    for (unsigned n = 0; n < sizeof(expected)/sizeof(expected[0]); ++n)
    {
        quad_boot();
        assert(chassis_slot(0) == 15 && !h60_quad_row(0));
        switch (n)
        {
        case 0: GPIOE->IDR = 0; h60_test_move_tick(1); break;
        case 1: GPIOB->IDR = 3; h60_test_move_tick(0); break;
        case 2: bench_vin.raw = 0; chassis_frame(1); bench_vin.raw = 1354; break;
        case 3: chassis_frame(0); break;
        case 4: TIM1->BDTR = 0; h60_test_move_tick(0); break;
        case 5: TIM12->SR &= ~TIM_SR_CC2IF; h60_test_move_tick(0); break;
        case 6:
            for (unsigned j = 0; j < MOVE_FRAME_MS * MOVE_TICKS_MS; ++j) chassis_slot(0);
            break;
        case 7: quad_stop(); break;
        case 8: ++move_sample; chassis_frame(1); break;
        case 9:
            for (int j = 0; j < 10; ++j)
            {
                move_counter(&turn_cases[DRIVE_RL], 100);
                assert(chassis_slot(0) == 15);
            }
            chassis_frame(1);
            break;
        case 10: chassis_slot_at(0, 299); break;
        case 11: bench_vin.mv = 13000; chassis_frame(1); bench_vin.mv = 12002; break;
        }
        quad_expect_fault(expected[n]);
        quad_stop();
        quad_expect_fault(expected[n]);
        if (n == 2) assert(h60_quad_row(1) && !h60_quad_row(1)->adc);
    }
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        quad_boot();
        assert(chassis_slot(0) == 15);
        move_counter(&turn_cases[w], -1);
        h60_test_move_tick(0);
        quad_expect_fault(MOVE_REVERSE);
        assert(h60_move_report().wheel == w && h60_move_report().off[w] == -1);
        quad_boot();
        assert(chassis_slot(0) == 15);
        move_counter(&turn_cases[w], MOVE_SLOT_LIMIT + 1);
        h60_test_move_tick(0);
        quad_expect_fault(MOVE_STEP);
        assert(h60_move_report().wheel == w);
        quad_boot();
        assert(chassis_slot(0) == 15);
        for (unsigned i = 0; i < 4; ++i)
            move_counter(&turn_cases[i], MOVE_PROGRESS - (i == w));
        for (unsigned ms = 10; ms < MOVE_STALL_MS; ms += 10)
        {
            if (ms == 100) assert(quad_keep(1));
            chassis_frame(1);
        }
        quad_expect_fault(MOVE_STALL);
        assert(quad_details().stalled == (1u << w));
    }
    test_write("SIM QUAD/1: one-shot ticket, keep, power, IMU, watchdog, ESTOP, GPIO, CC, speed, deadlines, 4 x reverse/step/stall LOCKED\n");
}

/* Drive FL at 640 counts/frame. The real 16-bit counters cross zero.
 * At frame 179 the next slot must cut FL after its final verified pulse.
 * The remaining three inputs still need power. */
static void quad_at_cut(void)
{
    quad_boot();
    for (unsigned frame = 1; frame <= 179; ++frame)
    {
        if (frame % 10 == 0) assert(quad_keep(frame / 10));
        for (unsigned j = 0; j < H60_SAMPLE_MS * MOVE_TICKS_MS; ++j)
        {
            assert(chassis_slot(0) == QUAD_ALL);
            for (unsigned w = 0; w < 4; ++w)
                move_counter(&turn_cases[w], w == DRIVE_FL ? 16 : 8);
        }
        chassis_frame(1);
    }
    assert(h60_move_report().count[DRIVE_FL] == 114560 && quad_details().lead[DRIVE_FL] == 8320);
    assert(!quad_details().cut);
}

static void check_quad_cut(void)
{
    const struct turn_fixture *fl = &turn_cases[DRIVE_FL];
    quad_at_cut();
    TIM1->SR &= ~TIM_SR_CC3IF;
    h60_test_move_tick(0);
    quad_expect_fault(MOVE_ROUTE);
    assert(!quad_details().cut);
    quad_at_cut();
    assert(chassis_slot(0) == (QUAD_ALL ^ (1u << DRIVE_FL)));
    assert(TIM1->CCER == TIM_CCER_CC1E && ((GPIOE->MODER >> 26) & 3u) == 1);
    assert(quad_details().cut == (1u << DRIVE_FL));
    for (unsigned n = 0; n < 2; ++n)
    {
        move_counter(fl, -64);
        assert(chassis_slot(0) == 14);
        move_counter(fl, 64);
        assert(chassis_slot(0) == 14);
    }
    move_counter(fl, -1);
    h60_test_move_tick(0);
    quad_expect_fault(MOVE_REVERSE);
    assert(quad_details().rollback[DRIVE_FL] == 129 && quad_details().retreat[DRIVE_FL] == 64);
    assert(h60_move_report().off[DRIVE_FL] == 114560 && h60_move_report().count[DRIVE_FL] == 114559);
    quad_at_cut();
    assert(chassis_slot(0) == 14);
    move_counter(fl, -65);
    h60_test_move_tick(0);
    quad_expect_fault(MOVE_REVERSE);
    quad_at_cut();
    assert(chassis_slot(0) == 14);
    assert(quad_keep(18));
    for (unsigned n = 0; n < MOVE_STILL_MS / H60_SAMPLE_MS; ++n) chassis_frame(1);
    quad_expect_fault(MOVE_RANGE);
    assert(quad_details().outside == (1u << DRIVE_FL));
    test_write("SIM QUAD/1: last FL CC missing, shared TIM1 FR only, 65 retreat, 129 rollback, short coast LOCKED\n");
}

static void check_quad_pads(void)
{
    for (unsigned lost = 0; lost < DRIVE_WHEELS; ++lost)
    {
        quad_boot();
        h60_test_move_tick(0);
        TIM1->CNT = TIM9->CNT = TIM12->CNT = 500;
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            const struct turn_fixture *c = &turn_cases[w];
            if (w != lost) c->port->IDR |= 1u << fixture_pin(c, w == DRIVE_RL || w == DRIVE_RR);
        }
        h60_test_move_tick(1);
        GPIOE->IDR = 1;
        GPIOB->IDR = 2;
        quad_expect_fault(MOVE_ROUTE);
        struct quad_report q = quad_details();
        assert(q.pin_fault == (1u << lost));
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            assert(q.high[w] == (w != lost));
    }
    test_write("SIM QUAD/1: four individual missing high levels, other three observations retained LOCKED\n");
}

/* Program a synthetic coast after a shared launch. No external state or
 * commanded motion is used. Include the exact +/-2% acceptance boundary. */
static void check_quad_tolerance(void)
{
    const int err[] = {0, (int)H60_TURN_TOLERANCE, -(int)H60_TURN_TOLERANCE,
                      (int)H60_TURN_TOLERANCE + 1, -(int)H60_TURN_TOLERANCE - 1};
    for (unsigned k = 0; k < sizeof(err)/sizeof(err[0]); ++k)
    {
        quad_boot();
        unsigned last = QUAD_ALL;
        for (unsigned n = 1; n < 250 && h60_move_running(); ++n)
        {
            if (n % 10 == 0) assert(quad_keep(n / 10));
            for (unsigned j = 0; j < 40 && h60_move_running(); ++j)
            {
                unsigned mask = chassis_slot(0);
                if (mask == 0) break;
                assert(!(mask & ~last));
                last = mask;
                for (unsigned w = 0; w < 4; ++w)
                    if (mask & (1u << w)) move_counter(&turn_cases[w], 16);
            }
            if (h60_move_running()) chassis_frame(1);
        }
        struct move_report r = h60_move_report();
        assert(r.phase == MOVE_DONE && r.settle == MOVE_COAST && h60_locked());
        assert(quad_details().cut == QUAD_ALL && !quad_fire());
        int left[DRIVE_WHEELS];
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            left[w] = QUAD_TARGET + (w == DRIVE_FR ? err[k] : 0) - r.off[w];
        for (unsigned n = 0; n < 42; ++n)
        {
            for (unsigned j = 0; j < 40; ++j)
            {
                for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                {
                    /* FL and the two rears coast first. Their 150 ms
                     * stillness must not arrive until they reach target. */
                    int d = left[w] > 20 ? 20 : left[w];
                    if (d > 0) { move_counter(&turn_cases[w], d); left[w] -= d; }
                }
                h60_test_move_tick(0);
            }
            chassis_frame(1);
        }
        r = h60_move_report();
        assert(r.count[DRIVE_FR] == QUAD_TARGET + err[k] && r.settle == MOVE_STILL);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            if (w != DRIVE_FR) assert(r.count[w] == QUAD_TARGET);
        if (k < 3) assert(r.phase == MOVE_DONE && !quad_details().outside && h60_locked());
        else
        {
            quad_expect_fault(MOVE_RANGE);
            assert(quad_details().outside == (1u << DRIVE_FR));
        }
    }
    test_write("SIM QUAD/1: four exact 122880, FR error +/-2457 accepted, +/-2458 rejected LOCKED\n");
}

static void check_move_board(void)
{
    chassis_start("60", "0", "0");
    GPIOE->IDR = 0;
    h60_test_move_tick(0);
    chassis_fault(MOVE_ESTOP);
    chassis_start("60", "0", "0");
    GPIOB->IDR = 3;
    h60_test_move_tick(1);
    chassis_fault(MOVE_SWITCH);
    chassis_start("60", "0", "0");
    chassis_frame(0);
    chassis_fault(MOVE_IMU);
    chassis_start("60", "0", "0");
    turn_now += MOVE_LEASE_MS;
    h60_test_move_tick(0);
    assert(h60_locked() && h60_move_report().phase == MOVE_FAULT);
}

static void check_turn(void)
{
    turn_boot();
    char *bad[] = {"h60_turn", "prepare", "ALL", "BATTERY_ONLY"};
    assert(!h60_turn_command(4, bad) && !turn_go());
    assert(turn_arm() && h60_locked() && turn_go());
    h60_test_turn_coast_disable(1);
    assert(H60_TURN_START_PERMILLE == 400u && H60_TURN_MAX_PERMILLE == 400u);
    assert(H60_TURN_MIN_PERMILLE == 300u && H60_TURN_BRAKE_MARGIN == 30720u);
    assert(H60_TURN_STALL_MS == 200u && H60_TURN_TIMEOUT_MS == 30000u);
    unsigned duty = H60_TURN_START_PERMILLE;
    /* Start near wrap, pass zero twice, slow down, cut power, then coast. */
    for (unsigned i = 0; i < 120; ++i)
    {
        if (i == 2) ++TIM3->CNT;
        if (i == 65) TIM5->CNT = UINT16_MAX;
        for (unsigned j = 0; j < 40; ++j) turn_slot();
        assert(h60_turn_phase() == TURN_RUNNING);
        turn_frame(1024);
        struct h60_turn_report r = h60_turn_report();
        assert(r.progress == 1024 * (int)(i + 1) && r.duty_permille <= duty);
        duty = r.duty_permille;
        if (r.phase == TURN_SETTLING) break;
        assert(duty >= 300u && duty <= 400u);
        if (r.progress <= 92160) assert(duty == 400u);
        if (r.progress == 93184) assert(duty == 396u);
        if (r.progress == 107520) assert(duty == 350u);
    }
    assert(h60_locked() && h60_turn_phase() == TURN_SETTLING);
    int coast = (int)(122880 - h60_turn_report().progress);
    assert(coast >= 0 && coast <= 1024);
    ++TIM4->CNT;
    turn_frame(coast + 35);
    for (unsigned n = 1; n < H60_TURN_SETTLE_SAMPLES; ++n) turn_frame(0);
    assert(h60_turn_phase() == TURN_SETTLING);
    turn_frame(0);
    struct h60_turn_report r = h60_turn_report();
    assert(r.result == TURN_DONE_RESULT && r.progress == 122915 && r.error == 35);
    assert(r.other[DRIVE_MB].offset == 1 && r.other[DRIVE_MC].offset == -1 &&
           r.other[DRIVE_MD].travel == 1);
    assert(r.starts && r.pin_high == r.starts && r.confirmed == r.starts);
    assert(h60_locked() && !turn_arm() && !turn_go());
    assert(h60_turn_report().result == TURN_DONE_RESULT);
}

/* Characterise the 200 ms progress check. Inject before the control
 * frame at the specified tick. Log late acceptances without requiring
 * future firmware to grant the same grace period. Stop each passing
 * case immediately, before simulating a further pulse. */
static void check_fr_progress_window(void)
{
    static const struct { unsigned ms, count, prior; } trials[] = {
        {199, 7, 0}, {199, 8, 0}, {200, 8, 0}, {201, 8, 0},
        {206, 8, 0}, {207, 8, 0}, {201, 1, 7}
    };
    enum { CASES = sizeof(trials) / sizeof(trials[0]) };
    const int signs[DRIVE_WHEELS] = {[DRIVE_FR] = 1};
    unsigned accepted[CASES] = {0};
    assert(MOVE_STALL_MS == 200 && MOVE_PROGRESS == 8 && H60_SAMPLE_MS == 10);
    for (unsigned delay = 1; delay <= H60_SAMPLE_MS; ++delay)
    for (unsigned k = 0; k < CASES; ++k)
    {
        chassis_boot();
        char *prep[] = {"h60_move","prepare4","0","80","0","0","BATTERY_ONLY"};
        assert(h60_move_command(7, prep));
        char *fire[] = {"h60_move","fire4",ticket_text(h60_move_report().ticket),"0","80","0","0"};
        turn_now += H60_SAMPLE_MS - delay;
        uint32_t start = turn_now;
        assert(h60_move_command(7, fire));
        unsigned due = MOVE_STALL_MS + delay % H60_SAMPLE_MS;
        for (unsigned ms = 0; ms <= due; ++ms)
        {
            turn_now = start + ms;
            if (ms == 199 && trials[k].prior)
                move_counter(&turn_cases[DRIVE_FR], trials[k].prior);
            if (ms == trials[k].ms)
                move_counter(&turn_cases[DRIVE_FR], trials[k].count);
            if (ms >= delay && (ms - delay) % H60_SAMPLE_MS == 0)
            {
                turn_now -= H60_SAMPLE_MS;
                chassis_frame(1);
            }
            if (!h60_move_running() || ms == due) break;
            if (ms == 89) assert(chassis_keep("1"));
            if (ms == 180) assert(chassis_keep("2"));
            for (unsigned j = 0; j < MOVE_TICKS_MS && h60_move_running(); ++j)
            {
                if (ms < delay) { h60_test_move_tick(0); h60_test_move_tick(1); }
                else chassis_slot(signs);
            }
        }
        struct move_report r = h60_move_report();
        assert(r.elapsed >= MOVE_STALL_MS && r.elapsed <= due && !r.reverse[DRIVE_FR]);
        if (h60_move_running())
        {
            assert(r.along[DRIVE_FR] == MOVE_PROGRESS && trials[k].ms <= due);
            ++accepted[k];
            char *stop[] = {"h60_move","stop"};
            assert(h60_move_command(2, stop));
        }
        else assert(r.reason == MOVE_STALL && r.wheel == DRIVE_FR);
        assert(h60_locked());
    }
    assert(!accepted[0] && accepted[1] == H60_SAMPLE_MS && accepted[2] == H60_SAMPLE_MS);
    test_write("SIM FR progress: accepted/10 7@199 8@199 8@200 8@201 8@206 8@207 7+1@201:");
    for (unsigned k = 0; k < CASES; ++k) { test_write(" "); test_write(ticket_text(accepted[k])); }
    test_write(" LOCKED\n");
}
#endif

static void check(int x, int y, int turn, int fl, int rl, int fr, int rr)
{
    int wheel[4];
    drive_mix(x, y, turn, 1000, wheel);
    assert(wheel[0] == fl && wheel[1] == rl && wheel[2] == fr && wheel[3] == rr);
}

/* Raw 16-bit readings from the four isolated forward hand turns.
 * These are replay fixtures, not calibrated counts per revolution. */
static void replay(unsigned socket, unsigned wheel, const uint16_t *trace,
                   unsigned length, int expected)
{
    struct drive_feedback f;
    uint16_t raw[4] = {0, 0, 0, 0};
    raw[socket] = trace[0];
    for (unsigned i = 0; i < 4; ++i)
    {
        f.raw[i] = raw[i];
        f.total[i] = 0;
    }
    for (unsigned j = 1; j < length; ++j)
    {
        raw[socket] = trace[j];
        drive_sample(&f, raw);
        assert(f.raw[socket] == trace[j]);
        for (unsigned i = 0; i < 4; ++i)
            if (i != wheel) assert(f.step[i] == 0 && f.total[i] == 0);
    }
    assert(f.total[wheel] == expected);
    drive_sample(&f, raw);
    assert(f.step[wheel] == 0 && f.total[wheel] == expected);

    /* Reverse motion past the signed 32-bit boundary. */
    f.total[wheel] = -(int64_t)2147483647;
    for (unsigned j = length - 1; j > 0; --j)
    {
        raw[socket] = trace[j - 1];
        drive_sample(&f, raw);
    }
    assert(f.total[wheel] == -(int64_t)2147483647 - expected);
}

static void check_feedback(void)
{
    static const uint16_t fl[] = {64930, 46317, 26259, 7798, 56086, 34749, 14220, 5263};
    static const uint16_t rl[] = {2491, 56736, 42498, 25893, 8146, 60153, 32984, 6726};
    static const uint16_t fr[] = {56739, 13721, 37294, 61985, 14320, 39134, 51611};
    static const uint16_t rr[] = {9177, 32391, 51058, 7814, 33722, 47710, 1315, 2652};
    /* Columns are physical MA, MB, MC, MD. Rows follow drive_mix. */
    replay(1, 0, fl, sizeof(fl) / sizeof(fl[0]), 125203);
    replay(3, 1, rl, sizeof(rl) / sizeof(rl[0]), 126837);
    replay(0, 2, fr, sizeof(fr) / sizeof(fr[0]), 125944);
    replay(2, 3, rr, sizeof(rr) / sizeof(rr[0]), 124547);
}

int main(void)
{
    check_feedback();
#ifdef H60_QEMU
    check_scale();
    check_control();
    check_heading();
    check_x5();
    check_bench();
    check_turn_selection();
    check_turn7_replay();
    check_turn9_replay();
    check_turn9_sequence();
    check_turn9_abort();
    check_turn8_selection();
    check_turn8_matrix();
    check_turn8_faults();
    check_half_range();
    check_wheel_rpm();
    check_turn_fl_measured_coast();
    check_turn_fl_prediction();
    check_turn_fl_gaps();
    check_turn_fl_coast();
    check_turn_fl_cutoff_faults();
    check_turn_wheels();
    check_turn_wheel_cutoff();
    check_turn_fl_settling();
    check_turn_wheel_faults();
    check_turn();
    check_turn_final_approach();
    check_turn_single_count();
    check_turn_other_limits();
    check_turn_cutoff();
    check_turn_interlocks();
    check_turn_timing();
    check_turn_faults();
    check_move_start();
    check_move_control();
    check_move_rl_route();
    check_move_board();
    check_quad_stall();
    quad_plant(0);
    quad_plant(1);
    check_quad_interlocks();
    check_quad_timing();
    check_quad_weak_fr();
    check_quad_cut();
    check_quad_pads();
    check_quad_tolerance();
    check_start_only();
    check_move9_replay();
    check_move9_fr_handoff();
    check_move9_fr_70246();
    check_move10_visible();
    check_move10_faults();
    check_move9_coast();
    check_move9_drive_faults();
    check_move9_preemption();
    check_move9_deadlines();
    check_move9_masks();
    check_move9_takeover();
    check_move9_plant();
    check_move9_body();
    check_move9_clock_edges();
    check_move_vectors();
    check_move_faults();
    check_move_late_edge();
    for (int legacy = 1; legacy >= 0; --legacy)
    {
        h60_test_move_legacy_waveform = legacy;
        test_write(legacy ? "SIM MOVE/6 baseline\n" : "SIM MOVE/7 breakaway\n");
        check_move_rr_trip();
        check_move_rr_stall();
        check_move_all_trip();
        check_move_rl_trip();
        check_move_front_stall_replays();
        check_move_delayed_start();
    }
    check_move_fr_stall();
    check_move_front_observation();
    check_move_fr_terminal_slot();
    check_move_fr_spacing();
    check_move_start_trace();
    check_move_fr_39204();
    check_fr_progress_window();
    check_trace_interlocks();
    check_move_breakaway_edges();
    check_move_breakaway_targets();
    check_move_breakaway_stops();
    check_move_authorization();
    check_move_independent();
    check_move_bad_targets();
    check_move_statistics();
    check_move_isolation();
    check_move_rollovers();
    check_move_plant();
    check_x5_chassis();
    check_link_permission();
    check_link_dynamic();
    check_link_hold();
    check_link_deadlines();
    check_link_faults();
    check_link_mask();
    check_link_last_edge();
    check_link_uart_irq();
    check_link_grid();
    check_link_chunks();
    check_move_deadlines();
    check_move_last_pulse();
    check_move_duration();
    check_move_heading_limits();
    check_move_heading();
    check_move_yaw_feedback();
    check_mpu();
    check_attitude();
    check_vin();
    check_panel();
#endif
    check(0, 0, 0, 0, 0, 0, 0);
    check(100, 0, 0, 100, 100, 100, 100);
    check(0, 100, 0, -100, 100, 100, -100);
    check(0, 0, 100, -100, -100, 100, 100);
    check(800, 800, 0, 0, 1000, 1000, 0);
    check(-800, -800, 0, 0, -1000, -1000, 0);
    check(600, 300, 300, 0, 500, 1000, 500);
    assert(drive_delta(2, 65534) == 4);
    assert(drive_delta(65534, 2) == -4);
    assert(drive_delta(200, 200) == 0);
    assert(drive_selftest());
#ifndef H60_QEMU
    puts("PASS: mecanum, normalization, encoder rollover, firmware self-test");
#endif
    return 0;
}

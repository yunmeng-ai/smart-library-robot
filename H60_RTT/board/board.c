#include <rtthread.h>
#include "board.h"

extern unsigned char _end;
#define H60_SRAM_END (SRAM_BASE + 128u * 1024u)
#define MOTOR_E ((1u << 5) | (1u << 6) | (1u << 9) | (1u << 11) | (1u << 13) | (1u << 14))
#define MOTOR_B ((1u << 14) | (1u << 15))

static void gpio_mode(GPIO_TypeDef *gpio, unsigned pin, unsigned mode, unsigned pull)
{
    unsigned shift = 2u * pin;
    gpio->PUPDR = (gpio->PUPDR & ~(3u << shift)) | (pull << shift);
    gpio->MODER = (gpio->MODER & ~(3u << shift)) | (mode << shift);
}

void h60_af(GPIO_TypeDef *gpio, unsigned pin, unsigned af)
{
    unsigned shift = (pin % 8u) * 4u;
    unsigned bank = pin / 8u;
    gpio->AFR[bank] = (gpio->AFR[bank] & ~(15u << shift)) | (af << shift);
    gpio_mode(gpio, pin, 2, 1);
}

static void safe_pins(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN;
    (void)RCC->AHB1ENR;
    /* All AT8236 inputs stay low. No PWM timer clock is enabled. */
    GPIOE->BSRR = MOTOR_E << 16;
    GPIOB->BSRR = MOTOR_B << 16;
    for (unsigned pin = 0; pin < 16; ++pin)
    {
        if (MOTOR_E & (1u << pin)) gpio_mode(GPIOE, pin, 1, 2);
        if (MOTOR_B & (1u << pin)) gpio_mode(GPIOB, pin, 1, 2);
    }
    h60_led(0);
    gpio_mode(GPIOD, H60_LED_PIN, 1, 0);
}

int h60_locked(void)
{
    return !(GPIOE->ODR & MOTOR_E) && !(GPIOB->ODR & MOTOR_B) &&
           !(RCC->APB2ENR & (RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM9EN)) &&
           !(RCC->APB1ENR & RCC_APB1ENR_TIM12EN);
}

#if defined(H60_MOTOR_BENCH) || defined(H60_JOG_BUILD) || defined(H60_TURN_BUILD) || defined(H60_MOVE_BUILD)
#include "drive.h"

/* H60 V3.2.2: IN1 and IN2 are consecutive channels. Keep the unused
 * side as GPIO low. No wheel polarity is inferred from the encoder. */
struct motor_route
{
    TIM_TypeDef *timer;
    GPIO_TypeDef *port;
    uint8_t in1, in2, af, first_channel;
};

static const struct motor_route routes[DRIVE_SOCKETS] = {
    [DRIVE_MA] = {TIM1,  GPIOE,  9, 11, 1, 1},
    [DRIVE_MB] = {TIM1,  GPIOE, 13, 14, 1, 3},
    [DRIVE_MC] = {TIM9,  GPIOE,  5,  6, 3, 1},
    [DRIVE_MD] = {TIM12, GPIOB, 14, 15, 9, 1},
};

static void motor_timer_reset(TIM_TypeDef *tim)
{
    if (tim == TIM12)
    {
        RCC->APB1ENR |= RCC_APB1ENR_TIM12EN;
        RCC->APB1RSTR |= RCC_APB1RSTR_TIM12RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM12RST;
    }
    else
    {
        unsigned enable = tim == TIM1 ? RCC_APB2ENR_TIM1EN : RCC_APB2ENR_TIM9EN;
        unsigned reset = tim == TIM1 ? RCC_APB2RSTR_TIM1RST : RCC_APB2RSTR_TIM9RST;
        RCC->APB2ENR |= enable;
        RCC->APB2RSTR |= reset;
        RCC->APB2RSTR &= ~reset;
    }
}

#define MOTOR_TIMERS_APB2 (RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM9EN)
#define MOTOR_PINS (RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN)
static int motor_pins_ok(const struct motor_route *active, unsigned input)
{
    if ((RCC->AHB1ENR & MOTOR_PINS) != MOTOR_PINS ||
        ((GPIOB->ODR | GPIOB->IDR | GPIOB->OTYPER) & MOTOR_B) ||
        ((GPIOE->ODR | GPIOE->IDR | GPIOE->OTYPER) & MOTOR_E)) return 0;
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
    {
        const struct motor_route *r = &routes[i];
        for (unsigned side = 1; side <= 2; ++side)
        {
            unsigned pin = side == 1 ? r->in1 : r->in2;
            int selected = r == active && side == input;
            if (((r->port->MODER >> (2 * pin)) & 3u) != (selected ? 2u : 1u) ||
                ((r->port->PUPDR >> (2 * pin)) & 3u) != 2u) return 0;
            if (selected && ((r->port->AFR[pin / 8] >> (4 * (pin % 8))) & 15u) != r->af)
                return 0;
        }
    }
    return 1;
}
#endif

#if defined(H60_MOTOR_BENCH) || defined(H60_JOG_BUILD)
#define BENCH_SYS_HZ 168000000u
/* Start at one SysTick, sample at the next. A 250 us slot has 1000
 * increments. Center the jog pulse on the 125 us sample point. */
#define BENCH_IRQ_HZ (2u * H60_JOG_HZ)
#define BENCH_COUNTER_HZ (1000u * H60_JOG_HZ)
#define BENCH_MID_COUNT (BENCH_COUNTER_HZ / BENCH_IRQ_HZ)
#define BENCH_END_COUNT (BENCH_MID_COUNT + H60_JOG_PERMILLE / 2u)
#define BENCH_WATCHDOG_TICKS (H60_BENCH_WATCHDOG_MS * H60_JOG_TICKS_PER_MS)
#define BENCH_MAX_PULSES (H60_BENCH_MAX_MS * H60_JOG_TICKS_PER_MS)
_Static_assert(RT_TICK_PER_SECOND == 1000 && H60_JOG_TICKS_PER_MS > 0 &&
               H60_JOG_TICKS_PER_MS * RT_TICK_PER_SECOND == H60_JOG_HZ,
               "Jog must divide down to a 1 ms kernel tick");
_Static_assert((BENCH_SYS_HZ / 2) % BENCH_COUNTER_HZ == 0, "Inexact PWM prescaler");
_Static_assert(H60_BENCH_MAX_PERMILLE < BENCH_END_COUNT, "Invalid pulse width");
_Static_assert(BENCH_END_COUNT < BENCH_COUNTER_HZ / H60_JOG_HZ &&
               H60_JOG_PERMILLE >= 2 && BENCH_SYS_HZ % BENCH_IRQ_HZ == 0,
               "Jog requires a high sample and a low guard interval");

static const struct motor_route *volatile bench_active;
static volatile unsigned bench_left, bench_input, bench_width;
static volatile unsigned bench_fresh_ticks, bench_stop_latched;
static volatile enum h60_jog_phase jog_phase;
static volatile struct h60_jog_report jog_report;
static volatile unsigned jog_fresh_ticks, jog_window_ticks, jog_wheel, jog_input;
_Static_assert(H60_JOG_PERMILLE <= H60_BENCH_MAX_PERMILLE && H60_JOG_MS <= H60_BENCH_MAX_MS,
               "Jog exceeds tested limits");

static int bench_switches_ok(void);

static int bench_clock_ok(void)
{
    const uint32_t mask = RCC_CFGR_SWS | RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2;
    const uint32_t config = RCC_CFGR_SWS_PLL | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    return SystemCoreClock == BENCH_SYS_HZ && (RCC->CFGR & mask) == config;
}

static void bench_off(enum h60_jog_result reason)
{
    if (jog_phase == JOG_RUNNING)
        jog_report.result = bench_stop_latched ? JOG_ESTOP : reason;
    jog_phase = JOG_IDLE;
    jog_window_ticks = jog_fresh_ticks = 0;
    bench_fresh_ticks = 0;
    bench_left = 0;
    bench_active = 0;
    GPIOE->BSRR = MOTOR_E << 16;
    GPIOB->BSRR = MOTOR_B << 16;
    for (unsigned i = 0; i < DRIVE_SOCKETS; i++)
    {
        const struct motor_route *r = &routes[i];
        gpio_mode(r->port, r->in1, 1, 2);
        gpio_mode(r->port, r->in2, 1, 2);
    }
    if (RCC->APB2ENR & RCC_APB2ENR_TIM1EN)
    {
        TIM1->BDTR = 0;
        TIM1->CCER = 0;
        TIM1->CR1 = 0;
    }
    if (RCC->APB2ENR & RCC_APB2ENR_TIM9EN)
    {
        TIM9->CCER = 0;
        TIM9->CR1 = 0;
    }
    if (RCC->APB1ENR & RCC_APB1ENR_TIM12EN)
    {
        TIM12->CCER = 0;
        TIM12->CR1 = 0;
    }
    RCC->APB2ENR &= ~MOTOR_TIMERS_APB2;
    RCC->APB1ENR &= ~RCC_APB1ENR_TIM12EN;
}

#ifdef H60_MOTOR_BENCH
void h60_bench_stop(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    bench_off(JOG_CANCELLED);
    __set_PRIMASK(saved);
}
#endif

static unsigned bench_prescaler(TIM_TypeDef *tim)
{
    return (tim == TIM12 ? BENCH_SYS_HZ / 2 : BENCH_SYS_HZ) / BENCH_COUNTER_HZ - 1;
}

static void bench_prepare(const struct motor_route *r, unsigned input, unsigned width)
{
    TIM_TypeDef *tim = r->timer;
    unsigned pin = input == 1 ? r->in1 : r->in2;
    unsigned channel = r->first_channel + input - 1;
    motor_timer_reset(tim);

    /* At 4 MHz and 40% the output is high from 75 to 175 us. Each
     * one-shot wraps to CNT=0 and stays low even if SysTick stops. */
    tim->CR1 = TIM_CR1_OPM;
    tim->PSC = bench_prescaler(tim);
    tim->ARR = BENCH_END_COUNT - 1;
    unsigned compare = BENCH_END_COUNT - width;
    switch (channel)
    {
    case 1: tim->CCMR1 = TIM_CCMR1_OC1M; tim->CCR1 = compare; break;
    case 2: tim->CCMR1 = TIM_CCMR1_OC2M; tim->CCR2 = compare; break;
    case 3: tim->CCMR2 = TIM_CCMR2_OC3M; tim->CCR3 = compare; break;
    case 4: tim->CCMR2 = TIM_CCMR2_OC4M; tim->CCR4 = compare; break;
    }
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0;
    tim->CCER = TIM_CCER_CC1E << (4u * (channel - 1));
    if (tim == TIM1) tim->BDTR = TIM_BDTR_MOE;
    unsigned shift = (pin % 8u) * 4u;
    volatile uint32_t *afr = &r->port->AFR[pin / 8u];
    *afr = (*afr & ~(15u << shift)) | ((uint32_t)r->af << shift);
    gpio_mode(r->port, pin, 2, 2);
}

static int bench_begin(unsigned socket, unsigned input, unsigned permille, unsigned ms)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    int accepted = 0;
    if (bench_switches_ok() && bench_fresh_ticks && !bench_active && h60_locked() &&
        motor_pins_ok(0, 0) && bench_clock_ok() &&
        socket < DRIVE_SOCKETS && (input == 1 || input == 2) &&
        permille && permille <= H60_BENCH_MAX_PERMILLE &&
        ms && ms <= H60_BENCH_MAX_MS)
    {
        bench_prepare(&routes[socket], input, permille);
        bench_left = ms * H60_JOG_TICKS_PER_MS;
        bench_input = input;
        bench_width = permille;
        bench_active = &routes[socket];
        accepted = 1;
    }
    else
        bench_off(JOG_ROUTE);
    __set_PRIMASK(saved);
    return accepted;
}

#ifdef H60_MOTOR_BENCH
int h60_bench_start(unsigned socket, unsigned input, unsigned permille, unsigned ms)
{
    return bench_begin(socket, input, permille, ms);
}
#endif

/* Between one-shots the timer must be stopped at zero with all inputs low. */
static int bench_ready(const struct motor_route *r, unsigned input, unsigned width)
{
    TIM_TypeDef *tim = r->timer;
    unsigned apb2 = tim == TIM1 ? RCC_APB2ENR_TIM1EN :
                    tim == TIM9 ? RCC_APB2ENR_TIM9EN : 0;
    unsigned apb1 = tim == TIM12 ? RCC_APB1ENR_TIM12EN : 0;
    if (!bench_clock_ok() || (RCC->APB2ENR & MOTOR_TIMERS_APB2) != apb2 ||
        (RCC->APB1ENR & RCC_APB1ENR_TIM12EN) != apb1 ||
        (input != 1 && input != 2) || !width || width > H60_BENCH_MAX_PERMILLE ||
        !motor_pins_ok(r, input)) return 0;
    unsigned ch = r->first_channel + input - 1;
    unsigned mode = ch <= 2 ? tim->CCMR1 : tim->CCMR2;
    unsigned compare = ch == 1 ? tim->CCR1 : ch == 2 ? tim->CCR2 :
                       ch == 3 ? tim->CCR3 : tim->CCR4;
    return tim->CR1 == TIM_CR1_OPM && tim->CNT == 0 &&
           tim->PSC == bench_prescaler(tim) && tim->ARR == BENCH_END_COUNT - 1 &&
           tim->CCER == (TIM_CCER_CC1E << (4u * (ch - 1))) &&
           mode == ((ch & 1u) ? TIM_CCMR1_OC1M : TIM_CCMR1_OC2M) &&
           compare == BENCH_END_COUNT - width &&
           (tim != TIM1 || tim->BDTR == TIM_BDTR_MOE);
}

/* Read the actual GPIO inputs, including the seven inactive motor inputs.
 * Bracket the reads with CNT so a late interrupt is not a false pin fault.
 * The MCU input cannot establish bridge output voltage or wheel motion. */
static void bench_midpoint(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    const struct motor_route *r = bench_active;
    if (!bench_switches_ok())
    {
        jog_fresh_ticks = 0;
        if (r || jog_phase == JOG_READY) bench_off(JOG_SWITCH);
    }
    else if (r && jog_phase == JOG_RUNNING && jog_report.starts > jog_report.pin_high)
    {
        unsigned pin = bench_input == 1 ? r->in1 : r->in2;
        uint32_t mask = 1u << pin;
        uint32_t before = r->timer->CNT;
        uint32_t pe = GPIOE->IDR & MOTOR_E;
        uint32_t pb = GPIOB->IDR & MOTOR_B;
        uint32_t after = r->timer->CNT;
        if (before < BENCH_END_COUNT - H60_JOG_PERMILLE || after < before ||
            after >= BENCH_END_COUNT || !(r->timer->CR1 & TIM_CR1_CEN))
            bench_off(JOG_TIMING);
        else if (pe != (r->port == GPIOE ? mask : 0u) ||
                 pb != (r->port == GPIOB ? mask : 0u))
            bench_off(JOG_PIN);
        else
            ++jog_report.pin_high;
    }
    __set_PRIMASK(saved);
}

/* Verify the preceding one-shot after bench_ready confirmed idle at zero. */
static void bench_step(const struct motor_route *r)
{
    int running = jog_phase == JOG_RUNNING;
    if (running)
    {
        unsigned index = r->first_channel + bench_input - 2u;
        uint32_t flags = TIM_SR_UIF | (TIM_SR_CC1IF << index);
        if (jog_report.starts)
        {
            if (jog_report.pin_high != jog_report.starts)
            {
                bench_off(JOG_TIMING);
                return;
            }
            if ((r->timer->SR & flags) != flags)
            {
                bench_off(JOG_UNVERIFIED);
                return;
            }
            ++jog_report.confirmed;
        }
        r->timer->SR = ~flags;
    }
    if (!bench_left)
    {
        bench_off(jog_report.starts == H60_JOG_PULSES && jog_report.confirmed == H60_JOG_PULSES &&
                  jog_report.pin_high == H60_JOG_PULSES
                  ? JOG_DONE : JOG_UNVERIFIED);
        return;
    }
    --bench_left;
    r->timer->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
    if (running) ++jog_report.starts;
}

/* Called once per PWM slot. Never extend a request or queue another. */
static void pulse_tick(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    const struct motor_route *r = bench_active;
    int service = bench_switches_ok();
    /* A raw OFF invalidates even an idle ON sample between panel polls. */
    if (!service) jog_fresh_ticks = 0;
    else if (jog_fresh_ticks) --jog_fresh_ticks;
    if (jog_window_ticks) --jog_window_ticks;
    if (jog_phase == JOG_READY && (!jog_fresh_ticks || !jog_window_ticks))
        bench_off(JOG_CANCELLED);
    if (!service || bench_fresh_ticks > BENCH_WATCHDOG_TICKS)
        bench_fresh_ticks = 0;
    else if (bench_fresh_ticks)
        --bench_fresh_ticks;
    if (r)
    {
        if (!service)
            bench_off(JOG_SWITCH);
        else if (!bench_fresh_ticks)
            bench_off(JOG_WATCHDOG);
        else if (bench_left > BENCH_MAX_PULSES || !bench_ready(r, bench_input, bench_width))
            bench_off(JOG_ROUTE);
        else
            bench_step(r);
    }
    __set_PRIMASK(saved);
}
#ifdef H60_MOTOR_BENCH
void h60_bench_tick(void) { pulse_tick(); }
#endif
#endif

void h60_led(int on)
{
    GPIOD->BSRR = 1u << (H60_LED_PIN + (on ? 16u : 0u));
}

enum {
    VIN_CHANNEL = 10, VIN_UPPER_KOHM = 100, VIN_LOWER_KOHM = 10,
    VIN_MAX_CODE = 4095, VIN_ZERO_CODE = 8
};

void h60_vin_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;
    gpio_mode(GPIOC, 0, 3, 0);
    /* PC0, ADC1_IN10, APB2 / 4, 480 cycles for the high impedance divider. */
    ADC123_COMMON->CCR = (ADC123_COMMON->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;
    ADC1->CR1 = 0;
    ADC1->SMPR1 |= ADC_SMPR1_SMP10;
    ADC1->SQR1 = 0;
    ADC1->SQR3 = VIN_CHANNEL;
    ADC1->SR = 0;
    ADC1->CR2 = ADC_CR2_ADON;
}

/* Start after at least one tick of ADC warm-up. Never spin in the wheel loop. */
void h60_vin_poll(struct h60_vin *vin)
{
    if (vin->pending)
    {
        uint32_t sr = ADC1->SR;
        vin->raw = ADC1->DR;
        if ((sr & (ADC_SR_OVR | ADC_SR_EOC)) != ADC_SR_EOC)
        {
            ++vin->errors;
            vin->raw = 0;
            vin->status = H60_VIN_ERROR;
        }
        else if (vin->raw >= VIN_MAX_CODE) vin->status = H60_VIN_CLIP;
        else if (vin->raw <= VIN_ZERO_CODE) vin->status = H60_VIN_ZERO;
        else vin->status = H60_VIN_OK;
        if (vin->status == H60_VIN_OK)
        {
            if (vin->count == H60_VIN_WINDOW) vin->sum -= vin->history[vin->next];
            else ++vin->count;
            vin->history[vin->next] = vin->raw;
            vin->next = (vin->next + 1) % H60_VIN_WINDOW;
            vin->sum += vin->raw;
            unsigned divisor = vin->count * VIN_MAX_CODE * VIN_LOWER_KOHM;
            uint64_t scaled = (uint64_t)vin->sum * H60_VREF_MV * (VIN_UPPER_KOHM + VIN_LOWER_KOHM);
            vin->mv = (unsigned)((scaled + divisor / 2) / divisor);
        }
        else vin->sum = vin->next = vin->count = vin->mv = 0;
    }
    ADC1->SR = 0;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    vin->pending = 1;
}

enum {
    PANEL_LED = 3, PANEL_KEY = 0, PANEL_BUZZER = 1,
    DIP_SERVICE = 0, DIP_SOUND = 1,
    PANEL_STABLE_MS = 30, PANEL_TONE_MS = 80, PANEL_SERVICE_MS = 125
};

#if defined(H60_MOTOR_BENCH) || defined(H60_JOG_BUILD)
/* Provisional 3S limits. Check the latest conversion as well as the
 * rolling average so that the filter cannot hide loss of battery power. */
enum { BENCH_MIN_MV = 10500, BENCH_MAX_MV = 12600 };
static int bench_vin_ok(const struct h60_vin *v)
{
    if (!v || v->status != H60_VIN_OK || v->count != H60_VIN_WINDOW ||
        v->mv < BENCH_MIN_MV || v->mv > BENCH_MAX_MV || v->raw >= VIN_MAX_CODE)
        return 0;
    unsigned scaled = v->raw * H60_VREF_MV * (VIN_UPPER_KOHM + VIN_LOWER_KOHM);
    unsigned divisor = VIN_MAX_CODE * VIN_LOWER_KOHM;
    return scaled >= BENCH_MIN_MV * divisor && scaled <= BENCH_MAX_MV * divisor;
}

/* A stop seen at any tick stays latched until reset, even if the 10 ms
 * panel sampler misses the press. */
static int bench_switches_ok(void)
{
    if ((RCC->AHB1ENR & MOTOR_PINS) != MOTOR_PINS) return 0;
    if (!(GPIOE->IDR & (1u << PANEL_KEY))) bench_stop_latched = 1;
    return !bench_stop_latched && !(GPIOB->IDR & (1u << DIP_SERVICE));
}

enum h60_jog_phase h60_jog_phase(void)
{
    return bench_stop_latched ? JOG_STOPPED : jog_phase;
}

/* Keep the last accepted shot visible until the next accepted fire. */
struct h60_jog_report h60_jog_report(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    struct h60_jog_report snapshot = jog_report;
    __set_PRIMASK(saved);
    return snapshot;
}

/* A stable ON sample permits preparation only. Each shot still needs a
 * new prepare and matching fire, even when the switch stays ON. */
void h60_jog_sample(struct h60_panel *p, const struct h60_vin *v,
                    int imu_ready, unsigned moving_wheels)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    if (p && (p->stop || p->pressed)) bench_stop_latched = 1;
    int service = bench_switches_ok();
    if (p && bench_stop_latched) p->stop = 1;
    int running = jog_phase == JOG_RUNNING;
    unsigned allowed = running && jog_wheel < DRIVE_WHEELS ? 1u << jog_wheel : 0;
    int valid = p && service && p->service && !p->debounce[DIP_SERVICE] &&
                p->released && !p->faults && imu_ready == 1 && bench_vin_ok(v) &&
                bench_clock_ok() && !(moving_wheels & ~allowed);
    if (!valid || (running ? !bench_active : !h60_locked()))
    {
        if (jog_phase != JOG_IDLE || !h60_locked())
            bench_off(service ? JOG_SAMPLE : JOG_SWITCH);
        jog_fresh_ticks = 0;
    }
    else
    {
        jog_fresh_ticks = BENCH_WATCHDOG_TICKS;
        if (jog_phase == JOG_READY || running) bench_fresh_ticks = jog_fresh_ticks;
    }
    __set_PRIMASK(saved);
}

static int jog_word(const char *a, const char *b)
{
    if (!a) return 0;
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}

/* BATTERY_ONLY is a human acknowledgement, never inferred from the ADC.
 * Nothing starts from a DIP edge, power-up or a prepare request alone. */
int h60_jog_command(int argc, char **argv)
{
    int named = argv && argc > 0 && jog_word(argv[0], "h60_jog");
    int stop = named && argc == 2 && jog_word(argv[1], "stop");
    int prepare = named && argc == 5 && jog_word(argv[1], "prepare") &&
                  jog_word(argv[4], "BATTERY_ONLY");
    int fire = named && argc == 4 && jog_word(argv[1], "fire");
    unsigned wheel = DRIVE_WHEELS, input = 0;
    if (prepare || fire)
    {
        for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
            if (jog_word(argv[2], drive_encoders[i].wheel)) wheel = i;
        if (jog_word(argv[3], "IN1")) input = 1;
        if (jog_word(argv[3], "IN2")) input = 2;
    }

    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    int accepted = 0;
    int service = bench_switches_ok();
    if (stop) bench_stop_latched = 1;
    if (service && jog_fresh_ticks && !bench_stop_latched && wheel < DRIVE_WHEELS && input &&
        h60_locked() && bench_clock_ok() && motor_pins_ok(0, 0))
    {
        if (prepare && jog_phase == JOG_IDLE)
        {
            jog_wheel = wheel;
            jog_input = input;
            jog_window_ticks = H60_JOG_WINDOW_MS * H60_JOG_TICKS_PER_MS;
            bench_fresh_ticks = jog_fresh_ticks; /* Preserve the age of the last good sample. */
            jog_phase = JOG_READY;
            accepted = 1;
        }
        else if (fire && jog_phase == JOG_READY && jog_window_ticks &&
                 jog_wheel == wheel && jog_input == input &&
                 bench_begin(drive_encoders[wheel].socket, input, H60_JOG_PERMILLE, H60_JOG_MS))
        {
            jog_report.result = JOG_ACTIVE;
            jog_report.starts = 0;
            jog_report.confirmed = 0;
            jog_report.pin_high = 0;
            jog_phase = JOG_RUNNING;
            jog_window_ticks = 0;
            accepted = 1;
        }
    }
    if (!accepted) bench_off(service ? JOG_CANCELLED : JOG_SWITCH);
    __set_PRIMASK(saved);
    return accepted || stop;
}

#ifdef H60_MOTOR_BENCH
/* Only a new simulated IO frame refreshes the watchdog. It cannot extend
 * the pulse train, resume an aborted request or start a motor. */
void h60_bench_sample(const struct h60_panel *p, const struct h60_vin *v,
                      unsigned supplies, int imu_ready)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    if (p && (p->stop || p->pressed)) bench_stop_latched = 1;
    if (bench_switches_ok() && p && p->released && p->service && !p->faults &&
        supplies == H60_BENCH_BATTERY && imu_ready == 1 && bench_vin_ok(v))
        bench_fresh_ticks = BENCH_WATCHDOG_TICKS;
    else
        bench_off(JOG_SAMPLE);
    __set_PRIMASK(saved);
}
#endif
#endif

void h60_panel_init(void)
{
    /* GPIO B/D/E clocks are already on from safe_pins(). */
    GPIOD->BSRR = (1u << PANEL_LED) | (1u << H60_LED_PIN);
    GPIOE->BSRR = 1u << (16 + PANEL_BUZZER);
    gpio_mode(GPIOD, PANEL_LED, 1, 0);
    gpio_mode(GPIOD, H60_LED_PIN, 1, 0);
    gpio_mode(GPIOE, PANEL_BUZZER, 1, 2);
    gpio_mode(GPIOE, PANEL_KEY, 0, 1);
    gpio_mode(GPIOB, DIP_SERVICE, 0, 1);
    gpio_mode(GPIOB, DIP_SOUND, 0, 1);
}

static void panel_debounce(uint8_t *state, uint8_t *ticks, int level)
{
    if (*state == level) *ticks = 0;
    else if (++*ticks * H60_SAMPLE_MS >= PANEL_STABLE_MS)
    {
        *state = level;
        *ticks = 0;
    }
}

void h60_panel_poll(struct h60_panel *p, unsigned faults, uint32_t now_ms)
{
    unsigned dip = GPIOB->IDR;
    int down = !(GPIOE->IDR & (1u << PANEL_KEY));
    int old_key = p->pressed;
    int enabled = p->service && p->sound;
    p->faults = faults;
    /* Latch on the first sample. No panel input may clear it or arm a motor. */
    if (down) p->stop = 1;
    panel_debounce(&p->service, &p->debounce[0], !(dip & (1u << DIP_SERVICE)));
    panel_debounce(&p->sound, &p->debounce[1], !(dip & (1u << DIP_SOUND)));
    panel_debounce(&p->pressed, &p->debounce[2], down);
    if (!down && !p->pressed) p->released = 1;
    if (p->pressed && !old_key && p->released && enabled)
    {
        p->buzzer = 1;
        p->tone_ms = now_ms;
    }
    if (!p->service || !p->sound || now_ms - p->tone_ms >= PANEL_TONE_MS)
        p->buzzer = 0;
    GPIOE->BSRR = 1u << (PANEL_BUZZER + (p->buzzer ? 0u : 16u));
    unsigned period = p->service ? PANEL_SERVICE_MS : H60_LED_PERIOD_MS;
    unsigned heartbeat = (now_ms / period) & 1u;
    GPIOD->BSRR = (1u << (H60_LED_PIN + (heartbeat ? 16u : 0u))) |
                  (1u << (PANEL_LED + ((faults || p->stop) ? 16u : 0u)));
}

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_MOVE_BUILD)
#define TURN_SYS_HZ 168000000u
#define TURN_MIN_MV 10500u
#define TURN_MAX_MV 12600u
static int turn_encoders_ok(void);

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_QUAD_BUILD)
static unsigned turn_duty_for_remaining(unsigned remaining)
{
    if (remaining >= H60_TURN_BRAKE_MARGIN) return H60_TURN_MAX_PERMILLE;
    unsigned range = H60_TURN_MAX_PERMILLE - H60_TURN_MIN_PERMILLE;
    return H60_TURN_MIN_PERMILLE + remaining * range / H60_TURN_BRAKE_MARGIN;
}
#endif

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH)
/* One selected wheel owns one bridge input until cutoff. */

#define TURN_COUNTER_HZ (1000u * H60_TURN_PWM_HZ)
#define TURN_MID_COUNT (TURN_COUNTER_HZ / H60_TURN_IRQ_HZ)
#define TURN_END_COUNT (TURN_MID_COUNT + H60_TURN_MAX_PERMILLE / 2u)
_Static_assert(H60_TURN_START_PERMILLE <= H60_TURN_MAX_PERMILLE &&
               H60_TURN_MAX_PERMILLE <= 400u && H60_TURN_MIN_PERMILLE > 0 &&
               H60_TURN_MIN_PERMILLE <= H60_TURN_START_PERMILLE, "Unsafe turn duty");
_Static_assert(RT_TICK_PER_SECOND == 1000 && H60_TURN_TICKS_PER_MS > 0 &&
               H60_TURN_TICKS_PER_MS * RT_TICK_PER_SECOND == H60_TURN_PWM_HZ,
               "Turn PWM must divide down to a 1 ms kernel tick");
_Static_assert((TURN_SYS_HZ / 2) % TURN_COUNTER_HZ == 0,
               "Turn timer prescaler must be exact");
_Static_assert(H60_TURN_MAX_PERMILLE < TURN_END_COUNT &&
               TURN_END_COUNT < TURN_COUNTER_HZ / H60_TURN_PWM_HZ,
               "Turn pulse must have a sampled high interval");

static volatile int turn_active, turn_cutoff_pending;
static volatile int turn_stop_latched;
static volatile int turn_frame_valid;
static volatile unsigned turn_fresh_ticks;
static volatile unsigned turn_width;
static uint32_t turn_last_sample, turn_last_frame_ms;
static volatile unsigned turn_window;
static volatile uint16_t turn_raw[DRIVE_SOCKETS];
static volatile int turn_last_step;
static unsigned turn_previous_step, turn_previous_gap;
/* At most one accepted frame per ms, plus one exceptional sample. */
_Static_assert(H60_TURN_TIMEOUT_MS * H60_TURN_MAX_STEP + 65536u +
               H60_TURN_COUNTS_PER_REV < INT32_MAX, "Turn progress overflow");
static int turn_checkpoint;
static volatile uint32_t turn_start_ms;
static volatile uint32_t turn_last_progress_ms;
static volatile unsigned turn_settle_samples;
static volatile int turn_observe_rollback, turn_coast_moved;
static volatile uint32_t turn_still_since, turn_ready_since;
static volatile enum h60_turn_phase turn_state;
static volatile struct h60_turn_report turn_report_state = {.wheel = DRIVE_WHEELS};
static const enum drive_wheel turn_order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
_Static_assert(sizeof(turn_order) / sizeof(turn_order[0]) == DRIVE_WHEELS, "SEQ4 order");
static struct h60_turn_report turn_history[DRIVE_WHEELS];
static volatile unsigned turn_completed;
static volatile uint32_t turn_group_start;
static uint32_t turn_gap_since;

static int turn_pending(void)
{
    return turn_state == TURN_READY || turn_state == TURN_RUNNING ||
           turn_state == TURN_SETTLING || turn_state == TURN_GAP;
}

static const struct drive_encoder *turn_encoder(void)
{
    unsigned wheel = turn_report_state.wheel;
    return wheel < DRIVE_WHEELS ? &drive_encoders[wheel] : 0;
}

static unsigned turn_prescaler(TIM_TypeDef *tim)
{
    /* TIM12 runs on APB1 at half the TIM1/TIM9 timer clock. */
    return (tim == TIM12 ? TURN_SYS_HZ / 2u : TURN_SYS_HZ) / TURN_COUNTER_HZ - 1u;
}

#endif
static int turn_clock_ok(void)
{
    const uint32_t mask = RCC_CFGR_SWS | RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2;
    const uint32_t config = RCC_CFGR_SWS_PLL | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    return SystemCoreClock == TURN_SYS_HZ && (RCC->CFGR & mask) == config;
}

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH)
static int turn_switches_ok(void)
{
    if ((RCC->AHB1ENR & (RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN)) !=
            (RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN)) return 0;
    if (!(GPIOE->IDR & (1u << PANEL_KEY))) turn_stop_latched = 1;
    return !turn_stop_latched &&
           (GPIOB->IDR & ((1u << DIP_SERVICE) | (1u << DIP_SOUND))) == (1u << DIP_SOUND);
}

#endif
static int turn_vin_ok(const struct h60_vin *v)
{
    if (!v || v->status != H60_VIN_OK || v->count != H60_VIN_WINDOW ||
        v->mv < TURN_MIN_MV || v->mv > TURN_MAX_MV || v->raw >= VIN_MAX_CODE)
        return 0;
    unsigned scaled = v->raw * H60_VREF_MV * (VIN_UPPER_KOHM + VIN_LOWER_KOHM);
    unsigned divisor = VIN_MAX_CODE * VIN_LOWER_KOHM;
    return scaled >= TURN_MIN_MV * divisor && scaled <= TURN_MAX_MV * divisor;
}

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH)
static enum h60_turn_result turn_invalid_result(const struct h60_panel *panel,
                                                const struct h60_vin *vin,
                                                int service)
{
    if (!service || (panel && (panel->stop || panel->pressed))) return TURN_SWITCH;
    if (panel && (panel->faults & H60_FAULT_ADC)) return TURN_ADC;
    if (panel && (panel->faults & H60_FAULT_IMU)) return TURN_IMU;
    if (!turn_vin_ok(vin)) return TURN_ADC;
    return TURN_ROUTE;
}

#endif
static void turn_motor_off(void)
{
    /* Restore port access even if loss of a GPIO clock caused the trip. */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN;
    (void)RCC->AHB1ENR;
    GPIOE->BSRR = MOTOR_E << 16;
    GPIOB->BSRR = MOTOR_B << 16;
    GPIOE->OTYPER &= ~MOTOR_E;
    GPIOB->OTYPER &= ~MOTOR_B;
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
    {
        const struct motor_route *r = &routes[i];
        gpio_mode(r->port, r->in1, 1, 2);
        gpio_mode(r->port, r->in2, 1, 2);
    }
    if (RCC->APB2ENR & RCC_APB2ENR_TIM1EN)
    {
        TIM1->BDTR = 0;
        TIM1->CCER = 0;
        TIM1->CR1 = 0;
    }
    if (RCC->APB2ENR & RCC_APB2ENR_TIM9EN)
    {
        TIM9->CCER = 0;
        TIM9->CR1 = 0;
    }
    if (RCC->APB1ENR & RCC_APB1ENR_TIM12EN)
    {
        TIM12->CCER = 0;
        TIM12->CR1 = 0;
    }
    RCC->APB2ENR &= ~(RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM9EN);
    RCC->APB1ENR &= ~RCC_APB1ENR_TIM12EN;
#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH)
    turn_active = turn_cutoff_pending = 0;
    turn_width = 0;
#endif
}

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH)
static void turn_fail_locked(enum h60_turn_result result)
{
    turn_motor_off();
    turn_report_state.result = result;
    turn_report_state.duty_permille = 0;
    turn_report_state.error = turn_report_state.progress - turn_report_state.target;
    turn_state = result == TURN_SWITCH ? TURN_STOPPED : TURN_FAULT;
    turn_frame_valid = 0;
    turn_fresh_ticks = 0;
}

static void turn_settling_locked(void)
{
    turn_motor_off();
    /* The IRQ step is relative to the frame baseline. Do not integrate it
     * twice when the next frame arrives. Zero denotes no normal cutoff. */
    turn_report_state.cutoff = (int)turn_report_state.progress + turn_last_step;
    turn_report_state.result = TURN_SETTLING_RESULT;
    turn_report_state.duty_permille = 0;
    turn_settle_samples = 0;
    turn_coast_moved = 0;
    turn_still_since = rt_tick_get();
    turn_state = TURN_SETTLING;
}

/* Change ARR/CCR only while OPM is stopped. Centre every high interval
 * on the observation tick, including the shortest deceleration pulse. */
static unsigned turn_end(unsigned width)
{
    return TURN_MID_COUNT + (width + 1u) / 2u;
}

static unsigned turn_pin(const struct motor_route *r)
{
    return turn_report_state.reverse ? r->in2 : r->in1;
}

static unsigned turn_channel(const struct motor_route *r)
{
    return r->first_channel + turn_report_state.reverse;
}

static volatile uint32_t *turn_ccr(const struct motor_route *r)
{
    TIM_TypeDef *tim = r->timer;
    switch (turn_channel(r))
    {
    case 1: return &tim->CCR1;
    case 2: return &tim->CCR2;
    case 3: return &tim->CCR3;
    default: return &tim->CCR4;
    }
}

static void turn_apply_width(const struct motor_route *r, unsigned width)
{
    turn_width = width;
    r->timer->ARR = turn_end(width) - 1u;
    *turn_ccr(r) = turn_end(width) - width;
}

static void turn_prepare_hw(const struct motor_route *r, unsigned width)
{
    TIM_TypeDef *tim = r->timer;
    unsigned ch = turn_channel(r);
    unsigned mode = ch & 1u ? TIM_CCMR1_OC1M : TIM_CCMR1_OC2M;
    motor_timer_reset(tim);
    tim->CR1 = TIM_CR1_OPM;
    tim->PSC = turn_prescaler(tim);
    tim->CCMR1 = ch <= 2 ? mode : 0;
    if (tim == TIM1) tim->CCMR2 = ch > 2 ? mode : 0;
    turn_apply_width(r, width);
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0;
    tim->CCER = TIM_CCER_CC1E << (4u * (ch - 1u));
    if (tim == TIM1) tim->BDTR = TIM_BDTR_MOE;
    unsigned pin = turn_pin(r);
    unsigned shift = (pin % 8u) * 4u;
    r->port->AFR[pin / 8u] =
        (r->port->AFR[pin / 8u] & ~(15u << shift)) | ((uint32_t)r->af << shift);
    gpio_mode(r->port, pin, 2, 2);
}

static int turn_ready_hw(const struct motor_route *r)
{
    TIM_TypeDef *tim = r->timer;
    unsigned ch = turn_channel(r);
    unsigned mode = ch & 1u ? TIM_CCMR1_OC1M : TIM_CCMR1_OC2M;
    unsigned apb2 = tim == TIM1 ? RCC_APB2ENR_TIM1EN : tim == TIM9 ? RCC_APB2ENR_TIM9EN : 0;
    unsigned apb1 = tim == TIM12 ? RCC_APB1ENR_TIM12EN : 0;
    return turn_clock_ok() && (RCC->APB2ENR & MOTOR_TIMERS_APB2) == apb2 &&
           (RCC->APB1ENR & RCC_APB1ENR_TIM12EN) == apb1 &&
           motor_pins_ok(r, 1u + turn_report_state.reverse) &&
           turn_width >= H60_TURN_MIN_PERMILLE && turn_width <= H60_TURN_MAX_PERMILLE &&
           tim->CR1 == TIM_CR1_OPM && tim->CNT == 0 && !tim->SMCR && !tim->DIER &&
           tim->PSC == turn_prescaler(tim) && tim->ARR == turn_end(turn_width) - 1u &&
           tim->CCER == (TIM_CCER_CC1E << (4u * (ch - 1u))) &&
           tim->CCMR1 == (ch <= 2 ? mode : 0u) &&
           (tim != TIM1 || (!tim->RCR && !tim->CR2 && tim->BDTR == TIM_BDTR_MOE &&
                            tim->CCMR2 == (ch > 2 ? mode : 0u))) &&
           *turn_ccr(r) == turn_end(turn_width) - turn_width;
}

/* Zero preserves the uncalibrated one-frame cutoff. FWD and REV are
 * independent. FL and FR FWD have measured long-coast estimates. */
struct turn_coast_config { uint16_t ms, max_lead; };
#ifdef H60_QEMU
static int turn_test_coast_disabled;
void h60_test_turn_coast_disable(int disabled) { turn_test_coast_disabled = !!disabled; }
#endif
static const struct turn_coast_config turn_coast[DRIVE_WHEELS][2] = {
    [DRIVE_FL] = {{H60_TURN_FL_COAST_MS, H60_TURN_FL_MAX_LEAD}, {0, 0}},
    [DRIVE_RL] = {{0, 0}, {0, 0}},
    [DRIVE_FR] = {{H60_TURN_FR_COAST_MS, H60_TURN_FR_MAX_LEAD}, {0, 0}},
    [DRIVE_RR] = {{0, 0}, {0, 0}},
};

static const struct turn_coast_config *turn_profile(void)
{
#ifdef H60_QEMU
    static const struct turn_coast_config uncalibrated = {0, 0};
    if (turn_test_coast_disabled) return &uncalibrated;
#endif
    /* Initial SEQ4 estimate from the FL trials. Keep it independent of
     * later calibration changes to individual wheels. */
    static const struct turn_coast_config initial = {
        H60_TURN_SEQ_COAST_MS, H60_TURN_SEQ_MAX_LEAD
    };
    const struct turn_coast_config *p = &turn_coast[turn_report_state.wheel][turn_report_state.reverse];
    return turn_report_state.sequence && !p->ms ? &initial : p;
}

/* Average over two real intervals to reduce frame jitter. */
static unsigned turn_coast_lead(unsigned step, unsigned gap)
{
    unsigned distance = step + turn_previous_step;
    unsigned ms = gap + turn_previous_gap;
    turn_previous_step = step;
    turn_previous_gap = gap;
    turn_report_state.speed_counts_10ms = distance * H60_SAMPLE_MS / ms;
    unsigned limit = H60_TURN_TOLERANCE / 2u;
    unsigned lead = step < limit ? step : limit;
    const struct turn_coast_config *profile = turn_profile();
    if (profile->ms)
    {
        unsigned prediction = distance * profile->ms / ms;
        if (prediction > profile->max_lead) prediction = profile->max_lead;
        if (prediction > lead) lead = prediction;
    }
    return lead;
}

static int turn_monitor(void)
{
    if (turn_switches_ok()) return 1;
    turn_fresh_ticks = 0;
    if (turn_pending())
        turn_fail_locked(TURN_SWITCH);
    return 0;
}

static void turn_midpoint(void)
{
    if (turn_monitor() && turn_active && turn_report_state.starts > turn_report_state.pin_high)
    {
        const struct drive_encoder *enc = turn_encoder();
        if (!enc) { turn_fail_locked(TURN_ROUTE); return; }
        const struct motor_route *r = &routes[enc->socket];
        uint32_t mask = 1u << turn_pin(r);
        uint32_t before = r->timer->CNT;
        uint32_t pe = GPIOE->IDR & MOTOR_E;
        uint32_t pb = GPIOB->IDR & MOTOR_B;
        uint32_t after = r->timer->CNT;
        if (before < turn_end(turn_width) - turn_width || after < before ||
            after >= turn_end(turn_width) || !(r->timer->CR1 & TIM_CR1_CEN))
            turn_fail_locked(TURN_SAMPLE);
        else if (pe != (r->port == GPIOE ? mask : 0u) || pb != (r->port == GPIOB ? mask : 0u))
            turn_fail_locked(TURN_ROUTE);
        else
            ++turn_report_state.pin_high;
    }
}

/* At an idle boundary, account for each completed pulse exactly once. */
static int turn_verify(const struct motor_route *r)
{
    if (!turn_ready_hw(r)) return 0;
    if (turn_report_state.starts != turn_report_state.confirmed)
    {
        uint32_t flags = TIM_SR_UIF | (TIM_SR_CC1IF << (turn_channel(r) - 1u));
        if (turn_report_state.starts != turn_report_state.pin_high ||
            (r->timer->SR & flags) != flags) return 0;
        r->timer->SR = ~flags;
        ++turn_report_state.confirmed;
    }
    return 1;
}

/* The IRQ and the interrupt-masked frame use the same last observation.
 * Never rebase the offset or discard back-and-forth travel between frames.
 * Preparation and the first pulse still require absolute stillness. */
static int turn_other_moved(unsigned i)
{
    uint16_t current = h60_counter(i);
    uint16_t previous = turn_raw[i];
    if (current == previous) return 0;
    turn_raw[i] = current;
    if (!turn_report_state.starts ||
        (turn_state != TURN_RUNNING && turn_state != TURN_SETTLING)) return 1;

    int step = drive_delta(current, previous);
    volatile struct h60_turn_motion *motion = &turn_report_state.other[i];
    motion->offset += step;
    motion->travel += (unsigned)(step < 0 ? -step : step);
    return motion->offset > H60_TURN_OTHER_MAX_OFFSET ||
           motion->offset < -H60_TURN_OTHER_MAX_OFFSET ||
           motion->travel > H60_TURN_OTHER_MAX_TRAVEL;
}

static enum h60_turn_result turn_guard_other_wheels(const struct drive_encoder *enc)
{
    if (!enc || !turn_encoders_ok()) return TURN_ROUTE;
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
        if (i != enc->socket && turn_other_moved(i)) return TURN_OTHER_WHEEL;
    return TURN_NONE;
}

/* Apply the encoder sign after modular subtraction. IRQ observations never
 * advance the selected wheel's baseline, only the 10 ms frame does. */
static int turn_signed_step(const struct drive_encoder *enc, uint16_t current)
{
    int step = drive_delta(current, turn_raw[enc->socket]) * enc->sign;
    return turn_report_state.reverse ? -step : step;
}

static enum h60_turn_result turn_guard_selected(const struct drive_encoder *enc)
{
    int step = turn_signed_step(enc, h60_counter(enc->socket));
    if (step < turn_last_step)
    {
        turn_report_state.reverse_step = step - turn_last_step;
        return TURN_REVERSE;
    }
    if (step > H60_TURN_MAX_STEP) return TURN_STEP;
    if (step && !turn_report_state.starts) return TURN_SAMPLE;
    turn_last_step = step;
    /* Preserve the hard target cap on every wheel. */
    int lead = turn_profile()->ms ? (int)turn_report_state.lead : 0;
    if (turn_report_state.progress + step >= turn_report_state.target - lead)
        turn_cutoff_pending = 1;
    return TURN_NONE;
}

/* IRQ and frame observations share a frame-relative baseline. Only a
 * verified, de-energized bridge can use the small rollback allowance. */
static int turn_check_coast(const struct drive_encoder *enc, uint16_t raw, int step)
{
    int delta = step - turn_last_step;
    if (!h60_locked()) { turn_fail_locked(TURN_ROUTE); return 0; }
    if (step < -H60_TURN_MAX_STEP || step > H60_TURN_MAX_STEP ||
        delta < -H60_TURN_MAX_STEP || delta > H60_TURN_MAX_STEP)
    {
        turn_fail_locked(TURN_STEP);
        return 0;
    }
    turn_last_step = step;
    if (delta) turn_coast_moved = 1;
    /* retreat = high-water position minus current position. Forward
     * travel can reduce this distance, but never the cumulative loss. */
    int retreat = (int)turn_report_state.retreat - delta;
    turn_report_state.retreat = retreat > 0 ? (unsigned)retreat : 0u;
    if (delta >= 0) return 1;
    if ((unsigned)retreat > turn_report_state.max_retreat)
        turn_report_state.max_retreat = (unsigned)retreat;
    turn_report_state.reverse_step = delta;
    turn_report_state.rollback += (unsigned)-delta;
    if (turn_report_state.rollback <= H60_TURN_ROLLBACK_MAX &&
        turn_report_state.retreat <= H60_TURN_RETREAT_MAX) return 1;

    /* Freeze the trip position. Continue passive coast measurement only. */
    turn_raw[enc->socket] = raw;
    turn_report_state.progress += step;
    turn_report_state.coast = turn_report_state.progress - turn_report_state.cutoff;
    turn_fail_locked(TURN_REVERSE);
    turn_observe_rollback = 1;
    turn_still_since = rt_tick_get();
    turn_settle_samples = 0;
    return 0;
}

static void turn_pulse_tick(void)
{
    if (!turn_monitor()) return;
    if (turn_fresh_ticks) --turn_fresh_ticks;
    if (turn_state == TURN_READY && turn_window && !--turn_window)
        turn_fail_locked(TURN_EXPIRED);
    if (!turn_pending()) return;
    if (!turn_fresh_ticks)
    {
        turn_fail_locked(TURN_WATCHDOG);
        return;
    }
    if (turn_state != TURN_READY &&
        rt_tick_get() - turn_group_start >= H60_TURN_TIMEOUT_MS)
    {
        turn_fail_locked(TURN_TIMEOUT);
        return;
    }
    if (turn_state == TURN_GAP)
    {
        if (!h60_locked() || !motor_pins_ok(0, 0) || !turn_encoders_ok()) turn_fail_locked(TURN_ROUTE);
        else
            for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
                if (h60_counter(i) != turn_raw[i]) { turn_fail_locked(TURN_OTHER_WHEEL); break; }
        return;
    }
    /* Watch the other encoders at the pulse rate even after cutoff.
     * The inactive path cannot touch the pulse generator or start a pulse. */
    if (!turn_active && turn_state != TURN_SETTLING) return;
    const struct drive_encoder *enc = turn_encoder();
    enum h60_turn_result fault = turn_guard_other_wheels(enc);
    if (fault != TURN_NONE)
    {
        turn_fail_locked(fault);
        return;
    }
    if (!turn_active)
    {
        uint16_t raw = h60_counter(enc->socket);
        turn_check_coast(enc, raw, turn_signed_step(enc, raw));
        return;
    }
    unsigned width = turn_report_state.duty_permille;
    const struct motor_route *r = &routes[enc->socket];
    fault = turn_guard_selected(enc);
    if (fault != TURN_NONE)
        turn_fail_locked(fault);
    else if (!turn_verify(r))
        turn_fail_locked(TURN_SAMPLE);
    else if (turn_report_state.starts >= H60_TURN_TIMEOUT_MS * H60_TURN_TICKS_PER_MS)
        turn_fail_locked(TURN_TIMEOUT);
    else if (turn_cutoff_pending)
        turn_settling_locked();
    else if (width < H60_TURN_MIN_PERMILLE || width > H60_TURN_MAX_PERMILLE)
        turn_fail_locked(TURN_SAMPLE);
    else
    {
        if (width != turn_width) turn_apply_width(r, width);
        r->timer->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
        ++turn_report_state.starts;
    }
}

static unsigned turn_read_steps(const struct drive_encoder *enc, int *step)
{
    *step = 0;
    unsigned moving = 0;
    if (enc)
    {
        uint16_t current = h60_counter(enc->socket);
        *step = turn_signed_step(enc, current);
        turn_raw[enc->socket] = current;
        if (*step) moving = 1u << enc->socket;
    }
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
        if ((!enc || i != enc->socket) && turn_other_moved(i)) moving |= 1u << i;
    return moving;
}

static int turn_still(int step, uint32_t now_ms)
{
    if (step)
    {
        turn_settle_samples = 0;
        turn_still_since = now_ms;
        return 0;
    }
    return ++turn_settle_samples >= H60_TURN_SETTLE_SAMPLES &&
           now_ms - turn_still_since >= H60_TURN_SETTLE_MS;
}

/* Called with interrupts masked, after a fresh, motion-free observation.
 * A sequence has one deadline, including all coasts and locked gaps. */
static void turn_begin(unsigned sequence, unsigned wheel, int reverse, int target)
{
    turn_report_state = (struct h60_turn_report){
        .sequence = sequence, .wheel = wheel, .reverse = reverse, .target = target, .error = -target
    };
    turn_prepare_hw(&routes[drive_encoders[wheel].socket], H60_TURN_START_PERMILLE);
    turn_active = 1;
    turn_window = 0;
    turn_checkpoint = turn_last_step = 0;
    turn_previous_step = turn_previous_gap = 0;
    turn_observe_rollback = turn_coast_moved = 0;
    turn_start_ms = rt_tick_get();
    if (sequence <= 1) turn_group_start = turn_start_ms;
    turn_last_progress_ms = turn_start_ms;
    turn_settle_samples = 0;
    turn_report_state.result = TURN_ACTIVE;
    turn_report_state.duty_permille = H60_TURN_START_PERMILLE;
    turn_state = TURN_RUNNING;
}

static void turn_complete(uint32_t now_ms)
{
    turn_report_state.result = TURN_DONE_RESULT;
    unsigned n = turn_report_state.sequence;
    if (n)
    {
        if (n > DRIVE_WHEELS || n != turn_completed + 1 ||
            turn_order[n - 1] != turn_report_state.wheel || turn_report_state.reverse ||
            turn_report_state.target != H60_TURN_COUNTS_PER_REV)
        {
            turn_fail_locked(TURN_ROUTE);
            return;
        }
        turn_history[n - 1] = turn_report_state;
        turn_history[n - 1].phase = TURN_DONE;
        turn_completed = n;
        if (n < DRIVE_WHEELS)
        {
            turn_gap_since = now_ms;
            turn_report_state.result = TURN_ACTIVE;
            turn_state = TURN_GAP;
            return;
        }
    }
    turn_state = TURN_DONE;
}

static void turn_update_frame(struct h60_panel *panel, const struct h60_vin *vin,
                              int imu_ready, uint32_t sample, uint32_t now_ms)
{
    if (panel && (panel->stop || panel->pressed)) turn_stop_latched = 1;
    if (panel && turn_stop_latched) panel->stop = 1;
    int service = turn_switches_ok() && panel && panel->service && panel->released &&
                  !panel->sound && !panel->debounce[DIP_SERVICE] && !panel->debounce[DIP_SOUND];
    if (!turn_active && (!h60_locked() || !motor_pins_ok(0, 0)))
    {
        turn_observe_rollback = 0;
        if (turn_state == TURN_FAULT || turn_state == TURN_STOPPED) turn_motor_off();
        else turn_fail_locked(TURN_ROUTE);
        return;
    }
    int valid = service && !panel->faults && imu_ready == 1 && turn_vin_ok(vin) &&
                turn_clock_ok() && turn_encoders_ok();
    const struct drive_encoder *enc = turn_encoder();
    int step;
    unsigned moved = turn_read_steps(enc, &step);
    uint32_t previous = turn_last_sample;
    uint32_t gap = now_ms - turn_last_frame_ms;
    turn_last_frame_ms = now_ms;
    turn_last_sample = sample;
    turn_frame_valid = valid && !moved;
    turn_fresh_ticks = valid ? H60_TURN_WATCHDOG_TICKS : 0;
    int continuous = sample == previous + 1u && gap && gap < 2u * H60_SAMPLE_MS;
    /* After a coast reversal, freeze the fault and its position. Only the
     * passive measurement may continue. Never return to a drive state. */
    if (turn_state == TURN_FAULT && turn_observe_rollback)
    {
        if (!enc || !valid || !continuous || now_ms - turn_start_ms >= H60_TURN_TIMEOUT_MS ||
            step < -H60_TURN_MAX_STEP || step > H60_TURN_MAX_STEP)
        {
            turn_observe_rollback = 0;
            return;
        }
        turn_report_state.coast += step;
        if (turn_still(step, now_ms))
        {
            turn_report_state.settled = 1;
            turn_observe_rollback = 0;
        }
        return;
    }
    if (!turn_pending()) return;
    if (!enc || !valid)
    {
        turn_fail_locked(service && !imu_ready ? TURN_IMU : turn_invalid_result(panel, vin, service));
        return;
    }
    if (!continuous)
    {
        turn_fail_locked(TURN_SAMPLE);
        return;
    }
    if (turn_state == TURN_READY)
    {
        if (now_ms - turn_ready_since >= H60_TURN_WINDOW_MS) turn_fail_locked(TURN_EXPIRED);
        else if (moved) turn_fail_locked(TURN_OTHER_WHEEL);
        return;
    }

    if (now_ms - turn_group_start >= H60_TURN_TIMEOUT_MS)
    {
        turn_fail_locked(TURN_TIMEOUT);
        return;
    }
    if (turn_state == TURN_GAP)
    {
        unsigned n = turn_report_state.sequence;
        if (moved) turn_fail_locked(TURN_OTHER_WHEEL);
        else if (!n || n >= DRIVE_WHEELS || n != turn_completed) turn_fail_locked(TURN_ROUTE);
        else if (now_ms - turn_gap_since >= H60_TURN_GAP_MS)
            turn_begin(n + 1, turn_order[n], 0, H60_TURN_COUNTS_PER_REV);
        return;
    }
    turn_report_state.elapsed_ms = now_ms - turn_start_ms;
    if (turn_state == TURN_SETTLING && !turn_check_coast(enc, turn_raw[enc->socket], step))
        return;
    turn_report_state.progress += step;
    turn_report_state.error = turn_report_state.progress - turn_report_state.target;
    int last_step = turn_last_step;
    turn_last_step = 0;
    if (turn_state == TURN_SETTLING)
        turn_report_state.coast = (int)turn_report_state.progress - turn_report_state.cutoff;
    if (step < last_step)
    {
        turn_report_state.reverse_step = step - last_step;
        turn_fail_locked(TURN_REVERSE);
    }
    else if (step > H60_TURN_MAX_STEP) turn_fail_locked(TURN_STEP);
    else if (step && !turn_report_state.starts) turn_fail_locked(TURN_SAMPLE);
    else if (moved & ~(1u << enc->socket)) turn_fail_locked(TURN_OTHER_WHEEL);
    else if (turn_state == TURN_RUNNING)
    {
        if (turn_report_state.progress - turn_checkpoint >= H60_TURN_MIN_PROGRESS)
        {
            turn_last_progress_ms = now_ms;
            turn_checkpoint = turn_report_state.progress;
        }
        else if (now_ms - turn_last_progress_ms >= H60_TURN_STALL_MS)
        {
            turn_fail_locked(TURN_STALL);
            return;
        }
        int remaining = (int)-turn_report_state.error;
        turn_report_state.lead = turn_coast_lead((unsigned)step, gap);
        if (remaining <= (int)turn_report_state.lead)
        {
            const struct motor_route *r = &routes[enc->socket];
            /* If the last one-shot is still in flight, inhibit all further
             * starts and verify its edge and update flags next slot. Faults
             * and emergency stops always cut the output immediately. */
            if (!turn_report_state.starts)
                turn_fail_locked(TURN_SAMPLE);
            else if (r->timer->CR1 & TIM_CR1_CEN)
                turn_cutoff_pending = 1;
            else if (!turn_verify(r))
                turn_fail_locked(TURN_SAMPLE);
            else
                turn_settling_locked();
        }
        else
            turn_report_state.duty_permille = turn_duty_for_remaining((unsigned)remaining);
    }
    else if (turn_still(step || turn_coast_moved, now_ms))
    {
        int error = turn_report_state.error;
        int tolerance = H60_TURN_TOLERANCE_FOR(turn_report_state.target);
        turn_report_state.settled = 1;
        if (!turn_report_state.starts || turn_report_state.confirmed != turn_report_state.starts ||
            turn_report_state.pin_high != turn_report_state.starts)
            turn_fail_locked(TURN_SAMPLE);
        else if (error > tolerance || error < -tolerance)
            turn_fail_locked(TURN_RANGE);
        else turn_complete(now_ms);
    }
    turn_coast_moved = 0;
}

void h60_turn_update(struct h60_panel *panel, const struct h60_vin *vin,
                     int imu_ready, uint32_t sample, uint32_t now_ms)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    turn_update_frame(panel, vin, imu_ready, sample, now_ms);
    __set_PRIMASK(saved);
}

enum h60_turn_phase h60_turn_phase(void)
{
    return turn_stop_latched ? TURN_STOPPED : turn_state;
}

struct h60_turn_report h60_turn_report(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    struct h60_turn_report snapshot = turn_report_state;
    snapshot.phase = h60_turn_phase();
    __set_PRIMASK(saved);
    return snapshot;
}

/* Slots are published once and never reused until power-on reset. */
int h60_turn_completed(unsigned index, struct h60_turn_report *out)
{
    if (index >= DRIVE_WHEELS || index >= turn_completed || !out) return 0;
    *out = turn_history[index];
    return 1;
}

#endif
static int turn_word(const char *a, const char *b)
{
    if (!a) return 0;
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH)
int h60_turn_command(int argc, char **argv)
{
    int named = argv && argc > 0 && turn_word(argv[0], "h60_turn");
    int stop = named && argc == 2 && turn_word(argv[1], "stop");
    int prepare = named && argc == 6 && turn_word(argv[1], "prepare") &&
                  turn_word(argv[5], "BATTERY_ONLY");
    int fire = named && argc == 5 && turn_word(argv[1], "fire");
    unsigned wheel = DRIVE_WHEELS;
    int reverse = 0, target = 0;
    unsigned sequence = 0;
    if (prepare || fire)
    {
        reverse = turn_word(argv[3], "REV");
        if (turn_word(argv[4], "180")) target = H60_TURN_HALF_REV;
        if (turn_word(argv[4], "360")) target = H60_TURN_COUNTS_PER_REV;
        if (target == H60_TURN_COUNTS_PER_REV && turn_word(argv[3], "FWD") &&
            turn_word(argv[2], "SEQ4"))
        {
            sequence = 1;
            wheel = turn_order[0];
        }
        else if (target && (reverse || turn_word(argv[3], "FWD")))
            for (wheel = 0; wheel < DRIVE_WHEELS; ++wheel)
                if (turn_word(argv[2], drive_encoders[wheel].wheel)) break;
    }
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    int accepted = 0;
    uint32_t now = rt_tick_get();
    if (stop)
    {
        turn_stop_latched = 1;
        if (turn_state != TURN_FAULT && turn_state != TURN_DONE)
            turn_fail_locked(TURN_CANCELLED);
        turn_state = TURN_STOPPED;
        accepted = 1;
    }
    else if (turn_state == TURN_READY && now - turn_ready_since >= H60_TURN_WINDOW_MS)
        turn_fail_locked(TURN_EXPIRED);
    else if (wheel < DRIVE_WHEELS &&
             ((prepare && turn_state == TURN_IDLE) ||
              (fire && turn_state == TURN_READY && sequence == turn_report_state.sequence &&
               wheel == turn_report_state.wheel &&
               reverse == turn_report_state.reverse && target == turn_report_state.target)) &&
             turn_switches_ok() && turn_frame_valid && turn_fresh_ticks && h60_locked() &&
             now - turn_last_frame_ms < 2u * H60_SAMPLE_MS &&
             turn_clock_ok() && motor_pins_ok(0, 0) && turn_encoders_ok())
    {
        /* Capture the exact raw origin on fire. A rejected attempt cannot
         * consume movement and permit immediate re-arming on the same frame. */
        int unused;
        if (turn_read_steps(turn_encoder(), &unused)) turn_frame_valid = 0;
        else if (prepare)
        {
            turn_report_state = (struct h60_turn_report){
                .sequence = sequence, .wheel = wheel, .reverse = reverse, .target = target, .error = -target
            };
            turn_ready_since = now;
            turn_window = H60_TURN_WINDOW_MS * H60_TURN_TICKS_PER_MS;
            turn_state = TURN_READY;
            accepted = 1;
        }
        else if (turn_window)
        {
            turn_begin(sequence, wheel, reverse, target);
            accepted = 1;
        }
    }
    if (!accepted && turn_pending())
        turn_fail_locked(TURN_CANCELLED);
    __set_PRIMASK(saved);
    return accepted;
}

#ifdef H60_MOTOR_BENCH
/* Synthetic reset is deliberately unavailable in every hardware build. */
void h60_test_turn_reset(void)
{
#ifdef H60_QEMU
    turn_test_coast_disabled = 0;
#endif
    safe_pins();
    turn_motor_off();
    turn_stop_latched = turn_frame_valid = 0;
    turn_observe_rollback = 0;
    turn_completed = 0;
    turn_fresh_ticks = turn_window = 0;
    turn_state = TURN_IDLE;
    turn_report_state = (struct h60_turn_report){.wheel = DRIVE_WHEELS};
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i) turn_raw[i] = 0;
}
void h60_test_turn_tick(int midpoint)
{
    if (midpoint) turn_midpoint();
    else turn_pulse_tick();
}
#endif
#endif

#endif /* shared motion helpers */

#if defined(H60_MOVE_BUILD) || defined(H60_MOTOR_BENCH)
/* Both front bridges share TIM1. PWM2 channels end together and have
 * independent compares. Keep very short requests observable at the middle
 * tick by distributing minimum-width pulses across the 4 kHz slots. */
enum { MOVE_END = 600, MOVE_MIN_WIDTH = 200, MOVE_TIMER_HZ = MOVE_PWM_HZ * 1000 };
_Static_assert(MOVE_BREAKAWAY_MS > H60_SAMPLE_MS && MOVE_BREAKAWAY_MS < MOVE_STALL_MS &&
               MOVE_BREAKAWAY_SPEED == (int)DRIVE_MAX_SPEED,
               "Invalid MOVE breakaway window");
_Static_assert((int)DRIVE_RECOVER_DEADLINE_MS <= MOVE_STALL_MS &&
               MOVE_MAX_MS <= UINT16_MAX, "Invalid MOVE recovery or diagnostic range");
_Static_assert(DRIVE_MAX_DUTY <= 400 && (int)MOVE_END > DRIVE_MAX_DUTY &&
               MOVE_END - MOVE_MIN_WIDTH < 500 && MOVE_END > 500 &&
               MOVE_IRQ_HZ == 2 * MOVE_TICKS_MS * RT_TICK_PER_SECOND &&
               84000000 % MOVE_TIMER_HZ == 0, "Unsafe MOVE timing");

static struct {
    volatile struct move_report report;
    struct drive_motion control;
    struct drive_guard guard[DRIVE_WHEELS];
    uint32_t last_ms, sample, prepared, started, keep, progress_ms[DRIVE_WHEELS];
    uint32_t ended, quiet;
    int checkpoint[DRIVE_WHEELS], vector[DRIVE_WHEELS], direct;
    uint16_t raw[DRIVE_SOCKETS];
    unsigned travel[DRIVE_WHEELS], credit[DRIVE_WHEELS], width[DRIVE_WHEELS];
    unsigned still, budget, slots, observed;
    int initialized, enabled, stop, cutoff;
#ifdef H60_HAS_START_TRACE
    /* Append only. Preserve the MOVE/7 control area for post-stop comparison. */
    volatile struct move_trace_row start_trace[MOVE_TRACE_ROWS];
    volatile unsigned cursor;
#endif
} move;
#ifdef H60_HAS_START_TRACE
#ifdef H60_HAS_MOVE10
_Static_assert(__builtin_offsetof(__typeof__(move), start_trace) == 656 &&
               sizeof(move) == 996, "Review QEMU telemetry");
#else
_Static_assert(__builtin_offsetof(__typeof__(move), start_trace) == 652 &&
               sizeof(move) == 992, "Review MOVE/8 post-stop decoder");
#endif
#endif
#ifdef H60_MOTOR_BENCH
static int start_selected, link_selected, move9_selected, move10_selected;
void (*h60_test_move9_precommit)(void);
#elif defined(H60_START_BUILD)
#define start_selected 1
#else
#define start_selected 0
#endif
#ifndef H60_MOTOR_BENCH
#ifdef H60_LINK_BUILD
#define link_selected 1
#else
#define link_selected 0
#endif
#ifdef H60_HAS_MOVE10
#define move10_selected 1
#endif
#ifdef H60_HAS_MOVE9
#define move9_selected 1
#else
#define move9_selected 0
#endif
#endif
#ifdef H60_HAS_MOVE9
static struct {
    volatile struct move9_report report;
    int peak[DRIVE_WHEELS];
    unsigned mask;
} move9;
_Static_assert(sizeof(move9) == 132 && MOVE9_RETREAT_LIMIT <= MOVE9_ROLLBACK_LIMIT,
               "Review MOVE/9 telemetry and rollback limits");

/* Copy both parts at one instant. UART printing must happen after unlock. */
void h60_move9_snapshot(struct move_report *base, struct move9_report *detail)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    *base = move.report;
    if (detail) *detail = move9.report;
    __set_PRIMASK(saved);
}
#endif
#ifdef H60_HAS_MOVE10
static struct {
    volatile unsigned cursor, ticks;
    uint16_t adc, handoff_ms;
    struct move10_row rows[MOVE10_ROWS];
} move10;
_Static_assert(sizeof(struct move10_row) == 48 && sizeof(move10) == 10764 &&
               MOVE_MAX_MS * MOVE_TICKS_MS <= UINT16_MAX &&
               MOVE_MAX_MS * MOVE_TICKS_MS * DRIVE_MAX_DUTY <= UINT32_MAX,
               "Review FR trace bounds");

/* Single-shot buffer. Only the already serialized control, cutoff and coast
 * paths write. Never read a peripheral, format text or divide in this path.
 * The sample can predate the commit. The next row closes the PWM interval. */
static void move10_record(enum move10_stage stage, uint32_t now, const struct drive_feedback *f)
{
    const unsigned w = DRIVE_FR;
    unsigned i = move10.cursor;
    if (!move10_selected || !move.report.target[w] || i >= MOVE10_ROWS) return;
    struct move10_row *r = &move10.rows[i];
    r->ms = now - move.started;
    r->sample_ms = f ? f->sample_ms - move.started : UINT16_MAX;
    r->phase = move.report.phase;
    r->stage = stage;
    r->settle = move.report.settle;
    r->target = move.report.target[w];
    r->adc = move10.adc;
    r->raw = f ? f->raw[DRIVE_MA] : move.raw[DRIVE_MA];
    r->count = move.report.count[w];
    r->sent = move.report.sent[w];
    r->verified = move.report.verified[w];
    r->ticks = move10.ticks;
    r->exit = move9.report.exit[w];
    r->handoff_ms = move10.handoff_ms;
    /* Each row starts zeroed in BSS and is written only once. */
    if (f)
    {
        r->step = f->step[w];
        r->speed = move.report.speed[w];
        if (stage != MOVE10_COAST)
        {
            r->goal = move.report.goal[w];
            r->error = r->goal - r->speed;
            r->trim = move.control.fr_trim;
            r->integral = move.control.pid[w].integral;
            r->request = move.control.fr_request;
            r->limited = move.control.duty[w];
            r->duty = move.report.duty[w];
        }
    }
    __DMB();
    move10.cursor = i + 1u;
}

/* Never publish a live buffer. One terminal ticket per boot, no re-arm. */
unsigned h60_move10_rows(void)
{
    if ((move.report.phase != MOVE_DONE && move.report.phase != MOVE_FAULT) ||
        move.report.settle == MOVE_COAST || !h60_locked()) return 0;
    return move10.cursor;
}

const struct move10_row *h60_move10_row(unsigned index)
{
    return index < h60_move10_rows() && index < MOVE10_ROWS ? &move10.rows[index] : 0;
}
#endif
#ifdef H60_HAS_START_CLOCK
_Static_assert(START_PULSES == 120 && (int)START_DUTY == DRIVE_MAX_DUTY &&
               START_MS < (int)MOVE_STALL_MS, "Independent launch limits");
#endif
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
static volatile struct h60_start_timing start_timing;

struct h60_start_timing h60_start_timing(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    struct h60_start_timing t = start_timing;
    __set_PRIMASK(saved);
    return t;
}
#endif
#ifdef H60_HAS_QUAD
_Static_assert(DRIVE_WHEELS == 4 && DRIVE_MAX_DUTY == H60_TURN_START_PERMILLE &&
               H60_TURN_MAX_PERMILLE <= 400u && H60_TURN_MIN_PERMILLE >= MOVE_MIN_WIDTH &&
               H60_TURN_MIN_PERMILLE <= H60_TURN_START_PERMILLE &&
               (int)QUAD_END > DRIVE_MAX_DUTY && QUAD_END - H60_TURN_MIN_PERMILLE < 500 &&
               QUAD_END < MOVE_TIMER_HZ / MOVE_PWM_HZ &&
               QUAD_LIMIT_MS * MOVE_TICKS_MS < UINT16_MAX &&
               QUAD_LIMIT_MS * MOVE_TICKS_MS * MOVE_SLOT_LIMIT < INT32_MAX &&
               MOVE_STALL_MS == H60_TURN_STALL_MS && MOVE_PROGRESS == H60_TURN_MIN_PROGRESS,
               "Unsafe four-channel angle trial");
static struct {
    volatile struct quad_report report;
    struct quad_row rows[QUAD_ROWS];
    int peak[DRIVE_WHEELS], previous[DRIVE_WHEELS];
    uint32_t quiet[DRIVE_WHEELS];
} quad;

void h60_quad_snapshot(struct move_report *base, struct quad_report *detail)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    *base = move.report;
    if (detail) *detail = quad.report;
    __set_PRIMASK(saved);
}

/* The trace is immutable once all timers are off. Never stream at speed. */
const struct quad_row *h60_quad_row(unsigned index)
{
    if (h60_move_running() || !h60_locked() || index >= quad.report.rows || index >= QUAD_ROWS)
        return 0;
    return &quad.rows[index];
}

static void quad_sample(uint32_t now, const struct h60_vin *vin, const struct drive_feedback *f)
{
    unsigned ms = now - move.started, i = quad.report.rows;
    if (ms > MOVE_STALL_MS || i >= QUAD_ROWS) return;
    struct quad_row *row = &quad.rows[i];
    row->ms = ms;
    row->adc = vin ? vin->raw : 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        const struct drive_encoder *e = &drive_encoders[w];
        row->count[w] = move.report.count[w] + e->sign * drive_delta(f->raw[e->socket], move.raw[e->socket]);
        row->duty[w] = move.report.duty[w];
    }
    quad.report.rows = i + 1;
}

#ifdef H60_MOTOR_BENCH
static int quad_selected;
#else
#define quad_selected 1
#endif
#else
#define quad_selected 0
#endif

/* A shared ARR keeps the fronts in phase. QUAD's initial high interval
 * matches TURN/10 (CCR=300, ARR=699), even when all four channels fire. */
static unsigned move_period(void)
{
#ifdef H60_HAS_QUAD
    if (quad_selected) return QUAD_END;
#endif
    return MOVE_END;
}

static TIM_TypeDef *const move_timers[] = {TIM1, TIM9, TIM12};
static const struct motor_route *move_route(unsigned w)
{
    return &routes[drive_encoders[w].socket];
}

static int move_sign(unsigned w)
{
    int v = move.control.target[w];
    return (v > 0) - (v < 0);
}

/* MOVE/6 trials MD/IN2 for positive RL. RR retains the verified MC/IN2.
 * Keep vehicle signs and the encoder map unchanged. Zero enables neither pin. */
static unsigned move_in2(unsigned w)
{
    int sign = move_sign(w);
    return (w == DRIVE_RL || w == DRIVE_RR) ? sign > 0 : sign < 0;
}

static unsigned move_pin(unsigned w)
{
    const struct motor_route *r = move_route(w);
    return move_in2(w) ? r->in2 : r->in1;
}

static unsigned move_ch(unsigned w)
{
    return move_route(w)->first_channel + move_in2(w);
}

static volatile uint32_t *move_compare(unsigned w)
{
    TIM_TypeDef *tim = move_route(w)->timer;
    switch (move_ch(w))
    {
    case 1: return &tim->CCR1;
    case 2: return &tim->CCR2;
    case 3: return &tim->CCR3;
    default: return &tim->CCR4;
    }
}

static unsigned move_psc(TIM_TypeDef *tim)
{
    return (tim == TIM12 ? 84000000u : 168000000u) / MOVE_TIMER_HZ - 1u;
}

static void move_configure(void)
{
    for (unsigned i = 0; i < 3; ++i)
    {
        TIM_TypeDef *tim = move_timers[i];
        motor_timer_reset(tim);
        tim->CR1 = TIM_CR1_OPM;
        tim->PSC = move_psc(tim);
        tim->ARR = move_period() - 1;
        tim->CCMR1 = TIM_CCMR1_OC1M | TIM_CCMR1_OC2M;
        if (tim == TIM1) tim->CCMR2 = TIM_CCMR2_OC3M | TIM_CCMR2_OC4M;
        tim->CCER = 0;
        tim->EGR = TIM_EGR_UG;
        tim->SR = 0;
    }
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (!move_sign(w)) continue;
        const struct motor_route *r = move_route(w);
        *move_compare(w) = move_period(); /* CCR > ARR: low until a nonzero request */
        r->timer->CCER |= TIM_CCER_CC1E << (4u * (move_ch(w) - 1u));
        unsigned pin = move_pin(w), shift = (pin % 8u) * 4u;
        volatile uint32_t *af = &r->port->AFR[pin / 8u];
        *af = (*af & ~(15u << shift)) | ((uint32_t)r->af << shift);
        gpio_mode(r->port, pin, 2, 2);
    }
    TIM1->BDTR = TIM_BDTR_MOE;
    move.enabled = 1;
}

static int move_hardware_ok(void)
{
    if ((RCC->AHB1ENR & MOTOR_PINS) != MOTOR_PINS ||
        (RCC->APB2ENR & MOTOR_TIMERS_APB2) != MOTOR_TIMERS_APB2 ||
        !(RCC->APB1ENR & RCC_APB1ENR_TIM12EN) ||
        ((GPIOE->IDR | GPIOE->ODR | GPIOE->OTYPER) & MOTOR_E) ||
        ((GPIOB->IDR | GPIOB->ODR | GPIOB->OTYPER) & MOTOR_B) ||
        TIM1->BDTR != TIM_BDTR_MOE || TIM1->RCR || TIM1->CR2 ||
        TIM1->CCMR2 != (TIM_CCMR2_OC3M | TIM_CCMR2_OC4M)) return 0;
    unsigned enable[3] = {0}, flags[3] = {0};
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        const struct motor_route *r = move_route(w);
        for (unsigned side = 0; side < 2; ++side)
        {
            unsigned pin = side ? r->in2 : r->in1;
            int active = move_sign(w) && move_pin(w) == pin;
            if (((r->port->MODER >> (2 * pin)) & 3u) != (active ? 2u : 1u) ||
                ((r->port->PUPDR >> (2 * pin)) & 3u) != 2u) return 0;
            if (active && ((r->port->AFR[pin/8] >> (4 * (pin%8))) & 15u) != r->af)
                return 0;
        }
        if (!move_sign(w)) continue;
        unsigned i = r->timer == TIM1 ? 0 : r->timer == TIM9 ? 1 : 2;
        unsigned shift = move_ch(w) - 1u;
        enable[i] |= TIM_CCER_CC1E << (4 * shift);
        if (*move_compare(w) != move_period() - move.width[w]) return 0;
        if (move.width[w]) flags[i] |= TIM_SR_UIF | (TIM_SR_CC1IF << shift);
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        TIM_TypeDef *tim = move_timers[i];
        if (tim->CR1 != TIM_CR1_OPM || tim->CNT || tim->SMCR || tim->DIER ||
            tim->PSC != move_psc(tim) || tim->ARR != move_period() - 1 ||
            tim->CCMR1 != (TIM_CCMR1_OC1M | TIM_CCMR1_OC2M) || tim->CCER != enable[i] ||
            (tim->SR & flags[i]) != flags[i]) return 0;
    }
    if (move.observed != move.report.pulses) return 0;
    move.report.confirmed = move.report.pulses;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        move.report.verified[w] = move.report.sent[w];
    return 1;
}

static int move_high_ok(void)
{
    unsigned pe = 0, pb = 0;
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
    unsigned fr_count = 0;
#endif
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (!move.width[w]) continue;
        const struct motor_route *r = move_route(w);
        unsigned count = r->timer->CNT;
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
        if (start_selected && w == DRIVE_FR) fr_count = count;
#endif
        if (count < move_period() - move.width[w] || count >= move_period() ||
            r->timer->CR1 != (TIM_CR1_OPM | TIM_CR1_CEN)) return 0;
        if (r->port == GPIOE) pe |= 1u << move_pin(w);
        else pb |= 1u << move_pin(w);
    }
#ifdef H60_HAS_QUAD
    if (quad_selected)
    {
        /* Keep the other three observations even if a pad is missing.
         * Snapshot each port once so diagnostics and the interlock agree. */
        unsigned e = GPIOE->IDR & MOTOR_E, b = GPIOB->IDR & MOTOR_B;
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            const struct motor_route *r = move_route(w);
            unsigned level = r->port == GPIOE ? e : b;
            unsigned expected = r->port == GPIOE ? pe : pb;
            if ((level ^ expected) & ((1u << r->in1) | (1u << r->in2)))
                quad.report.pin_fault |= 1u << w;
            if (move.width[w] && (level & (1u << move_pin(w))))
                quad.report.high[w] = move.report.sent[w];
        }
        if (e != pe || b != pb) return 0;
    }
    else
#endif
    if ((GPIOE->IDR & MOTOR_E) != pe || (GPIOB->IDR & MOTOR_B) != pb) return 0;
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
    if (start_selected && fr_count)
    {
        if (!start_timing.observed || fr_count < start_timing.min_cnt) start_timing.min_cnt = fr_count;
        if (fr_count > start_timing.max_cnt) start_timing.max_cnt = fr_count;
        ++start_timing.observed;
    }
#endif
    move.observed = move.report.pulses;
    return 1;
}

#ifdef H60_HAS_MOVE9
/* Called once, before the first timer is enabled. Do not apply the tested
 * +80 launch to reduced, mixed-speed or reverse vectors. Bits only clear. */
static unsigned move9_launch_mask(void)
{
    unsigned mask = 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (!move.control.target[w]) continue;
        if (move.control.target[w] != MOVE_BREAKAWAY_SPEED) return 0;
        mask |= 1u << w;
    }
    return mask;
}

/* The speed loop has already calculated a fallback for every channel.
 * Switch at a slot boundary, even if the 30 ms control frame is late. */
static void move9_handoff(void)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (!(move9.mask & (1u << w))) continue;
        enum move9_exit why;
        if (move.report.reverse[w]) why = MOVE9_BACK;
        else if (move.report.speed[w] >= MOVE_BREAKAWAY_SPEED) why = MOVE9_SPEED;
        else if (move.report.along[w] >= MOVE9_LAUNCH_COUNTS) why = MOVE9_COUNTS;
        else if (move.slots > START_PULSES) why = MOVE9_TIME;
        else continue;
        move9.mask &= ~(1u << w);
        move9.report.exit[w] = why;
#ifdef H60_HAS_MOVE10
        if (move10_selected && w == DRIVE_FR) move10.handoff_ms = move.report.elapsed;
#endif
        move9.report.handoff_count[w] = move.report.along[w];
        move9.report.handoff[w] = move.report.duty[w] = move.control.duty[w];
    }
    if (!move9.mask) RCC->APB1ENR &= ~RCC_APB1ENR_TIM6EN;
}
#endif

static int move_output(void)
{
    unsigned gates = 0;
    /* Wait for the slowest requested channel to earn its first pulse.
     * Preserve every channel's credit and skip deliberately idle wheels. */
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
    if (start_selected)
    {
        /* A diagnostic is a separate profile. No wheel, duration or duty
         * comes from the wire. Verify the full vector before every pulse. */
        if (move.slots > START_PULSES || move.report.pulses + 1 != move.slots) return 0;
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            if (move_sign(w) != (w == DRIVE_FR) ||
                move.report.duty[w] != (w == DRIVE_FR ? START_DUTY : 0)) return 0;
    }
    else
#endif
#ifdef H60_HAS_MOVE9
    if (move9_selected && move9.mask)
    {
        if (move.report.phase != MOVE_RUN || move.slots > START_PULSES) return 0;
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            if ((move9.mask & (1u << w)) &&
                (move.control.target[w] != MOVE_BREAKAWAY_SPEED ||
                 move.report.duty[w] != START_DUTY || move.report.sent[w] + 1 != move.slots))
                return 0;
    }
    else
#endif
    if (!quad_selected && !move.report.pulses)
    {
        int together = 1;
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            if (!move_sign(w)) continue;
            int duty = move_sign(w) * move.report.duty[w];
            if (duty < 0 || duty > DRIVE_DUTY_STEP) return 0;
            move.credit[w] += duty;
            if (!duty || move.credit[w] < MOVE_MIN_WIDTH) together = 0;
        }
        if (!together) return 1;
    }
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int duty = move_sign(w) * move.report.duty[w];
        if (duty < 0 || duty > DRIVE_MAX_DUTY || (!move_sign(w) && move.report.duty[w]))
            return 0;
#ifdef H60_HAS_QUAD
        if (quad_selected)
        {
            int cut = (quad.report.cut >> w) & 1u;
            if (move.control.target[w] != 1 - cut || (cut ? duty != 0 :
                (duty < (int)H60_TURN_MIN_PERMILLE || duty > (int)H60_TURN_MAX_PERMILLE ||
                 move.report.sent[w] + 1 != move.slots))) return 0;
        }
#endif
        unsigned width = duty;
        if (!duty || duty >= MOVE_MIN_WIDTH) move.credit[w] = 0;
        else
        {
            if (move.report.pulses) move.credit[w] += duty;
            width = move.credit[w] >= MOVE_MIN_WIDTH ? MOVE_MIN_WIDTH : 0;
            move.credit[w] -= width;
        }
        move.width[w] = width;
        if (move_sign(w)) *move_compare(w) = move_period() - width;
        if (width)
        {
            TIM_TypeDef *t = move_route(w)->timer;
            gates |= t == TIM1 ? 1u : t == TIM9 ? 2u : 4u;
        }
    }
    if (gates)
    {
        TIM1->SR = TIM9->SR = TIM12->SR = 0;
        if (gates & 1u) TIM1->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
        if (gates & 2u) TIM9->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
        if (gates & 4u) TIM12->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
        ++move.report.pulses;
#ifdef H60_HAS_MOVE10
        /* Only after the one-shot is started. A later failed verification
         * leaves sent > verified and must not be counted as a good pulse. */
        if (move10_selected) move10.ticks += move.width[DRIVE_FR];
#endif
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            if (move.width[w])
            {
                ++move.report.sent[w];
#ifdef H60_HAS_MOVE9
                if (move9_selected && (move9.mask & (1u << w))) ++move9.report.launch[w];
#endif
                int duty = move.report.duty[w];
                if (duty < 0) duty = -duty;
                if (duty > move.report.peak_duty[w]) move.report.peak_duty[w] = duty;
            }
    }
    return 1;
}

int h60_move_running(void)
{
    return move.report.phase == MOVE_RUN || move.report.phase == MOVE_SLOW;
}

static int move_pending(void)
{
    return move.report.phase == MOVE_READY || h60_move_running();
}

/* The last observed edge is shared by the ISR and the 10 ms task. Use
 * live counters here: the task's snapshot can predate an ISR cutoff. */
static int move_delta(unsigned w)
{
    const struct drive_encoder *enc = &drive_encoders[w];
    uint16_t raw = h60_counter(enc->socket);
    int d = drive_delta(raw, move.raw[enc->socket]) * enc->sign;
    move.raw[enc->socket] = raw;
    move.report.count[w] += d;
    return d;
}

static void move_peak(const struct drive_feedback *f)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int rpm = f->rpm_x100[w], prev = move.report.peak_rpm_x100[w];
        if ((rpm < 0 ? -rpm : rpm) > (prev < 0 ? -prev : prev))
            move.report.peak_rpm_x100[w] = rpm;
    }
}

/* Preserve the first fault. A failed measurement after a nominal cutoff
 * must not leave a successful trial in the diagnostic profiles. */
static void trial_coast_fault(enum move_reason reason, unsigned wheel)
{
    if ((start_selected || link_selected || move9_selected || quad_selected) && move.report.phase == MOVE_DONE)
    {
        move.report.phase = MOVE_FAULT;
        move.report.reason = reason;
        move.report.wheel = wheel;
#ifdef H60_HAS_MOVE10
        move10_record(MOVE10_FAULT, rt_tick_get(), 0);
#endif
    }
}

/* The last edge at cutoff still belongs to the powered interval. */
static enum move_reason move_drive_delta(unsigned w, int delta, uint32_t now)
{
    int sign = move_sign(w);
    enum move_reason fault = MOVE_OK;
    if (delta < -MOVE_SLOT_LIMIT || delta > MOVE_SLOT_LIMIT) fault = MOVE_STEP;
    else if (move.report.phase == MOVE_READY || !move.report.pulses)
    {
        if (delta) fault = MOVE_OTHER;
    }
    else if (!sign)
    {
        move.travel[w] += delta < 0 ? -delta : delta;
        int net = move.report.along[w] += delta;
        if (net < -MOVE_OTHER_OFFSET || net > MOVE_OTHER_OFFSET ||
            move.travel[w] > MOVE_OTHER_TRAVEL) fault = MOVE_OTHER;
    }
    else
    {
        if (!move.report.sent[w] && delta) fault = MOVE_OTHER;
        else if (!drive_guard_step(&move.guard[w], sign * delta, now - move.started))
        {
            fault = MOVE_REVERSE;
            move.report.reverse_cause = move.guard[w].fault;
            move.report.first_reverse_ms = move.guard[w].first_reverse_ms;
            move.report.recover_until_ms = move.guard[w].recover_until;
        }
        if (!fault && move.guard[w].position > 0 && !move.report.first_forward_ms[w])
            move.report.first_forward_ms[w] = now - move.started;
        move.report.along[w] = move.guard[w].position;
        move.report.reverse[w] = move.guard[w].reverse;
    }
    return fault;
}

#ifdef H60_HAS_MOVE9
/* Called only after verified shutdown, under the same IRQ lock as
 * move_delta. Accumulate reverse travel even when a later edge cancels
 * the displacement before the next 10 ms speed sample. */
static void move9_coast_delta(unsigned w, int d, uint32_t now)
{
    if (!d || move.report.phase != MOVE_DONE) return;
    move.quiet = now;
    int sign = move_sign(w);
    if (!sign)
    {
        move.travel[w] += d < 0 ? -d : d;
        if (move.report.count[w] > MOVE_OTHER_OFFSET || move.report.count[w] < -MOVE_OTHER_OFFSET ||
            move.travel[w] > MOVE_OTHER_TRAVEL) trial_coast_fault(MOVE_OTHER, w);
        return;
    }
    int pos = sign * move.report.count[w];
    if (pos > move9.peak[w]) move9.peak[w] = pos;
    if (sign * d >= 0) return;
    volatile struct move9_report *r = &move9.report;
    if (!r->rollback[w]) r->first_back_ms[w] = now - move.started;
    r->rollback[w] += (unsigned)(-sign * d);
    unsigned retreat = move9.peak[w] - pos;
    if (retreat > r->retreat[w]) r->retreat[w] = retreat;
    if (retreat > MOVE9_RETREAT_LIMIT || r->rollback[w] > MOVE9_ROLLBACK_LIMIT)
    {
        move.report.reverse_cause = retreat > MOVE9_RETREAT_LIMIT ?
                                    MOVE9_RETREAT_FAULT : MOVE9_ROLLBACK_FAULT;
        move.report.first_reverse_ms = r->first_back_ms[w];
        trial_coast_fault(MOVE_REVERSE, w);
    }
}
#endif

#ifdef H60_HAS_QUAD
/* A wheel that cut early may coast while the other three are driving.
 * Never refresh its powered progress, nor accept a second start. */
static enum move_reason quad_coast(unsigned w, int d, uint32_t now)
{
    int pos = move.report.count[w];
    if (d) quad.quiet[w] = move.quiet = now;
    if (pos > quad.peak[w]) quad.peak[w] = pos;
    if (d < 0)
    {
        unsigned drop = quad.peak[w] - pos;
        quad.report.rollback[w] += (unsigned)-d;
        if (drop > quad.report.retreat[w]) quad.report.retreat[w] = drop;
        if (drop > H60_TURN_RETREAT_MAX || quad.report.rollback[w] > H60_TURN_ROLLBACK_MAX)
            return MOVE_REVERSE;
    }
    int err = pos - QUAD_TARGET;
    int still = now - quad.quiet[w] >= MOVE_STILL_MS;
    if (err > (int)H60_TURN_TOLERANCE || (still && err < -(int)H60_TURN_TOLERANCE))
    {
        quad.report.outside |= 1u << w;
        return MOVE_RANGE;
    }
    if (!still && now - move.started - quad.report.off_ms[w] >= MOVE_COAST_MS)
        return MOVE_TIMEOUT;
    return MOVE_OK;
}
#endif

static void move_coast(uint32_t now, const struct drive_feedback *f, int valid)
{
    if (!valid || !f->rpm_valid || !turn_encoders_ok())
    {
        move.report.settle = MOVE_INVALID;
        trial_coast_fault(MOVE_SAMPLE, DRIVE_WHEELS);
        return;
    }
    move_peak(f);
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int d = move_delta(w);
        int speed;
        int limit = quad_selected && move.report.phase == MOVE_DONE ? MOVE_SLOT_LIMIT : MOVE_STEP_LIMIT;
        if (d < -limit || d > limit ||
            !drive_speed(&drive_trial_scale, f->step[w], f->dt_ms, &speed))
        {
            move.report.settle = MOVE_INVALID;
            trial_coast_fault(d < -limit || d > limit ? MOVE_STEP : MOVE_SAMPLE, w);
            return;
        }
        move.report.speed[w] = speed;
#ifdef H60_HAS_QUAD
        if (quad_selected && move.report.phase == MOVE_DONE)
        {
            enum move_reason reason = (speed < -MOVE_OVERSPEED || speed > MOVE_OVERSPEED) ?
                MOVE_SPEED : quad_coast(w, d, now);
            if (reason) trial_coast_fault(reason, w);
        }
#endif
#ifdef H60_HAS_MOVE9
        if (move9_selected)
        {
            if (speed < -MOVE_OVERSPEED || speed > MOVE_OVERSPEED) trial_coast_fault(MOVE_SPEED, w);
            else move9_coast_delta(w, d, now);
        }
#endif
#if defined(H60_START_BUILD) || defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
        if ((start_selected || link_selected) && move.report.phase == MOVE_DONE)
        {
            enum move_reason reason = MOVE_OK;
            if (speed < -MOVE_OVERSPEED || speed > MOVE_OVERSPEED) reason = MOVE_SPEED;
            else if (move_sign(w))
            {
                if (!drive_guard_step(&move.guard[w], move_sign(w) * d, now - move.started))
                {
                    reason = MOVE_REVERSE;
                    move.report.reverse_cause = move.guard[w].fault;
                    move.report.first_reverse_ms = move.guard[w].first_reverse_ms;
                    move.report.recover_until_ms = move.guard[w].recover_until;
                }
                move.report.reverse[w] = move.guard[w].reverse;
                if (move_sign(w) * move.report.count[w] > 0 && !move.report.first_forward_ms[w])
                    move.report.first_forward_ms[w] = now - move.started;
            }
            else
            {
                move.travel[w] += d < 0 ? -d : d;
                if (move.report.count[w] > MOVE_OTHER_OFFSET ||
                    move.report.count[w] < -MOVE_OTHER_OFFSET ||
                    move.travel[w] > MOVE_OTHER_TRAVEL) reason = MOVE_OTHER;
            }
            if (reason) trial_coast_fault(reason, w);
        }
#endif
        if (d || f->step[w]) move.quiet = now;
    }
    if (now - move.quiet >= MOVE_STILL_MS) move.report.settle = MOVE_STILL;
    else if (now - move.ended >= MOVE_COAST_MS)
    {
        move.report.settle = MOVE_UNSTABLE;
        trial_coast_fault(MOVE_TIMEOUT, DRIVE_WHEELS);
    }
}

static void move_end(enum move_reason reason, unsigned wheel)
{
    turn_motor_off();
#ifdef H60_HAS_QUAD
    if (quad_selected && (RCC->APB1ENR & RCC_APB1ENR_TIM6EN))
    {
        TIM6->CR1 = 0;
        RCC->APB1ENR &= ~RCC_APB1ENR_TIM6EN;
    }
#endif
#ifdef H60_HAS_START_CLOCK
    if (start_selected || move9_selected) RCC->APB1ENR &= ~RCC_APB1ENR_TIM6EN;
#endif
#ifdef H60_HAS_MOVE9
    if (move9_selected) move9.mask = 0;
#endif
    move.enabled = 0;
    move.still = 0;
    if (move.report.phase == MOVE_FAULT || move.report.phase == MOVE_DONE) return;
    if (h60_move_running())
    {
        move.ended = move.quiet = rt_tick_get();
        move.report.elapsed = move.ended - move.started;
        move.report.settle = (reason == MOVE_STEP || reason == MOVE_SAMPLE ||
                              reason == MOVE_WATCHDOG || !turn_encoders_ok())
                             ? MOVE_INVALID : MOVE_COAST;
#ifdef H60_HAS_MOVE9
        if (move9_selected && !reason && (!h60_locked() || !motor_pins_ok(0, 0) ||
            move.report.confirmed != move.report.pulses || move.observed != move.report.pulses))
        {
            reason = MOVE_ROUTE;
            move.report.settle = MOVE_INVALID;
        }
#endif
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            int d = move_delta(w);
            if (d < -MOVE_SLOT_LIMIT || d > MOVE_SLOT_LIMIT) move.report.settle = MOVE_INVALID;
#ifdef H60_HAS_QUAD
            if (quad_selected && (quad.report.cut & (1u << w)))
            {
                if (!reason)
                {
                    reason = quad_coast(w, d, move.ended);
                    if (reason) wheel = w;
                }
                continue;
            }
            if (quad_selected) quad.report.off_ms[w] = move.report.elapsed;
#endif
            move.report.off[w] = move.report.count[w];
#ifdef H60_HAS_MOVE9
            if (move9_selected && !reason)
            {
                int sign = move_sign(w);
                move9.peak[w] = sign * move.report.off[w];
                reason = move_drive_delta(w, d, move.ended);
                if (!reason && move.report.sent[w] != move.report.verified[w]) reason = MOVE_ROUTE;
                if (!reason && sign && (!move.report.sent[w] || move9.peak[w] < MOVE_PROGRESS))
                    reason = MOVE_STALL;
                if (reason) wheel = w;
            }
#endif
        }
    }
    if ((start_selected || link_selected || move9_selected || quad_selected) && !reason && move.report.settle == MOVE_INVALID)
        reason = MOVE_STEP;
#ifdef H60_HAS_QUAD
    if (quad_selected && !reason && (quad.report.cut != QUAD_ALL || !h60_locked() ||
        !motor_pins_ok(0, 0) || move.report.confirmed != move.report.pulses))
        reason = MOVE_ROUTE;
#endif
    move.report.phase = reason == MOVE_OK ? MOVE_DONE : MOVE_FAULT;
    move.report.reason = reason;
    move.report.wheel = wheel;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        move.report.duty[w] = move.report.goal[w] = 0;
        move.control.pid[w] = (struct drive_pid){0};
    }
#ifdef H60_HAS_MOVE10
    if (move.report.settle != MOVE_NONE)
        move10_record(reason ? MOVE10_FAULT : MOVE10_OFF, move.ended, 0);
#endif
}

static enum move_reason move_check(uint32_t now)
{
    if ((RCC->AHB1ENR & MOTOR_PINS) != MOTOR_PINS) return MOVE_ROUTE;
    if (!(GPIOE->IDR & (1u << PANEL_KEY))) move.stop = 1;
    if (move.stop) return MOVE_ESTOP;
    if ((GPIOB->IDR & 3u) != (1u << DIP_SOUND)) return MOVE_SWITCH;
    if (!turn_clock_ok() || !turn_encoders_ok()) return MOVE_ROUTE;
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
    if (link_selected && h60_x5_uart_errors()) return MOVE_LINK;
#endif
    if (!move.budget || now - move.last_ms >= MOVE_FRAME_MS) return MOVE_WATCHDOG;
    if (move.report.phase == MOVE_READY && now - move.prepared >= MOVE_READY_MS)
        return MOVE_TIMEOUT;
    if (h60_move_running())
    {
        move.report.elapsed = now - move.started;
        unsigned limit = MOVE_MAX_MS;
#ifdef H60_HAS_QUAD
        if (quad_selected) limit = QUAD_LIMIT_MS;
#endif
        if (move.report.elapsed >= limit || move.slots >= limit * MOVE_TICKS_MS) return MOVE_TIMEOUT;
        if (now - move.keep >= MOVE_LEASE_MS) return MOVE_LINK;
    }
    return MOVE_OK;
}

/* Earlier MOVE revisions use frame-level checks for replay. LINK,
 * MOVE/9 and QUAD check each 250 us boundary before admitting a late edge. */
static int move_progress_ok(unsigned w, uint32_t now)
{
    uint32_t age = now - move.progress_ms[w];
    int position = move.report.along[w];
    if ((link_selected || move9_selected || quad_selected) && age > MOVE_STALL_MS) return 0;
    if (position - move.checkpoint[w] >= MOVE_PROGRESS)
    {
        move.checkpoint[w] = position;
        move.progress_ms[w] = now;
        return 1;
    }
    return age < MOVE_STALL_MS;
}

#ifdef H60_HAS_QUAD
/* Read every channel at the same control boundary before choosing the
 * first reported fault. A silent second wheel cannot hide behind FL. */
static int quad_observe(uint32_t now)
{
    enum move_reason first = MOVE_OK;
    unsigned which = DRIVE_WHEELS;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int d = move_delta(w);
        enum move_reason fault = MOVE_OK;
        if (d < -MOVE_SLOT_LIMIT || d > MOVE_SLOT_LIMIT) fault = MOVE_STEP;
        else if (quad.report.cut & (1u << w)) fault = quad_coast(w, d, now);
        else if (!move.report.sent[w] && d) fault = MOVE_OTHER;
        else if (d < 0)
        {
            move.report.reverse[w] += (unsigned)-d;
            fault = MOVE_REVERSE;
        }
        else
        {
            move.report.along[w] = move.report.count[w];
            if (d && !move.report.first_forward_ms[w])
                move.report.first_forward_ms[w] = now - move.started;
            if (!move_progress_ok(w, now))
            {
                quad.report.stalled |= 1u << w;
                fault = MOVE_STALL;
            }
        }
        if (fault && !first) { first = fault; which = w; }
    }
    if (first) move_end(first, which);
    return !first;
}

/* No motor pins on TIM6. Check the interval between requests even when an
 * interrupt was missed and the preceding one-shot has valid CC/UIF flags.
 * Restart the counter from zero each slot. OPM latches long gaps instead
 * of silently aliasing a 16-bit wrap to a good interval. */
static int quad_interval(void)
{
    enum { US = 1000000, PERIOD = US / MOVE_PWM_HZ, MARGIN = PERIOD / 5,
           PSC = TURN_SYS_HZ / 2 / US - 1 };
    _Static_assert(US % MOVE_PWM_HZ == 0 && PERIOD - MARGIN >
                   QUAD_END / (MOVE_TIMER_HZ / US), "Invalid QUAD pulse spacing");
    volatile struct quad_report *q = &quad.report;
    if (!move.report.pulses)
    {
        RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
        RCC->APB1RSTR |= RCC_APB1RSTR_TIM6RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM6RST;
        TIM6->CR1 = TIM_CR1_OPM;
        TIM6->DIER = 0;
        TIM6->PSC = PSC;
        TIM6->ARR = UINT16_MAX;
        TIM6->CNT = 0;
        TIM6->EGR = TIM_EGR_UG;
        (void)TIM6->SR;
        TIM6->SR = 0;
        TIM6->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
    }
    if (!(RCC->APB1ENR & RCC_APB1ENR_TIM6EN) || TIM6->DIER ||
        TIM6->PSC != PSC || TIM6->ARR != UINT16_MAX ||
        TIM6->CR1 != (TIM_CR1_OPM | TIM_CR1_CEN) || (TIM6->SR & TIM_SR_UIF))
    {
        q->bad_clock = 1;
        return 0;
    }
    unsigned us = TIM6->CNT;
    TIM6->CNT = 0;
    if (!move.report.pulses) return 1;
    if (!q->gaps || us < q->min_us) q->min_us = us;
    if (!q->gaps || us > q->max_us)
    {
        q->max_us = us;
        q->max_after = move.report.pulses;
    }
    ++q->gaps;
    return us >= PERIOD - MARGIN && us <= PERIOD + MARGIN;
}

/* Called only between one-shots, after the previous high and compare
 * events have been verified. Disable just this CC channel, not TIM1. */
static int quad_cutoffs(uint32_t now)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (quad.report.cut & (1u << w)) continue;
        int pos = move.report.count[w];
        if (pos < QUAD_TARGET - (int)quad.report.lead[w]) continue;
        if (!move.report.sent[w] || move.report.verified[w] != move.report.sent[w] ||
            quad.report.high[w] != move.report.sent[w])
        {
            move_end(MOVE_ROUTE, w);
            return 0;
        }
        const struct motor_route *r = move_route(w);
        unsigned pin = move_pin(w);
        r->port->BSRR = 1u << (pin + 16u);
        gpio_mode(r->port, pin, 1, 2);
        r->timer->CCER &= ~(TIM_CCER_CC1E << (4u * (move_ch(w) - 1u)));
        *move_compare(w) = move_period();
        move.control.target[w] = move.report.duty[w] = move.width[w] = 0;
        quad.report.cut |= 1u << w;
        quad.quiet[w] = now;
        quad.report.off_ms[w] = now - move.started;
        quad.peak[w] = move.report.off[w] = pos;
    }
    if (quad.report.cut != QUAD_ALL) return 1;
    move_end(MOVE_OK, DRIVE_WHEELS);
    return 0;
}

/* Only use recent forward feedback. Lead is a distance, never a timer.
 * The two rear estimates are provisional, just as in TURN/10 SEQ4. */
static void quad_regulate(const struct drive_feedback *f)
{
    static const uint16_t coast_ms[DRIVE_WHEELS] = {
        [DRIVE_FL] = H60_TURN_FL_COAST_MS, [DRIVE_FR] = H60_TURN_FR_COAST_MS,
        [DRIVE_RL] = H60_TURN_SEQ_COAST_MS, [DRIVE_RR] = H60_TURN_SEQ_COAST_MS
    };
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int speed;
        if (!drive_speed(&drive_trial_scale, f->step[w], f->dt_ms, &speed) ||
            speed < -MOVE_OVERSPEED || speed > MOVE_OVERSPEED)
        { move_end(MOVE_SPEED, w); return; }
        move.report.speed[w] = speed;
        if (quad.report.cut & (1u << w)) continue;
        int remaining = QUAD_TARGET - move.report.count[w];
        unsigned step = f->step[w] > 0 ? (unsigned)f->step[w] : 0;
        unsigned lead = (step + quad.previous[w]) * coast_ms[w] / (2u * H60_SAMPLE_MS);
        quad.previous[w] = step;
        if (lead > H60_TURN_SEQ_MAX_LEAD) lead = H60_TURN_SEQ_MAX_LEAD;
        quad.report.lead[w] = lead;
        move.report.duty[w] = turn_duty_for_remaining(remaining > 0 ? (unsigned)remaining : 0);
    }
}
#endif

/* One common raw baseline for interrupts and frames. Monitor every wheel
 * even if the current PWM slot is empty. */
static int move_observe(uint32_t now)
{
#ifdef H60_HAS_QUAD
    if (quad_selected && h60_move_running()) return quad_observe(now);
#endif
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        enum move_reason fault = move_drive_delta(w, move_delta(w), now);
        if ((link_selected || move9_selected) && !fault && move_sign(w) && h60_move_running() &&
            !move_progress_ok(w, now))
            fault = MOVE_STALL;
        if (fault != MOVE_OK) { move_end(fault, w); return 0; }
    }
    return 1;
}

#ifdef H60_HAS_START_CLOCK
/* A separate APB1 timebase measures the burst even if SysTick loses a
 * slot. TIM6 drives no pins. Reject a late/early slot before arming TIM1.
 * At the last permitted instant there is still 200 us for a 150 us OPM. */
static int start_in_window(void)
{
    enum { US = 1000000, LIMIT = START_MS * 1000, PERIOD = US / MOVE_PWM_HZ,
           PSC = TURN_SYS_HZ / 2 / US - 1, MARGIN = PERIOD / 5 };
    _Static_assert(LIMIT <= UINT16_MAX && PERIOD - MARGIN > MOVE_END / (MOVE_TIMER_HZ / US),
                   "Invalid start deadline");
    if (move.slots == 1)
    {
        RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
        RCC->APB1RSTR |= RCC_APB1RSTR_TIM6RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_TIM6RST;
        TIM6->CR1 = TIM_CR1_OPM;
        TIM6->DIER = 0;
        TIM6->PSC = PSC;
        TIM6->ARR = LIMIT - 1;
        TIM6->CNT = 0;
        TIM6->EGR = TIM_EGR_UG;
        TIM6->SR = 0;
        TIM6->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
    }
    unsigned expected = (move.slots - 1u) * PERIOD;
    unsigned us = TIM6->CNT;
    unsigned error = us > expected ? us - expected : expected - us;
#ifdef H60_HAS_MOVE9
    if (move9_selected)
    {
        /* Check the outgoing timebase before relinquishing ANY wheel.
         * At boundary 121 the one-shot may just have expired, or still
         * be within the allowed early margin. Never arm another burst. */
        if (!(RCC->APB1ENR & RCC_APB1ENR_TIM6EN) || TIM6->DIER ||
            TIM6->PSC != PSC || TIM6->ARR != LIMIT - 1) return 0;
        if (move.slots > START_PULSES)
        {
            if (move.slots != START_PULSES + 1u) return 0;
            if (TIM6->SR & TIM_SR_UIF)
                return TIM6->CR1 == TIM_CR1_OPM && !TIM6->CNT;
            return us >= LIMIT - MARGIN && us < LIMIT &&
                   (TIM6->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN) ||
                    (TIM6->CR1 == TIM_CR1_OPM && (TIM6->SR & TIM_SR_UIF)));
        }
        if (move.slots == 1) move9.report.delay_ms = move.report.elapsed;
        move9.report.last_us = us;
        if (error > move9.report.max_error_us) move9.report.max_error_us = error;
    }
#endif
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
    if (start_selected)
    {
        if (move.slots == 1) start_timing.delay_ms = move.report.elapsed;
        start_timing.last_us = us;
        if (error > start_timing.max_error_us) start_timing.max_error_us = error;
    }
#endif
    return (RCC->APB1ENR & RCC_APB1ENR_TIM6EN) && TIM6->PSC == PSC &&
           TIM6->ARR == LIMIT - 1 && TIM6->CR1 == (TIM_CR1_OPM | TIM_CR1_CEN) &&
           !(TIM6->SR & TIM_SR_UIF) && error <= MARGIN;
}
#endif

static void move_tick(int midpoint)
{
    if (!(GPIOE->IDR & (1u << PANEL_KEY))) move.stop = 1;
    if (!midpoint && move.budget) --move.budget;
#if defined(H60_HAS_MOVE9) || defined(H60_HAS_QUAD)
    if ((move9_selected || quad_selected) && !midpoint &&
        move.report.phase == MOVE_DONE && move.report.settle == MOVE_COAST)
    {
        uint32_t now = rt_tick_get();
        enum move_reason fault = move_check(now);
        if (!h60_locked() || !motor_pins_ok(0, 0))
        {
            turn_motor_off();
            fault = MOVE_ROUTE;
        }
        if (fault)
        {
            move.report.settle = MOVE_INVALID;
            trial_coast_fault(fault, DRIVE_WHEELS);
            return;
        }
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        {
            int d = move_delta(w);
            if (d < -MOVE_SLOT_LIMIT || d > MOVE_SLOT_LIMIT)
            {
                move.report.settle = MOVE_INVALID;
                trial_coast_fault(MOVE_STEP, w);
                return;
            }
#ifdef H60_HAS_QUAD
            if (quad_selected)
            {
                enum move_reason reason = quad_coast(w, d, now);
                if (reason) { trial_coast_fault(reason, w); return; }
            }
#endif
#ifdef H60_HAS_MOVE9
            if (move9_selected) move9_coast_delta(w, d, now);
#endif
        }
        return;
    }
#endif
    if (!move_pending()) return;
    uint32_t now = rt_tick_get();
    enum move_reason fault = move_check(now);
    if (fault) { move_end(fault, DRIVE_WHEELS); return; }
    if (midpoint)
    {
        if (move.enabled && !move_high_ok()) move_end(MOVE_ROUTE, DRIVE_WHEELS);
        return;
    }
    if (!move_observe(now)) return;
    if (!move.enabled)
    {
        if (!h60_locked() || !motor_pins_ok(0, 0)) move_end(MOVE_ROUTE, DRIVE_WHEELS);
        return;
    }
    ++move.slots;
    if (!move_hardware_ok()) move_end(MOVE_ROUTE, DRIVE_WHEELS);
#ifdef H60_HAS_QUAD
    else if (quad_selected && !quad_cutoffs(now)) return;
    else if (quad_selected && !quad_interval()) move_end(MOVE_TIMING, DRIVE_WHEELS);
#endif
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
    else if (start_selected && move.slots > START_PULSES)
        move_end(move.report.confirmed == START_PULSES ? MOVE_OK : MOVE_ROUTE, DRIVE_FR);
    else if (start_selected && !start_in_window()) move_end(MOVE_TIMEOUT, DRIVE_FR);
#endif
#ifdef H60_HAS_MOVE9
    else if (move9_selected && move9.mask && (!move.cutoff || move.report.pulses) &&
             !start_in_window()) move_end(MOVE_TIMEOUT, DRIVE_WHEELS);
#endif
    else if (move.cutoff) move_end(MOVE_OK, DRIVE_WHEELS);
    else
    {
#ifdef H60_HAS_MOVE9
        if (move9_selected && move9.mask) move9_handoff();
#endif
        if (!move_output()) move_end(MOVE_ROUTE, DRIVE_WHEELS);
    }
}

static void move_frame(struct h60_panel *p, const struct h60_vin *v, int ready,
                       const struct drive_feedback *f, uint32_t sample)
{
    uint32_t now = rt_tick_get();
#ifdef H60_HAS_MOVE10
    if (move10_selected && (h60_move_running() ||
        (move.report.phase == MOVE_DONE && move.report.settle == MOVE_COAST)))
        move10.adc = v ? v->raw : 0;
#endif
    if (p->stop || p->pressed) move.stop = 1;
    if (move.stop) p->stop = 1;
    enum move_reason fault = move_pending() ? move_check(now) : MOVE_OK;
    if (!fault && (!move.initialized || sample != move.sample + 1u ||
                   f->sample_ms - move.last_ms != H60_SAMPLE_MS ||
                   now - f->sample_ms >= H60_SAMPLE_MS || f->dt_ms != H60_SAMPLE_MS))
        fault = MOVE_SAMPLE;
    int timed = !fault;
    if (!fault && (move.stop || !p->released || !p->service || p->sound ||
                   p->debounce[DIP_SERVICE] || p->debounce[DIP_SOUND])) fault = MOVE_SWITCH;
#ifdef H60_HAS_START_TRACE
    /* Record the preceding committed duties and this frame's raw samples,
     * including a VIN trip. Never read CCR or clear encoder flags. */
    unsigned index = move.cursor;
    if (!fault && h60_move_running() && index < MOVE_TRACE_ROWS)
    {
        move.start_trace[index].ms = now - move.started;
        move.start_trace[index].raw = v ? v->raw : 0;
        move.start_trace[index].fr_duty = move.report.duty[DRIVE_FR];
        move.start_trace[index].fr_counter = f->raw[DRIVE_MA];
        move.start_trace[index].fr_status = TIM2->SR;
        move.start_trace[index].fl_duty = move.report.duty[DRIVE_FL];
        move.start_trace[index].fl_counter = f->raw[DRIVE_MB];
        move.start_trace[index].fl_status = TIM3->SR;
        move.cursor = index + 1u;
    }
#endif
#ifdef H60_HAS_QUAD
    if (quad_selected && h60_move_running()) quad_sample(now, v, f);
#endif
    if (!fault && (!turn_vin_ok(v) || (p->faults & H60_FAULT_ADC))) fault = MOVE_VIN;
    if (!fault && (ready != 1 || (p->faults & H60_FAULT_IMU))) fault = MOVE_IMU;
    if (!fault && (p->faults || !turn_clock_ok() || !turn_encoders_ok())) fault = MOVE_ROUTE;
    if (!move.enabled && (!h60_locked() || !motor_pins_ok(0, 0)))
    {
        if (move.report.settle == MOVE_COAST)
        {
            move.report.settle = MOVE_INVALID;
            trial_coast_fault(MOVE_ROUTE, DRIVE_WHEELS);
        }
        move_end(MOVE_ROUTE, DRIVE_WHEELS);
        return;
    }
    move.initialized = 1;
    move.last_ms = f->sample_ms;
    move.sample = sample;
    move.budget = fault ? 0 : MOVE_FRAME_MS * MOVE_TICKS_MS;
    if (move.report.settle == MOVE_COAST)
    {
        if (fault) trial_coast_fault(move.stop ? MOVE_ESTOP : fault, DRIVE_WHEELS);
        move_coast(now, f, timed);
        /* Movement while coasting cannot make an unresponsive powered
         * interval pass. No second attempt, even after standstill. */
        if ((start_selected || link_selected || move9_selected) && move.report.phase == MOVE_DONE &&
            move.report.settle == MOVE_STILL)
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                if (move_sign(w) && move_sign(w) *
                    (move9_selected ? move.report.count[w] : move.report.off[w]) < MOVE_PROGRESS)
                    trial_coast_fault(MOVE_STALL, w);
#ifdef H60_HAS_MOVE10
        if (move.report.phase == MOVE_DONE) move10_record(MOVE10_COAST, now, f);
#endif
        return;
    }
    if (!move_pending())
    {
        int still = !fault && f->rpm_valid;
        for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
        {
            move.raw[i] = f->raw[i];
            if (f->delta[i]) still = 0;
        }
        move.still = !still ? 0 : move.still < 2 ? move.still + 1 : 2;
        return;
    }
    if (fault) { move_end(fault, DRIVE_WHEELS); return; }
    if (!move_observe(now) || move.report.phase == MOVE_READY) return;
    uint32_t brake_stamp = (link_selected || move9_selected) ? f->sample_ms : now;
    if (!quad_selected && brake_stamp - move.started >= MOVE_BRAKE_MS) move.report.phase = MOVE_SLOW;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        if (f->step[w] > MOVE_STEP_LIMIT || f->step[w] < -MOVE_STEP_LIMIT)
        { move_end(MOVE_STEP, w); return; }
        if (!quad_selected && !link_selected && !move9_selected && move_sign(w) && !move_progress_ok(w, now))
        { move_end(MOVE_STALL, w); return; }
    }
    if (!f->rpm_valid) { move_end(MOVE_SAMPLE, DRIVE_WHEELS); return; }
    move_peak(f);
    if (!move.enabled)
    {
        if (move.report.phase == MOVE_SLOW) { move_end(MOVE_OK, DRIVE_WHEELS); return; }
        /* MOVE/9 must commit the first valid vector before an IRQ can
         * consume slot one or start the independent TIM6 deadline. */
        if (!move9_selected) move_configure();
    }
}

void h60_move_update(struct h60_panel *p, const struct h60_vin *v, int ready,
                     const struct drive_feedback *f, uint32_t sample)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    move_frame(p, v, ready, f, sample);
    int run = h60_move_running();
#ifdef H60_HAS_QUAD
    if (quad_selected)
    {
        if (run) quad_regulate(f);
        __set_PRIMASK(saved);
        return;
    }
#endif
#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
    if (start_selected)
    {
        /* No PID, command shaping, retries, or continuation for this one shot. */
        if (run)
        {
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                int speed;
                if (!drive_speed(&drive_trial_scale, f->step[w], f->dt_ms, &speed) ||
                    speed > MOVE_OVERSPEED || speed < -MOVE_OVERSPEED)
                { move_end(MOVE_SPEED, w); break; }
                move.report.speed[w] = speed;
            }
            if (h60_move_running()) move.report.duty[DRIVE_FR] = START_DUTY;
        }
        __set_PRIMASK(saved);
        return;
    }
#endif
    if (run && !(move9_selected && move.cutoff))
    {
        /* Keep the 64-bit divisions outside the IRQ-masked region. The
         * ISR consumes only committed duties and the immutable target. */
        struct drive_motion next = move.control;
#ifdef H60_HAS_MOVE9
        /* Seed the slew limit from the actual launch duty. A PID request
         * remains ready for takeover even between two 10 ms commits. */
        unsigned forced = move9_selected ? move9.mask : 0;
        if (forced)
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                if (forced & (1u << w)) next.duty[w] = move.report.duty[w];
#endif
        int slowing = move.report.phase == MOVE_SLOW;
        __set_PRIMASK(saved);
        int ok = drive_regulate(&next, f->step, f->dt_ms, slowing);
#ifdef H60_MOTOR_BENCH
        if (move9_selected && h60_test_move9_precommit) h60_test_move9_precommit();
#endif
        __disable_irq();
        if (h60_move_running())
        {
            enum move_reason fault = move_check(rt_tick_get());
            if (fault || !ok) move_end(fault ? fault : MOVE_SAMPLE, DRIVE_WHEELS);
            else if (slowing == (move.report.phase == MOVE_SLOW))
            {
                /* Only include intervals spent entirely at the final setpoint. */
                int cruise = !slowing && move.control.ramp == move.control.peak;
                if (link_selected)
                    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                        if (move.control.goal[w] != move.report.target[w] ||
                            next.goal[w] != move.report.target[w]) cruise = 0;
                unsigned elapsed = move.report.elapsed;
                int assist = !move9_selected && !slowing && elapsed >= MOVE_BREAKAWAY_MS &&
                             elapsed < MOVE_STALL_MS;
#ifdef H60_MOTOR_BENCH
                if (h60_test_move_legacy_waveform) assist = 0;
#endif
#ifdef H60_HAS_MOVE9
                /* An IRQ can end the override while drive_regulate runs.
                 * Reapply the positive slew limit from the duty actually
                 * handed to the actuator, without integrating a clipped step. */
                unsigned released = forced & ~move9.mask;
                if (released)
                    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                    {
                        if (!(released & (1u << w))) continue;
                        int cap = move.report.duty[w] + DRIVE_DUTY_STEP;
                        if (next.duty[w] > cap)
                        {
                            next.duty[w] = cap;
                            next.pid[w].integral = move.control.pid[w].integral;
                        }
                    }
#endif
                /* Only the next idle boundary can certify the last pulse. */
                move.cutoff = !next.ramp;
                move.control = next;
#ifdef H60_HAS_MOVE9
                if (move9_selected && !move.enabled) move9.mask = move9_launch_mask();
#endif
                for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                {
                    move.report.speed[w] = next.speed[w];
                    if (next.speed[w] > MOVE_OVERSPEED || next.speed[w] < -MOVE_OVERSPEED)
                    { move_end(MOVE_SPEED, w); break; }
                    move.report.goal[w] = next.goal[w];
                    /* Use live edge history at commit, including IRQs during
                     * PID calculation. Only the +80 trial may finish its
                     * original slew. Never extend the progress deadline. */
                    if (assist && next.target[w] == MOVE_BREAKAWAY_SPEED && !f->step[w] &&
                        !move.report.first_forward_ms[w] && !move.report.reverse[w])
                    {
                        int cap = move.report.duty[w] + DRIVE_DUTY_STEP;
                        move.control.duty[w] = cap < DRIVE_MAX_DUTY ? cap : DRIVE_MAX_DUTY;
                    }
                    move.report.duty[w] = move.control.duty[w];
#ifdef H60_HAS_MOVE9
                    if (move9_selected && (move9.mask & (1u << w)))
                    {
                        /* The PID is not driving this wheel yet. Discard
                         * accumulated error until this channel hands off. */
                        move.control.pid[w] = (struct drive_pid){0};
                        move.report.duty[w] = START_DUTY;
                    }
#endif
                }
                if (move9_selected && !move.enabled && h60_move_running())
                {
                    if (!h60_locked() || !motor_pins_ok(0, 0)) move_end(MOVE_ROUTE, DRIVE_WHEELS);
                    else if (move_observe(rt_tick_get())) move_configure();
                }
                if (cruise && h60_move_running())
                {
                    ++move.report.cruise_frames;
                    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                        move.report.cruise_sum[w] += next.speed[w];
                }
#ifdef H60_HAS_MOVE10
                if (move10_selected && h60_move_running())
                {
                    enum move10_stage stage = (move9.mask & (1u << DRIVE_FR)) ? MOVE10_LAUNCH :
                                              slowing ? MOVE10_SLOW : cruise ? MOVE10_CRUISE : MOVE10_PID;
                    move10_record(stage, move.started + elapsed, f);
                }
#endif
            }
        }
    }
    __set_PRIMASK(saved);
}

struct move_report h60_move_report(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    struct move_report r = move.report;
    __set_PRIMASK(saved);
    return r;
}

static int move_number(const char *s, int limit, int *out)
{
    if (!s || !*s) return 0;
    int negative = *s == '-';
    if (negative) ++s;
    if (!*s || (*s == '0' && (negative || s[1]))) return 0;
    int value = 0;
    while (*s)
    {
        if (*s < '0' || *s > '9') return 0;
        value = 10 * value + (*s++ - '0');
        if (value > limit) return 0;
    }
    *out = negative ? -value : value;
    return 1;
}

#ifdef H60_HAS_MOVE10
int h60_move10_page(int argc, char **argv)
{
    int first;
    if (argc != 3 || !argv || !turn_word(argv[0], "h60_status") || !turn_word(argv[1], "fr") ||
        !move_number(argv[2], MOVE10_ROWS - 1, &first) || !h60_move10_row(first)) return -1;
    return first;
}
#endif

#if defined(H60_START_BUILD) || defined(H60_LINK_BUILD) || defined(H60_HAS_QUAD)
/* Called only under the motor IRQ lock, with the same live interlocks as MOVE. */
static int move_armed_still(uint32_t now)
{
    if (move_check(now) || move.still < 2 || !h60_locked() || !motor_pins_ok(0, 0)) return 0;
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
        if (move.raw[i] != h60_counter(i)) return 0;
    return 1;
}

static void move_trial_prepare(uint32_t now)
{
    move.prepared = now;
    move.report.ticket = 1u + now % UINT16_MAX;
    move.report.wheel = DRIVE_WHEELS;
    move.report.phase = MOVE_READY;
}

static void move_trial_begin(uint32_t now)
{
    move.started = move.keep = now;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w) move.progress_ms[w] = now;
    move.report.phase = MOVE_RUN;
}
#endif

#ifdef H60_HAS_QUAD
/* One irreversible attempt per boot. A heartbeat never starts a wheel
 * or extends either the global or individual progress deadlines. */
int h60_quad_command(int argc, char **argv)
{
    int named = argv && argc >= 2 && turn_word(argv[0], "h60_quad");
    int stop = named && argc == 2 && turn_word(argv[1], "stop");
    int prep = named && argc == 5 && turn_word(argv[1], "prepare") &&
               turn_word(argv[2], "FWD") && turn_word(argv[3], "360") &&
               turn_word(argv[4], "BATTERY_ONLY");
    int key = 0, seq = 0;
    int fire = named && argc == 5 && turn_word(argv[1], "fire") &&
               move_number(argv[2], UINT16_MAX, &key) &&
               turn_word(argv[3], "FWD") && turn_word(argv[4], "360");
    int keep = named && argc == 4 && turn_word(argv[1], "keep") &&
               move_number(argv[2], UINT16_MAX, &key) &&
               move_number(argv[3], QUAD_LIMIT_MS / QUAD_KEEP_MIN_MS, &seq);
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    uint32_t now = rt_tick_get();
    int accepted = 0;
    enum move_reason fault = move_check(now);
    if (stop)
    {
        move_end(MOVE_CANCEL, DRIVE_WHEELS);
        accepted = 1;
    }
    else if (!fault && (prep || fire) && move_armed_still(now))
    {
        if (prep && move.report.phase == MOVE_IDLE)
        {
#ifdef H60_MOTOR_BENCH
            quad_selected = 1;
#endif
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                move.control.target[w] = 1; /* forward polarity, no speed setpoint */
                move.report.target[w] = QUAD_TARGET;
            }
            move_trial_prepare(now);
            accepted = 1;
        }
        else if (fire && quad_selected && move.report.phase == MOVE_READY &&
                 (unsigned)key == move.report.ticket)
        {
            move_trial_begin(now);
            accepted = 1;
        }
    }
    else if (!fault && keep && quad_selected && move.report.phase == MOVE_RUN &&
             (unsigned)key == move.report.ticket && (unsigned)seq == move.report.sequence + 1 &&
             now - move.keep >= QUAD_KEEP_MIN_MS)
    {
        move.report.sequence = seq;
        move.keep = now;
        accepted = 1;
    }
    if (!accepted && move_pending()) move_end(fault ? fault : MOVE_COMMAND, DRIVE_WHEELS);
    __set_PRIMASK(saved);
    return accepted;
}
#endif

#if defined(H60_START_BUILD) || defined(H60_MOTOR_BENCH)
unsigned h60_start_trace(unsigned index, struct move_trace_row *row)
{
    unsigned count = move.cursor;
    if (row && index < count && index < MOVE_TRACE_ROWS) *row = move.start_trace[index];
    return count;
}

int h60_start_command(int argc, char **argv)
{
    int named = argv && argc >= 2 && turn_word(argv[0], "h60_start");
    int prepare = named && argc == 4 && turn_word(argv[1], "prepare") &&
                  turn_word(argv[2], "FR") && turn_word(argv[3], "BATTERY_ONLY");
    int key = 0;
    int fire = named && argc == 4 && turn_word(argv[1], "fire") &&
               move_number(argv[2], UINT16_MAX, &key) && turn_word(argv[3], "FR");
    int stop = named && turn_word(argv[1], "stop");
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    uint32_t now = rt_tick_get();
    int ok = 0;
    if (stop) { move_end(MOVE_CANCEL, DRIVE_WHEELS); ok = 1; }
    else if ((prepare || fire) && move_armed_still(now))
    {
        if (prepare && move.report.phase == MOVE_IDLE)
        {
#ifdef H60_MOTOR_BENCH
            start_selected = 1;
#endif
            move.control.target[DRIVE_FR] = 1; /* Polarity only. No velocity target. */
            move_trial_prepare(now);
            ok = 1;
        }
        else if (fire && start_selected && move.report.phase == MOVE_READY &&
                 (unsigned)key == move.report.ticket)
        {
            move_trial_begin(now);
            ok = 1;
        }
    }
    if (!ok && move_pending())
    {
        enum move_reason fault = move_check(now);
        move_end(fault ? fault : MOVE_COMMAND, DRIVE_WHEELS);
    }
    __set_PRIMASK(saved);
    return ok;
}
#endif

#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
_Static_assert((int)X5_TIMEOUT_MS == MOVE_LEASE_MS && DRIVE_MIN_SPEED * DRIVE_RAMP_STEP >= DRIVE_MAX_SPEED,
               "LINK timing or first nonzero goal");
enum link_gate { LINK_CLOSED, LINK_DRAIN, LINK_LISTEN };
static struct {
    struct h60_x5 stream;
    enum link_gate gate;
    int quiet, respond;
    enum move_phase last_phase;
    enum move_settle last_settle;
} live;

int h60_link_command(int argc, char **argv)
{
    int named = argv && argc >= 2 && turn_word(argv[0], "h60_link");
    int prep = named && argc == 3 && turn_word(argv[1], "prepare") &&
               turn_word(argv[2], "BATTERY_ONLY");
    int key = 0;
    int arm = named && argc == 3 && turn_word(argv[1], "arm") &&
              move_number(argv[2], UINT16_MAX, &key);
    int stop = named && turn_word(argv[1], "stop");
    int ok = 0;
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    uint32_t now = rt_tick_get();
    if (stop) { move_end(MOVE_CANCEL, DRIVE_WHEELS); ok = 1; }
    else if (live.quiet && move_armed_still(now))
    {
        if (prep && move.report.phase == MOVE_IDLE)
        {
#ifdef H60_MOTOR_BENCH
            link_selected = 1;
#endif
            move_trial_prepare(now);
            ok = 1;
        }
        else if (arm && link_selected && move.report.phase == MOVE_READY &&
                 live.gate == LINK_CLOSED && (unsigned)key == move.report.ticket)
        {
            live.gate = LINK_DRAIN;
            live.stream.ticket = key;
            live.last_phase = MOVE_READY;
            ok = 1;
        }
    }
    if (!ok && move_pending())
    {
        enum move_reason fault = move_check(now);
        move_end(fault ? fault : MOVE_COMMAND, DRIVE_WHEELS);
    }
    __set_PRIMASK(saved);
    return ok;
}

/* The planner slews ONCE. Promote its intermediate goal to a fully
 * ramped regulator setpoint. During braking the regulator owns the
 * remaining slope. Never clear an encoder checkpoint or PID on retarget. */
static int link_targets(const struct h60_x5 *s)
{
    int peak = 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int goal = s->goal[w], target = s->target[w];
        int sign = (target > 0) - (target < 0);
        int change = goal - move.control.goal[w];
        int mag = goal * sign;
        if ((target && (sign * target < DRIVE_MIN_SPEED || sign * target > DRIVE_MAX_SPEED)) ||
            (target ? mag <= 0 || mag > DRIVE_MAX_SPEED : goal != 0) ||
            change < -DRIVE_RAMP_STEP || change > DRIVE_RAMP_STEP ||
            (move.report.phase == MOVE_RUN && sign != move_sign(w))) return 0;
        if (mag > peak) peak = mag;
    }
    if (!peak) return 0;
    move.control.peak = move.control.ramp = peak;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        move.control.target[w] = s->goal[w];
        move.report.target[w] = s->target[w];
    }
    return 1;
}

/* Call on every 10 ms sample including empty reads. Parse outside the
 * IRQ lock, then recheck all interlocks before committing any vector. */
void h60_link_receive(const uint8_t *data, unsigned size, const struct x5_sample *a)
{
    struct h60_x5 *s = &live.stream;
    int serial = a->fault == X5_SERIAL || size >= X5_RX_LIMIT || (size && !data);
    live.quiet = !size && !a->fault && a->still && a->imu_ok;
    live.respond = 0;
    if (!link_selected || !move_pending()) return;
    enum move_reason fault = MOVE_OK;
    if (serial) fault = MOVE_LINK;
    else if (a->fault == X5_ESTOP) fault = MOVE_ESTOP;
    else if (!a->imu_ok) fault = MOVE_IMU;
    else if (a->fault) fault = MOVE_ROUTE;
    else if (live.gate != LINK_LISTEN)
    {
        /* No previously queued byte is allowed across the local gate. */
        if (size) fault = MOVE_LINK;
        else
        {
            if (live.gate == LINK_DRAIN) live.gate = LINK_LISTEN;
            return;
        }
    }
    else
    {
        unsigned accepted = s->accepted;
        enum x5_phase before = s->phase;
        live.respond = h60_x5_receive(s, data, size, a, 0);
        if (s->reason == X5_STOPPED) fault = MOVE_CANCEL;
        else if (s->reason == X5_EXPIRED || s->reason == X5_SERIAL) fault = MOVE_LINK;
        else if (s->reason == X5_TIMING) fault = MOVE_SAMPLE;
        else if (s->reason == X5_IMU) fault = MOVE_IMU;
        else if (s->phase == X5_FAULT || s->reason == X5_RANGE ||
                 (s->phase == X5_WAIT && live.respond) || s->accepted - accepted > 1 ||
                 (before == X5_WAIT && s->phase == X5_READY && s->used)) fault = MOVE_COMMAND;
    }
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    uint32_t now = rt_tick_get();
    if (move_pending())
    {
        if (!fault) fault = move_check(now);
        if (!fault && now - a->ms >= H60_SAMPLE_MS) fault = MOVE_SAMPLE;
        /* Use the same sample timestamp as move_frame. At the brake
         * boundary let ONLY the stop ramp change the previously applied
         * vector, even if a fresh HOLD correction arrived on this tick. */
        if (!fault && move.report.phase == MOVE_RUN && a->ms - move.started >= MOVE_BRAKE_MS)
            move.report.phase = MOVE_SLOW;
        if (!fault && move.report.phase != MOVE_SLOW)
        {
            if (s->phase == X5_TRACK)
            {
                int initial = move.report.phase == MOVE_READY;
                if (initial && (!a->still || !move_armed_still(now))) fault = MOVE_OTHER;
                else if (!link_targets(s)) fault = MOVE_COMMAND;
                else if (initial) move_trial_begin(a->ms);
            }
            else if (s->phase == X5_BRAKE && move.report.phase == MOVE_RUN)
                move.report.phase = MOVE_SLOW;
            else if (move.report.phase == MOVE_RUN) fault = MOVE_COMMAND;
        }
        if (!fault && h60_move_running())
        {
            /* Renew the lease only on accepted input. No packet can
             * leave MOVE_SLOW or extend the hard trial deadline. */
            move.keep = s->last_rx;
            move.report.sequence = s->seq;
        }
        if (fault) move_end(fault, DRIVE_WHEELS);
    }
    __set_PRIMASK(saved);
}

unsigned h60_link_feedback(uint8_t reply[X5_REPLY])
{
    if (live.gate == LINK_CLOSED) return 0;
    struct move_report r = h60_move_report();
    if (!live.respond && live.last_phase == r.phase && live.last_settle == r.settle) return 0;
    live.last_phase = r.phase;
    live.last_settle = r.settle;
    unsigned result = live.respond ? live.stream.result : X5_OK;
    if (r.phase == MOVE_FAULT && r.reason != MOVE_CANCEL) result = X5_DENIED;
    else if (r.phase == MOVE_SLOW) result = X5_BUSY;
    h60_x5_feedback(reply, live.respond ? live.stream.reply_seq : r.sequence, result, &r);
    live.respond = 0;
    return X5_REPLY;
}

struct h60_link_stats h60_link_stats(void)
{
    const struct h60_x5 *s = &live.stream;
    return (struct h60_link_stats){move_pending() ? live.gate : LINK_CLOSED, s->accepted,
                                   s->rejected, s->bad_crc, s->truncated,
                                   move.report.phase == MOVE_RUN && s->heading};
}
#endif

#if !defined(H60_START_BUILD) && !defined(H60_LINK_BUILD) && !defined(H60_QUAD_BUILD)
int h60_move_command(int argc, char **argv)
{
    enum { TICKET_MAX = 999999, KEEP_MIN_MS = 40 };
    int named = argc >= 2 && argv && turn_word(argv[0], "h60_move");
    int stop = named && turn_word(argv[1], "stop");
    int direct = argc == 7;
    int prep = named && (direct || argc == 6) &&
               turn_word(argv[1], direct ? "prepare4" : "prepare") &&
               turn_word(argv[argc - 1], "BATTERY_ONLY");
    int fire = named && (direct || argc == 6) && turn_word(argv[1], direct ? "fire4" : "fire");
    int keep = named && argc == 4 && turn_word(argv[1], "keep");
    int slow = named && argc == 3 && turn_word(argv[1], "slow");
    int key = 0, seq = 0, v[DRIVE_WHEELS] = {0};
    if ((fire || keep || slow) && !move_number(argv[2], TICKET_MAX, &key))
        fire = keep = slow = 0;
    if (keep && !move_number(argv[3], MOVE_MAX_MS / KEEP_MIN_MS, &seq)) keep = 0;
    if (prep || fire)
        for (int i = 0; i < argc - 3; ++i)
            if (!move_number(argv[2 + fire + i], DRIVE_MAX_SPEED, &v[i]))
            { prep = fire = 0; break; }
    struct drive_motion plan;
    if (prep && direct)
    {
        const int wheels[] = {[DRIVE_FL] = v[0], [DRIVE_FR] = v[1],
                              [DRIVE_RL] = v[2], [DRIVE_RR] = v[3]};
        prep = drive_plan_wheels(&plan, wheels);
    }
    else if (prep) prep = drive_plan(&plan, v[0], v[1], v[2]);
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    uint32_t now = rt_tick_get();
    int accepted = 0;
    enum move_reason fault = move_check(now);
    if (stop)
    {
        move_end(MOVE_CANCEL, DRIVE_WHEELS);
        accepted = 1;
    }
    else if (fault && move_pending()) move_end(fault, DRIVE_WHEELS);
    else if (!fault && (prep || fire) && move.still >= 2 &&
             h60_locked() && motor_pins_ok(0, 0))
    {
        int still = 1;
        for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
            if (move.raw[i] != h60_counter(i)) still = 0;
        if (!still) move.still = 0;
        else if (prep && move.report.phase == MOVE_IDLE)
        {
            move.control = plan;
            move.direct = direct;
            for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
            {
                move.vector[i] = v[i];
                move.report.target[i] = plan.target[i];
            }
            move.prepared = now;
            move.report.ticket = 1u + now % TICKET_MAX;
            move.report.wheel = DRIVE_WHEELS;
            move.report.phase = MOVE_READY;
            accepted = 1;
        }
        else if (fire && move.report.phase == MOVE_READY && (unsigned)key == move.report.ticket &&
                 direct == move.direct && v[0] == move.vector[0] && v[1] == move.vector[1] &&
                 v[2] == move.vector[2] && v[3] == move.vector[3])
        {
            move.started = move.keep = now;
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w) move.progress_ms[w] = now;
            move.report.phase = MOVE_RUN;
            accepted = 1;
        }
    }
    else if (!fault && h60_move_running() && (unsigned)key == move.report.ticket)
    {
        if (keep && (unsigned)seq == move.report.sequence + 1 && now - move.keep >= KEEP_MIN_MS)
        {
            move.keep = now;
            move.report.sequence = seq;
            accepted = 1;
        }
        if (slow && move.report.phase == MOVE_RUN)
        {
#ifdef H60_HAS_MOVE9
            /* Never finish a forced launch after a slow request. Certify
             * the pending pulse at the next boundary before locking. */
            if (move9_selected && move9.mask) move.cutoff = 1;
#endif
            move.report.phase = MOVE_SLOW;
            accepted = 1;
        }
    }
    if (!accepted && move_pending()) move_end(MOVE_COMMAND, DRIVE_WHEELS);
    __set_PRIMASK(saved);
    return accepted;
}

#endif /* standard MOVE command */

#ifdef H60_MOTOR_BENCH
/* QEMU only. Exercise same-direction updates without adding a UART or
 * motor entry point to any hardware image. This cannot arm, renew the
 * watchdog or extend a trial. The initial ramp must already be finished. */
int h60_test_move_retarget(const int target[DRIVE_WHEELS])
{
    if (move.report.phase != MOVE_RUN) return 0;
    enum move_reason fault = move_check(rt_tick_get());
    if (fault) { move_end(fault, DRIVE_WHEELS); return 0; }
    struct drive_motion plan;
    if (!target || move.control.ramp != move.control.peak ||
        !drive_plan_wheels(&plan, target)) goto invalid;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int sign = (target[w] > 0) - (target[w] < 0);
        int delta = target[w] - move.control.goal[w];
        if (sign != move_sign(w) || delta < -DRIVE_RAMP_STEP || delta > DRIVE_RAMP_STEP)
            goto invalid;
    }
    /* Keep PID memory, real progress checkpoints and the safety envelope. */
    move.control.ramp = move.control.peak = plan.peak;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        move.report.target[w] = move.control.target[w] = target[w];
    return 1;
invalid:
    move_end(MOVE_COMMAND, DRIVE_WHEELS);
    return 0;
}

unsigned h60_test_move_trace(unsigned index, struct move_trace_row *row)
{
    if (row && index < move.cursor && index < MOVE_TRACE_ROWS) *row = move.start_trace[index];
    return move.cursor;
}

void h60_test_move9_select(void)
{
    if (move.report.phase == MOVE_IDLE) move9_selected = 1;
}

void h60_test_move10_select(void)
{
    if (move.report.phase == MOVE_IDLE) move9_selected = move10_selected = 1;
}

void h60_test_move_reset(void)
{
    turn_motor_off();
    move = (__typeof__(move)){0};
    move9 = (__typeof__(move9)){0};
    move10 = (__typeof__(move10)){0};
    quad = (__typeof__(quad)){0};
    quad_selected = 0;
    start_selected = link_selected = move9_selected = move10_selected = 0;
    h60_test_move9_precommit = 0;
    start_timing = (struct h60_start_timing){0};
    live = (__typeof__(live)){0};
    h60_test_uart_reset();
}
void h60_test_move_tick(int midpoint) { move_tick(midpoint); }
#endif
#endif

static void clock_init(void)
{
    /* HSI 16 MHz / 16 x 336 / 2. APB1 42 MHz, APB2 84 MHz. */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->PLLCFGR = 16u | (336u << RCC_PLLCFGR_PLLN_Pos) | (7u << RCC_PLLCFGR_PLLQ_Pos);
    RCC->CR |= RCC_CR_PLLON;
    unsigned wait = 1000000;
    while (!(RCC->CR & RCC_CR_PLLRDY) && --wait) {}
    if (wait)
    {
        RCC->CFGR |= RCC_CFGR_SW_PLL;
        wait = 1000000;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL && --wait) {}
    }
    if (!wait) RCC->CFGR &= ~RCC_CFGR_SW;
    SystemCoreClockUpdate();
}

void SysTick_Handler(void)
{
    rt_interrupt_enter();
#ifdef H60_MOVE_BUILD
    static unsigned move_sub_tick;
    move_tick(move_sub_tick & 1u);
    if (++move_sub_tick == MOVE_IRQ_HZ / RT_TICK_PER_SECOND)
    {
        move_sub_tick = 0;
        rt_tick_increase();
    }
#elif defined(H60_TURN_BUILD)
    static unsigned turn_sub_tick;
    if (turn_sub_tick & 1u) turn_midpoint();
    else turn_pulse_tick();
    if (++turn_sub_tick == H60_TURN_IRQ_HZ / RT_TICK_PER_SECOND)
    {
        turn_sub_tick = 0;
        rt_tick_increase();
    }
#elif defined(H60_MOTOR_BENCH) || defined(H60_JOG_BUILD)
    static unsigned sub_tick;
    if (sub_tick & 1u) bench_midpoint();
    else pulse_tick();
    if (++sub_tick == BENCH_IRQ_HZ / RT_TICK_PER_SECOND)
    {
        sub_tick = 0;
        rt_tick_increase();
    }
#else
    rt_tick_increase();
#endif
    rt_interrupt_leave();
}

void rt_hw_board_init(void)
{
    safe_pins();
    clock_init();
#if defined(H60_JOG_BUILD) || defined(H60_TURN_BUILD) || defined(H60_MOVE_BUILD)
    /* Configure the pulled-up stop input before the first SysTick. */
    h60_panel_init();
#endif
    NVIC_SetPriorityGrouping(3);
#if defined(H60_MOVE_BUILD)
    SysTick_Config(SystemCoreClock / MOVE_IRQ_HZ);
#elif defined(H60_TURN_BUILD)
    SysTick_Config(SystemCoreClock / H60_TURN_IRQ_HZ);
#elif defined(H60_MOTOR_BENCH) || defined(H60_JOG_BUILD)
    SysTick_Config(SystemCoreClock / BENCH_IRQ_HZ);
#else
    SysTick_Config(SystemCoreClock / RT_TICK_PER_SECOND);
#endif
    rt_system_heap_init(&_end, (void *)H60_SRAM_END);
    h60_uart_init();
    rt_console_set_device(RT_CONSOLE_DEVICE_NAME);
    rt_components_board_init();
}

/* Physical MA/J7, MB/J8, MC/J9, MD/J10 in schematic order. */
static TIM_TypeDef *const encoders[] = {TIM2, TIM3, TIM5, TIM4};

#if defined(H60_TURN_BUILD) || defined(H60_MOTOR_BENCH) || defined(H60_MOVE_BUILD)
static int turn_encoders_ok(void)
{
    const uint32_t clocks = RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN |
                            RCC_APB1ENR_TIM4EN | RCC_APB1ENR_TIM5EN;
    if ((RCC->APB1ENR & clocks) != clocks) return 0;
    for (unsigned i = 0; i < DRIVE_SOCKETS; ++i)
    {
        TIM_TypeDef *tim = encoders[i];
        /* DIR is hardware-owned in encoder mode. */
        if ((tim->CR1 & ~TIM_CR1_DIR) != TIM_CR1_CEN || tim->ARR != UINT16_MAX ||
            tim->PSC || tim->SMCR != (TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1) ||
            tim->CCMR1 != (TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 |
                           TIM_CCMR1_IC1F_2 | TIM_CCMR1_IC2F_2) ||
            tim->CCER != (TIM_CCER_CC1E | TIM_CCER_CC2E)) return 0;
    }
    return 1;
}
#endif

void h60_enc_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN |
                    RCC_APB1ENR_TIM4EN | RCC_APB1ENR_TIM5EN;
    (void)RCC->APB1ENR;
    h60_af(GPIOA, 15, 1); h60_af(GPIOB, 3, 1);  /* MA, TIM2 */
    h60_af(GPIOB, 4, 2);  h60_af(GPIOB, 5, 2);  /* MB, TIM3 */
    h60_af(GPIOA, 0, 2);  h60_af(GPIOA, 1, 2);  /* MC, TIM5 */
    h60_af(GPIOD, 12, 2); h60_af(GPIOD, 13, 2); /* MD, TIM4 */
    for (unsigned i = 0; i < sizeof(encoders) / sizeof(encoders[0]); ++i)
    {
        TIM_TypeDef *tim = encoders[i];
        tim->ARR = UINT16_MAX;
        tim->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 |
                     TIM_CCMR1_IC1F_2 | TIM_CCMR1_IC2F_2;
        tim->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
        tim->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
        tim->EGR = TIM_EGR_UG;
        tim->CNT = 0;
        tim->CR1 = TIM_CR1_CEN;
    }
}

uint16_t h60_counter(unsigned channel)
{
    return (uint16_t)encoders[channel]->CNT;
}

/* U5, external 4.7k pull-ups. Only the IMU worker owns these pins. */
enum {
    IMU_SCL_PIN = 6, IMU_SDA_PIN = 7,
    IMU_SCL = 1u << IMU_SCL_PIN, IMU_SDA = 1u << IMU_SDA_PIN,
    MPU_ADDR = 0x68, MPU_ID = 0x68, MPU_WHO_AM_I = 0x75,
    MPU_PWR = 0x6b, MPU_INT_STATUS = 0x3a, MPU_READY = 1,
    I2C_HALF_US = 5, I2C_STRETCH_US = 100
};

static void imu_delay(void)
{
#ifndef H60_QEMU
    /* SysTick counts down at HCLK. Bound the spin even if SysTick stops. */
    uint32_t period = SysTick->LOAD + 1u, start = SysTick->VAL;
    uint32_t ticks = (SystemCoreClock / 1000000u) * I2C_HALF_US;
    for (unsigned i = 0; i < ticks; ++i)
    {
        uint32_t now = SysTick->VAL;
        if ((start >= now ? start - now : start + period - now) >= ticks) break;
    }
#endif
}

static void imu_line(unsigned pin, int release)
{
    GPIOB->BSRR = release ? pin : pin << 16;
#ifdef H60_QEMU
    extern void h60_test_i2c(unsigned mask, int release);
    h60_test_i2c(pin, release);
#endif
}

static int imu_raise_clock(void)
{
    imu_delay();
    imu_line(IMU_SCL, 1);
    for (unsigned i = 0; i < I2C_STRETCH_US / I2C_HALF_US; ++i)
    {
        if (GPIOB->IDR & IMU_SCL)
        {
            imu_delay();
            return 1;
        }
        imu_delay();
    }
    return 0;
}

static int imu_stop(void)
{
    imu_line(IMU_SCL, 0);
    imu_line(IMU_SDA, 0);
    int ok = imu_raise_clock();
    imu_line(IMU_SDA, 1);
    imu_delay();
    return ok && (GPIOB->IDR & IMU_SDA);
}

static int imu_start(void)
{
    imu_line(IMU_SDA, 1);
    if (!imu_raise_clock() || !(GPIOB->IDR & IMU_SDA)) return 0;
    imu_line(IMU_SDA, 0);
    imu_delay();
    imu_line(IMU_SCL, 0);
    return 1;
}

static int imu_bit(int release)
{
    imu_line(IMU_SDA, release);
    if (!imu_raise_clock()) return -1;
    int level = !!(GPIOB->IDR & IMU_SDA);
    imu_line(IMU_SCL, 0);
    return level;
}

static int imu_send(uint8_t byte)
{
    for (unsigned mask = 0x80; mask; mask >>= 1)
        if (imu_bit(byte & mask) != !!(byte & mask)) return 0;
    return imu_bit(1) == 0;
}

static int imu_receive(uint8_t *data, unsigned count)
{
    for (unsigned i = 0; i < count; ++i)
    {
        unsigned byte = 0;
        for (unsigned b = 0; b < 8; ++b)
        {
            int level = imu_bit(1);
            if (level < 0) return 0;
            byte = (byte << 1) | level;
        }
        data[i] = (uint8_t)byte;
        int last = i + 1 == count;
        if (imu_bit(last) != last) return 0;
    }
    return 1;
}

static int imu_write(uint8_t reg, uint8_t value)
{
    int ok = imu_start() && imu_send(MPU_ADDR << 1) && imu_send(reg) && imu_send(value);
    return imu_stop() && ok;
}

static int imu_read(uint8_t reg, uint8_t *data, unsigned count)
{
    int ok = imu_start() && imu_send(MPU_ADDR << 1) && imu_send(reg) &&
             imu_start() && imu_send((MPU_ADDR << 1) | 1) && imu_receive(data, count);
    return imu_stop() && ok;
}

enum h60_imu_result h60_imu_init(uint8_t *id)
{
    /* Divisor 4 with DLPF enabled gives 200 Hz, read latest at 100 Hz.
     * Data-ready is polled, leaving PD7 and the IRQ controller alone. */
    static const uint8_t settings[][2] = {
        {MPU_PWR, 1}, {0x6c, 0}, {0x1a, 4}, {0x19, 4},
        {0x1b, 0}, {0x1c, 0}, /* 250 deg/s, 2 g */
        {0x37, 0}, {0x38, MPU_READY}
    };
    *id = 0;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;
    GPIOB->OTYPER |= IMU_SCL | IMU_SDA;
    imu_line(IMU_SDA, 1);
    imu_line(IMU_SCL, 1);
    gpio_mode(GPIOB, IMU_SCL_PIN, 1, 0);
    gpio_mode(GPIOB, IMU_SDA_PIN, 1, 0);
    imu_delay();
    /* Finish at most one interrupted byte after a controller reset. */
    for (unsigned i = 0; i < 9 && !(GPIOB->IDR & IMU_SDA); ++i)
    {
        imu_line(IMU_SCL, 0);
        if (!imu_raise_clock()) return H60_IMU_BUS;
    }
    if (!imu_stop() || !imu_read(MPU_WHO_AM_I, id, 1)) return H60_IMU_BUS;
    if (*id != MPU_ID) return H60_IMU_ID;
    if (!imu_write(MPU_PWR, 0x80)) return H60_IMU_BUS;
#ifndef H60_QEMU
    rt_thread_mdelay(100);
#endif
    for (unsigned i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i)
    {
        uint8_t reg = settings[i][0], value = settings[i][1], check;
        if (!imu_write(reg, value)) return H60_IMU_BUS;
#ifndef H60_QEMU
        if (reg == MPU_PWR) rt_thread_mdelay(100);
#endif
        if (!imu_read(reg, &check, 1)) return H60_IMU_BUS;
        if (check != value) return H60_IMU_CONFIG;
    }
    return H60_IMU_OK;
}

static int16_t imu_word(const uint8_t *p)
{
    return (int16_t)((p[0] << 8) | p[1]);
}

enum h60_imu_result h60_imu_read(struct h60_imu_frame *frame)
{
    uint8_t data[15];
    if (!imu_read(MPU_INT_STATUS, data, sizeof(data))) return H60_IMU_BUS;
    if (!(data[0] & MPU_READY)) return H60_IMU_WAIT;
    unsigned any_one = 0, any_zero = 0;
    for (unsigned i = 1; i < sizeof(data); ++i)
    {
        any_one |= data[i];
        any_zero |= 0xffu ^ data[i];
    }
    if (!any_one || !any_zero) return H60_IMU_DATA;
    for (unsigned i = 0; i < 3; ++i)
    {
        frame->accel[i] = imu_word(data + 1 + i * 2);
        frame->gyro[i] = imu_word(data + 9 + i * 2);
    }
    frame->temp = imu_word(data + 7);
    return H60_IMU_OK;
}

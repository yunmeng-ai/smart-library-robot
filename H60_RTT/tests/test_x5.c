#include <rtdevice.h>
#include "board.h"
#include "x5_link.h"
#ifndef H60_QEMU
#error "X5 tests require simulated peripherals"
#endif

extern void test_write(const char *message);
extern void test_failure(const char *message) __attribute__((noreturn));
#define STRING_(x) #x
#define STRING(x) STRING_(x)
#define assert(condition) do { if (!(condition)) \
    test_failure("test_x5.c:" STRING(__LINE__) ": " #condition "\n"); } while (0)

/* X5 preview protocol. Independent reference frames use Python crc_hqx(., 0xffff).
 * The response is deliberately checked in wire order FL FR RL RR. */
static const uint8_t x5_sync_frame[] = {
    0xa5,0x5a,1,0,0,0,0,0,0,0,0,0,0xc9,0x32
};
static const uint8_t x5_velocity_frame[] = {
    0xa5,0x5a,1,1,1,0,60,0,12,0,3,0,0x37,0xa0
};
static const uint8_t x5_velocity_ack[] = {
    0x5a,0xa5,1,0x80,1,0,2,0,45,0,75,0,69,0,51,0,3,0,5,0,4,0,3,0,0x47,0x1d
};

static struct x5_sample x5_good(uint32_t now)
{
    return (struct x5_sample){.ms = now, .still = 1, .imu_ok = 1};
}

void x5_packet(uint8_t *wire, unsigned op, unsigned seq, int x, int y, int turn)
{
    unsigned fields[] = {0x5aa5u, 1u | op << 8, seq, (uint16_t)x, (uint16_t)y, (uint16_t)turn};
    for (unsigned i = 0; i < 6; ++i)
    {
        wire[2*i] = fields[i];
        wire[2*i+1] = fields[i] >> 8;
    }
    unsigned crc = 0xffff;
    for (unsigned i = 0; i < 12; ++i)
    {
        unsigned v = wire[i] ^ (crc >> 8);
        v ^= v >> 4;
        crc = ((crc << 8) ^ (v << 12) ^ (v << 5) ^ v) & 0xffff;
    }
    wire[12] = crc;
    wire[13] = crc >> 8;
}

static unsigned x5_send(struct h60_x5 *s, uint32_t now, unsigned op, unsigned seq,
                        int x, int y, int turn)
{
    uint8_t frame[X5_FRAME], out[X5_REPLY];
    struct x5_sample sample = x5_good(now);
    x5_packet(frame, op, seq, x, y, turn);
    assert(h60_x5_receive(s, frame, sizeof(frame), &sample, out) == sizeof(out));
    assert(out[0] == 0x5a && out[1] == 0xa5 && out[2] == 1 && (out[3] & 0x80));
    assert(out[4] == (uint8_t)seq && out[5] == (uint8_t)(seq >> 8));
    assert(out[6] == s->phase && out[7] == s->reason);
    return out[3] & 0x3fu;
}

static void x5_idle(struct h60_x5 *s, uint32_t now)
{
    struct x5_sample sample = x5_good(now);
    uint8_t out[X5_REPLY];
    assert(!h60_x5_receive(s, 0, 0, &sample, out));
}

static void x5_zero(const struct h60_x5 *s)
{
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
        assert(!s->goal[w] && !s->target[w]);
    assert(!s->hold.tracking);
}

static void check_x5_protocol(void)
{
    uint8_t in[2*X5_FRAME + 3], out[X5_REPLY];
    assert(sizeof(x5_velocity_ack) == X5_REPLY && sizeof(x5_velocity_frame) == X5_FRAME);
    for (unsigned split = 0; split <= X5_FRAME; ++split)
    {
        struct h60_x5 s = {0};
        struct x5_sample a = x5_good(0);
        assert(h60_x5_receive(&s, x5_sync_frame, X5_FRAME, &a, out) == X5_REPLY);
        assert(s.phase == X5_READY && s.accepted == 1);
        a.ms += H60_SAMPLE_MS;
        unsigned n = h60_x5_receive(&s, x5_velocity_frame, split, &a, out);
        if (split < X5_FRAME)
        {
            assert(!n && s.phase == X5_READY);
            a.ms += H60_SAMPLE_MS;
            n = h60_x5_receive(&s, x5_velocity_frame + split, X5_FRAME - split, &a, out);
        }
        assert(n == X5_REPLY && s.accepted == 2 && s.phase == X5_TRACK);
        for (unsigned i = 0; i < X5_REPLY; ++i) assert(out[i] == x5_velocity_ack[i]);
        assert(!s.bad_crc && !s.rejected && !s.low);
    }
    struct h60_x5 s = {0};
    struct x5_sample a = x5_good(0);
    in[0] = 0x52; in[1] = in[2] = 0xa5;
    for (unsigned i = 0; i < X5_FRAME; ++i)
    {
        in[3+i] = x5_sync_frame[i];
        in[3+X5_FRAME+i] = x5_velocity_frame[i];
    }
    assert(h60_x5_receive(&s, in, sizeof(in), &a, out) == X5_REPLY);
    assert(s.accepted == 2 && s.seq == 1 && s.goal[DRIVE_FR] == DRIVE_RAMP_STEP);
    for (unsigned i = 0; i < X5_REPLY; ++i) assert(out[i] == x5_velocity_ack[i]);
    /* Every one-bit corruption leaves both the target and lease untouched. */
    for (unsigned bit = 0; bit < 8*X5_FRAME; ++bit)
    {
        struct h60_x5 c = {0};
        assert(x5_send(&c, 0, X5_SYNC, 0, 0, 0, 0) == X5_OK);
        for (unsigned i = 0; i < X5_FRAME; ++i) in[i] = x5_velocity_frame[i];
        in[bit/8] ^= 1u << (bit%8);
        a.ms = 10;
        assert(!h60_x5_receive(&c, in, X5_FRAME, &a, out));
        assert(c.accepted == 1 && !c.last_rx && !c.seq && c.phase == X5_READY);
        a.ms = 20;
        assert(h60_x5_receive(&c, x5_velocity_frame, X5_FRAME, &a, out) == X5_REPLY);
        assert(c.accepted == 2 && c.seq == 1);
    }
    /* Truncation followed by a new header, including overlap in the CRC bytes. */
    for (unsigned k = 1; k < X5_FRAME; ++k)
    {
        struct h60_x5 c = {0};
        assert(x5_send(&c, 0, X5_SYNC, 0, 0, 0, 0) == X5_OK);
        for (unsigned i = 0; i < k; ++i) in[i] = x5_velocity_frame[i];
        for (unsigned i = 0; i < X5_FRAME; ++i) in[k+i] = x5_velocity_frame[i];
        a.ms = 10;
        assert(h60_x5_receive(&c, in, k + X5_FRAME, &a, out) == X5_REPLY);
        assert(c.accepted == 2 && c.seq == 1 && c.phase == X5_TRACK && !c.used);
    }
    struct h60_x5 c = {0};
    assert(x5_send(&c, 0, X5_SYNC, 0, 0, 0, 0) == X5_OK);
    a.ms = 10;
    assert(!h60_x5_receive(&c, x5_velocity_frame, 7, &a, out));
    x5_idle(&c, 20); x5_idle(&c, 30);
    a.ms = 40;
    assert(!h60_x5_receive(&c, x5_velocity_frame+7, 7, &a, out));
    assert(c.phase == X5_READY && !c.last_rx && !c.used && c.truncated == 1);
    test_write("SIM X5 framing: 15 splits, coalescing, noise, 112 bit flips, 13 overlaps, expiry, golden ACK PASS\n");
}

static void check_x5_session(void)
{
    struct h60_x5 s = {0};
    uint32_t t = UINT32_MAX - 90u;
    assert(x5_send(&s, t, X5_SET, 1, 80, 0, 0) == X5_NEED_SYNC);
    x5_zero(&s);
    assert(x5_send(&s, t+=10, X5_SYNC, 65534, 0, 0, 0) == X5_OK);
    assert(x5_send(&s, t+=10, X5_SET, 65535, 80, 0, 0) == X5_OK);
    assert(x5_send(&s, t+=10, X5_SET, 0, 60, 0, 0) == X5_OK);
    uint32_t fresh = t;
    assert(x5_send(&s, t+=10, X5_SET, 0, 0, 80, 0) == X5_OLD_SEQ);
    assert(x5_send(&s, t+=10, X5_SET, 65535, -80, 0, 0) == X5_OLD_SEQ);
    assert(x5_send(&s, t+=10, X5_SET, 32768, -80, 0, 0) == X5_OLD_SEQ);
    assert(s.last_rx == fresh && s.seq == 0 && s.target[DRIVE_FR] == 60);
    while (t - fresh < X5_TIMEOUT_MS - H60_SAMPLE_MS) x5_idle(&s, t+=10);
    assert(s.phase == X5_TRACK && s.goal[DRIVE_FL] == 60);
    assert(x5_send(&s, t+=10, X5_SET, 1, 80, 0, 0) == X5_NEED_SYNC);
    assert(s.phase == X5_WAIT && s.reason == X5_EXPIRED && s.last_rx == fresh);
    x5_zero(&s);
    assert(x5_send(&s, t+=10, X5_SET, 2, 80, 0, 0) == X5_NEED_SYNC);
    assert(x5_send(&s, t+=10, X5_SYNC, 3, 0, 0, 0) == X5_OK);
    assert(x5_send(&s, t+=10, X5_SET, 6, -1, 0, 0) == X5_OK);
    assert(s.low && s.goal[DRIVE_FL] == -1);
    assert(x5_send(&s, t+=10, X5_STOP, 1, 0, 0, 0) == X5_OK);
    assert(s.phase == X5_WAIT && s.reason == X5_STOPPED);
    x5_zero(&s);
    assert(x5_send(&s, t+=10, X5_SET, 7, 80, 0, 0) == X5_NEED_SYNC);
    static const int bad[] = {-32768,-81,81,32767};
    for (unsigned i = 0; i < 4; ++i)
        for (unsigned k = 0; k < 3; ++k)
        {
            int v[3] = {0};
            v[k] = bad[i];
            assert(x5_send(&s, t+=10, X5_SYNC, 0, 0, 0, 0) == X5_OK);
            assert(x5_send(&s, t+=10, X5_SET, 1, v[0], v[1], v[2]) == X5_INVALID);
            assert(s.phase == X5_WAIT && s.reason == X5_RANGE);
            x5_zero(&s);
        }
    assert(x5_send(&s, t+=10, X5_SYNC, 0, 40, 0, 0) == X5_INVALID);
    assert(x5_send(&s, t+=10, X5_SYNC, 0, 0, 0, 0) == X5_OK);
    assert(x5_send(&s, t+=10, 0xff, 1, 1, 0, 0) == X5_INVALID);
    assert(x5_send(&s, t+=10, X5_SYNC, 0, 0, 0, 0) == X5_OK);
    assert(x5_send(&s, t+=10, X5_HOLD, 1, 60, 0, 1) == X5_INVALID);
    assert(x5_send(&s, t+=10, X5_SYNC, 0, 0, 0, 0) == X5_OK);
    assert(x5_send(&s, t+=10, X5_HOLD, 1, 20, 0, 0) == X5_INVALID);
    x5_zero(&s);
    test_write("SIM X5 lease: sync, range, duplicate, stale, wrap, exact 200 ms cutoff, no auto-resume PASS\n");
}

/* Exercise the actual UART3 ISR against the ARM test register window.
 * Only the RT-Thread receive queue is replaced. */
static unsigned rx_irq;
extern void USART3_IRQHandler(void);
void rt_hw_serial_isr(struct rt_serial_device *serial, int event)
{
    assert(event == RT_SERIAL_EVENT_RX_IND && serial);
    assert(USART3->DR == 0xa5);
    ++rx_irq;
}

static void check_x5_uart(void)
{
    uint8_t buf[X5_REPLY];
    for (unsigned k = 0; k < X5_REPLY; ++k) buf[k] = x5_velocity_ack[k];
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    USART1->DR = 0x99;
    assert(!h60_x5_uart_errors());
    assert(h60_x5_transmit(buf));
    assert(USART3->CR1 & USART_CR1_TXEIE);
    buf[5] ^= 1;
    assert(!h60_x5_transmit(buf)); /* Never overwrite an in-flight response. */
    assert(h60_x5_uart_errors() == 1);
    USART3->DR = 0xa5;
    USART3->SR = USART_SR_RXNE;
    USART3_IRQHandler();
    assert(rx_irq == 1 && USART3->DR == 0xa5);
    for (unsigned i = 0; i < X5_REPLY; ++i)
    {
        USART3->SR = USART_SR_TXE;
        if (i == 3) { USART3->DR = 0xa5; USART3->SR |= USART_SR_RXNE; }
        USART3_IRQHandler();
        assert(USART3->DR == x5_velocity_ack[i]);
    }
    assert(rx_irq == 2 && !(USART3->CR1 & USART_CR1_TXEIE));
    assert(USART3->CR1 & USART_CR1_RXNEIE);
    assert(USART1->DR == 0x99);
    assert(h60_x5_transmit(buf));
    for (unsigned i = 0; i < X5_REPLY; ++i)
    {
        USART3->SR = USART_SR_TXE | (i < 4 ? USART_SR_PE << i : 0);
        USART3_IRQHandler();
        assert(USART3->DR == buf[i]);
    }
    assert(!(USART3->CR1 & USART_CR1_TXEIE) && h60_x5_uart_errors() == 5);
    assert(h60_locked());
    test_write("SIM X5 UART3 IRQ: RX/TX overlap, two binary ACKs, busy, PE FE NE ORE, UART1 untouched LOCKED\n");
}

static void x5_forward(struct h60_x5 *s)
{
    assert(x5_send(s, 0, X5_SYNC, 0, 0, 0, 0) == X5_OK);
    assert(x5_send(s, 10, X5_SET, 1, 80, 0, 0) == X5_OK);
    for (unsigned ms = 20; ms <= 160; ms += 10)
    {
        x5_idle(s, ms);
        for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            assert(s->goal[w] == (int)ms / 2);
    }
}

static void check_x5_dynamic(void)
{
    for (int reverse = 0; reverse <= 1; ++reverse)
    {
        struct h60_x5 s = {0};
        x5_forward(&s);
        assert(x5_send(&s, 170, X5_SET, 2, reverse ? -80 : 0, 0, 0) == X5_OK);
        assert(s.phase == X5_BRAKE && s.reason == (reverse ? X5_REVERSAL : X5_ZERO));
        for (unsigned ms = 170; ms <= 320; ms += 10)
        {
            if (ms > 170) assert(x5_send(&s, ms, X5_SET, ms, -80, 0, 0) == X5_BUSY);
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
                assert(!s.target[w] && s.goal[w] == (320-(int)ms)/2);
        }
        uint8_t out[X5_REPLY];
        for (unsigned ms = 330; ms < 540; ms += 10)
        {
            struct x5_sample a = x5_good(ms);
            if (ms == 390) a.still = 0;
            assert(!h60_x5_receive(&s, 0, 0, &a, out));
            assert(s.phase == X5_BRAKE);
            x5_zero(&s);
        }
        x5_idle(&s, 540);
        assert(s.phase == X5_WAIT && s.last_rx == 170);
        assert(x5_send(&s, 550, X5_SET, 100, -60, 0, 0) == X5_NEED_SYNC);
        assert(x5_send(&s, 560, X5_SYNC, 101, 0, 0, 0) == X5_OK);
        assert(x5_send(&s, 570, X5_SET, 102, -60, 0, 0) == X5_OK);
        assert(s.goal[DRIVE_FR] == -5 && s.goal[DRIVE_RL] == -5);
    }
    /* A wheel passing through zero must not evade reversal detection. */
    struct h60_x5 s = {0};
    x5_forward(&s);
    for (unsigned ms = 170; ms <= 320; ms += 10)
        assert(x5_send(&s, ms, X5_SET, ms, 40, 40, 0) == X5_OK);
    assert(!s.goal[DRIVE_FL] && !s.goal[DRIVE_RR] && s.goal[DRIVE_FR] == 80);
    assert(x5_send(&s, 330, X5_SET, 330, 0, 80, 0) == X5_OK);
    assert(s.phase == X5_BRAKE && s.reason == X5_REVERSAL && s.goal[DRIVE_FR] == 75);
    /* Long operation, 20 Hz commands and a single 100 Hz update per sample. */
    s = (struct h60_x5){0};
    assert(x5_send(&s, 0, X5_SYNC, 65500, 0, 0, 0) == X5_OK);
    for (unsigned i = 1; i <= 12000; ++i)
    {
        int before[4];
        for (unsigned w = 0; w < 4; ++w) before[w] = s.goal[w];
        if (i % 5 == 1)
        {
            int y = (int)((i/25) % 21) - 10, turn = (int)((i/35) % 11) - 5;
            assert(x5_send(&s, i*10, X5_SET, 65501 + i/5, 60, y, turn) == X5_OK);
            assert(s.target[DRIVE_FL] == 60-y-turn && s.target[DRIVE_FR] == 60+y+turn);
            assert(s.target[DRIVE_RL] == 60+y-turn && s.target[DRIVE_RR] == 60-y+turn);
        }
        else x5_idle(&s, i*10);
        for (unsigned w = 0; w < 4; ++w)
        {
            int diff = s.goal[w] - before[w];
            assert(diff <= DRIVE_RAMP_STEP && diff >= -DRIVE_RAMP_STEP);
            assert(s.goal[w] > 0 && s.goal[w] <= DRIVE_MAX_SPEED);
        }
    }
    assert(s.accepted == 2401 && s.phase == X5_TRACK && !s.rejected && h60_locked());
    test_write("SIM X5 dynamic: 120 s, 2400 commands, 12000 ramps, zero, sign change, 150 ms quiet, resync LOCKED\n");
}

static void check_x5_faults(void)
{
    uint8_t buf[3*X5_FRAME], out[X5_REPLY];
    struct h60_x5 s = {0};
    x5_forward(&s);
    x5_packet(buf, X5_STOP, 5, 0, 0, 0);
    x5_packet(buf + X5_FRAME, X5_SYNC, 6, 0, 0, 0);
    x5_packet(buf + 2*X5_FRAME, X5_SET, 7, 80, 0, 0);
    struct x5_sample a = x5_good(170);
    assert(h60_x5_receive(&s, buf, sizeof(buf), &a, out) == X5_REPLY);
    assert(s.phase == X5_WAIT && s.reason == X5_STOPPED && s.accepted == 3);
    x5_zero(&s);
    for (enum x5_reason reason = X5_TIMING; reason <= X5_FEEDBACK; ++reason)
    {
        s = (struct h60_x5){0};
        x5_forward(&s);
        a = x5_good(170);
        if (reason == X5_TIMING) a.ms++;
        else if (reason == X5_IMU)
        {
            a.imu_ok = 0;
            x5_packet(buf, X5_HOLD, 2, 60, 0, 0);
        }
        else a.fault = reason;
        unsigned n = reason == X5_IMU ? X5_FRAME : 0;
        assert(h60_x5_receive(&s, buf, n, &a, out) == (n ? X5_REPLY : 0));
        assert(s.phase == X5_FAULT && s.reason == reason);
        if (reason == X5_IMU) assert(s.accepted == 2 && s.rejected == 1 && s.last_rx == 10);
        x5_zero(&s);
        assert(x5_send(&s, a.ms + 10, X5_SYNC, 10, 0, 0, 0) == X5_DENIED);
        assert(x5_send(&s, a.ms + 20, X5_STOP, 11, 0, 0, 0) == X5_DENIED);
        assert(s.phase == X5_FAULT && s.reason == reason);
    }
    s = (struct h60_x5){0};
    x5_forward(&s);
    a = x5_good(170);
    assert(!h60_x5_receive(&s, buf, X5_RX_LIMIT+1, &a, out));
    assert(s.phase == X5_FAULT && s.reason == X5_SERIAL);
    x5_zero(&s);
    s = (struct h60_x5){0};
    x5_forward(&s);
    assert(x5_send(&s, 170, X5_SET, 2, 0, 0, 0) == X5_OK);
    for (unsigned ms = 180; ms <= 1170; ms += 10)
    {
        a = x5_good(ms);
        a.still = 0;
        assert(!h60_x5_receive(&s, 0, 0, &a, out));
    }
    assert(s.phase == X5_FAULT && s.reason == X5_FEEDBACK);
    x5_zero(&s);
    test_write("SIM X5 faults: stop priority, time, IMU, ESTOP, lock, UART, feedback, failed settle latched PASS\n");
}

static void check_x5_yaw(void)
{
    uint8_t wire[X5_FRAME], out[X5_REPLY];
    for (int sign = -1; sign <= 1; sign += 2)
    {
        struct h60_x5 s = {0};
        assert(x5_send(&s, 0, X5_SYNC, 0, 0, 0, 0) == X5_OK);
        for (unsigned i = 1; i <= 20; ++i)
        {
            struct x5_sample a = x5_good(i*10);
            a.rate_mdps = sign * 10000;
            x5_packet(wire, X5_HOLD, i, 60, 0, 0);
            assert(h60_x5_receive(&s, wire, sizeof(wire), &a, out) == X5_REPLY);
            assert(s.hold.offset_udeg == sign * 100000 * ((int)i-1));
            assert(s.target[DRIVE_FL] == s.target[DRIVE_RL]);
            assert(s.target[DRIVE_FR] == s.target[DRIVE_RR]);
            assert((s.target[DRIVE_FR]-60) * sign <= -10);
            assert((s.target[DRIVE_FL]-60) * sign >= 10);
        }
        assert(s.goal[DRIVE_FL] == 60 + sign*15 && s.goal[DRIVE_RR] == 60 - sign*15);
        assert(x5_send(&s, 210, X5_SET, 21, 60, 0, 5) == X5_OK);
        assert(!s.heading && !s.hold.tracking && s.target[DRIVE_FR] == 65);
        assert(x5_send(&s, 220, X5_HOLD, 22, 60, 0, 0) == X5_OK);
        struct x5_sample a = x5_good(230);
        a.imu_ok = 0;
        assert(!h60_x5_receive(&s, 0, 0, &a, out));
        assert(s.phase == X5_FAULT && s.reason == X5_IMU);
        x5_zero(&s);
    }
    test_write("SIM X5 yaw: signed IMU trim, bounded, direct-turn override, stale rejection LOCKED\n");
}

/* Independent axes and divisor in external wheel order. Check signed
 * encoding as well as the distinction between a preview and MOVE limits. */
static void check_x5_grid(void)
{
    static const int v[] = {-80,-79,-60,-41,-40,-39,-20,-1,0,1,20,39,40,41,60,79,80};
    enum { N = sizeof(v) / sizeof(v[0]) };
    unsigned count = 0, low_count = 0, scaled = 0;
    for (unsigned i = 0; i < N; ++i)
        for (unsigned j = 0; j < N; ++j)
            for (unsigned k = 0; k < N; ++k)
            {
                struct h60_x5 s = {0};
                struct x5_sample a = x5_good(10);
                int x = v[i], y = v[j], turn = v[k];
                int peak = (x < 0 ? -x : x) + (y < 0 ? -y : y) + (turn < 0 ? -turn : turn);
                int raw[] = {x-y-turn, x+y+turn, x+y-turn, x-y+turn};
                int div = peak > 80 ? peak : 80;
                int max = peak > 80 ? 80 : peak;
                int low = 0;
                uint8_t wire[X5_FRAME], ack[X5_REPLY];
                assert(x5_send(&s, 0, X5_SYNC, 0, 0, 0, 0) == X5_OK);
                x5_packet(wire, X5_SET, 1, x, y, turn);
                assert(h60_x5_receive(&s, wire, X5_FRAME, &a, ack) == X5_REPLY);
                for (unsigned w = 0; w < 4; ++w)
                {
                    int target = raw[w] * 80 / div;
                    int goal = max > 5 ? target * 5 / max : target;
                    if (target && target > -40 && target < 40) low = 1;
                    assert(ack[8+2*w] == (uint8_t)target && ack[9+2*w] == (uint16_t)target / 256);
                    assert(ack[16+2*w] == (uint8_t)goal && ack[17+2*w] == (uint16_t)goal / 256);
                }
                assert(ack[3] == (0x80 | (low << 6)) && ack[6] == (peak ? X5_TRACK : X5_READY));
                unsigned crc = 0xffff;
                for (unsigned n = 0; n < X5_REPLY-2; ++n)
                {
                    unsigned b = ack[n] ^ (crc >> 8);
                    b ^= b >> 4;
                    crc = ((crc << 8) ^ (b << 12) ^ (b << 5) ^ b) & 0xffff;
                }
                assert(ack[24] == (uint8_t)crc && ack[25] == (crc >> 8));
                ++count;
                low_count += low;
                scaled += peak > 80;
            }
    assert(count == 4913 && low_count == 4198 && scaled == 4104);
    test_write("SIM X5 grid: 4913 vectors, 4198 low, 4104 scaled, wire order, signed targets, ramps and CRC PASS\n");
}

void check_x5(void)
{
    check_x5_protocol();
    check_x5_grid();
    check_x5_session();
    check_x5_dynamic();
    check_x5_faults();
    check_x5_yaw();
    check_x5_uart();
}

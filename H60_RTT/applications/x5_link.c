#include "board.h"
#include "x5_link.h"

static int within(int value, int limit)
{
    return value >= -limit && value <= limit;
}

/* Bounded stream decoder. Never pass UART3 bytes to the debug shell. */
static uint16_t x5_get(const uint8_t *p)
{
    return (uint16_t)(p[0] | (unsigned)p[1] << 8);
}

static void x5_put(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static uint16_t x5_crc(const uint8_t *p, unsigned n)
{
    uint16_t crc = 0xffffu;
    while (n--)
    {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

/* A broken frame can contain the front of a good frame. Preserve the
 * earliest possible suffix instead of losing the next 13 bytes. */
static int x5_byte(struct h60_x5 *s, uint8_t ch, uint32_t now)
{
    if (!s->used)
    {
        if (ch != 0xa5) return 0;
        s->partial_since = now;
    }
    s->frame[s->used++] = ch;
    if ((s->used < 2 || s->frame[1] == 0x5a) &&
        (s->used < 3 || s->frame[2] == 1))
    {
        if (s->used < X5_FRAME) return 0;
        if (x5_crc(s->frame, X5_FRAME - 2) == x5_get(s->frame + X5_FRAME - 2))
        {
            s->used = 0;
            return 1;
        }
        ++s->bad_crc;
    }
    unsigned i = 1;
    while (i < s->used)
    {
        if (s->frame[i] == 0xa5 && (i+1 >= s->used || s->frame[i+1] == 0x5a) &&
            (i+2 >= s->used || s->frame[i+2] == 1)) break;
        ++i;
    }
    s->used -= i;
    for (unsigned j = 0; j < s->used; ++j) s->frame[j] = s->frame[i+j];
    s->partial_since = now;
    return 0;
}

static void x5_clear(struct h60_x5 *s, enum x5_phase phase, enum x5_reason reason)
{
    if (s->phase == X5_FAULT) return; /* Keep the first fault until reset. */
    s->phase = phase;
    s->reason = reason;
    s->heading = s->quiet = s->low = 0;
    s->x = s->y = s->turn = 0;
    s->hold = (struct drive_heading){0};
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        s->target[w] = 0;
        if (phase != X5_BRAKE) s->goal[w] = s->direction[w] = 0;
    }
}

/* Only a valid command in the current session refreshes the deadline.
 * A stop has priority over sequence checks. Never queue a turn-around. */
static enum x5_result x5_command(struct h60_x5 *s, const struct x5_sample *a,
                                 uint16_t seq, int inhibited)
{
    unsigned op = s->frame[3];
    int16_t x = (int16_t)x5_get(s->frame + 6);
    int16_t y = (int16_t)x5_get(s->frame + 8);
    int16_t turn = (int16_t)x5_get(s->frame + 10);
    int zero = !x && !y && !turn;
    if (s->phase == X5_FAULT) return X5_DENIED;
    if (op == X5_STOP && zero)
    {
        x5_clear(s, X5_WAIT, X5_STOPPED);
        return X5_OK;
    }
    if (op == X5_SYNC && zero)
    {
        if (s->phase != X5_WAIT || !a->still || inhibited) return X5_BUSY;
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
        if (s->ticket && seq != s->ticket) goto invalid;
#endif
        x5_clear(s, X5_READY, X5_NONE);
    }
    else
    {
        if (op != X5_SET && op != X5_HOLD) goto invalid;
        if (s->phase == X5_WAIT) return X5_NEED_SYNC;
        if (s->phase == X5_BRAKE) return X5_BUSY;
        uint16_t advance = (uint16_t)(seq - s->seq);
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
        /* A motor session must observe a separate SYNC response before
         * the first nonzero vector. Never accept a queued SYNC+SET pair. */
        if (s->ticket && s->phase == X5_READY &&
            (advance != 1 || a->ms == s->last_rx || zero)) goto invalid;
#endif
        if (!advance || advance >= 0x8000u) return X5_OLD_SEQ;
        if (!within(x, DRIVE_MAX_SPEED) || !within(y, DRIVE_MAX_SPEED) ||
            !within(turn, DRIVE_MAX_SPEED) || (op == X5_HOLD && turn)) goto invalid;
        if (zero)
        {
            if (s->phase == X5_TRACK) x5_clear(s, X5_BRAKE, X5_ZERO);
        }
        else
        {
            int v[DRIVE_WHEELS];
            drive_mix(x, y, turn, DRIVE_MAX_SPEED, v);
            int reverse = 0, low = 0;
            for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
            {
                if (s->direction[w] * v[w] < 0) reverse = 1;
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
                if (s->ticket && s->phase == X5_TRACK &&
                    !!s->direction[w] != !!v[w]) reverse = 1;
#endif
                if (v[w] && within(v[w], DRIVE_MIN_SPEED - 1)) low = 1;
            }
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
            if (s->ticket && low) goto invalid;
#endif
            if (op == X5_HOLD && low) goto invalid;
            if (op == X5_HOLD && !a->imu_ok)
            {
                x5_clear(s, X5_FAULT, X5_IMU);
                return X5_DENIED;
            }
            if (reverse) x5_clear(s, X5_BRAKE, X5_REVERSAL);
            else
            {
                s->x = x; s->y = y; s->turn = turn;
                s->low = low;
                s->heading = op == X5_HOLD;
                if (!s->heading) s->hold = (struct drive_heading){0};
                s->phase = X5_TRACK;
                for (unsigned w = 0; w < DRIVE_WHEELS; ++w) s->target[w] = v[w];
            }
        }
    }
    s->last_rx = a->ms;
    s->seq = seq;
    return X5_OK;
invalid:
    x5_clear(s, X5_WAIT, X5_RANGE);
    return X5_INVALID;
}

/* Slew once per control sample, regardless of the number of packets.
 * Scale the change vector together. Remember signs through zero crossings. */
static void x5_step(struct h60_x5 *s, const struct x5_sample *a)
{
    static const struct drive_heading_gains gains = {4, 1, 15, DRIVE_MIN_SPEED};
    if (s->phase != X5_TRACK && s->phase != X5_BRAKE) return;
    if (s->heading && (!a->imu_ok ||
        !drive_hold(&s->hold, &gains, s->x, s->y, s->turn, DRIVE_MAX_SPEED,
                    a->rate_mdps, H60_SAMPLE_MS, s->target)))
    {
        x5_clear(s, X5_FAULT, X5_IMU);
        return;
    }
    int peak = 0;
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int d = s->target[w] - s->goal[w];
        if (!within(d, peak)) peak = d < 0 ? -d : d;
    }
    for (unsigned w = 0; w < DRIVE_WHEELS; ++w)
    {
        int d = s->target[w] - s->goal[w];
        s->goal[w] += peak > DRIVE_RAMP_STEP ? d * DRIVE_RAMP_STEP / peak : d;
        if (s->goal[w]) s->direction[w] = s->goal[w] > 0 ? 1 : -1;
    }
    if (s->phase == X5_BRAKE)
    {
        if (a->ms - s->last_rx >= X5_COAST_MS)
            x5_clear(s, X5_FAULT, X5_FEEDBACK);
        else if (peak || !a->still) s->quiet = 0;
        else if (++s->quiet * H60_SAMPLE_MS >= X5_SETTLE_MS)
            x5_clear(s, X5_WAIT, s->reason);
    }
}

static void x5_reply(uint8_t *reply, uint16_t seq, unsigned status, unsigned phase,
                     unsigned reason, const int first[4], const int second[4])
{
    static const uint8_t order[] = {DRIVE_FL, DRIVE_FR, DRIVE_RL, DRIVE_RR};
    reply[0] = 0x5a; reply[1] = 0xa5; reply[2] = 1;
    reply[3] = status;
    x5_put(reply + 4, seq);
    reply[6] = phase; reply[7] = reason;
    for (unsigned i = 0; i < DRIVE_WHEELS; ++i)
    {
        x5_put(reply + 8 + 2*i, first[order[i]]);
        x5_put(reply + 16 + 2*i, second[order[i]]);
    }
    x5_put(reply + X5_REPLY - 2, x5_crc(reply, X5_REPLY - 2));
}

#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
void h60_x5_feedback(uint8_t reply[X5_REPLY], unsigned seq, unsigned result,
                     const struct move_report *r)
{
    unsigned flags = X5_LIVE_FLAG | (r->settle == MOVE_STILL ? X5_STILL_FLAG : 0);
    x5_reply(reply, seq, flags | result, r->phase, r->reason, r->goal, r->speed);
}
#endif

unsigned h60_x5_receive(struct h60_x5 *s, const uint8_t *data, unsigned size,
                        const struct x5_sample *a, uint8_t reply[X5_REPLY])
{
    uint32_t now = a->ms;
    int inhibited = 0;
    if (a->fault) x5_clear(s, X5_FAULT, a->fault);
    if (size > X5_RX_LIMIT || (size && !data))
    {
        x5_clear(s, X5_FAULT, X5_SERIAL);
        size = 0;
    }
    if (s->timed && now - s->last_tick != H60_SAMPLE_MS)
    {
        if (s->phase != X5_WAIT) x5_clear(s, X5_FAULT, X5_TIMING);
        s->used = 0;
        inhibited = 1;
    }
    s->timed = 1;
    s->last_tick = now;
    if (s->used && now - s->partial_since >= X5_PARTIAL_MS)
    {
        ++s->truncated;
        s->used = 0;
    }
    if ((s->phase == X5_TRACK || s->phase == X5_READY) && now - s->last_rx >= X5_TIMEOUT_MS)
    {
        x5_clear(s, X5_WAIT, X5_EXPIRED);
        s->used = 0;
        inhibited = 1;
    }
    enum x5_result result = X5_OK;
    uint16_t seq = 0;
    int respond = 0;
    for (unsigned i = 0; i < size; ++i)
    {
        if (!x5_byte(s, data[i], now)) continue;
        respond = 1;
        seq = x5_get(s->frame + 4);
        result = x5_command(s, a, seq, inhibited);
        if (result == X5_OK) ++s->accepted;
        else ++s->rejected;
        if (s->phase == X5_WAIT || s->phase == X5_FAULT) inhibited = 1;
    }
    x5_step(s, a);
    if (!respond) return 0;
    if (s->phase == X5_FAULT) result = X5_DENIED;
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
    if (s->ticket)
    {
        s->reply_seq = seq;
        s->result = result;
        return X5_REPLY; /* LINK sends feedback after applying the sample. */
    }
#endif
#ifndef H60_LINK_BUILD
    x5_reply(reply, seq, X5_PREVIEW_FLAG | (s->low ? X5_LOW_FLAG : 0u) | result,
             s->phase, s->reason, s->target, s->goal);
#else
    (void)reply;
    return 0;
#endif
    return X5_REPLY;
}

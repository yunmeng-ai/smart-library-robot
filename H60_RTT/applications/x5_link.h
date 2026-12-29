#ifndef H60_X5_LINK_H
#define H60_X5_LINK_H
#if !defined(H60_QEMU) && !defined(H60_X5_BUILD) && !defined(H60_LINK_BUILD)
#error "X5 link requires QEMU, locked X5 or explicit LINK"
#endif
#include "drive.h"

/* X5/1 is a locked planner. LINK/1 uses the parser with a local gate.
 * RX: A5 5A 01 op seq:u16 x:i16 y:i16 turn:i16 crc:u16.
 * TX: 5A A5 01 status seq:u16 phase reason target[4] goal[4] crc:u16.
 * Little endian. CRC16/CCITT-FALSE covers everything except the CRC.
 * Both vectors are signed mm/s, in FL FR RL RR order on the wire only.
 * Preview status bit 7: planned target/goal. LINK status bit 5: applied
 * goal/measured speed, phase and reason from move_report. LINK bit 4
 * marks confirmed standstill, including a settled fault. */
enum { X5_PREVIEW_FLAG = 0x80, X5_LOW_FLAG = 0x40, X5_LIVE_FLAG = 0x20,
       X5_STILL_FLAG = 0x10 };
enum { X5_FRAME = 14, X5_REPLY = 26, X5_RX_LIMIT = 128,
       X5_TIMEOUT_MS = 200, X5_PARTIAL_MS = 30, X5_SETTLE_MS = 150, X5_COAST_MS = 1000 };
enum x5_operation { X5_SYNC, X5_SET, X5_HOLD, X5_STOP };
enum x5_phase { X5_WAIT, X5_READY, X5_TRACK, X5_BRAKE, X5_FAULT };
enum x5_result { X5_OK, X5_NEED_SYNC, X5_OLD_SEQ, X5_INVALID, X5_BUSY, X5_DENIED };
enum x5_reason {
    X5_NONE, X5_STOPPED, X5_EXPIRED, X5_RANGE, X5_REVERSAL, X5_ZERO,
    X5_TIMING, X5_IMU, X5_ESTOP, X5_LOCK, X5_SERIAL, X5_FEEDBACK
};

struct x5_sample {
    uint32_t ms;
    int32_t rate_mdps;
    int still, imu_ok;
    enum x5_reason fault;
};
struct h60_x5 {
    enum x5_phase phase;
    enum x5_reason reason;
    struct drive_heading hold;
    int target[DRIVE_WHEELS], goal[DRIVE_WHEELS], direction[DRIVE_WHEELS];
    int16_t x, y, turn;
    uint16_t seq;
#if defined(H60_LINK_BUILD) || defined(H60_MOTOR_BENCH)
    uint16_t ticket, reply_seq;
    uint8_t result;
#endif
    uint32_t last_rx, last_tick, partial_since;
    unsigned accepted, rejected, bad_crc, truncated;
    uint8_t frame[X5_FRAME], used, timed, heading, low, quiet;
};

/* Call once per 10 ms sample even with no data. One response at most,
 * for the last complete V1 frame in this sample. Zero-initialize s on boot. */
unsigned h60_x5_receive(struct h60_x5 *s, const uint8_t *data, unsigned size,
                        const struct x5_sample *sample, uint8_t reply[X5_REPLY]);
#endif

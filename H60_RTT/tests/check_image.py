"""Validate H60 firmware vectors, profile markers and linked MSH exports offline."""
import re
import struct
from pathlib import Path


FLASH_BASE = 0x08000000
MOVE_ID = b'H60-MOVE/7 '
MOVE8_ID = b'H60-MOVE/8 '
MOVE9_ID = b'H60-MOVE/9 '
MOVE10_ID = b'H60-MOVE/10 '
X5_ID = b'H60-X5/1 '
START_ID = b'H60-START/1 '
LINK_ID = b'H60-LINK/1 '
QUAD_ID = b'H60-QUAD/1 '


def check_symbols(elf, *, jog=False, turn=False, move=False, move8=False, x5=False, start=False, link=False, move9=False, move10=False, quad=False):
    """Use defined ELF symbols, not names in DWARF or discarded sections."""
    if sum((jog, turn, move, move8, x5, start, link, move9, move10, quad)) > 1:
        raise ValueError('Conflicting motion profiles')
    move = move or move9 or move10
    if elf[:6] != b'\x7fELF\x01\x01' or struct.unpack_from('<H', elf, 18)[0] != 40:
        raise ValueError('Expected an ARM ELF32 image')
    offset, = struct.unpack_from('<I', elf, 32)
    stride, count = struct.unpack_from('<HH', elf, 46)
    if stride != 40 or not count or offset + count * stride > len(elf):
        raise ValueError('Bad section table')
    sections = [struct.unpack_from('<10I', elf, offset + i*stride) for i in range(count)]
    tables = [s for s in sections if s[1] == 2]  # SHT_SYMTAB
    if len(tables) != 1 or tables[0][9] != 16 or tables[0][6] >= count:
        raise ValueError('Missing or invalid ELF symbol table')
    symbols = tables[0]
    strings = sections[symbols[6]]
    if strings[1] != 3 or any(s[4] + s[5] > len(elf) for s in (symbols, strings)):
        raise ValueError('Bad symbol or string bounds')
    names = elf[strings[4]:strings[4]+strings[5]]
    entries = elf[symbols[4]:symbols[4]+symbols[5]]
    defined = {}
    for pos, _, size, info, _, section in struct.iter_unpack('<IIIBBH', entries):
        if not section or not pos or (info & 15) in (3, 4):
            continue
        name = names[pos:names.index(0, pos)]
        defined[name] = size
    if b'h60_locked' not in defined:
        raise ValueError('Missing motor lock verification')
    forbidden = (b'h60_bench_', b'h60_test_', b'drive_preview', b'check_x5', b'x5_sim_')
    if not (jog or turn or move or move8 or start or link or quad):
        forbidden += (b'motor_', b'move_', b'jog_', b'turn_', b'h60_move', b'h60_jog', b'h60_turn')
    if not move10:
        forbidden += (b'h60_move10', b'move10')
    if not (move9 or move10):
        forbidden += (b'h60_move9', b'move9')
    if not quad:
        forbidden += (b'h60_quad', b'quad')
    if not start:
        forbidden += (b'h60_start',)
    if not link:
        forbidden += (b'h60_link',)
    if not (x5 or link):
        forbidden += (b'x5_', b'h60_x5_')
    bad = sorted(n for n in defined if n.startswith(forbidden))
    if bad:
        raise ValueError('Disallowed hardware symbols: ' + repr(bad))
    for enabled, group in (
            (jog, (b'h60_jog_command', b'h60_jog_sample', b'h60_jog_phase')),
            (turn, (b'h60_turn_command', b'h60_turn_update')),
            (move or move8, (b'h60_move_command',)),
            (move9 or move10, (b'h60_move9_snapshot', b'move9')),
            (move10, (b'h60_move10_row', b'h60_move10_rows', b'h60_move10_page', b'move10')),
            (quad, (b'h60_quad_command', b'h60_quad_row', b'h60_quad_snapshot', b'quad')),
            (start, (b'h60_start_command', b'h60_start_trace', b'h60_start_timing')),
            (link, (b'h60_link_command', b'h60_link_receive', b'h60_link_feedback',
                    b'h60_link_stats', b'h60_x5_feedback')),
            (move or move8 or start or link or quad, (b'h60_move_update', b'move')),
            (move or move8 or link, (b'drive_regulate',)),
            (x5 or link, (b'h60_x5_receive', b'h60_x5_transmit', b'h60_x5_uart_errors', b'drive_hold'))):
        for name in group:
            if (name in defined) != enabled:
                raise ValueError('Unexpected firmware feature: ' + repr(name))
    control_bytes = 992 if move8 or start else 656 if move10 else 652
    if (move or move8 or start or link or quad) and defined[b'move'] != control_bytes:
        raise ValueError('Unexpected MOVE telemetry layout')
    if move10 and defined[b'move10'] != 12 + 224 * 48:
        raise ValueError('Unexpected MOVE/10 diagnostic layout')
    if (move9 or move10) and defined[b'move9'] != 132:
        raise ValueError('Unexpected MOVE/9 diagnostic layout')
    print('PASS: linked symbols, motion profile and telemetry isolation')


def check_formats(image, ihex, elf):
    """Reassemble the addressed HEX records and ARM ELF load segments in memory."""
    reset, = struct.unpack_from('<I', image, 4)
    base, address, entry, ended = 0, FLASH_BASE, None, False
    for line in ihex.splitlines():
        if ended or not line.startswith(b':'):
            raise ValueError('Unexpected HEX record')
        rec = bytes.fromhex(line[1:].decode('ascii'))
        if len(rec) < 5 or len(rec) != rec[0] + 5 or sum(rec) & 255:
            raise ValueError('Bad HEX length or checksum')
        size, offset, kind = struct.unpack_from('>BHB', rec)
        data = rec[4:-1]
        if kind == 0 and size:
            pos = address - FLASH_BASE
            if base + offset != address or image[pos:pos+size] != data:
                raise ValueError('Non-contiguous HEX or BIN mismatch')
            address += size
        elif kind == 4 and not offset and size == 2:
            base = int.from_bytes(data, 'big') << 16
        elif kind == 5 and not offset and size == 4 and entry is None:
            entry = int.from_bytes(data, 'big')
        elif kind == 1 and not offset and not size:
            ended = True
        else:
            raise ValueError('Unexpected HEX record type or size')
    if not ended or entry != reset or address != FLASH_BASE + len(image):
        raise ValueError('Bad HEX entry, end marker or flash coverage')

    if elf[:6] != b'\x7fELF\x01\x01' or struct.unpack_from('<H', elf, 18)[0] != 40:
        raise ValueError('Expected 32-bit little-endian ARM ELF')
    entry, table = struct.unpack_from('<II', elf, 24)
    stride, count = struct.unpack_from('<HH', elf, 42)
    if entry != reset or stride != 32:
        raise ValueError('Bad ELF entry or program headers')
    address = FLASH_BASE
    for i in range(count):
        kind, start, _, load, size, mem, _, _ = struct.unpack_from('<8I', elf, table + stride * i)
        if kind != 1 or not size:
            continue
        pos = load - FLASH_BASE
        if (address != load or size > mem or start + size > len(elf) or
                image[pos:pos+size] != elf[start:start+size]):
            raise ValueError('ELF load segment differs from BIN')
        address += size
    if address != FLASH_BASE + len(image):
        raise ValueError('Incomplete ELF coverage')
    print('PASS: HEX + ELF flash segments match BIN, last byte 0x%08X' % (address - 1))


def check_exports(image, link_map, *, jog=False, turn=False, move=False, move8=False, x5=False, start=False, link=False, move9=False, move10=False, quad=False):
    """Read the real 32-bit {name, description, function} table from flash."""
    # A Thumb address in flash can still point to the wrong routine.
    # Check each named vector and each H60 shell function against its map.
    for slot, routine in ((1, b'Reset_Handler'), (3, b'HardFault_Handler'),
                          (14, b'PendSV_Handler'), (15, b'SysTick_Handler'),
                          (16 + 37, b'USART1_IRQHandler'), (16 + 39, b'USART3_IRQHandler')):
        address = re.search(rb'0x([0-9a-fA-F]+)\s+' + routine + rb'\s*$', link_map, re.M)
        if not address or struct.unpack_from('<I', image, slot*4)[0] != (int(address[1], 16) | 1):
            raise ValueError('Wrong vector for ' + routine.decode())
    matches = re.findall(rb'0x([0-9a-fA-F]+)\s+__fsymtab_(start|end)\s*=', link_map)
    bounds = {name: int(addr, 16) - FLASH_BASE for addr, name in matches}
    begin, end = bounds.get(b'start', -1), bounds.get(b'end', -1)
    if not 0 <= begin < end <= len(image) or begin % 4 or (end - begin) % 12:
        raise ValueError('Invalid FSymTab bounds')
    expected = set(b'help h60_mix h60_io h60_imu h60_wheel h60_enc h60_status'.split())
    if not (link or move9 or move10 or quad):
        expected.update(b'list list_device list_timer list_mutex list_sem list_thread version '
                        b'clear free ps'.split())
    if sum((jog, turn, move, move8, x5, start, link, move9, move10, quad)) > 1:
        raise ValueError('Conflicting motion profiles')
    move = move or move8 or move9 or move10
    if jog:
        expected.add(b'h60_jog')
    if turn:
        expected.add(b'h60_turn')
    if move:
        expected.add(b'h60_move')
    if start:
        expected.add(b'h60_start')
    if link:
        expected.add(b'h60_link')
    if quad:
        expected.add(b'h60_quad')
    if turn or move or x5 or start or link or quad:
        # Verify the KEEP/SORT init table after RT-Thread link-time optimization.
        # The shell must be invoked between board_end and rti_end on boot.
        slots = re.findall(rb'0x([0-9a-fA-F]+)\s+__rt_init_(\w+)\s*\r?$', link_map, re.M)
        labels = b'rti_start rti_board_start rti_board_end finsh_system_init rti_end'.split()
        if [label for _, label in slots] != labels or end + 4 * len(labels) > len(image):
            raise ValueError('Unexpected RT-Thread init sequence')
        for i, (addr, _) in enumerate(slots):
            pos = end + 4 * i
            handler, = struct.unpack_from('<I', image, pos)
            if (int(addr, 16) != FLASH_BASE + pos or not handler & 1 or
                    not FLASH_BASE < handler < FLASH_BASE + begin):
                raise ValueError('Bad RT-Thread init entry')
        finsh = re.search(rb'\.text\.finsh_system_init\s+0x([0-9a-fA-F]+)\s+', link_map)
        pos = end + 4 * labels.index(b'finsh_system_init')
        if not finsh or struct.unpack_from('<I', image, pos)[0] != (int(finsh[1], 16) | 1):
            raise ValueError('Missing FinSH initializer')
    exported = set()
    for name, _, handler in struct.iter_unpack('<III', image[begin:end]):
        pos = name - FLASH_BASE
        if not 0 <= pos < begin or not FLASH_BASE < handler < FLASH_BASE + begin or not handler & 1:
            raise ValueError('Invalid MSH command pointer')
        cmd = image[pos:image.index(0, pos, begin)]
        if cmd.startswith(b'h60_'):
            section = re.search(rb'\.text\.' + re.escape(cmd) + rb'\s+0x([0-9a-fA-F]+)\s+', link_map)
            if not section or handler != (int(section[1], 16) | 1):
                raise ValueError('Mismatched H60 command handler: ' + repr(cmd))
        if cmd in exported:
            raise ValueError('Duplicate MSH export: ' + repr(cmd))
        exported.add(cmd)
    if exported != expected:
        raise ValueError('Unexpected MSH command set: ' + repr(exported ^ expected))
    print('PASS: %d MSH exports, motion=%s' %
          (len(exported), 'h60_jog' if jog else 'h60_turn' if turn else 'h60_move' if move else
           'h60_start' if start else 'h60_link' if link else 'h60_quad' if quad else 'LOCKED'))


def check_image(image, *, jog=False, turn=False, move=False, move8=False, x5=False, start=False, link=False, move9=False, move10=False, quad=False):
    if sum((jog, turn, move, move8, x5, start, link, move9, move10, quad)) > 1:
        raise ValueError('motion profiles are mutually exclusive')
    move = move or move8 or move9 or move10
    if not 1024 <= len(image) <= 512 * 1024:
        raise ValueError('Image length outside STM32F407VE flash')
    sp, = struct.unpack_from('<I', image)
    if not 0x20000000 < sp <= 0x20020000 or sp % 8:
        raise ValueError('Initial MSP must be aligned in SRAM')
    vectors = [struct.unpack_from('<I', image, 4 * n)[0]
               for n in (1, 3, 14, 15, 16 + 37, 16 + 39)]
    if len(set(vectors)) != len(vectors) or not all(
            0x08000000 < v < 0x08000000 + len(image) and v & 1 for v in vectors):
        raise ValueError('Bad reset, fault, scheduler or UART vectors')
    if jog:
        required = (b'H60-JOG/5 ', b'h60_jog\0', b'BATTERY_ONLY\0', b'dip_mode=HOLD_ON',
                    b'pin_high=%u pin_expected=%u', b'PIN_MISMATCH\0', b'SAMPLE_MISSED\0',
                    b'pwm_hz=%u timer_expected=%u',
                    b'READY\0', b'RUNNING\0', b'STOPPED\0',
                    b'jog_result=%s timer_starts=%u timer_confirmed=%u')
        forbidden = (b'H60-LIB/', b'H60-TURN/', b'h60_turn', b'H60-JOG/1 ', b'H60-JOG/2 ',
                     b'H60-JOG/3 ', b'H60-JOG/4 ', b'WAIT_DIP\0')
    elif start or link or quad:
        identity = QUAD_ID if quad else START_ID if start else LINK_ID
        if len(image) > 32 * 1024 or image.count(identity) != 2:
            raise ValueError('Invalid START/LINK/QUAD identity or image beyond sector 1')
        required = (identity + b'cpu=%u tick_hz=%u tick=%u samples=%u',
                    identity + b'OpenCTR H60 V3.2 ready. Motor outputs locked.',
                    b'BATTERY_ONLY\0', b'prepare\0', b'stop\0', b'LINK_LOST\0',
                    b'ABNORMAL_STEP\0', b'OVERSPEED\0', b'REVERSE\0', b'OTHER_WHEEL\0',
                    b'WATCHDOG\0', b'STALL\0', b'ESTOP\0', b'TIMEOUT\0', b'STILL\0',
                    b'UNSTABLE\0', b'INVALID\0', b'settle=%s')
        if quad:
            if image.count(b'H60-QUAD/') != 2:
                raise ValueError('Unexpected QUAD identity')
            required += (b'h60_quad\0', b'fire\0', b'keep\0', b'FWD\0', b'360\0',
                         b'FWD360 target=%u tolerance=%u max_permille=%u lease_ms=%u timeout_ms=%u',
                         b'bits=FL1,RL2,FR4,RR8 cut=%u stalled=%u outside=%u rows=%u pin_fault=%u',
                         b'gaps=%u min_us=%u max_us=%u max_after=%u bad_clock=%u', b'SLOT_TIMING\0',
                         b'Q ms adc FL FR RL RR pwmFL pwmFR pwmRL pwmRR',
                         b'count=%d deg_x100=%d error=%d off=%d off_ms=%u lead=%u',
                         b'sent=%u verified=%u high=%u peak_duty=%u back=%u retreat=%u rollback=%u',
                         b'SETTLING\0', b'OUT_OF_RANGE\0', b'trace\0')
        elif start:
            required += (b'h60_start\0', b'fire\0', b'FR MA/IN1 diagnostic',
                         b'last_slot_us=%u max_error_us=%u pin_high=%u TIM1_cnt=%u..%u',
                         b'trace_ms=%u adc=%u FR=%d raw=%u flags=%u')
        else:
            required += (b'h60_link\0', b'arm\0', b'UART3', b'crc_errors=%u')
        forbidden = (b'H60-LIB/', b'H60-JOG/', b'H60-TURN/', b'h60_jog', b'h60_turn',
                     b'slow\0', b'prepare4\0', b'fire4\0')
        forbidden += (b'REV\0', b'180\0', b'arm\0') if quad else (b'keep\0',)
    elif move:
        if len(image) > 32 * 1024:
            raise ValueError('MOVE image exceeds the first two 16 KiB sectors')
        # Both the status line and the boot banner identify this firmware.
        identity = MOVE10_ID if move10 else MOVE9_ID if move9 else MOVE8_ID if move8 else MOVE_ID
        identities = (identity + b'cpu=%u tick_hz=%u tick=%u samples=%u',
                      identity + b'OpenCTR H60 V3.2 ready. Motor outputs locked.')
        required = (*identities, b'h60_move\0', b'BATTERY_ONLY\0', b'prepare\0', b'fire\0',
                    b'keep\0', b'slow\0', b'stop\0', b'lease_ms=%u', b'LINK_LOST\0',
                    b'ABNORMAL_STEP\0', b'OVERSPEED\0', b'REVERSE\0', b'OTHER_WHEEL\0',
                    b'WATCHDOG\0', b'STALL\0', b'ESTOP\0', b'TIMEOUT\0', b'rpm_x100=%d',
                    b'prepare4\0', b'fire4\0', b'settle=%s', b'UNSTABLE\0', b'STILL\0',
                    b'cruise_frames=%u', b'mean_mm_s_x10=%d', b'first_forward_ms=%u peak_duty=%u',
                    b'reverse_cause=%u first_reverse_ms=%u recover_until_ms=%u',
                    b'target=%d goal=%d speed=%d duty=%d along=%d back=%u count=%d',
                    b'off=%d rev_x10000=%d deg_x100=%d peak_rpm_x100=%d pulses=%u verified=%u')
        forbidden = (b'H60-LIB/', b'H60-JOG/', b'H60-TURN/', b'h60_jog', b'h60_turn')
        if image.count(b'H60-MOVE/') != len(identities):
            raise ValueError('Unexpected additional or missing MOVE firmware identity')
    elif turn:
        if len(image) > 32 * 1024:
            raise ValueError('TURN image exceeds the first two 16 KiB sectors')
        required = (b'H60-TURN/10 ', b'h60_turn\0', b'BATTERY_ONLY\0',
                    b'SEQ4\0', b'SEQ4 step=%u/4 FL FR RL RR', b'GAP\0', b'pass=%s pos=%d',
                    b'max_retreat=%u retreat_limit=%u',
                    b'cutoff=%d lead=%u speed_counts_10ms=%u coast=%d reverse_step=%d settled=%u',
                    b'settled_pos=%d settled_error=%d',
                    b'FL\0', b'RL\0', b'FR\0', b'RR\0', b'prepare\0', b'fire\0', b'stop\0',
                    b'min_permille=%u brake_margin_counts=%u',
                    b'other_raw offset_limit=%d travel_limit=%u',
                    b'wheel=NONE route=NONE', b'wheel=%s route=M%c/IN%u dir=%s',
                    b'FWD\0', b'REV\0', b'180\0', b'360\0', b'rollback=%u limit=%u',
                    b'rpm_x100=%d', b'rpm_valid=%d', b' M%c=%d/%u', b'turn_progress=%d error=%d',
                    b'REVERSE\0', b'OTHER_WHEEL\0', b'STALL\0', b'SETTLING\0',
                    b'WATCHDOG\0', b'ABNORMAL_STEP\0', b'TIMEOUT\0', b'OUT_OF_RANGE\0')
        forbidden = (b'H60-LIB/', b'H60-JOG/', b'H60-TURN/1 ', b'H60-TURN/2 ',
                     b'H60-TURN/3 ', b'H60-TURN/4 ', b'H60-TURN/5 ', b'H60-TURN/6 ',
                     b'H60-TURN/7 ', b'H60-TURN/8 ', b'wheel=FR route=MA/IN1', b'wheel=%s route=M%c/IN1',
                     b'h60_jog', b'WAIT_DIP\0',
                     b'motor_test\0', b'move_spd\0')
    else:
        if x5:
            if len(image) > 32 * 1024 or image.count(b'H60-X5/') != 2:
                raise ValueError('Invalid X5 preview identity or size')
            required = (X5_ID + b'cpu=%u tick_hz=%u tick=%u samples=%u',
                        X5_ID + b'OpenCTR H60 V3.2 ready. Motor outputs locked.',
                        b'x5=PREVIEW_ONLY', b'target fl=%d fr=%d rl=%d rr=%d',
                        b'goal fl=%d fr=%d rl=%d rr=%d', b'crc_errors=%u')
        else:
            required = (b'H60-LIB/4',)
        forbidden = (b'H60-JOG/', b'H60-TURN/', b'h60_jog', b'h60_turn', b'BATTERY_ONLY', b'dip_mode=HOLD_ON',
                     b'jog_result=', b'timer_confirmed=', b'pwm_hz=', b'timer_expected=',
                     b'pin_high=', b'pin_expected=', b'PIN_MISMATCH', b'SAMPLE_MISSED')
    launch = (b'launch_ms=%u launch_limit=%u delay_ms=%u last_check_us=%u max_error_us=%u retreat_limit=%u rollback_limit=%u',
              b'launch=%u exit=%u handoff_count=%d handoff=%d retreat=%u rollback=%u first_back_ms=%u')
    trace = (b'fr_rows=%u page=%u', b'fr_count=%d fr_mm_s=%d', b'fr10=UNAVAILABLE',
             b'FR10 ticket=%u rows=%u first=%d', b'T%u' + b',%d' * 19 + b',%u' + b',%d' * 3 + b'\n')
    if move10:
        required += trace
        forbidden += (MOVE9_ID,)
    else:
        forbidden += trace + (MOVE10_ID,)
    if move9 or move10:
        required += launch
    else:
        forbidden += launch + (MOVE9_ID,)
    forbidden += (b'H60-LIB/',) if x5 else (b'H60-X5/', b'x5=PREVIEW_ONLY')
    if not start:
        forbidden += (b'H60-START/', b'h60_start', b'FR MA/IN1 diagnostic')
    if not link:
        forbidden += (b'H60-LINK/', b'h60_link')
    if not move:
        forbidden += (b'H60-MOVE/', b'h60_move', b'prepare4\0', b'fire4\0')
    if not quad:
        forbidden += (b'H60-QUAD/', b'h60_quad', b'FWD360 target=', b'SLOT_TIMING\0')
    if not (move or start or link or quad):
        forbidden += (b'lease_ms=', b'LINK_LOST', b'rev_x10000=')
    if not turn:
        forbidden += (b'SEQ4', b'max_retreat=', b'pass=%s pos=')
    for marker in forbidden:
        if marker in image:
            raise ValueError('Wrong firmware profile: ' + repr(marker))
    common = (b'h60_status\0', b'h60_enc\0', b'h60_wheel\0',
              b'h60_mix\0', b'h60_imu\0', b'h60_io\0')
    if not (link or move9 or move10 or quad):
        common += (b'list_device\0', b'list_thread\0')
    for marker in (*required, *common):
        if marker not in image:
            raise ValueError('Required marker missing: ' + repr(marker))
    for cmd in (b'motor_test', b'pwm', b'pin', b'move_spd', b'm_dir', b'pid'):
        if b'\0' + cmd + b'\0' in image:
            raise ValueError('Unexpected command: ' + repr(cmd))
    print('PASS: %d bytes, MSP=%08X, reset=%08X, handlers and commands OK' %
          (len(image), sp, vectors[0]))


if __name__ == '__main__':
    check_image((Path(__file__).resolve().parents[1] / 'build/H60_RTT.bin').read_bytes())

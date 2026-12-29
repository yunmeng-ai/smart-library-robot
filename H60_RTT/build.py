"""Compile only the selected RT-Thread kernel, CMSIS files and local sources."""
import argparse
import hashlib
import os
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
from subprocess import run

from tests.check_image import check_exports, check_image, check_formats, check_symbols

ROOT = Path(__file__).resolve().parent
if not os.environ.get('RTT_STUDIO_HOME'):
    raise SystemExit('请将 RTT_STUDIO_HOME 指向本机 RT-Thread Studio 安装目录。')
STUDIO = Path(os.environ['RTT_STUDIO_HOME'])
PACKS = STUDIO / 'repo/Extract'
RT = PACKS / 'RT-Thread_Source_Code/RT-Thread/4.1.1'
F4 = PACKS / 'Chip_Support_Packages/RealThread/STM32F4/0.2.3'
CMSIS = F4 / 'libraries/CMSIS'
CHIP = CMSIS / 'Device/ST/STM32F4xx'
BIN = PACKS / 'ToolChain_Support_Packages/ARM/GNU_Tools_for_ARM_Embedded_Processors/5.4.1/bin'
OUT = ROOT / 'build'
QEMU = STUDIO / 'platform/env_released/env/tools/qemu/qemu32/qemu-system-arm.exe'
CPU = ['-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=soft']
JOG_FLAGS = ['-DH60_JOG_BUILD', '-DH60_JOG_EXPLICIT']
TURN_FLAGS = ['-DH60_TURN_BUILD', '-DH60_TURN_EXPLICIT']
MOVE_FLAGS = ['-DH60_MOVE_BUILD', '-DH60_MOVE_EXPLICIT']
MOVE8_FLAGS = [*MOVE_FLAGS, '-DH60_MOVE8_BUILD']
MOVE9_FLAGS = [*MOVE_FLAGS, '-DH60_MOVE9_BUILD', '-DH60_MOVE9_EXPLICIT']
MOVE10_FLAGS = [*MOVE_FLAGS, '-DH60_MOVE10_BUILD', '-DH60_MOVE10_EXPLICIT']
X5_FLAGS = ['-DH60_X5_BUILD', '-DH60_X5_EXPLICIT']
START_FLAGS = [*MOVE_FLAGS, '-DH60_START_BUILD', '-DH60_START_EXPLICIT']
LINK_FLAGS = [*MOVE_FLAGS, '-DH60_LINK_BUILD', '-DH60_LINK_EXPLICIT']
QUAD_FLAGS = [*MOVE_FLAGS, '-DH60_QUAD_BUILD', '-DH60_QUAD_EXPLICIT']
PROFILES = ('jog', 'turn', 'move', 'move8', 'x5', 'start', 'link', 'move9', 'move10', 'quad')
CC = ['-Os', '-g', '-std=gnu11', '-ffunction-sections', '-fdata-sections', '-Wall']
DRIVERS = RT / 'components/drivers'
SHELL = RT / 'components/finsh'
INC = [ROOT, ROOT / 'applications', ROOT / 'board', RT / 'include', DRIVERS / 'include',
       SHELL, CMSIS / 'Include', CHIP / 'Include']
KERNEL = 'clock components device idle ipc irq kservice mem object scheduler thread timer'
SOURCES = [RT / 'src' / (unit + '.c') for unit in KERNEL.split()]
SOURCES += [RT / 'libcpu/arm/cortex-m4' / f for f in ('cpuport.c', 'context_gcc.S')]
SOURCES += [SHELL / f for f in ('cmd.c', 'msh.c', 'msh_parse.c', 'shell.c')]
SOURCES += [DRIVERS / f for f in ('serial/serial.c', 'ipc/completion.c', 'ipc/dataqueue.c')]
SOURCES += [CHIP / 'Source/Templates/system_stm32f4xx.c',
            CHIP / 'Source/Templates/gcc/startup_stm32f407xx.s',
            ROOT / 'board/board.c', ROOT / 'board/uart.c',
            ROOT / 'applications/main.c', ROOT / 'applications/drive.c']


def tool(name, *args):
    exe = BIN / ('arm-none-eabi-' + name + '.exe')
    run([exe, *args], cwd=ROOT, check=True)


def profile(*, jog=False, turn=False, move=False, move8=False, x5=False,
            start=False, link=False, move9=False, move10=False, quad=False):
    if sum((jog, turn, move, move8, x5, start, link, move9, move10, quad)) > 1:
        raise ValueError('motion profiles are mutually exclusive')
    if jog:
        return 'H60_JOG', JOG_FLAGS
    if turn:
        return 'H60_TURN', TURN_FLAGS
    if move:
        return 'H60_MOVE', MOVE_FLAGS
    if move8:
        return 'H60_MOVE8', MOVE8_FLAGS
    if move9:
        return 'H60_MOVE9', MOVE9_FLAGS
    if move10:
        return 'H60_MOVE10', MOVE10_FLAGS
    if x5:
        return 'H60_X5', X5_FLAGS
    if start:
        return 'H60_START', START_FLAGS
    if link:
        return 'H60_LINK', LINK_FLAGS
    if quad:
        return 'H60_QUAD', QUAD_FLAGS
    return 'H60_RTT', []


def compile_one(source, **options):
    flags = CC if source.suffix == '.c' else []
    if ROOT in source.parents:
        flags = [*flags, '-Wextra', '-Werror']
    name, defines = profile(**options)
    flags = [*flags, *defines]
    if name not in ('H60_RTT', 'H60_JOG'):
        # Optimize the RT-Thread C units together. Leave hardware code,
        # startup and the Cortex-M port on their original compilation path.
        if source.suffix == '.c' and RT in source.parents and source.name != 'cpuport.c':
            flags.append('-flto')
    prefix = '' if name == 'H60_RTT' else name + '.'
    obj = OUT / (prefix + source.name + '.o')
    tool('gcc', *CPU, *flags, '-DSTM32F407xx', *['-I' + str(i) for i in INC],
         '-c', source, '-o', obj)
    return obj


def firmware(**options):
    name, _ = profile(**options)
    sources = [*SOURCES, ROOT / 'applications/x5_link.c'] if name in ('H60_X5', 'H60_LINK') else SOURCES
    if name in ('H60_LINK', 'H60_MOVE9', 'H60_MOVE10', 'H60_QUAD'):
        sources = [s for s in sources if s != SHELL / 'cmd.c']
    with ThreadPoolExecutor(max_workers=6) as pool:
        objects = list(pool.map(partial(compile_one, **options), sources))
    script = ROOT / 'board/h60.ld'
    elf = OUT / (name + '.elf')
    lto = name not in ('H60_RTT', 'H60_JOG')
    link_flags = ['-Os', '-flto', '-ffunction-sections', '-fdata-sections'] if lto else []
    tool('gcc', *CPU, *link_flags, '-nostartfiles', '--specs=nano.specs', '--specs=nosys.specs',
         '-T', script, f'-Wl,--gc-sections,-Map=build/{name}.map', *objects, '-o', elf)
    tool('size', elf)
    verify(export=True, **options)


def verify(*, export=False, **options):
    """Check linked symbols before export. By default only read existing artifacts."""
    name, _ = profile(**options)
    elf = OUT / (name + '.elf')
    data = elf.read_bytes()
    check_symbols(data, **options)
    if export:
        for fmt, extension in [('binary', 'bin'), ('ihex', 'hex')]:
            tool('objcopy', '-O', fmt, elf, OUT / (name + '.' + extension))
    image = (OUT / (name + '.bin')).read_bytes()
    check_formats(image, (OUT / (name + '.hex')).read_bytes(), data)
    check_image(image, **options)
    check_exports(image, (OUT / (name + '.map')).read_bytes(), **options)
    print(f'{name}.bin {len(image)} bytes SHA256 {hashlib.sha256(image).hexdigest()}')


def verify_profiles():
    """Read-only verification. An unbuilt optional profile must not mask a partial build."""
    present = {}
    for key in ('', *PROFILES):
        options = {key: True} if key else {}
        name, _ = profile(**options)
        if key in ('start', 'link', 'move9', 'move10', 'quad') and not any(OUT.glob(name + '.*')):
            print(name + ' not built')
            continue
        verify(**options)
        present[name] = options
    rejected = 0
    for name in present:
        for ext, check in [('elf', check_symbols), ('bin', check_image)]:
            data = (OUT / (name + '.' + ext)).read_bytes()
            for other, options in present.items():
                if name == other:
                    continue
                try:
                    check(data, **options)
                except ValueError:
                    rejected += 1
                else:
                    raise ValueError(f'{name}.{ext} accepted as {other}')
    print(f'PASS: {len(present)} profiles, {rejected} wrong ELF/BIN assignments rejected')


def test():
    includes = ['-I' + str(i) for i in INC]
    for flags, message in [
            *[(flags, b'H60_QUAD_BUILD requires the isolated four-wheel turn target') for flags in
              (['-DH60_QUAD_BUILD'], [*MOVE_FLAGS, '-DH60_QUAD_BUILD'], QUAD_FLAGS[2:],
               [*QUAD_FLAGS, *START_FLAGS], [*QUAD_FLAGS, *LINK_FLAGS],
               [*QUAD_FLAGS, *X5_FLAGS], [*QUAD_FLAGS, '-DH60_MOVE8_BUILD'],
               [*QUAD_FLAGS, *MOVE9_FLAGS], [*QUAD_FLAGS, *MOVE10_FLAGS])],
            *[(flags, b'H60_MOVE10_BUILD requires the isolated telemetry target') for flags in
              (['-DH60_MOVE10_BUILD'], [*MOVE_FLAGS, '-DH60_MOVE10_BUILD'], MOVE10_FLAGS[2:],
               [*MOVE10_FLAGS, *START_FLAGS], [*MOVE10_FLAGS, *LINK_FLAGS],
               [*MOVE10_FLAGS, *X5_FLAGS], [*MOVE10_FLAGS, '-DH60_MOVE8_BUILD'],
               [*MOVE10_FLAGS, *MOVE9_FLAGS])],
            *[(flags, b'H60_MOVE9_BUILD requires the isolated closed-loop target') for flags in
              (['-DH60_MOVE9_BUILD'], [*MOVE_FLAGS, '-DH60_MOVE9_BUILD'], MOVE9_FLAGS[2:],
               [*MOVE9_FLAGS, *START_FLAGS], [*MOVE9_FLAGS, *LINK_FLAGS],
               [*MOVE9_FLAGS, *X5_FLAGS], [*MOVE9_FLAGS, '-DH60_MOVE8_BUILD'])],
            *[(flags, b'H60_START_BUILD requires the isolated FR target') for flags in
              (['-DH60_START_BUILD'], [*MOVE_FLAGS, '-DH60_START_BUILD'],
               [*START_FLAGS, '-DH60_MOVE8_BUILD'], [*START_FLAGS, *LINK_FLAGS])],
            *[(flags, b'H60_LINK_BUILD requires the isolated UART3 target') for flags in
              (['-DH60_LINK_BUILD'], [*MOVE_FLAGS, '-DH60_LINK_BUILD'],
               [*LINK_FLAGS, '-DH60_MOVE8_BUILD'], [*LINK_FLAGS, *X5_FLAGS])],
            *[(flags, b'H60_MOVE_BUILD requires an isolated hardware target')
              for opts in (START_FLAGS, LINK_FLAGS, MOVE9_FLAGS, MOVE10_FLAGS, QUAD_FLAGS)
              for flags in ([*opts, '-DH60_QEMU'], [*opts, *TURN_FLAGS], [*opts, *JOG_FLAGS],
                            [*opts, '-DH60_MOTOR_BENCH'])],
            *[(flags, b'H60_X5_BUILD requires an isolated locked preview') for flags in
              (['-DH60_X5_BUILD'], [*X5_FLAGS, '-DH60_QEMU'], [*X5_FLAGS, '-DH60_MOTOR_BENCH'],
               [*X5_FLAGS, *JOG_FLAGS], [*X5_FLAGS, *TURN_FLAGS],
               [*X5_FLAGS, *MOVE_FLAGS], [*X5_FLAGS, *MOVE8_FLAGS])],
            (['-DH60_MOVE8_BUILD'], b'H60_MOVE8_BUILD requires the explicit MOVE hardware profile'),
            *[(flags, b'H60_MOVE_BUILD requires an isolated hardware target') for flags in
              (['-DH60_MOVE_BUILD'], [*MOVE_FLAGS, '-DH60_QEMU'], [*MOVE_FLAGS, *TURN_FLAGS],
               [*MOVE_FLAGS, *JOG_FLAGS], [*MOVE_FLAGS, '-DH60_MOTOR_BENCH'])],
            (['-DH60_MOTOR_BENCH'], b'H60_MOTOR_BENCH requires simulated peripherals'),
            (['-DH60_JOG_BUILD'], b'H60_JOG_BUILD requires the separate hardware jog target'),
            ([*JOG_FLAGS, '-DH60_QEMU'], b'H60_JOG_BUILD requires the separate hardware jog target'),
            ([*TURN_FLAGS, *JOG_FLAGS], b'H60_TURN_BUILD and H60_JOG_BUILD are separate hardware targets'),
            (['-DH60_TURN_BUILD'], b'H60_TURN_BUILD requires the separate authorized hardware target'),
            ([*TURN_FLAGS, '-DH60_QEMU'], b'H60_TURN_BUILD requires the separate authorized hardware target')]:
        guard = run([BIN / 'arm-none-eabi-gcc.exe', *CPU, '-fsyntax-only',
                     '-DSTM32F407xx', *flags, *includes, 'board/board.c'],
                    cwd=ROOT, capture_output=True)
        if not guard.returncode or message not in guard.stderr:
            raise ValueError('Missing hardware guard: ' + repr(guard.stderr))
    for flags in ([], JOG_FLAGS, TURN_FLAGS, MOVE_FLAGS, MOVE8_FLAGS, X5_FLAGS,
                  START_FLAGS, LINK_FLAGS, MOVE9_FLAGS, MOVE10_FLAGS, QUAD_FLAGS):
        units = ['board/board.c', 'board/uart.c', 'applications/main.c', 'applications/drive.c']
        if flags in (X5_FLAGS, LINK_FLAGS):
            units.append('applications/x5_link.c')
        tool('gcc', *CPU, *CC, '-Wextra', '-Werror', '-fsyntax-only',
             '-DSTM32F407xx', *flags, *includes, *units)
    simulate()
    print('PASS: hardware profile syntax and isolation guards')


def simulate():
    """Rebuild and run only the simulated peripheral suite during development."""
    elf = OUT / 'test_drive.elf'
    tool('gcc', *CPU, *CC, '-Wextra', '-Werror', '-nostdlib', '-Wl,--gc-sections',
         '-DSTM32F407xx', '-DH60_QEMU', '-DH60_MOTOR_BENCH', *['-I' + str(i) for i in INC],
         '-Ttests/qemu.ld', 'tests/test_drive.c', 'tests/test_x5.c', 'tests/start.S',
         'applications/x5_link.c', 'board/uart.c',
         'applications/drive.c', 'board/board.c', '-lc', '-lgcc', '-o', elf)
    run([QEMU, '-M', 'mps2-an386', '-nographic', '-semihosting', '-kernel', elf],
        timeout=15, check=True)
    print('PASS: Cortex-M4 VIN ADC, panel, MPU6050 bus, calibration, tilt, relative yaw, encoder replay, '
          'speed PID, heading hold, mecanum, bench (8 routes, supply, faults, watchdog, '
          'stop latch), jog permission, single shot, 16 wheel/direction/angle combinations, '
          'signed RPM, TURN replay, dual rollback bounds, SEQ4, coast, inactive wheel limits, '
          'MOVE startup, four PID loops, 8 vectors, independent wheel commands, '
          'signed counts, per-wheel pulses, peak RPM, coast, heartbeat, final pulse, '
          'fault injection, simulated heading, MOVE/8 trace, X5 protocol, FR START, '
          'LINK control, MOVE/9 launch, closed-loop handoff and coast, MOVE/10 FR trace, '
          'QUAD simultaneous turn and individual cutoff')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('target', choices=('all', 'firmware', 'test', 'clean', 'verify', *PROFILES),
                        nargs='?', default='all')
    target = parser.parse_args().target
    if target == 'verify':
        verify_profiles()
        raise SystemExit(0)
    OUT.mkdir(exist_ok=True)
    if target == 'clean':
        for name in [s.name + '.o' for s in SOURCES] + ['H60_RTT.' + e for e in ('bin', 'elf', 'hex', 'map')] + ['test_drive.elf']:
            (OUT / name).unlink(missing_ok=True)
    if target in ('test', 'all', *PROFILES):
        test()
    if target in ('firmware', 'all'):
        firmware()
    if target in PROFILES:
        firmware(**{target: True})

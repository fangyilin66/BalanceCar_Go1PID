"""Run actual CCD/PID C code on a host GCC with hardware calls stubbed.

This checks control logic, not ADC timing, wiring, or physical steering direction.
Run: python tests/run_ccd_checks.py
"""
from pathlib import Path
import ctypes as C
import os
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
GCC = os.environ.get('CCD_TEST_CC') or shutil.which('gcc')
if not GCC:
    candidate = Path(r'D:\Mworks\Syslab 2026b\Tools\SyslabCC\mingw64\bin\gcc.exe')
    GCC = str(candidate) if candidate.exists() else None
if not GCC:
    raise SystemExit('Set CCD_TEST_CC to a host GCC executable.')

STUB = '''
#include <stdint.h>
#include <math.h>
#include "upright_config.h"
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint32_t uint32;
typedef int UARTn_e;
enum { PORTE=4, GPO=1, ADC0=0, ADC0_SE16=16, ADC_10bit=2 };
#define DisableInterrupts ((void)0)
void PID_Reset(void);
void GPIO_Init(int,int,int,int);
void GPIO_Ctrl(int,int,int);
void ADC_Init(int);
u16 ADC_Mid(int,int,int);
void UART_Put_Char(int,u8);
#include "CCD.h"
'''
HARDWARE = '''
#include "include.h"
volatile uint32 control_ms;
int adc_reads;
void GPIO_Init(int a,int b,int c,int d) {(void)a;(void)b;(void)c;(void)d;}
void GPIO_Ctrl(int a,int b,int c) {(void)a;(void)b;(void)c;}
void ADC_Init(int a) {(void)a;}
u16 ADC_Mid(int a,int b,int c) {(void)a;(void)b;(void)c; ++adc_reads; return 800;}
void UART_Put_Char(int a,u8 b) {(void)a;(void)b;}
'''


def build(work, tag, overrides=None):
    folder = work / tag
    folder.mkdir()
    for name in ['CCD.c', 'CCD.h', 'pid.c', 'upright_config.h']:
        (folder / name).write_bytes((ROOT / 'src/User' / name).read_bytes())
    if overrides:
        p = folder / 'upright_config.h'
        text = p.read_bytes().decode('gbk')
        for key, value in overrides.items():
            text, n = re.subn(r'^#define ' + key + r'\s+[^\r\n]+',
                              '#define ' + key + ' ' + value, text, flags=re.M)
            assert n == 1, key
        p.write_bytes(text.encode('gbk'))
    (folder / 'include.h').write_text(STUB, encoding='ascii')
    (folder / 'intrinsics.h').write_text('''
static inline uint32 __get_PRIMASK(void) { return 0; }
static inline void __set_PRIMASK(uint32 x) { (void)x; }
''', encoding='ascii')
    (folder / 'hardware.c').write_text(HARDWARE, encoding='ascii')
    # Test the mixer copied verbatim from Balance_Control, not a rewritten model.
    balance = (ROOT / 'src/User/balance.c').read_bytes().decode('gbk')
    a = balance.index('    PWN_out = (int)clampf(')
    b = balance.index('\n    /* ----', a)
    mixer = balance[a:b]
    driver = '''#include "include.h"
static float clampf(float x,float lo,float hi) {return x<lo?lo:(x>hi?hi:x);}
static void limit(int *a,int *b,int hi,int lo) {
 if(*a>hi)*a=hi; if(*a<lo)*a=lo; if(*b>hi)*b=hi; if(*b<lo)*b=lo;
}
void test_mix(int input,int steer,int *left,int *right) {
 int PWN_out=input,Turn_out=steer,steer_room,MOTO_L,MOTO_R;
''' + mixer + '\n *left=MOTO_L; *right=MOTO_R;\n}\n'
    (folder / 'mixer.c').write_bytes(driver.encode('gbk'))
    dll = folder / ('test.dll' if os.name == 'nt' else 'test.so')
    args = [GCC, '-std=gnu99', '-O2', '-shared', '-finput-charset=GBK']
    args += ['-static-libgcc'] if os.name == 'nt' else ['-fPIC']
    args += [str(folder / name) for name in ['CCD.c', 'pid.c', 'hardware.c', 'mixer.c']]
    args += ['-I', str(folder), '-o', str(dll), '-lm']
    p = subprocess.run(args, capture_output=True)
    if p.returncode:
        raise RuntimeError((p.stdout + p.stderr).decode(errors='replace'))
    lib = C.CDLL(str(dll))
    lib.CCD_Control.argtypes = [C.c_ubyte, C.POINTER(C.c_int)]
    lib.CCD_Control.restype = C.c_int
    lib.Turn.argtypes = [C.c_float]
    lib.Turn.restype = C.c_int
    lib.test_mix.argtypes = [C.c_int, C.c_int, C.POINTER(C.c_int), C.POINTER(C.c_int)]
    return lib


def var(lib, name, typ=C.c_uint32):
    return typ.in_dll(lib, name)


def reset(lib, now=1000):
    var(lib, 'control_ms').value = now
    lib.CCD_Init()


def image(lib, spans=(), background=100, white=800, advance=20):
    data = (C.c_uint16 * 128).in_dll(lib, 'CCD')
    for i in range(128):
        data[i] = background
    for lo, hi in spans:
        for i in range(lo, hi + 1):
            data[i] = white
    var(lib, 'control_ms').value += advance
    lib.calculate_something()
    lib.calculate_line()
    return var(lib, 'lane_valid', C.c_ubyte).value, var(lib, 'Radius', C.c_float).value


def control(lib, enabled=1, speed=10, count=1):
    output = 0
    for _ in range(count):
        target = C.c_int(speed)
        output = lib.CCD_Control(enabled, C.byref(target))
    return output, target.value


checks = []


def check(name, condition):
    assert condition, name
    checks.append(name)
    print('PASS', name)


with tempfile.TemporaryDirectory(prefix='go1_ccd_host_', ignore_cleanup_errors=True) as temp:
    work = Path(temp)
    lib = build(work, 'normal')
    reset(lib)
    mode, error = image(lib, [(44, 83)])
    check('centred white lane: both edges, zero error', mode == 1 and abs(error) < 0.01)
    check('centred control: forward speed preserved, no steering', control(lib) == (0, 10))

    reset(lib)
    mode, error = image(lib, [(64, 103)])
    output, target = control(lib, count=20)
    check('offset lane detected when optical centre is dark', mode == 1 and error == 20.0)
    check('positive offset generates bounded positive correction', 0 < output <= 80 and target == 10)
    reset(lib)
    mode, error = image(lib, [(24, 63)])
    check('opposite offset gives opposite correction', mode == 1 and error == -20 and control(lib, count=20)[0] < 0)

    reset(lib)
    image(lib, [(44, 83)])  # learn width=40
    mode, error = image(lib, [(0, 23)])
    output, target = control(lib, count=20)
    check('one high-index edge: infer missing edge and continue slowly', mode == 2 and error < 0 and output < 0 and target == 6)
    mode, error = image(lib, [(104, 127)])
    output, target = control(lib, count=40)
    check('one low-index edge: steer the opposite way and continue', mode == 2 and error > 0 and output > 0 and target == 6)
    output, target = control(lib, speed=-10)
    check('single-edge speed cap preserves reverse target sign', target == -6)

    reset(lib)
    image(lib, [(64, 103)])
    control(lib, count=20)
    image(lib)
    check('brief total line loss retains correction at reduced speed', control(lib)[0] > 0 and control(lib)[1] == 6)
    var(lib, 'control_ms').value += 151
    output, target = control(lib, count=30)
    check('prolonged line loss: target zero and steering settles to zero', output == 0 and target == 0)
    image(lib, [(44, 83)])
    check('lane reacquisition automatically restores forward target', control(lib)[1] == 10)

    reset(lib)
    image(lib, [(64, 103)])
    control(lib)
    var(lib, 'control_ms').value += 151
    check('frozen frame times out even if lane flag stays valid', control(lib)[1] == 0)
    reset(lib)
    check('no lane since start: no blind forward target', control(lib) == (0, 0))
    image(lib, [(64, 103)])
    control(lib, count=20)
    check('C9 off immediately removes CCD and restores original speed', control(lib, enabled=0) == (0, 10))
    check('turning C9 back on starts with limited steering step', 0 < control(lib)[0] <= 4)

    reset(lib)
    check('uniform white rejected', image(lib, [(0, 127)])[0] == 0)
    check('uniform dark rejected', image(lib)[0] == 0)
    check('insufficient contrast rejected', image(lib, [(44, 83)], background=500, white=520)[0] == 0)
    check('narrow reflection rejected', image(lib, [(50, 52)])[0] == 0)
    image(lib, [(44, 83)])
    data = (C.c_uint16 * 128).in_dll(lib, 'CCD')
    data[60] = 0
    data[10] = 1023
    lib.calculate_something(); lib.calculate_line()
    check('isolated bright and dark pixel noise removed', var(lib, 'lane_valid', C.c_ubyte).value == 1 and abs(var(lib, 'Radius', C.c_float).value) < 0.01)

    reset(lib)
    image(lib, [(15, 24), (44, 83), (105, 114)])
    check('multiple white regions: select centre lane', abs(var(lib, 'Radius', C.c_float).value) < 0.01)
    reset(lib)
    image(lib, [(64, 103)])
    lib.CCD_ResetControl()
    last = 0
    limited = True
    for _ in range(30):
        output, _ = control(lib)
        limited &= abs(output - last) <= 4
        last = output
    check('steering slew limited each 10 ms update', limited)
    var(lib, 'Radius', C.c_float).value = 64
    check('large error respects CCD output cap', abs(control(lib, count=50)[0]) <= 80)

    reset(lib, 0xFFFFFFE0)
    image(lib, [(44, 83)])
    var(lib, 'control_ms').value = 10
    check('timestamp wrap keeps recent frames usable', control(lib)[1] == 10)

    reset(lib)
    var(lib, 'adc_reads', C.c_int).value = 0
    lib.CCD_Service()
    var(lib, 'control_ms').value = 1010
    lib.CCD_Service()
    check('nonblocking exposure wait does not read early', var(lib, 'adc_reads', C.c_int).value == 0)
    var(lib, 'control_ms').value = 1020
    lib.CCD_Service()
    check('foreground service samples one complete frame when ready', var(lib, 'adc_reads', C.c_int).value == 128)

    check('yaw feedback retains fractional angle-rate input', lib.Turn(C.c_float(0.5)) == 4)
    left, right = C.c_int(), C.c_int()
    all_safe = True
    for common in range(-350, 351, 5):
        for steer in range(-500, 501, 10):
            lib.test_mix(common, steer, C.byref(left), C.byref(right))
            clipped = min(250, max(-250, common))
            all_safe &= abs(left.value) <= 250 and abs(right.value) <= 250
            all_safe &= left.value + right.value == 2 * clipped
    check('14241 mixer combinations preserve balance common-mode and 25% cap', all_safe)

    flipped = build(work, 'flipped', {'CFG_CCD_SIGN': '(-1.0f)'})
    reset(flipped)
    image(flipped, [(64, 103)])
    check('CCD sign setting reverses correction independently', control(flipped, count=20)[0] < 0)
    disabled = build(work, 'disabled', {'CFG_CCD_ENABLE': '0'})
    reset(disabled)
    image(disabled, [(64, 103)])
    check('compile-time CCD bypass preserves forward target', control(disabled) == (0, 10))

print(f'{len(checks)} checks passed. No hardware timing or vehicle dynamics validated.')

"""Compile the real direction/input drivers and inject hardware/RTOS failures.

python tests/test_direction_guard.py --cc path/to/gcc
Also supports cl.exe; generated stubs and binaries stay inside .tmp/direction-guard.
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--cc', default=shutil.which('gcc') or shutil.which('clang') or shutil.which('cl'))
args = parser.parse_args()
if not args.cc:
    parser.error('Provide a native C compiler with --cc')
scratch = root / '.tmp' / 'direction-guard'
scratch.mkdir(parents=True, exist_ok=True)
headers = {
    'stm32h7xx_hal.h': '''#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK=0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET=0, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t ErrorCode; } I2C_HandleTypeDef;
#define I2C_MEMADD_SIZE_8BIT 1U
uint32_t __get_IPSR(void), __get_PRIMASK(void), __get_BASEPRI(void), HAL_GetTick(void);
void __disable_irq(void), __set_PRIMASK(uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef*,uint16_t,uint16_t,uint16_t,uint8_t*,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef*,uint16_t,uint16_t,uint16_t,uint8_t*,uint16_t,uint32_t);
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef*,uint16_t,uint32_t,uint32_t);
#endif
''',
    'cmsis_os2.h': '''#ifndef TEST_OS_H
#define TEST_OS_H
#include <stdint.h>
typedef void *osMutexId_t;
typedef enum { osKernelInactive=0, osKernelReady, osKernelRunning, osKernelLocked } osKernelState_t;
typedef enum { osOK=0, osErrorTimeout=-2 } osStatus_t;
typedef struct { const char *name; uint32_t attr_bits; void *cb_mem; uint32_t cb_size; } osMutexAttr_t;
#define osMutexPrioInherit 2U
osKernelState_t osKernelGetState(void);
osMutexId_t osMutexNew(const osMutexAttr_t*);
osStatus_t osMutexAcquire(osMutexId_t,uint32_t), osMutexRelease(osMutexId_t);
#endif
''',
    'FreeRTOS.h': '#ifndef TEST_FREERTOS_H\n#define TEST_FREERTOS_H\n#include <stddef.h>\n#endif\n',
    'semphr.h': 'typedef struct { unsigned char storage[128]; } StaticSemaphore_t;\n',
    'main.h': '''#include "stm32h7xx_hal.h"
enum { XY_REF_X_Pin=1, XY_REF_Y_Pin=2, Z_REF_UPPER_Pin=3, Z_REF_LOWER_Pin=4,
Y_LIMIT2_Pin=5, X_LEFT_Pin=6, X2_RIGHT_Pin=7, Z2_UPPER_Pin=8, Y2_REF_Pin=9,
Z2_LOWER_Pin=10, Y2_LIMIT_Pin=11, X2_LEFT_Pin=12 };
void SafetyMonitor_OnGpioExti(uint16_t);
''',
}
compiler = Path(args.cc).resolve()
msvc = compiler.name.lower() == 'cl.exe'
if msvc:
    headers['stdint.h'] = '''#ifndef TEST_STDINT_H
#define TEST_STDINT_H
typedef unsigned char uint8_t;
typedef unsigned short uint16_t;
typedef unsigned int uint32_t;
typedef signed int int32_t;
#endif
'''
for name, content in headers.items():
    (scratch / name).write_text(content, encoding='utf-8')
sources = [root / 'tests/direction_guard_test.c', root / 'APP/xl9555_output.c', root / 'APP/XL9555.c']
executable = scratch / 'direction_guard_test.exe'
env = os.environ.copy()
if msvc:
    installation = compiler.parent.parent
    env['INCLUDE'] = str(installation / 'Include')
    env['LIB'] = str(installation / 'Lib')
    common_bin = installation.parent / 'Common' / 'MSDev98' / 'Bin'
    env['PATH'] = str(common_bin) + os.pathsep + str(compiler.parent) + os.pathsep + env.get('PATH', '')
    command = [str(compiler), '/nologo', '/W3', '/TC', '/MD', '/I' + str(scratch),
               '/I' + str(root / 'APP'), '/Fe' + str(executable), *map(str, sources), '/link', '/incremental:no']
else:
    command = [str(compiler), '-std=c99', '-Wall', '-Wextra', '-Werror', '-I' + str(scratch),
               '-I' + str(root / 'APP'), *map(str, sources), '-o', str(executable)]
subprocess.run(command, cwd=scratch, env=env, check=True)
for scenario in range(1, 26):
    subprocess.run([str(executable), str(scenario)], cwd=scratch, env=env, check=True)

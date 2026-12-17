"""Exercise the real engineering handlers with hardware/RTOS/UART stubs.

python tests/test_engineering_params.py --cc "D:/Microsoft Visual Studio/VC98/Bin/CL.EXE"
The harness extracts the production handlers and defaults without rewriting them.
Full firmware compilation and hardware acceptance remain separate checks.
"""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--cc', default=shutil.which('gcc') or shutil.which('clang') or shutil.which('cl'))
args = parser.parse_args()
if not args.cc:
    parser.error('Provide a native compiler with --cc')
scratch = root / '.tmp' / 'engineering-params-test'
scratch.mkdir(parents=True, exist_ok=True)
sm = (root / 'APP/sorting_state_machine.c').read_text(encoding='utf-8')
ic = (root / 'APP/intercept_calculator.c').read_text(encoding='utf-8')
types = (root / 'APP/production_types.h').read_text(encoding='utf-8')


def function(source, name):
    match = re.search(r'^\w[^\n]*\b' + name + r'\([^;{}]*\)\s*\{', source, re.M)
    if not match:
        raise RuntimeError('Cannot locate ' + name)
    start = source.index('{', match.start())
    depth = 1
    end = start + 1
    while depth:
        if source[end] == '{':
            depth += 1
        elif source[end] == '}':
            depth -= 1
        end += 1
    return source[match.start():end] + '\n'


parts = [re.search(r'^#define DEFAULT_CAMERA_OFFSET_MM\s+\S+', types, re.M)[0]]
parts.append(re.search(r'typedef struct \{[^{}]*\} ZMeasureCfg_t;', sm)[0])
parts.append(re.search(r'^static ZMeasureCfg_t g_zcfg\[ARM_COUNT\] = \{.*?^\};', sm, re.M | re.S)[0])
parts.append(re.search(r'^static float g_x_comp_mm\[ARM_COUNT\] = \{.*?^\};', ic, re.M | re.S)[0])
parts.append('static float g_camera_offset_mm = DEFAULT_CAMERA_OFFSET_MM;')
for name in ('Intercept_GetXCompensationMm', 'Intercept_SetXCompensationMm',
             'Intercept_SetCameraOffset', 'Intercept_GetCameraOffset'):
    parts.append(function(ic, name))
parts.append(function(sm, 'ZCfg_Get'))
parts.append(function(sm, 'CalculatePlaceZDescent'))
start = sm.index('/* Engineering maintenance:')
end = sm.index('/**\n  * @brief  处理接收到的命令', start)
parts.append(sm[start:end])
(scratch / 'engineering_impl.h').write_text('\n'.join(parts), encoding='utf-8')
(scratch / 'stdint.h').write_text('''#ifndef TEST_STDINT_H
#define TEST_STDINT_H
typedef unsigned char uint8_t;
typedef signed char int8_t;
typedef unsigned short uint16_t;
typedef short int16_t;
typedef unsigned int uint32_t;
typedef int int32_t;
#endif
''', encoding='utf-8')
(scratch / 'usart.h').write_text('''#include <stdint.h>
typedef enum { HAL_OK=0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { int unused; } UART_HandleTypeDef;
''', encoding='utf-8')
compiler = Path(args.cc).resolve()
env = os.environ.copy()
executable = scratch / 'engineering_params_test.exe'
if compiler.name.lower() == 'cl.exe':
    installation = compiler.parent.parent
    env['INCLUDE'] = str(installation / 'Include')
    env['LIB'] = str(installation / 'Lib')
    env['PATH'] = os.pathsep.join((str(installation.parent / 'Common/MSDev98/Bin'),
                                 str(compiler.parent), env.get('PATH', '')))
    command = [str(compiler), '/nologo', '/W3', '/TP', '/MT',
               '/I' + str(scratch), '/I' + str(root / 'APP'),
               str(root / 'tests/engineering_params_test.cpp'), '/Fe' + str(executable),
               '/link', '/incremental:no']
else:
    command = [str(compiler), '-x', 'c++', '-Wall', '-Wextra', '-Werror',
               '-I' + str(scratch), '-I' + str(root / 'APP'),
               str(root / 'tests/engineering_params_test.cpp'), '-o', str(executable)]
subprocess.run(command, cwd=scratch, env=env, check=True)
subprocess.run([str(executable)], cwd=scratch, env=env, check=True)

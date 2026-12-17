"""Run the real UART/heartbeat code with diagnostics disabled and enabled.

Usage: python tests/test_uart_diag.py --cc path/to/gcc
Requires a native GCC compiler; all generated files stay in a temporary directory.
"""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument('--cc', default=shutil.which('gcc'))
args = parser.parse_args()
if not args.cc:
    parser.error('Provide the path to a native GCC compiler with --cc')
root = Path(__file__).resolve().parents[1]
scratch_root = root / '.tmp'
scratch_root.mkdir(exist_ok=True)
with tempfile.TemporaryDirectory(prefix='uart-diag-', dir=scratch_root) as scratch:
    # Verify the cleanup target stays inside the explicitly chosen workspace directory.
    Path(scratch).resolve().relative_to(scratch_root.resolve())
    for diagnostics in (0, 1):
        executable = Path(scratch) / f'uart_diag_test_{diagnostics}.exe'
        command = [args.cc, '-std=c99', '-Wall', '-Wextra',
                   f'-DUART_RING_DIAG_ENABLE={diagnostics}',
                   '-I' + str(root / 'tests/uart_diag_stubs'),
                   '-I' + str(root / 'APP'), '-I' + str(root / 'Components'),
                   str(root / 'tests/uart_diag_test.c'), str(root / 'APP/uart_ring.c'),
                   str(root / 'APP/production_uart.c'), str(root / 'Components/ringbuffer.c'),
                   '-o', str(executable)]
        subprocess.run(command, check=True)
        subprocess.run([str(executable)], check=True)

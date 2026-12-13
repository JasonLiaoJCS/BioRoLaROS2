"""Compile actual Driver loop and callbacks with a fake clock and register bank.

Run with python3 test_driver_watchdog.py path/to/rinbo_fpga_driver/src.
No NI library, hardware or middleware is loaded.
"""
from pathlib import Path
import subprocess
import sys
import tempfile

def run(src):
    code=(src/'fpga_server.cpp').read_text()
    callbacks=code[code.index('static uint64_t accepted_echo'):code.index('volatile sig_atomic_t')]
    loop=code[code.index('static void sensorDisable'):code.index('int main(')]
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)
        (path/'driver.inc').write_text(callbacks+loop)
        subprocess.run(['g++','-std=c++17','-I',str(src),'-I',tmp,
                        str(Path(__file__).with_name('watchdog_mock.cpp')),'-o',str(path/'test')],check=True)
        subprocess.run([str(path/'test')],check=True)

if __name__=='__main__':
    run(Path(sys.argv[1]))

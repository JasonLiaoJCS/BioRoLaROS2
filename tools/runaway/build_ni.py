"""Build a driver candidate on NI Linux RT; never starts or writes the FPGA.

Use the current compile/link recipe and sources, with staged Core transport
headers first. Live objects, executable, bitfile and configuration stay intact.
Compatible with the sbRIO's minimal Python standard library (no pathlib).
"""
import hashlib
import json
import os
import shlex
import subprocess
import sys

stage = os.path.dirname(os.path.abspath(__file__))
root = '/home/admin/rinbo_sbRIO_ws/rinbo_fpga_driver'
with open(root+'/build/compile_commands.json') as stream:
    database = json.load(stream)
objects, sources = {}, {}
def digest(path):
    with open(path, 'rb') as stream:
        return hashlib.sha256(stream.read()).hexdigest()
def notice(message):
    print(message)
    sys.stdout.flush()
for entry in database:
    source = entry['file']
    argv = shlex.split(entry['command'])
    output = stage+'/'+os.path.basename(source)+'.o'
    original = os.path.realpath(os.path.join(entry['directory'], argv[argv.index('-o')+1]))
    argv[argv.index('-o')+1] = output
    if source.startswith(root+'/src/'):
        staged=stage+source[len(root):]
        argv[argv.index(source)] = staged
        source=staged
    argv[1:1]=['-I'+stage+'/transport-recovery-20260914', '-I'+stage+'/include']
    if not source.startswith((stage+'/src/', root+'/build/src/')):
        raise RuntimeError('unrecognized source')
    if source.endswith('fpga_handler.cpp'):
        flags=argv[:argv.index('-o')]+['-ffunction-sections','-fdata-sections']
    notice('Compiling '+os.path.basename(source))
    subprocess.check_call(argv, cwd=entry['directory'])
    objects[original] = output
    sources[source] = digest(source)
link_dir = root+'/build/src'
with open(link_dir+'/CMakeFiles/fpga_driver.dir/link.txt') as stream:
    link = shlex.split(stream.read())
link = [objects.get(os.path.realpath(os.path.join(link_dir, arg)), arg) if arg.endswith('.o') else arg
        for arg in link]
candidate = stage+'/fpga_driver.candidate'
link[link.index('-o')+1] = candidate
notice('Linking candidate; production driver untouched')
subprocess.check_call(link, cwd=link_dir)
manifest = dict(sources=sources, candidate_sha256=digest(candidate),
                production_sha256=digest(root+'/build/fpga_driver'), started_hardware=False)
with open(stage+'/build-manifest.json', 'w') as stream:
    json.dump(manifest, stream, indent=2)
for unit in ('leg_registers.cpp','io_test.cpp'):
    test=stage+'/'+unit+'.test'
    subprocess.check_call(flags+['-pthread','-Wl,--gc-sections',stage+'/'+unit,stage+'/src/fpga_handler.cpp','-o',test])
    subprocess.check_call([test])
notice('BUILD_OK')

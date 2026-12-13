#!/usr/bin/env python3
"""List interruption candidates or copy the longest structurally complete CSV prefixes."""
import argparse
import csv
import shutil
from pathlib import Path

def state(run):
    checkpoint=run/'checkpoint'
    if checkpoint.exists():
        try:
            lines=checkpoint.read_text().splitlines()
            if lines[0]=='closed' and len(lines)==8+int((run/'transport.csv').exists()) and all(
                    (run/name).stat().st_size==int(size)
                    for name,size in (line.split() for line in lines[1:])):
                return 'closed'
        except (ValueError,IndexError,OSError):
            pass
        return 'open or incomplete'
    return 'legacy / unknown'

def recover(run,dest):
    dest.mkdir()
    for path in sorted(run.glob('*.csv')):
        data=path.read_bytes()
        # csv.reader handles quoted fields containing newlines.
        lines=data[:data.rfind(b'\n')+1].splitlines(keepends=True)
        reader=csv.reader((line.decode('utf8') for line in lines),strict=True)
        last=rows=0
        try:
            width=len(next(reader))
            last=reader.line_num
            for row in reader:
                if len(row)!=width or any('\0' in x for x in row):
                    break
                last=reader.line_num
                rows+=1
        except (csv.Error,UnicodeError,StopIteration):
            pass
        prefix=b''.join(lines[:last])
        (dest/path.name).write_bytes(prefix)
        print(path.name,rows,'rows;',len(data)-len(prefix),'bytes excluded')
    if (run/'metadata.yaml').exists():
        shutil.copyfile(run/'metadata.yaml',dest/'metadata.yaml')

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('run',nargs='?',type=Path)
    cli.add_argument('new_folder',nargs='?',type=Path)
    args=cli.parse_args()
    if not args.run:
        for path in sorted((Path.home()/'rinbo_logs').glob('*/metadata.yaml'),reverse=True):
            print(state(path.parent),path.parent)
    elif args.new_folder:
        recover(args.run,args.new_folder)
    else:
        print(state(args.run))

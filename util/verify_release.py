"""Verify SHA256SUMS.txt using only Python 3.9+ standard-library modules."""
from pathlib import Path, PurePosixPath
import argparse
import hashlib
import os
import sys

ROOT=Path(__file__).resolve().parent.parent
if os.name=='nt' and not str(ROOT).startswith('\\\\?\\'):
    ROOT=Path('\\\\?\\UNC\\'+str(ROOT)[2:] if str(ROOT).startswith('\\\\') else '\\\\?\\'+str(ROOT))
def digest(path):
    result=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):result.update(block)
    return result.hexdigest()

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--strict',action='store_true',help='Also reject files not listed in the original release.')
    args=parser.parse_args()
    listed=set();failures=[]
    for line in (ROOT/'SHA256SUMS.txt').read_text(encoding='utf-8-sig').splitlines():
        expected,separator,name=line.partition('  ')
        relative=PurePosixPath(name)
        if not separator or len(expected)!=64 or any(c not in '0123456789abcdef' for c in expected):
            raise ValueError('Invalid checksum record')
        if relative.is_absolute() or '..' in relative.parts or '\\' in name or name in listed:
            raise ValueError('Invalid or duplicate relative path')
        path=ROOT/relative
        if path.is_symlink() or not path.resolve().is_relative_to(ROOT.resolve()):
            raise ValueError('Checksum path escapes the release directory')
        listed.add(name)
        if not path.is_file():failures.append('MISSING '+name)
        elif digest(path)!=expected:failures.append('MISMATCH '+name)
    actual={p.relative_to(ROOT).as_posix() for p in ROOT.rglob('*') if p.is_file()}
    extra=sorted(actual-listed-{'SHA256SUMS.txt'})
    if args.strict:failures.extend('UNLISTED '+p for p in extra)
    if failures:
        print('\n'.join(failures));return 1
    print(f'PASS: {len(listed)} file SHA-256 values verified.')
    if extra:print(f'{len(extra)} additional generated files permitted (use --strict to reject them).')
    print('SHA256SUMS.txt excludes itself; use the adjacent archive checksum to verify the whole ZIP.')
    return 0

if __name__=='__main__':sys.exit(main())

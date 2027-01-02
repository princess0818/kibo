import hashlib, io, sys, tarfile
from pathlib import Path

base, dest = map(Path, sys.argv[1:3])
version = sys.argv[3] if len(sys.argv)>3 else 'R3'
if version not in ('R3','R4','R5','R6','R7','R8','R9','R10','R11','R12','R13','R14','R15','R15b','R16','R16b','R17','R18','R19','R20','R21','R22','R23'):
    raise SystemExit('Expected R3, R4, R5, R6, R7, R8, R9, R10, R11, R12, R13, R14, R15, R15b, R16, R16b, R17, R18, R19, R20, R21, R22 or R23')
expected = next(x.split()[0] for x in Path('docs/SHA256.txt').read_text().splitlines()
                if x.endswith(' Kibo7-Regular-169R2.tar.gz'))
if hashlib.sha256(base.read_bytes()).hexdigest() != expected:
    raise SystemExit('Use the original team R2 archive')
target = 'catkin_ws/src/krpc_user/scripts/krpc_strategy.py'
code = Path('src',version,'krpc_strategy.py').read_bytes()
with tarfile.open(base) as src, tarfile.open(dest, 'x:gz') as out:
    src.getmember(target)
    for item in src:
        f = src.extractfile(item) if item.isfile() else None
        if item.name == target:
            item.size = len(code)
            f = io.BytesIO(code)
        out.addfile(item, f)
print(dest, hashlib.sha256(dest.read_bytes()).hexdigest())

import hashlib, io, sys, tarfile
from pathlib import Path

base, dest = map(Path, sys.argv[1:])
expected = next(x.split()[0] for x in Path('docs/SHA256.txt').read_text().splitlines()
                if x.endswith(' Kibo7-Regular-169R2.tar.gz'))
if hashlib.sha256(base.read_bytes()).hexdigest() != expected:
    raise SystemExit('Use the original team R2 archive')
target = 'catkin_ws/src/krpc_user/scripts/krpc_strategy.py'
code = Path('src/R3/krpc_strategy.py').read_bytes()
with tarfile.open(base) as src, tarfile.open(dest, 'x:gz') as out:
    src.getmember(target)
    for item in src:
        f = src.extractfile(item) if item.isfile() else None
        if item.name == target:
            item.size = len(code)
            f = io.BytesIO(code)
        out.addfile(item, f)
print(dest, hashlib.sha256(dest.read_bytes()).hexdigest())

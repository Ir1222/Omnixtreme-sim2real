"""Fetch the locked official motion atomically, or verify an existing copy."""
from pathlib import Path
import hashlib,json,subprocess,sys

root=Path(__file__).resolve().parents[1]
lock=json.loads((root/'motion.lock.json').read_text())
target=root/'artifacts/official_motion_download'
target.parent.mkdir(parents=True,exist_ok=True)
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
if target.exists():
    if digest(target)!=lock['sha256']:raise SystemExit('Existing motion differs from motion.lock.json; preserve it separately and retry')
else:
    temporary=target.with_suffix('.partial')
    subprocess.run([sys.executable,'-m','gdown','--no-cookies',lock['google_drive_file_id'],'-O',str(temporary)],check=True,timeout=900)
    if digest(temporary)!=lock['sha256']:raise SystemExit('Downloaded motion hash mismatch; partial file retained for inspection')
    temporary.replace(target)
print('Official motion matches motion.lock.json')

import json,subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
for name,entry in json.loads((root/'repos.lock.json').read_text()).items():
    target=root/'vendor'/name
    if not target.exists():
        subprocess.run(['git','clone','--no-checkout','--depth','1',entry['url'],str(target)],check=True)
        subprocess.run(['git','-C',str(target),'fetch','--depth','1','origin',entry['commit']],check=True)
        subprocess.run(['git','-C',str(target),'checkout','--detach',entry['commit']],check=True)
    actual=subprocess.check_output(['git','-C',str(target),'rev-parse','HEAD'],text=True).strip()
    if actual!=entry['commit']:raise SystemExit(f'{name}: unexpected revision; preserve this checkout and resolve manually')
    subprocess.run(['git','-C',str(target),'diff','--exit-code'],check=True)
    print(name,actual)

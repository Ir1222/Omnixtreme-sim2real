"""Package portable sources and separately preserve the measured evidence."""
from pathlib import Path
import tarfile,hashlib,json,difflib

root=Path(__file__).resolve().parents[1]
patches=root/'patches';patches.mkdir(exist_ok=True)
pairs=[
 ('vendor/unitree_cpp_deploy/deploy/robots/g1/src/State_OmniXtreme.cpp','src/State_OmniXtreme.cpp'),
 ('vendor/unitree_cpp_deploy/deploy/robots/g1/include/State_OmniXtreme.h','include/State_OmniXtreme.h'),
 ('vendor/unitree_cpp_deploy/deploy/include/FSM/CtrlFSM.h','include/FSM/CtrlFSM.h'),
 ('vendor/unitree_cpp_deploy/deploy/include/FSM/FSMState.h','include/FSM/FSMState.h'),
 ('vendor/unitree_mujoco/simulate/src/unitree_sdk2_bridge.h','sim/unitree_sdk2_bridge.h'),
 ('vendor/unitree_sdk2/include/unitree/dds_wrapper/common/Subscription.h','include/unitree/dds_wrapper/common/Subscription.h'),
]
for source,target in pairs:
    content=''.join(difflib.unified_diff((root/source).read_text().splitlines(True),(root/target).read_text().splitlines(True),fromfile=source,tofile=target))
    (patches/(Path(target).name+'.patch')).write_text(content)

dist=root/'dist';dist.mkdir(exist_ok=True)
def add(archive,path):
    if path.is_file() and '__pycache__' not in path.parts and path.suffix!='.pyc':
        archive.add(path,arcname=str(Path('omnixtreme_deploy')/path.relative_to(root)),recursive=False)

source=dist/'omnixtreme_deploy_source.tar.gz'
with tarfile.open(source,'w:gz') as archive:
    for directory in ['src','include','sim','scripts','tests','configs','docs','patches','licenses']:
        for path in sorted((root/directory).rglob('*')):add(archive,path)
    for path in sorted(root.iterdir()):
        if path.is_file():add(archive,path)
    for path in sorted((root/'reports').glob('*')):
        if path.suffix in ['.json','.md','.log','.txt']:add(archive,path)

evidence=dist/'omnixtreme_deploy_evidence.tar.gz'
with tarfile.open(evidence,'w:gz') as archive:
    for path in sorted((root/'reports').rglob('*')):add(archive,path)
    for path in sorted((root/'artifacts').rglob('*')):
        if not path.is_symlink() and path.suffix in ['.npz','.json','.yaml']:add(archive,path)
    add(archive,root/'artifacts/official_motion_download')
    for name in ['models.lock.json','repos.lock.json','motion.lock.json']:add(archive,root/name)

manifest={p.name:dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in [source,evidence]}
(dist/'SHA256.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps(manifest,indent=2))

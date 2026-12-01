from common import *
import subprocess

def main():
    checks={}
    for name,flags in [('dds_timeout',['--drop-after','3']),('inference_stall',['--inject-stall-ms','100'])]:
        log=ROOT/f'reports/{name}.log'
        with log.open('w') as f:
            r=subprocess.run([sys.executable,str(ROOT/'scripts/run_sim2sim.py'),'--name',name,'--skip-replay',*flags],stdout=f,stderr=subprocess.STDOUT,timeout=30)
        ctrl=(ROOT/f'reports/raw/{name}_ctrl.log').read_text()
        physics=np.genfromtxt(ROOT/f'reports/raw/{name}_physics.csv',delimiter=',',names=True)
        active=physics['command_active']>0
        checks[name]=dict(returncode=r.returncode,fault_latched='STOP status=FAULT' in ctrl,
            active_commands_seen=bool(active.any()),damping_after_fault=bool(active.any() and not active[-1]),
            active_samples=int(active.sum()))
        checks[name]['passed']=bool(r.returncode!=0 and checks[name]['fault_latched'] and checks[name]['damping_after_fault'])
    result=dict(passed=all(c['passed'] for c in checks.values()),checks=checks,controller_sha256=sha(ROOT/'build/omni_ctrl'),metadata=metadata())
    (ROOT/'reports/fault_tests.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    if not result['passed']:raise SystemExit(1)
if __name__=='__main__':main()

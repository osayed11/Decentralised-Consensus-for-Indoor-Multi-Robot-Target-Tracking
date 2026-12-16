import os,sys,json,time,hashlib,platform
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
out=Path(__file__).resolve().parent
root=out.parents[1]
os.chdir(root)
sys.path.insert(0,str(root))
for key in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'): os.environ[key]='1'
from run_paper_experiments import _config,Simulation,CRASH,MAIN,EXPERIMENTS,np,pd
from sim.comms import COORDINATOR
from sim.metrics import gating_metrics,per_step
def jobs():
    for i in range(50):
        for st in MAIN: yield ('baseline',st,i,{})
        yield ('crash','centralized',i,CRASH)
        if i>=20: continue
        yield ('outage','centralized',i,dict(CRASH,coordinator_downtime=60.,failure_window_after=60.))
        for label,over in EXPERIMENTS['loss'][0][1:]:
            for st in ['centralized','decentralized']: yield ('loss_'+label,st,i,over)
        for label,over in EXPERIMENTS['gating'][0]:
            if label!='p0.99_c3': yield (label,'centralized',i,over)
def run(job):
    label,st,i,over=job
    cfg=_config(st,over)
    sim=Simulation(cfg,seed=i)
    sim.run()
    m=sim.summary()
    assert m['n_queries_issued']==0
    assert len(sim.gate_log)==len(sim.strategy.estimator.decisions)
    gate=[r for r in sim.gate_log if r['robot_id']==COORDINATOR]
    m.update({'server_'+k:v for k,v in gating_metrics(gate).items()})
    for name,fn in [('good',lambda x:x<=1),('small',lambda x:1.5<=x<3),('large',lambda x:x>=3)]:
        rows=[r for r in gate if fn(r['prior_error']) and (name=='good' or r['prior_std']<=0.5)]
        m[name+'_n']=len(rows)
        m[name+'_events']=sum(int(r['reset'] if name=='good' else not r['outlier']) for r in rows)
    m.update(condition=label,seed=i,strategy=st)
    for k in ('messages_sent','bytes_sent'): m[k+'_per_robot_s']=m[k]/(cfg.time_limit*cfg.n_robots)
    df=per_step(sim.step_dataframe())
    for a,b in [(0,100),(100,160),(160,300),(100,300)]:
        m[f'rmse_{a}_{b}']=np.sqrt(df.loc[(df.t>=a-1e-7)&(df.t<b-1e-7),'mse'].mean())
    return m
if __name__=='__main__':
    tasks=list(jobs())
    files=[*sorted(Path('sim').glob('*.py')),Path('sim/configs/default.yaml'),Path('run_paper_experiments.py'),Path(__file__).resolve()]
    meta=dict(python=platform.python_version(),numpy=np.__version__,pandas=pd.__version__,commit='4169f753d705a34b6ff5d8bf77ef8e4aee85ea42',local_change='same-step gate logging fix',hashes={str(f.resolve().relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},configs={label+'_'+st:_config(st,ov).to_dict() for label,st,i,ov in tasks if i==0})
    manifest=out/'manifest.json'
    if manifest.exists(): assert json.loads(manifest.read_text())==json.loads(json.dumps(meta))
    manifest.write_text(json.dumps(meta,indent=2))
    path=out/'runs.jsonl'
    done={(r['condition'],r['strategy'],r['seed']) for r in map(json.loads,path.read_text().splitlines())} if path.exists() else set()
    todo=[j for j in tasks if j[:3] not in done]
    print(len(todo),'remaining',flush=True)
    start=time.time()
    with ProcessPoolExecutor(22) as pool,path.open('a') as f:
        for n,m in enumerate(pool.map(run,todo),1):
            f.write(json.dumps(m,default=float)+'\n')
            f.flush()
            if n%40==0 or n==1: print(n,round(time.time()-start,1),flush=True)
    print('completed',flush=True)

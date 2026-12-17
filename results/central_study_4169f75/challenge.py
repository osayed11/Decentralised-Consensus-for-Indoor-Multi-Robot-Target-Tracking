"""Controlled coordinator-only sensitivity check, separate from natural motion trials."""
from run import out,np,pd,EXPERIMENTS
from sim.strategies import CentralizedStrategy
from sim.robot import Robot
from sim.comms import CommunicationLayer
from sim.messages import observation_message
from sim.metrics import gating_metrics

rows=[]
for seed in range(20):
    noise=np.random.default_rng(seed).normal(0,.3,(31,2))
    for label,options in EXPERIMENTS['gating'][0]:
        s=CentralizedStrategy(absence_update='truncate',**options['kw'])
        robots=[Robot(0,np.zeros(2))]
        comm=CommunicationLayer()
        s.reset(robots,np.random.default_rng(seed))
        for i in range(30):
            s.coordinator_step([observation_message(0,0,noise[i],.3,i/10)],comm,robots,i/10)
        from copy import deepcopy
        for distance in [0.,2.,4.]:
            test=deepcopy(s)
            truth=np.array([distance,0])
            test.coordinator_step([observation_message(0,0,truth+noise[30],.3,3.)],comm,robots,3.)
            dec=test.estimator.decisions[-1]
            rows.append(dict(seed=seed,distance=distance,**options['kw'],prior_error=np.linalg.norm(np.array(dec.prior_mean)-truth),prior_std=dec.prior_std,outlier=dec.outlier,reset=dec.reset))
df=pd.DataFrame(rows)
assert len(df)==840
df.to_csv(out/'challenge_trials.csv',index=False)
g=df.groupby(['gate_prob','confirm','distance']).agg(trials=('seed','size'),accepted=('outlier',lambda x:(~x).sum()),immediate_resets=('reset','sum'),max_prior_std=('prior_std','max')).reset_index()
g.to_csv(out/'challenge.csv',index=False)
print(g[g.gate_prob.isin([.99,.9999])].to_string(index=False))


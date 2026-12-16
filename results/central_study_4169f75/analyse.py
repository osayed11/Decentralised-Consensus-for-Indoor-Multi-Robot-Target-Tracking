from run import out,jobs,pd,np,json,root,hashlib
from scipy.stats import t,binomtest
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
meta=json.loads((out/'manifest.json').read_text())
for file,digest in meta['hashes'].items():
    assert hashlib.sha256((root/file).read_bytes()).hexdigest()==digest,file
d=pd.DataFrame(map(json.loads,(out/'runs.jsonl').read_text().splitlines()))
assert len(d)==640 and set(zip(d.condition,d.strategy,d.seed))=={a[:3] for a in jobs()}
assert d.rmse_mean.notna().all() and d.n_queries_issued.eq(0).all()
assert d.n_coordinator_failures.eq(d.condition.isin(['crash','outage']).astype(int)).all()
assert d.groupby('seed').n_relocations.nunique().max()==1
assert d.groupby('seed').total_distance.std().max()<1e-7
d.to_csv(out/'trials.csv',index=False)
def get(st,c='baseline',n=50):
    return d[(d.strategy==st)&(d.condition==c)&(d.seed<n)].set_index('seed').sort_index()
C,D,I='centralized','decentralized','independent'
base=get(C)
def ci(x):
    x=x.dropna()
    u=x.mean()
    h=t.ppf(.975,len(x)-1)*x.sem() if len(x)>1 else np.nan
    return len(x),u,u-h,u+h
def show(x):
    n,u,l,h=ci(x)
    return f'{u:.2f} [{l:.2f}, {h:.2f}]'
metrics=['rmse_mean','time_all_localised','search_success_all','frac_robots_with_belief','frac_robots_localised','reloc_time_all','reloc_found_all','messages_sent_per_robot_s','bytes_sent_per_robot_s','rmse_0_100','rmse_100_160','rmse_160_300','rmse_100_300','coordinator_failure_recovery_time','coordinator_failure_recovered','server_gate_false_reset_rate','server_gate_missed_rate','server_gate_missed_small_rate']
summary=[]
for (c,st),g in d.groupby(['condition','strategy']):
    for k in metrics:
        n,u,l,h=ci(g[k])
        if not n: continue
        if k=='search_success_all': l,h=binomtest(int(g[k].sum()),n).proportion_ci(method='wilson')
        summary.append((c,st,k,n,u,l,h))
pd.DataFrame(summary,columns=['condition','strategy','metric','n','mean','lower95','upper95']).to_csv(out/'summary.csv',index=False)
paired=[]
def diff(label,a,b,k='rmse_mean'):
    assert a.index.equals(b.index)
    x=a[k]-b[k]
    paired.append((label,k,*ci(x)))
    return show(x)
lines=['# Centralised tracking experiments','',
'We ran 640 distinct 300 s simulations with three robots and one carried target. Queries were disabled. All runs used the paper configuration, including the centralised truncated absence update. The default gate used p = 0.99 and three consecutive outliers. The run includes the local same-step gate logging fix on commit 4169f75.','',
'## Normal operation and coordinator failure','',
'| Condition | Seeds | RMSE in m [95% CI] | Team localised | Time if successful (s) | Valid beliefs | Messages / robot / s | Bytes / robot / s |',
'|---|---:|---:|---:|---:|---:|---:|---:|']
for st,c in [(I,'baseline'),(C,'baseline'),(D,'baseline'),(C,'crash'),(C,'outage')]:
    g=get(st,c)
    lines.append(f'| {st} / {c} | {len(g)} | {show(g.rmse_mean)} | {int(g.search_success_all.sum())}/{len(g)} | {g.time_all_localised.mean():.1f} | {g.frac_robots_with_belief.mean():.1%} | {g.messages_sent_per_robot_s.mean():.2f} | {g.bytes_sent_per_robot_s.mean():.0f} |')
lines+=['','Team localisation requires all three evaluated position errors to be at most 1 m at the same instant. Missing beliefs are scored at the building centre and can meet that threshold by chance. The time column includes successful trials only. Communication totals include infrastructure traffic divided by three robots and 300 seconds.','',
'## Matched differences','',
'Negative differences favour the first condition. Values are mean differences in RMSE in metres with pointwise 95% paired t intervals.','']
for st in [D,I]:
    lines.append(f'- Centralised minus {st} under normal operation was {diff("baseline C minus "+st,base,get(st))}.')
for c,n in [('crash',50),('outage',20)]:
    a,b=get(C,c),base.iloc[:n]
    assert np.allclose(a.rmse_0_100,b.rmse_0_100)
    lines.append(f'- Centralised with {c} minus decentralised baseline over 300 s was {diff(c+" C minus D",a,get(D).iloc[:n])}.')
    for k in ['rmse_mean','rmse_100_300'] if c=='crash' else ['rmse_mean','rmse_100_160','rmse_160_300']:
        lines.append(f'- Centralised {c} minus healthy server over {k[5:].replace("_","–") if k!="rmse_mean" else "0–300"} s was {diff(c+" minus healthy",a,b,k)}.')
lines+=['','The permanent crash begins at 100 s. The temporary outage lasts from 100 to 160 s. Independent and decentralised tracking do not use the server, so their matched healthy runs serve as controls. Pre-failure RMSE matched across centralised conditions for every seed.','',
'## Packet loss','',
'| Loss | Centralised RMSE (m) | Decentralised RMSE (m) | Centralised minus decentralised (m) | Centralised minus 0% loss (m) |',
'|---|---:|---:|---:|---:|']
loss=[]
for p in [0,.1,.2,.4,.6]:
    c='loss_'+str(p) if p else 'baseline'
    a,b=get(C,c,20),get(D,c,20)
    lines.append(f'| {p:.0%} | {show(a.rmse_mean)} | {show(b.rmse_mean)} | {diff(c+" C minus D",a,b)} | {diff(c+" C minus healthy",a,base.iloc[:20])} |')
    loss.append((p,a,b))
lines+=['',f'The communication-free control averaged {show(get(I,n=20).rmse_mean)} m across the same 20 seeds. Each eligible link transmission is subject to loss.','',
'## Coordinator gating','',
'| p | Confirm | RMSE (m) | False resets / good priors | Accepted / short confident errors | Accepted / large confident errors |','|---:|---:|---:|---:|---:|---:|']
gates=[]
for k in [1,3]:
    for p in [.5,.8,.9,.95,.99,.999,.9999]:
        c='baseline' if (p,k)==(.99,3) else f'p{p:g}_c{k}'
        a=get(C,c,20)
        assert len(a)==20
        counts=[(int(a[v+'_events'].sum()),int(a[v+'_n'].sum())) for v in ['good','small','large']]
        cells=['%d/%d'%(x,n) if n else 'No eligible decisions' for x,n in counts]
        lines.append(f'| {p} | {k} | {show(a.rmse_mean)} | '+' | '.join(cells)+' |')
        gates.append([p,k,*ci(a.rmse_mean),*sum(([x,n] for x,n in counts),[])])
        diff(c+' minus default gate',a,base.iloc[:20])
lines+=['','Counts pool coordinator decisions over seeds, excluding local robot decisions. A good prior has error at most 1 m. A confident prior has standard deviation at most 0.5 m. Short errors are 1.5 to below 3 m and large errors are at least 3 m. Acceptance of a sighting in either group is the simulator’s missed-relocation proxy. Sparse or absent denominators limit interpretation. The gate sweep changes both local and coordinator settings.','',
'## Reproduction','',
'From the repository root run python -B results/central_study_4169f75/run.py and then python -B results/central_study_4169f75/analyse.py. The runner resumes from runs.jsonl. Use a fresh output folder for a new run. The manifest contains configurations and source hashes. Seeds start at zero. Baseline seeds 0–19 also provide the zero-loss and default-gate controls. Intervals for continuous means use Student’s t across seeds. Search success uses Wilson intervals. Intervals are pointwise without multiplicity correction. The summary CSV uses non-missing seed values and reports each sample count. Gate counts here are pooled, whereas server rate means in the summary weight eligible seeds equally.']
pd.DataFrame(paired,columns=['contrast','metric','n','mean','lower95','upper95']).to_csv(out/'paired.csv',index=False)
g=pd.DataFrame(gates,columns=['p','confirm','n','rmse','low','high','false','good','accepted_short','short','accepted_large','large'])
g.to_csv(out/'gating.csv',index=False)
lines+=['','## Supplementary controlled gate check','',
'Because eligible confident errors were rare in the moving-target runs, a separate diagnostic tested sudden jumps. A single observer supplies 30 stationary sightings spaced 0.1 s apart with 0.3 m Gaussian noise. Each saved coordinator state receives one more noisy sighting after a 0, 2 or 4 m displacement. The same 20 noise sequences are reused for all 14 gate settings. These 840 paired probes are separate from the 640 full simulations.','',
'At p = 0.99, both confirmation settings accepted all 20 stationary probes and flagged all 20 jumps at each distance. Confirming one outlier reset immediately on all jumps. Confirming three reset on none of the first jumps. This check measures the first response only. It cannot establish recovery time or the missed-relocation rate during continuous motion.','',
'The exact local changes are in gate_logging.patch. Apply it on a clean checkout of the recorded commit before reproducing the runs. Run challenge.py for the supplementary diagnostic and plot.py to regenerate the analysis and figures. The checkpoint runs.jsonl uses Python NaN for unavailable rates. Use trials.csv for portable tabular data.']
(out/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
print('\n'.join(lines[:44]))


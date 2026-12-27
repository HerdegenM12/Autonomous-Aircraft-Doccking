"""Independent route calibration. No route contributes to both sets."""
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import csv,tempfile
import numpy as np
from scipy.special import ndtri
from verify32 import H, t, n, evaluate, errors, p95, pct, tanker, V0
training=list(range(1,18))+[19,20]
testing=[18]+list(range(21,30))
def trial(seed):
    # Preserve the original sensor seed for Flight 18, with distinct draws elsewhere.
    ns=14001 if seed==18 else 15000+seed
    noise=ndtri(np.random.RandomState(ns).rand(n,6))*np.array([3.]*3+[.15]*3)
    y=np.zeros((n,6));y[:,0]=V0*t;y[:,2]=-9000;y[:,3]=V0
    output=[]
    for tr in (y,tanker(seed)):
        f=evaluate(tr+noise,.4,2)[1]
        e=errors(f,tr)
        output.append([e[np.isfinite(e[:,j]),j] for j in range(len(H))])
    return output
def run(out):
    assert not set(training)&set(testing)
    with ProcessPoolExecutor(4) as pool:
        runs=dict(zip(training+testing,pool.map(trial,training+testing)))
    with open(out/'calibration.csv','w',newline='') as f,open(out/'heldout.csv','w',newline='') as g:
        w=csv.writer(f);v=csv.writer(g)
        w.writerow(['TrackClass','Ahead_s','TrainingRuns','TrainingN','Radius_m','TestRuns','TestN','Coverage_pct','MinRunCoverage_pct','MaxRunCoverage_pct'])
        v.writerow(['TrackClass','Ahead_s','Trial','Samples','Coverage_pct','RMSE_m'])
        for k,name in enumerate(['Straight','Maneuver']):
            for j,h in enumerate(H):
                train=np.concatenate([runs[m][k][j] for m in training])
                val=[runs[m][k][j] for m in testing]
                r=p95(train)
                assert abs(pct(train<=r)-95)<.01
                cov=[pct(z<=r) for z in val]
                alltest=np.concatenate(val)
                w.writerow([name,h,len(training),len(train),r,len(testing),len(alltest),pct(alltest<=r),min(cov),max(cov)])
                for m,z,c in zip(testing,val,cov):
                    v.writerow([name,h,m,len(z),c,np.sqrt(np.mean(z*z))])
    print('PASS | calibration and held-out route groups are disjoint')
if __name__=='__main__':
    out=Path(tempfile.mkdtemp(prefix='calib32_'));print(out,flush=True)
    run(out)

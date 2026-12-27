"""Independent numerical cross-check. Run with Python 3, NumPy and SciPy.
Prints results and writes CSVs in a new directory. No MATLAB dependency."""
from pathlib import Path
import tempfile,csv
import numpy as np
from scipy.special import ndtri
from scipy.stats import chi2
from tank32 import tanker,V0
H=np.array([0,5,10,30,60])
t=np.arange(3001)/5
n=len(t)
noise=ndtri(np.random.RandomState(14001).rand(n,6))*np.array([3.]*3+[.15]*3)
def evaluate(z,delay,loss):
    z=z.copy()
    z[(t>=300)&(t<300+loss)]=np.nan
    lag=round(delay*5)
    raw=np.full((n,5,3),np.nan);flt=raw.copy();rad=np.full((n,5),np.nan)
    age=np.full(n,np.nan)
    Q=.035*np.array([[.2**3/3,.2**2/2],[.2**2/2,.2]])
    R=np.diag([9.,.15**2]); F=np.array([[1.,.2],[0.,1.]])
    model=chi2.ppf(.95,3);x=None
    for k,v in enumerate(z[:n-lag]):
        i=k+lag;ok=np.isfinite(v).all()
        if ok: r=v.reshape(2,3); last=k
        if x is None:
            if not ok:continue
            x=r.copy();P=R.copy()
        else:
            x=F@x;P=F@P@F.T+Q
            if ok:
                # Independent information-form measurement update.
                J=np.linalg.inv(P);M=np.linalg.inv(R)
                P=np.linalg.inv(J+M);x=P@(J@x+M@r)
        age[i]=(i-last)/5
        raw[i]=r[0]+(H+age[i])[:,None]*r[1]
        flt[i]=x[0]+(H+delay)[:,None]*x[1]
        u=H+delay
        rad[i]=np.sqrt(model*(P[0,0]+2*u*P[0,1]+u**2*P[1,1]+.035*u**3/3))
    return raw,flt,rad,age
def errors(p,y):
    truth=np.full_like(p,np.nan)
    for j,h in enumerate(H):
        truth[:n-h*5,j]=y[h*5:,:3]
    return np.linalg.norm(p-truth,axis=2)
def rms(x):return np.sqrt(np.mean(x**2))
def p95(x):return np.sort(x)[int(np.ceil(.95*len(x)))-1]
def pct(x):return 100*np.mean(x)
def run(out):
    straight=np.zeros((n,6));straight[:,2]=-9000;straight[:,0]=t*V0;straight[:,3]=V0
    turn=tanker()
    assert abs(turn-tanker(step=.2)).max()<1e-4
    assert np.max(abs(turn[:,4]))>1
    # The original reference table uses a different covariance update.
    path=Path(__file__).resolve().parents[1]/'tests'/'independent_reference29.csv'
    with open(path) as f: ref=list(csv.DictReader(f))
    for name,z,delay,loss in [('Clean',straight,0,0),('Degraded',straight+noise,.4,2)]:
        raw,flt,_,_=evaluate(z,delay,loss)
        for method,p in [('Filtered',flt),('Raw',raw)]:
            e=errors(p,straight)
            for j,r in enumerate([r for r in ref if r['Channel']==name]):
                x=e[:,j];x=x[np.isfinite(x)]
                assert len(x)==int(r['Samples'])
                for stat,v in [('RMSE',rms(x)),('P95',p95(x))]:
                    assert abs(v-float(r[method+stat+'_m']))<1e-6
    # Future perturbations cannot affect forecasts issued before arrival.
    z=turn+noise;changed=z.copy();changed[900:,0]+=100
    a=evaluate(z,.4,2)[1];b=evaluate(changed,.4,2)[1]
    assert np.array_equal(a[:902],b[:902],equal_nan=True) and not np.allclose(a[902],b[902])
    head={
        'phase30':'Route Group Ahead_s Samples RawRMSE_m FilteredRMSE_m FilteredP95_m',
        'phase31':'Route Ahead_s CalibrationN TestN MedianModelRadius_m ModelCoverage_pct EmpiricalRadius_m EmpiricalCoverage_pct',
        'phase32_links':'Route Delay_s Loss_s Ahead_s Samples RMSE_m MaxError_m ModelCoverage_pct',
        'phase32_outages':'Route Delay_s Loss_s OldestReport_s PeakDuringLoss_m PeakRadius_m CoverageDuringLoss_pct AtReacquisition_m Recovery_s'}
    rows={k:[] for k in head}
    cases=[(0,0),(.4,0),(1,0),(2,0),(5,0),(.4,2),(.4,10),(.4,30),(.4,60)]
    for name,y in [('Straight',straight),('Flight18',turn)]:
        angle=np.unwrap(np.arctan2(y[:,4],y[:,3]))
        moving=np.abs(np.r_[0,np.diff(angle)]*5*180/np.pi)>=.05
        for d,g in cases:
            raw,flt,rad,age=evaluate(y+noise,d,g)
            er=errors(raw,y);ef=errors(flt,y)
            assert np.isfinite(ef[25:-300]).all()
            assert np.nanmin(rad)>0 and np.all(np.diff(rad[25:],axis=1)>0)
            for j,h in enumerate(H):
                valid=np.isfinite(ef[:,j]);ix=valid&(t>=5)
                e=ef[ix,j];r=rad[ix,j]
                rows['phase32_links'].append([name,d,g,h,len(e),rms(e),max(e),pct(e<=r)])
                if d==.4 and g==2:
                    for label,mask in [('All',valid),('Turning',valid&moving),('LowRate',valid&~moving)]:
                        if mask.any():
                            v=ef[mask,j]
                            rows['phase30'].append([name,label,h,len(v),rms(er[mask,j]),rms(v),p95(v)])
                    cal=valid&(t+h<300);test=valid&(t>=300)
                    assert t[cal].max()+h<t[test].min()
                    emp=p95(ef[cal,j]);r=rad[test,j];e=ef[test,j]
                    rows['phase31'].append([name,h,cal.sum(),test.sum(),np.median(r),pct(e<=r),emp,pct(e<=emp)])
            if g>0:
                ix=(t>=300+d)&(t<300+d+g);first=np.flatnonzero(ix)[-1]+1
                assert ix.sum()==5*g and abs(max(age[ix])-(d+g))<1e-8 and age[first]==d
                assert np.all(np.diff(rad[ix,0])>0)
                e=ef[ix,0];r=rad[ix,0]
                run=np.convolve((ef[first:,0]<=5).astype(int),np.ones(11),'valid')
                starts=np.flatnonzero(run==11)
                rec=starts[0]/5 if len(starts) else np.nan
                rows['phase32_outages'].append([name,d,g,max(age[ix]),max(e),max(r),pct(e<=r),ef[first,0],rec])
    assert [len(rows[k]) for k in head]==[25,10,90,8]
    for key,h in head.items():
        with open(out/(key+'.csv'),'w',newline='') as f:
            w=csv.writer(f);w.writerow(h.split());w.writerows(rows[key])
    print('PASS | baseline, tanker convergence, timing, covariance growth, 18 link cases, 8 outages')
if __name__=='__main__':
    out=Path(tempfile.mkdtemp(prefix='forecast32_'))
    print('Output directory',out,flush=True)
    run(out)

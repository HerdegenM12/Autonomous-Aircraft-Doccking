"""Independent integration of the project tanker equations for validation."""
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq
from math import sin,cos,atan,atan2,asin,hypot,sqrt,tan,pi
g=9.81;m=217000.;W=m*g;V0=300*1852/3600;CL0=.68-4.67*6.8*pi/180;k=.366/(2*.68*4.67);cd0=.0393-k*.68**2
I=np.array([[18.2,0,-.97],[0,33.1,0],[-.97,0,49.7]])
inv=np.linalg.inv(I)
def forces(d,V,alpha):
    T=288.15+.0065*d;P=(T/288.15)**(9.80665/(287.05*.0065));M=V/sqrt(1.4*287.05*T);R=1+.2*M*M
    thrust=4*43500*.45359237*9.80665*P*R**3.5*(1-.49*sqrt(M)-3*max(T*R/288.15-1,0)/(1.5+M))
    qs=.5*101325*P/(287.05*T)*V*V*511;cl=CL0+4.67*alpha
    return qs*cl,qs*(cd0+k*cl**2),thrust,qs
def residual(a):
    L,D,_,_=forces(-9000,V0,a);return L+D*tan(a)-W
def clamp(x,lim):return min(lim,max(-lim,x))
def dx(t,x,seg,init,end):
    s=max(0,min(1,(t-seg*60)/60))
    chi0,speed=init+(end-init)*s**3*(10+s*(-15+6*s))
    N,E,d,u,v,w,ph,th,ps,p,q,r=x
    sp,cp,st,ct,sy,cy=sin(ph),cos(ph),sin(th),cos(th),sin(ps),cos(ps)
    V=hypot(u,v,w);a=atan2(w,u);b=atan2(v,hypot(u,w));ca=cos(a);sa=sin(a)
    f=ct*u+st*(sp*v+cp*w);z=cp*v-sp*w
    vn,ve,vd=cy*f-sy*z,sy*f+cy*z,-st*u+ct*(sp*v+cp*w)
    chi=atan2(ve,vn);gam=asin(-vd/V)
    L,D,T,qs=forces(d,V,a)
    force=(D+m*clamp(.2*(speed-V),.55)+W*sin(gam))/ca/cos(b)
    assert 0<force<T and abs(a)<pi/18
    blend=min(1,max(0,(V-speed+3)/2.5))
    rate=blend**2*(3-2*blend)*max(-1,min(1,.07*(9000+d),.8*max(0,V*(T*ca-D))/W))
    gammaR=asin(rate/V)
    alphaR=((W*cos(gam)/cp-force*sa)/qs-CL0)/4.67
    pitch=atan(cp*tan(alphaR))+gammaR+.25*(gammaR-gam)
    yaw=chi+atan2(sp*sa,ct*ca+st*cp*sa)
    bank=clamp(1.6*(chi0-chi),pi/36)
    yr=g*tan(ph)/V
    rates=x[9:];rot=np.array([bank-ph,pitch-th,yaw-ps])-1.8*(rates-np.array([-st*yr,sp*ct*yr,cp*ct*yr]))-inv@np.cross(rates,I@rates)
    return np.array([vn,ve,vd,(force-D*u/V+L*sa)/m-g*st-q*w+r*v,-D*v/V/m+g*ct*sp-r*u+p*w,(-D*w/V-L*ca)/m+g*ct*cp-p*v+q*u,p+tan(th)*(q*sp+r*cp),q*cp-r*sp,(q*sp+r*cp)/ct,*rot])
def tanker(seed=18,step=.5):
    rng=np.random.RandomState(seed);a=brentq(residual,0,.2,xtol=1e-15)
    x=np.array([0,0,-9000,V0*cos(a),0,V0*sin(a),0,a,0,0,0,0])
    center=np.array([0,V0]);init=center
    assert max(abs(dx(0,x,0,init,init)[1:]))<1e-7
    rows=[]
    for seg in range(10):
        end=.25*init+.75*(center+np.array([pi/30,1.4])*(2*rng.rand(2)-1))
        tt=60*seg+np.arange(301)/5
        sol=solve_ivp(dx,(tt[0],tt[-1]),x,t_eval=tt,args=(seg,init,end),rtol=1e-9,atol=1e-11,max_step=step)
        assert sol.success
        for t,X in zip(tt[int(seg>0):],sol.y.T[int(seg>0):]):rows.append([*X[:3],*dx(t,X,seg,init,end)[:3]])
        x=sol.y[:,-1];init=end
    return np.array(rows)
if __name__=='__main__':
    a=tanker();b=tanker(step=.2);print(a.shape,a[-1],np.max(abs(a-b),axis=0))
    assert abs(a-b).max()<1.e-4
    np.save('tanker32.npy',a)

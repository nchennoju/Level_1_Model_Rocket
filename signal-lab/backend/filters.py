"""Registry and causal estimators. Time inputs are seconds, Kalman state uses minutes."""
import numpy as np
import pandas as pd
from scipy import signal
from numba import njit

def param(name,default,lo=0,hi=1e12,unit='',log=False,desc=''):
    return dict(name=name,default=default,min=lo,max=hi,unit=unit,log=log,
                type='bool' if type(default)==bool else 'integer' if type(default)==int else 'number',
                description=desc or name)

SPAN=param('Window',7,1,100001,'samples')
ALPHA=param('EMA weight',.25,.00001,1)
GATE=param('Threshold',3.,0,100,'σ')
CUT=param('Cutoff',.002,1e-10,1e9,'Hz',True)
ORDER=param('Order',3,1,12)
KF=dict(auto=param('Estimate noise',True,desc='Calibrate from the complete record. Disable for strict causality.'),
    sigma=param('Measurement σ',.01,1e-15,1e12,'unit',True),
    R=param('Variance R',.0001,1e-30,1e24,'unit²',True),
    q=param('Process Q',.00001,1e-30,1e24,'unit²/min³',True,'Continuous white rate diffusion'),
    p0=param('Initial diagonal P',1.,1e-20,1e15),
    gate=param('Innovation gate',4.,0,100,'σ',False,'Zero disables gating'),
    limit=param('Rejection limit',4,1,100000),reacquire=param('Reacquire',True))
REG={}
def register(key,name,color,params,causal=True):
    def wrap(fn):
        REG[key]=(dict(id=key,name=name,color=color,params=params,causal=causal),fn)
        return fn
    return wrap

def defaults(key):
    return {k:v['default'] for k,v in REG[key][0]['params'].items()}

def resolve(key,overrides):
    p=defaults(key)
    for k,v in overrides.items():
        if k not in p:continue
        spec=REG[key][0]['params'][k]
        if spec['type']=='bool':
            if type(v)!=bool:raise ValueError(k+' must be boolean')
        elif type(v) not in (float,int) or not spec['min']<=v<=spec['max'] or spec['type']=='integer' and int(v)!=v:
            raise ValueError('Invalid '+spec['name'])
        p[k]=int(v) if spec['type']=='integer' else v
    if key in ('kalman','rts'):
        if 'R' in overrides and 'sigma' not in overrides:p['sigma']=np.sqrt(p['R'])
        p['R']=p['sigma']**2
    return p

@njit(cache=True,nogil=True)
def forward(t,y,q,R,p0,gate,limit,reacquire):
    # Symmetric two-state covariance stored as P00, P01, P11.
    out=np.full((len(y),11),np.nan)
    x=np.nan
    v=b=0.
    a=c=p0
    rejects=0
    for i,z in enumerate(y):
        dt=(t[i]-t[i-1])/60 if i else 0.
        out[i,9]=out[i,10]=0.
        if np.isnan(x):
            if np.isnan(z):continue
            x=z
        else:
            x+=v*dt
            a,b,c=a+2*dt*b+dt*dt*c+q*dt**3/3,b+dt*c+q*dt*dt/2,c+q*dt
            if np.isfinite(z):
                S=a+R
                e=z-x
                n=e/np.sqrt(S)
                k=a/S
                l=b/S
                out[i,5]=e
                out[i,6]=n
                out[i,7]=n*n
                out[i,8]=k
                if gate and abs(n)>gate:
                    rejects+=1
                    if reacquire and rejects>=limit:
                        x=z
                        v=b=0.
                        a=c=p0
                        rejects=0
                        out[i,10]=1.
                    else:out[i,9]=1.
                else:
                    rejects=0
                    x+=k*e
                    v+=l*e
                    # Joseph form (I-KH)P(I-KH)' + KRK'
                    m=1-k
                    a,b,c=m*m*a+k*k*R,m*(b-l*a)+k*l*R,c-2*l*b+l*l*(a+R)
        out[i,0]=x
        out[i,1]=v
        out[i,2]=a
        out[i,3]=b
        out[i,4]=c
    return out

def estimate(y):
    d=np.diff(y)
    d=d[np.isfinite(d)]
    return max(float(np.median(abs(d-np.median(d))))/.95387255,1e-12) if len(d) else 1e-12

def state(t,y,p,smooth=False):
    if p['auto']:
        p['sigma']=estimate(y)
        p['R']=p['sigma']**2
    a=forward(t,y,p['q'],p['R'],p['p0'],p['gate'],p['limit'],p['reacquire'])
    if smooth:backward(t,a,p['q'])
    u=np.sqrt(np.maximum(a[:,2],0))
    x=a[:,0].copy()
    return x,dict(rate_per_min=a[:,1],uncertainty=u,innovation=a[:,5],normalized=a[:,6],NIS=a[:,7],
                  gain=a[:,8],rejected=a[:,9],reacquired=a[:,10],lower=x-2*u,upper=x+2*u)

@register('kalman','Kalman','#60b9ff',KF)
def kalman(t,y,p,dt):return state(t,y,p)

@njit(cache=True,nogil=True)
def ema(y,alpha):
    z=np.empty_like(y)
    x=np.nan
    for i,a in enumerate(y):
        if np.isfinite(a):
            x=a if np.isnan(x) else x+alpha*(a-x)
            z[i]=x
        else:z[i]=np.nan
    return z

@register('sma','Moving average','#ad9cff',dict(window=SPAN))
def sma(t,y,p,dt):return pd.Series(y).rolling(p['window'],min_periods=1).mean().to_numpy(copy=True),{}

@register('ema','Exponential average','#ff9b66',dict(alpha=ALPHA))
def smooth(t,y,p,dt):return ema(y,p['alpha']),{}

@register('median','Rolling median','#91dc94',dict(window=SPAN))
def median(t,y,p,dt):return pd.Series(y).rolling(p['window'],min_periods=1).median().to_numpy(copy=True),{}

@njit(cache=True,nogil=True)
def hampel(y,w,threshold):
    z=y.copy()
    flag=np.zeros(len(y),np.bool_)
    for i in range(2,len(y)):
        if np.isnan(y[i]):continue
        vals=y[max(i-w+1,0):i+1]
        center=np.nanmedian(vals)
        mad=np.nanmedian(np.abs(vals-center))
        if np.abs(y[i]-center)>threshold*1.4826*mad:
            z[i]=center
            flag[i]=True
    return z,flag

@register('hampel','Hampel + EMA','#faacda',dict(window=SPAN,threshold=GATE,alpha=ALPHA))
def robust(t,y,p,dt):
    z,flag=hampel(y,p['window'],p['threshold'])
    return ema(z,p['alpha']),dict(rejected=flag)

def chunks(y,fn):
    z=np.full_like(y,np.nan)
    edges=np.flatnonzero(np.diff(np.r_[False,np.isfinite(y),False]))
    for a,b in edges.reshape(-1,2):
        try:z[a:b]=fn(y[a:b])
        except ValueError:continue
    if not np.isfinite(z).any():raise ValueError('Insufficient contiguous data for this window or filter order')
    return z,{}

def butter(p,dt,mode='lowpass'):
    if p['cutoff']>=.5/dt:raise ValueError('Cutoff must be below Nyquist')
    return signal.butter(p['order'],p['cutoff'],btype=mode,fs=1/dt,output='sos')

@register('low','Butterworth low-pass','#ffd174',dict(cutoff=CUT,order=ORDER),False)
def low(t,y,p,dt):
    sos=butter(p,dt)
    return chunks(y,lambda a:signal.sosfiltfilt(sos,a))

@register('savgol','Savitzky–Golay','#a9d4f0',dict(window=SPAN,degree=param('Degree',2,0,10)),False)
def sg(t,y,p,dt):
    if p['window']%2==0 or p['degree']>=p['window']:raise ValueError('Use an odd window larger than degree')
    return chunks(y,lambda a:signal.savgol_filter(a,p['window'],p['degree']))

def apply(key,t,y,config,dt):
    p=resolve(key,config)
    z,extra=REG[key][1](t,y,p,dt)
    z[~np.isfinite(y)]=np.nan
    return z,extra,p
from .dataset import read
import pandas as pd
import numpy as np

def generate(shape='Sine',n=3000,hz=50.,seed=42,amplitude=1.,freq=1.,noise=.1,spikes=False,
             drift=False,frozen=False,intermittent=False,missing=False,irregular=False):
    if not 20<=n<=2000000 or not 0<hz<=1e7 or not 0<=freq<hz/2:raise ValueError('Check sample count, rate and frequency below Nyquist.')
    rng=np.random.default_rng(seed)
    t=np.arange(n)/hz
    if irregular:t[1:]=np.cumsum(rng.uniform(.7,1.3,n-1))/hz
    u=t/t[-1]
    truth=amplitude*{'Constant':lambda:np.ones(n),'Sine':lambda:np.sin(2*np.pi*t*freq),
        'Step':lambda:(u>=.4).astype(float),'Ramp':lambda:u,'Polynomial':lambda:4*(u-.5)**2}[shape]()
    y=truth+rng.normal(0,noise,n)
    if spikes:y[::113]+=amplitude*3
    if drift:y+=amplitude*u*.4
    if frozen:y[n//3:n//2]=y[n//3]
    if intermittent:y[(u>.6)&(u<.7)]=np.nan
    if missing:y[rng.random(n)<.025]=np.nan
    data=pd.DataFrame({'Time (ns)':np.rint(t*1e9).astype('int64'),'Bench.signal (au)':y})
    ds=read(data.to_csv(index=False).encode(),'Synthetic · '+shape)
    ds.truth[next(iter(ds.x))]=truth
    return ds
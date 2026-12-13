"""Loopback-only service. One local console session per process."""
import io,json,csv,threading,uuid
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from fastapi import FastAPI,Request,HTTPException
from fastapi.responses import ORJSONResponse,StreamingResponse
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware
import pandas as pd
import numpy as np
from .dataset import read
from .filters import REG
from .analysis import build,indices,frame,samples

app=FastAPI(default_response_class=ORJSONResponse,docs_url=None,redoc_url=None,openapi_url=None)
app.add_middleware(TrustedHostMiddleware,allowed_hosts=['127.0.0.1','localhost','testserver'])
pool=ThreadPoolExecutor(max_workers=1)
state={'dataset':None,'result':None,'job':None}

@app.middleware('http')
async def local(request:Request,call_next):
    origin=request.headers.get('origin')
    if origin and origin!='http://'+request.headers['host']:
        return ORJSONResponse({'detail':'Only same-origin requests allowed'},403)
    resp=await call_next(request)
    resp.headers['Cache-Control']='no-store'
    return resp

@app.get('/api/filters')
def filters():return [v[0] for v in REG.values()]

def job(fn):
    ident=uuid.uuid4().hex
    task=dict(id=ident,progress=0,label='Queued',done=False)
    state['job']=task
    def update(n,label):
        if task is not state['job'] or task.get('cancelled'):raise InterruptedError('Cancelled')
        task.update(progress=n,label=label)
    def work():
        try:
            update(.01,'Reading')
            changes=fn(update)
            update(1,'Ready')
            state.update(changes)
        except Exception as e:task.update(error=str(e) or type(e).__name__)
        finally:task['done']=True
    pool.submit(work)
    return ident

@app.get('/api/job')
def status():return state['job']

@app.post('/api/cancel')
def cancel():
    if state['job']:state['job']['cancelled']=True
    return True

@app.post('/api/open')
async def upload(request:Request,name:str,policy:str='keep',column:str=''):
    body=await request.body()
    return job(lambda update:dict(dataset=read(body,name,policy,column or None),result=None))

def current(result=False):
    ds,r=state['dataset'],state['result']
    if ds is None or (result and r is None):raise HTTPException(409,'Open data and apply filters first')
    return (ds,r) if result else ds

@app.get('/api/meta')
def meta():
    ds=current()
    return dict(**ds.info,channels=list(ds.meta.values()))

@app.post('/api/run')
def run(cfg:dict):
    ds=current()
    return job(lambda update:dict(result=build(ds,cfg,update)))

@app.get('/api/report')
def report():
    ds,r=current(True)
    diag=[]
    for k,o in r['series'].items():
        for f,m in o['metrics'].items():
            ex=m['extra']
            diag.append(dict(channel=k,filter=f,ms=m['ms'],params=m['params'],causal=m['causal'],
              rejected=int(np.sum(ex.get('rejected',0))),reacquired=int(np.sum(ex.get('reacquired',0)))))
    return dict(diag=diag,warnings=r['warnings'],elapsed=r['elapsed'])

def trace(k,f,u,x,y,**rest):
    return dict(k=k,f=f,u=u,x=np.asarray(x,dtype=float).tolist(),y=np.asarray(y,dtype=float).tolist(),**rest)

@app.get('/api/chart')
def chart(view:str='Signal',measure:str='variance',lo:float=-1,hi:float=-1,pixels:int=1200,detail:str='signal',envelope:bool=False):
    ds,r=current(True)
    t=ds.t
    traces=[]
    n=max(120,min(5000,2*pixels,150000//max(1,sum(len(o['data']) for o in r['series'].values()))))
    def add(k,f,u,x,y,**extra):
        a=max(0,np.searchsorted(x,lo)-1) if lo>=0 else 0
        b=min(len(x),np.searchsorted(x,hi,'right')+1) if hi>=0 else len(x)
        ix=indices(y,a,b,n)
        stamps=ds.stamps[ix].tolist() if x is t else None
        traces.append(trace(k,f,u,x[ix],y[ix],stamp=stamps,**extra))
    for k,o in r['series'].items():
        unit=o['unit']
        if view=='Signal' and envelope and ds.meta[k].get('pair'):
            for c in ds.meta[k]['pair']:add(k,'bounds',unit,t,ds.x[c]*o['scale'])
        for f,v in o['data'].items():
            if view=='Variance':
                st=o['stats'][f]
                u='%' if measure=='reduction_pct' else unit+'²' if measure=='variance' and unit else unit
                add(k,f,u,st.start_s.to_numpy(),st[measure].to_numpy())
            elif view=='Signal':
                ex=o['metrics'].get(f,{}).get('extra',{})
                if detail=='signal':
                    if envelope and 'lower' in ex:
                        for name in ['lower','upper']:add(k,'bounds',unit,t,ex[name])
                    add(k,f,unit,t,v)
                elif detail in ex:
                    u=unit+'/min' if detail=='rate_per_min' else unit if detail in ('innovation','uncertainty') else '1'
                    add(k,f,u,t,ex[detail])
    return traces

@app.get('/api/rows')
def rows(kind:str='signals',offset:int=0,limit:int=100):
    ds,r=current(True)
    offset=max(0,offset)
    stop=offset+min(500,max(1,limit))
    if kind=='signals':
        total=len(ds.t)
        df=samples(ds,r,offset,stop)
    else:
        all_rows=pd.concat(frame(ds,r),ignore_index=True)
        total=len(all_rows)
        df=all_rows.iloc[offset:stop]
    return dict(total=total,columns=list(df.columns),rows=df.to_numpy(dtype=object).tolist())

@app.get('/api/export/{kind}')
def export(kind:str):
    ds,r=current(True)
    def stream():
        if kind=='original':
            reader=csv.reader(io.TextIOWrapper(io.BytesIO(ds.original),encoding='utf-8-sig'),delimiter=ds.delimiter)
            header=next(reader)
            cols={ds.time_name}
            for k in r['series']:cols.update(ds.meta[k]['source'] or [k])
            keep=[i for i,name in enumerate(header) if name in cols]
            buf=io.StringIO()
            writer=csv.writer(buf)
            for row in [header]:
                writer.writerow([row[i] for i in keep])
            for row in reader:
                writer.writerow([row[i] if i<len(row) else '' for i in keep])
                if buf.tell()>65536:
                    yield buf.getvalue()
                    buf.seek(0);buf.truncate()
            yield buf.getvalue()
            return
        frames=frame(ds,r) if kind=='variance' else (samples(ds,r,i,i+5000) for i in range(0,len(ds.t),5000))
        for i,df in enumerate(frames):yield df.to_csv(index=False,header=i==0)
    return StreamingResponse(stream(),media_type='text/csv',headers={'Content-Disposition':f'attachment; filename="signal-{kind}.csv"'})

dist=Path(__file__).resolve().parents[1]/'frontend'/'dist'
if dist.is_dir():app.mount('/',StaticFiles(directory=dist,html=True))
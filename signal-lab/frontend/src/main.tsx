import {useState,useEffect,useRef} from 'react'
import {createRoot} from 'react-dom/client'
import {Activity,FolderOpen,Download,Settings,PanelLeft,PanelRight,Terminal,ChevronDown,FileSpreadsheet,Square} from 'lucide-react'
import {type Meta,type Spec,type Config,initial,api,fmt,download} from './lib'
import {Controls,Explorer,VarianceOptions} from './panels'
import {Plot,Table} from './chart'
import './style.css'
const tabs=['Signal Comparison','Variance','Statistics','Data Table']
const options={time:'s',cols:2,thickness:1.6,opacity:1,colors:{} as Record<string,string>,policy:'keep',column:''}
function App(){
const [meta,load]=useState<Meta|null>(null),[specs,registry]=useState<Spec[]>([]),[cfg,configure]=useState<Config>(initial)
const [ids,set]=useState<string[]>([]),[tab,select]=useState(tabs[0]),[menu,open]=useState(''),[auto,toggle]=useState(false),[revision,rev]=useState(0)
const [aliases,names]=useState<Record<string,string>>({}),[settings,style]=useState(options)
const [logs,log]=useState<string[]>(['Ready · Drop a CSV here or choose Open CSV.']),[busy,working]=useState(''),[report,results]=useState<any>(null)
const [sizes,size]=useState([242,284,115]),file=useRef<HTMLInputElement>(null)
const note=(s:string)=>log(a=>[s,...a].slice(0,100))
const patch=(p:Partial<Config>)=>configure(c=>({...c,...p}))
useEffect(()=>{api('filters').then(registry).catch(e=>note(e.message))},[])
const job=async(path:string,body:any,after:()=>Promise<void>)=>{
working('Queued')
try{const id=await api(path,body)
while(true){await new Promise(r=>setTimeout(r,120));const task=await api('job')
if(id!==task.id)throw Error('A newer job replaced this request')
if(task.error)throw Error(task.error)
if(task.done)break
working(Math.round(task.progress*100)+'% '+task.label)}
await after()
}catch(e:any){note('ERROR · '+e.message);size(a=>[a[0],a[1],a[2]||120])}finally{working('')}}
async function analyze(selected=ids,config=cfg){
if(!selected.length){note('Select at least one channel.');return}
await job('run',{...config,ids:selected},async()=>{
const r=await api('report');results(r);rev(v=>v+1)
note('Processed '+selected.length+' elements · '+Object.entries(r.elapsed).map(([k,v])=>k+' '+Number(v).toFixed(1)+' ms').join(' · '))
r.warnings.forEach((s:string)=>note('WARNING · '+s))
})}
async function importFile(f?:File){
if(!f||busy)return
let selected:string[]=[]
await job('open?'+new URLSearchParams({name:f.name,policy:settings.policy,column:settings.column}),f,async()=>{
const d:Meta=await api('meta');load(d);results(null);rev(0);names({});select(tabs[0])
selected=[(d.channels.find(c=>c.kind==='Midpoint')||d.channels[0]).id];set(selected)
note(d.name+' · '+d.rows+' rows · '+d.channels.length+' elements · '+d.timeUnit+' · '+d.gaps+' gaps (~'+d.estimatedLost+' missing) · '+d.invalid+' invalid · '+d.missing+' blank · '+d.duplicates+' duplicate ('+d.policy+') · '+d.reversals+' reversed')
if(d.irregular)note('WARNING · irregular intervals · index-based smoothers assume equal spacing')
})
if(selected.length)await analyze(selected)}
useEffect(()=>{if(!auto||!meta||busy)return;const timer=setTimeout(()=>analyze(),500);return()=>clearTimeout(timer)},[cfg,ids,auto])
function split(i:number){return <div className={'split '+(i===2?'horizontal':'')} onPointerDown={e=>{
const start=i===2?e.clientY:e.clientX,base=sizes[i]
e.currentTarget.setPointerCapture(e.pointerId)
e.currentTarget.onpointermove=ev=>{const value=base+((i===2?ev.clientY:ev.clientX)-start)*(i?-1:1);size(sizes.map((a,k)=>k===i?Math.max(i===2?55:195,Math.min(value,i===2?360:500)):a))}
e.currentTarget.onlostpointercapture=ev=>{(ev.currentTarget as HTMLDivElement).onpointermove=null}
}}/>}
function collapse(i:number){size(sizes.map((a,k)=>k===i?(a?0:[242,284,115][i]):a))}
const pop=(v:string)=>open(menu===v?'':v)
return <main onDragOver={e=>e.preventDefault()} onDrop={e=>{e.preventDefault();importFile(e.dataTransfer.files[0])}}>
<header><strong><Activity/> SIGNAL LAB</strong><div className="filename" title={meta?.name}>{meta?.name||'No recording'}</div>
{[['Samples',meta?.rows.toLocaleString()],['Duration',meta&&fmt(meta.duration)+' s'],['Median rate',meta&&fmt(meta.rate)+' Hz'],['Selected',ids.length]].map(([k,v])=><div key={k} className="read"><small>{k}</small>{v??'—'}</div>)}
<span className="status" title={busy}>{busy||(!meta?'Idle':report?'Ready':'Loaded')}</span>
{busy&&<button title="Cancel" onClick={()=>api('cancel',{})}><Square/></button>}
<input ref={file} hidden type="file" accept=".csv,.tsv,.txt" onChange={e=>{importFile(e.target.files?.[0]);e.target.value=''}}/>
<button className="primary" disabled={!!busy} onClick={()=>file.current?.click()}><FolderOpen/> Open CSV</button>
<button onClick={()=>pop('Export')}><Download/> Export</button><button title="Settings" onClick={()=>pop('Settings')}><Settings/></button></header>
{menu&&<div className="pop"><h3>{menu}<button onClick={()=>open('')}>×</button></h3>
{menu==='Export'?<>{revision>0&&['original','signals','variance'].map(k=><a key={k} href={'/api/export/'+k}>{k} CSV</a>)}
<button onClick={()=>download(JSON.stringify({cfg,aliases,settings,ids,meta:meta?.info,report},null,2),'session.json')}>Session JSON</button></>:<>
<label>Time units<select value={settings.time} onChange={e=>style({...settings,time:e.target.value})}>{['s','min','h'].map(t=><option key={t}>{t}</option>)}</select></label>
<label>Grid columns<input type="number" min="1" max="6" value={settings.cols} onChange={e=>style({...settings,cols:Math.min(6,Math.max(1,+e.target.value))})}/></label>
<label>Width<input type="range" min=".5" max="5" step=".1" value={settings.thickness} onChange={e=>style({...settings,thickness:+e.target.value})}/></label>
<label>Opacity<input type="range" min=".1" max="1" step=".1" value={settings.opacity} onChange={e=>style({...settings,opacity:+e.target.value})}/></label>
<label>Convert V to mV<input type="checkbox" checked={cfg.mv} onChange={()=>patch({mv:!cfg.mv})}/></label>
<h3>Next import</h3>
<label>Time column<input placeholder="Detect" value={settings.column} onChange={e=>style({...settings,column:e.target.value})}/></label>
<label>Duplicates<select value={settings.policy} onChange={e=>style({...settings,policy:e.target.value})}>{['keep','first','last','error'].map(t=><option key={t}>{t}</option>)}</select></label>
</>}</div>}
<div className="body">
{!!sizes[0]&&<><div style={{width:sizes[0]}}><Explorer {...{meta,ids,set,aliases}} rename={id=>{const name=prompt('Channel alias',aliases[id]||'');if(name!=null)names({...aliases,[id]:name})}}/></div>{split(0)}</>}
<section><nav><button aria-label="Toggle explorer" onClick={()=>collapse(0)}><PanelLeft/></button><div className="tabs">{tabs.map(t=><button key={t} className={tab===t?'active':''} onClick={()=>select(t)}>{t}</button>)}</div><button aria-label="Toggle filters" onClick={()=>collapse(1)}><PanelRight/></button></nav>
{!revision?<div className="empty"><FileSpreadsheet size={44}/><h2>Open a telemetry recording</h2><p>Drop a CSV here or browse local files.</p><button className="primary" onClick={()=>file.current?.click()}>Choose file</button></div>:
<>{['Variance','Statistics'].includes(tab)&&<VarianceOptions {...{cfg,patch}}/>}
{['Statistics','Data Table'].includes(tab)?<Table key={tab+revision} kind={tab==='Statistics'?'variance':'signals'} revision={revision}/>:<Plot key={tab} view={tab.split(' ')[0]} {...{revision,specs,settings,aliases}} error={note}/>}</>}
</section>
{!!sizes[1]&&<>{split(1)}<div style={{width:sizes[1]}}><Controls {...{specs,cfg,patch,auto}} toggle={()=>toggle(!auto)} apply={()=>analyze()} busy={!!busy}/></div></>}
</div>
{!!sizes[2]&&split(2)}
<footer><button onClick={()=>collapse(2)}><Terminal/> Diagnostics <small>{meta&&fmt(meta.validPercent)+'% valid  ·  Nyquist '+fmt(meta.rate/2)+' Hz'}</small><ChevronDown/></button>
{!!sizes[2]&&<div className="console" style={{height:sizes[2]}}>{logs.map((l,i)=><div key={i} className={l.includes('ERROR')?'err':l.includes('WARNING')?'warn':''}>{l}</div>)}{report?.diag.map((x:any,i:number)=><div key={i}>{x.channel} / {x.filter} · {x.ms.toFixed(2)} ms · {x.causal?'causal':'offline'} · rejected {x.rejected} · reacquired {x.reacquired} · {JSON.stringify(x.params)}</div>)}</div>}</footer></main>}
createRoot(document.getElementById('root')!).render(<App/>)
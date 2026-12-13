import {useEffect,useState,useRef} from 'react'
import {Maximize,Scan,ImageDown} from 'lucide-react'
import {api,fmt,download} from './lib'
import type {Spec} from './lib'
import plotURL from 'plotly.js-cartesian-dist-min/plotly-cartesian.min.js?url'
const ready=new Promise<any>((resolve,reject)=>{
 const script=document.createElement('script');script.src=plotURL;script.onload=()=>resolve((window as any).Plotly);script.onerror=reject;document.head.append(script)})
type Trace={k:string,f:string,u:string,x:number[],y:number[],stamp?:string[],[key:string]:any}
export function Plot({view,revision,specs,aliases,settings,error,focus}:{view:string,revision:number,specs:Spec[],aliases:Record<string,string>,settings:any,error:(msg:string)=>void,focus?:number}){
const ref=useRef<HTMLDivElement>(null)
const [lines,setLines]=useState<Trace[]>([]),[metric,measure]=useState('variance'),[detail,show]=useState('signal'),[group,layout]=useState('Overlay'),[raw,toggle]=useState(true),[bands,shade]=useState(false),[log,scale]=useState(false),[variant,change]=useState('Lines')
const [range,zoom]=useState<number[]>([]),[width,resize]=useState(1000)
const variance=view==='Variance'
const div=settings.time==='h'?3600:settings.time==='min'?60:1
useEffect(()=>{const el=ref.current!,obs=new ResizeObserver(()=>{resize(el.clientWidth);if((el as any).data)ready.then(p=>p.Plots.resize(el))});obs.observe(el);return()=>{obs.disconnect();ready.then(p=>p.purge(el))}},[])
useEffect(()=>{if(focus!==undefined)zoom([Math.max(0,focus-10),focus+10])},[focus])
useEffect(()=>{
const abort=new AbortController()
const args=new URLSearchParams({view,measure:metric,detail,pixels:String(width),lo:String(range[0]??-1),hi:String(range[1]??-1),envelope:String(bands)})
const timer=setTimeout(()=>api('chart?'+args,undefined,abort.signal).then(setLines).catch(e=>{if(!abort.signal.aborted)error(e.message)}),90)
return()=>{clearTimeout(timer);abort.abort()}},[revision,view,metric,detail,width,range,bands])
useEffect(()=>{
let dead=false
ready.then(async P=>{
if(dead)return
const el:any=ref.current!
const list=lines.filter(t=>raw||t.f!=='raw')
const key=(t:Trace)=>[t.u,group==='Channel'||group==='Grid'?t.k:group==='Filter'?t.f:group==='Raw vs filtered'?(t.f==='raw'?'raw':'filtered'):''].join('|')
const groups=[...new Set(list.map(key))]
const cols=group==='Grid'?Math.min(settings.cols,groups.length||1):1
const rows=Math.ceil(groups.length/cols)
const obj:any={paper_bgcolor:'#101d2b',plot_bgcolor:'#0c1826',font:{family:'Consolas,monospace',size:11,color:'#a6bed5'},showlegend:true,legend:{orientation:'h',y:1.015,yanchor:'bottom',font:{size:11}},margin:{l:72,r:18,b:48,t:12},hovermode:'x unified',hoversubplots:'axis',uirevision:view+revision+group+settings.time+range.join(),dragmode:'zoom'}
if(!list.length)obj.annotations=[{text:'No matching traces · check filters and display options',showarrow:false}]
const data=list.map(t=>{
 const i=groups.indexOf(key(t)),axis=i?i+1:'',r=Math.floor(i/cols),c=i%cols
 const common={gridcolor:'#21364b',zerolinecolor:'#37516b',automargin:true,showspikes:true,spikemode:'across',spikesnap:'cursor',spikecolor:'#93bdcd',spikethickness:1}
 obj['xaxis'+axis]={...common,domain:[c/cols+(c?.055:0),(c+1)/cols],anchor:'y'+axis,matches:i?'x':undefined,title:{text:r===rows-1?'Elapsed ('+settings.time+')':''},range:range.length?range.map(v=>v/div):undefined}
 obj['yaxis'+axis]={...common,domain:[1-(r+1)/rows+(r<rows-1?.065:0),1-r/rows],anchor:'x'+axis,type:log?'log':'linear',title:{text:t.u||'unitless'}}
 const spec=specs.find(s=>s.id===t.f)
 const color=settings.colors[t.f]||spec?.color||(t.f==='truth'?'#ffce62':'#52e5cf')
 const x=t.x.map(a=>a/div)
 const name=(aliases[t.k]||t.k)+' · '+(spec?.name||t.f)
 const base:any={x,y:t.y,name,xaxis:'x'+axis,yaxis:'y'+axis,mode:'lines',type:'scatter',line:{color,width:settings.thickness},opacity:settings.opacity,customdata:t.stamp,hovertemplate:'%{y:.6g} '+t.u+(t.stamp?'<br>%{customdata}':'')+'<extra>'+name+'</extra>'}
 if(t.f==='bounds'){base.line.width=.6;base.showlegend=false;base.fill=list[list.indexOf(t)-1]?.f==='bounds'&&list[list.indexOf(t)-1]?.k===t.k?'tonexty':'none';base.fillcolor='rgba(96,185,255,.14)'}
 if(variance&&variant==='Bars'){base.type='bar';base.marker={color}}
 if(variance&&variant==='Heatmap'){base.type='heatmap';base.z=[t.y];base.y=[name];base.colorscale='Viridis';base.hovertemplate='%{z:.5g} '+t.u;delete base.mode;obj['yaxis'+axis].type='category'}
 return base})
el.style.minHeight=Math.max(260,rows*205)+'px'
el.removeAllListeners?.('plotly_relayout')
await P.react(el,data,obj,{displaylogo:false,responsive:true,scrollZoom:true,modeBarButtonsToRemove:['select2d','lasso2d']})
if(dead)return
el.on('plotly_relayout',(e:any)=>{
const k=Object.keys(e).find(k=>/^xaxis\d*\.range\[0\]/.test(k))
if(k)zoom([e[k]*div,e[k.replace('[0]','[1]')]*div])
else if(range.length&&Object.keys(e).some(k=>k.endsWith('.autorange')))zoom([])
})
}).catch(e=>error(e.message))
return()=>{dead=true}},[lines,group,raw,log,variant,settings,aliases])
return <><div className="toolbar">
{variance?<><select value={metric} onChange={e=>measure(e.target.value)}>{['variance','std','reduction_pct','mad','rms','peak_to_peak','missing_pct'].map(v=><option key={v}>{v}</option>)}</select>
<select value={variant} onChange={e=>change(e.target.value)}>{['Lines','Bars','Heatmap'].map(v=><option key={v}>{v}</option>)}</select></>:<select value={detail} onChange={e=>show(e.target.value)}>{['signal','rate_per_min','uncertainty','innovation','normalized','NIS','gain','rejected','reacquired'].map(v=><option key={v}>{v}</option>)}</select>}
<select value={group} onChange={e=>layout(e.target.value)}>{['Overlay','Channel','Filter','Grid','Raw vs filtered'].map(v=><option key={v}>{v}</option>)}</select>
<label><input type="checkbox" checked={raw} onChange={()=>toggle(!raw)}/>Raw</label>
{!variance&&<label><input type="checkbox" checked={bands} onChange={()=>shade(!bands)}/>Bounds</label>}
<label><input type="checkbox" checked={log} onChange={()=>scale(!log)}/>Log</label>
<button title="Fit axes" onClick={()=>{zoom([]);ready.then(p=>p.relayout(ref.current,{'xaxis.autorange':true,'yaxis.autorange':true}))}}><Scan/></button>
<button title="Full screen" onClick={()=>ref.current?.parentElement?.parentElement?.requestFullscreen()}><Maximize/></button>
{['png','svg'].map(f=><button key={f} onClick={()=>ready.then(p=>p.downloadImage(ref.current,{format:f,filename:'signal-lab'}))}>{f.toUpperCase()}</button>)}</div>
<div className="plotwrap"><div ref={ref} style={{height:'100%'}}/></div></>}
export function Table({kind,revision}:{kind:string,revision:number}){
const [page,go]=useState(0),[data,update]=useState<any>()
useEffect(()=>{api('rows?kind='+kind+'&offset='+(page*100)).then(update)},[page,revision,kind])
return data?<><div className="toolbar"><button disabled={!page} onClick={()=>go(page-1)}>Previous</button>{page*100+1} – {Math.min(data.total,(page+1)*100)} / {data.total}<button disabled={(page+1)*100>=data.total} onClick={()=>go(page+1)}>Next</button></div><div className="scroll"><table><thead><tr>{data.columns.map((c:string)=><th key={c}>{c}</th>)}</tr></thead><tbody>{data.rows.map((row:any[],i:number)=><tr key={i}>{row.map((v,j)=><td key={j}>{fmt(v)}</td>)}</tr>)}</tbody></table></div></>:null}
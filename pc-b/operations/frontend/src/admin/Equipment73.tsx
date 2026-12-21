import {useState,useEffect} from 'react'
import {Link,useLocation} from 'react-router-dom'
type Snapshot={summary:string,rows:{name:string,text:string,warn:boolean,live:boolean}[]}
export function Equipment73({detail=false}:{detail?:boolean}){
 const path=useLocation().pathname
 const [data,set]=useState<Snapshot|null>(null)
 useEffect(()=>{
  let active=true, timer=0
  async function refresh(){
   try{
    const r=await fetch('http://127.0.0.1:8787/equipment',{signal:AbortSignal.timeout(2000),cache:'no-store'})
    if(!r.ok)throw Error()
    const v=await r.json()
    if(active)set(v)
   }catch{if(active)set(null)}
   if(active)timer=window.setTimeout(refresh,1000)
  }
  void refresh()
  return ()=>{active=false;clearTimeout(timer)}
 },[])
 if(!detail && path.endsWith('/hardware'))return null
 return <div style={{background:'#101c2a',padding:'7px 18px',flexShrink:0,fontSize:14,display:detail?'block':'flex',alignItems:'center',gap:12}}>
 <div><Link to="/admin/hardware" style={{color:'#a3d5ff'}}>실장비 관측 · ROS 73</Link><br/>{data?.summary??'수신 확인 중 또는 연결 끊김'}</div>
 {data?.rows.map(x=><span key={x.name} title={x.text} style={{display:detail?'block':'inline',color:x.warn?'#ffd089':'#65e1ba',marginLeft:10,flex:1,minWidth:0,overflow:'hidden',whiteSpace:detail?'normal':'nowrap',textOverflow:'ellipsis'}}>
 <b>{x.name}</b>{detail?' · ':<br/>}{detail?x.text:<>{x.text.split(' · ')[0]}{x.text.includes('중복')?' · 중복 경고':''}{x.live&&x.text.includes('관절 미수신')?' · 관절 미수신':''}{x.live&&x.text.includes('°')?' · 관절 수신':''}{x.live&&x.text.includes('배터리')?' · '+x.text.split('배터리')[1]:''}{x.warn&&x.live&&!x.text.includes('중복')&&!x.text.includes('미수신')?' · 오류':''}</>}</span>)}
 </div>
}

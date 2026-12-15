import { useEffect, useState } from 'react'

// Coordinates are in LKZC preview pixels. Positive rotation is clockwise.
type Box = [number,number,number,number,number]
type Sample = { tables: (Box|null)[], ts:number, ms:number, pair_ms?:number, mode:string, camera_offset?:number|null, intrusions?:string[], blocked?:string[], estimates?:Record<string,{state:string,age_s:number}>, last_known?:Record<string,string>, top_verified?:Record<string,string>, side_aligned?:boolean, gap_review?:Record<string,{before:string,after:string,same:boolean}>, partial_side?:string[], side_verified?:Record<string,string>, verified_empty?:string[], objects?:Record<string,string>|null }
type Reference = {tables: Box[], ts:number}
const key = 'frybot.lkzc.reference.v1'
const initial: Reference = {ts:1797316164275,tables:[
  [255.4,319,35,30,0], [190.1,35.7,50.7,48.2,-2.4], [219.6,152.7,44.5,40.5,32.5],
  [409,196.5,42,39,0], [466.5,319.8,35,27.5,0], [515.7,35.5,50.8,48.3,4.4],
]}
function reference(): Reference {
  try {
    const saved=JSON.parse(localStorage.getItem(key) || 'null')
    if(saved?.tables?.length===6 && saved.tables.every((b:number[])=>b?.length===5 && b.every(Number.isFinite))) return saved
  } catch { /* storage can be disabled */ }
  return initial
}
function change(box:Box, ref:Box) {
  const dx=box[0]-ref[0], dy=box[1]-ref[1]
  const distance=Math.hypot(dx,dy), angle=((box[4]-ref[4]+135)%90)-45
  return {dx,dy,distance,angle,moved:distance>=6,rotated:Math.abs(angle)>=6}
}
const signed=(n:number)=> (Math.round(n)>0?'+':'')+Math.round(n)
const button={color:'inherit',background:'transparent',border:'1px solid #61758d',borderRadius:5,padding:'4px 9px',cursor:'pointer'}

export function TablePose({time}:{time:number}) {
  const [ref,setRef]=useState(reference)
  const [data,setData]=useState<{src:string,sample:Sample}|null>(null)
  const [failed,setFailed]=useState(false)
  useEffect(()=>{
    const controller=new AbortController()
    let active=true
    const timer=setTimeout(()=>controller.abort(),900)
    async function read(){
      try {
        const response=await fetch('http://127.0.0.1:5185/frame',{signal:controller.signal})
        if(!response.ok) throw Error()
        const sample:Sample=JSON.parse(response.headers.get('X-Table-Poses') || 'null')
        if(sample?.tables.length!==6 || Math.abs(Date.now()-sample.ts)>2500) throw Error()
        const image=await response.blob()
        if(active){setData({src:URL.createObjectURL(image),sample});setFailed(false)}
      } catch {if(active){setFailed(true);setData(null)}}
      finally {clearTimeout(timer)}
    }
    void read()
    return ()=>{active=false;clearTimeout(timer);controller.abort()}
  },[time])
  useEffect(()=>()=>{if(data)URL.revokeObjectURL(data.src)},[data])
  function save(){
    if(!data || !data.sample.tables.every((p):p is Box=>p!==null))return
    const next={tables:data.sample.tables,ts:data.sample.ts}
    try{localStorage.setItem(key,JSON.stringify(next));setRef(next)}
    catch {window.alert('브라우저 저장 공간을 확인하세요.')}
  }
  if(!data)return <>
    <img alt="LKZC 실시간 미리보기" src={'http://127.0.0.1:5174/preview/LKZC?t='+time} style={{height:222,width:'100%',objectFit:'contain'}}/>
    <p>{failed?'위치 추적 서비스 미연결 · 영상만 표시':'상판 분석 중'}</p>
  </>
  const sample=data.sample
  const seats=Object.entries(sample.objects ?? {})
  const occupied=seats.filter(([,s])=>s==='OCCUPIED').map(([id])=>'T'+id).sort()
  const vacant=seats.filter(([,s])=>s==='AVAILABLE').length
  const unresolved=seats.filter(([,s])=>s==='UNKNOWN'||s==='PENDING').length
  return <>
    <div style={{fontSize:13,lineHeight:1.7,marginBottom:8}}>
      <b>C920 물체 판정 시험</b> · {seats.length ?
        <>점유 {occupied.length}석 · 빈자리 {vacant}석{unresolved>0 && <> · 확인 중 {unresolved}석</>} <strong>{occupied.join(' · ')}</strong></> : '입력 대기'}
      {!!sample.partial_side?.length && <div>로봇 옆으로 보이는 부분 대조 · {sample.partial_side.map(id=>'T'+id).join(' · ')}</div>}
      {!!sample.intrusions?.length && <div style={{color:'#f4cc81'}}>팔 등 외부 가림 · 점유 확정 중지 {sample.intrusions.map(id=>'T'+id).join(' · ')}</div>}
      {!!sample.blocked?.length && <div style={{color:'#f4cc81'}}>로봇 근접 의심 · 판정 보류 {sample.blocked.map(id=>'T'+id+(sample.last_known?.[id] ? ' (직전 '+(sample.last_known[id]==='OCCUPIED'?'점유':'공석')+')' : '')).join(' · ')}</div>}
      {Object.entries(sample.estimates ?? {}).map(([id,e])=>
        <div key={id}>T{id} 가림 중 추정 · {e.state==='OCCUPIED'?'점유':'공석'} · {e.age_s.toFixed(1)}초 전 관측 기준 · 확정 수 제외</div>)}
      {Object.entries(sample.gap_review ?? {}).map(([id,g])=>
        <div key={'review-'+id}>T{id} 가림 전후 {g.same ? (g.after==='OCCUPIED'?'모두 점유':'모두 빈자리') : '상태 변경'} · 가린 동안은 확인 불가</div>)}
      {sample.side_aligned===false && <div>측면 정렬 불가 · 천장 영상으로 확인 중</div>}
      {!!Object.keys(sample.side_verified ?? {}).length && <div>측면 대조 · {Object.keys(sample.side_verified ?? {}).map(id=>'T'+id).join(' · ')}</div>}
      {!!Object.keys(sample.top_verified ?? {}).length && <div>천장 대조 · {Object.keys(sample.top_verified ?? {}).map(id=>'T'+id).join(' · ')}</div>}
      {!!sample.verified_empty?.length && <div>천장 빈자리 대조 {sample.verified_empty.map(id=>'T'+id).join(' · ')}</div>}
      <div>천장 카메라 {sample.camera_offset==null?'정렬 보류':sample.camera_offset?'화면 보정 적용':'기준 정렬'} · 테이블 {sample.tables.filter(Boolean).length}/6</div>
    </div>
    <svg viewBox="0 0 640 360" role="img" aria-label="천장 카메라 테이블 위치와 회전" style={{display:'block',width:'100%',height:222,background:'#0b0e14'}}>
      <image href={data.src} width="640" height="360"/>
      {sample.tables.map((box,i)=>{
        if(!box)return null
        const [x,y,w,h,a]=box, base=ref.tables[i], d=change(box,base)
        const color=d.rotated||d.moved?'#ffb436':'#11f4bd'
        return <g key={i}>
          {(d.moved||d.rotated)&&<g fill="none" stroke="#ff5b56" strokeWidth="3">
            <rect x={base[0]-base[2]/2} y={base[1]-base[3]/2} width={base[2]} height={base[3]} strokeDasharray="5 3" transform={'rotate('+base[4]+' '+base[0]+' '+base[1]+')'}/>
            <line x1={base[0]} y1={base[1]} x2={x} y2={y}/>
          </g>}
          <g transform={'translate('+x+' '+y+') rotate('+a+')'} fill="none" stroke={color} strokeWidth="3">
            <rect x={-w/2} y={-h/2} width={w} height={h}/><line x1={0} y1={0} x2={w/2+9} y2={0} stroke="#153653"/>
          </g>
          <rect x={x-16} y={y-12} width="32" height="24" rx="5" fill="#11283c"/>
          <text x={x} y={y+6} fontSize="17" fontWeight="700" textAnchor="middle" fill={color}>T{i+1}</text>
        </g>
      })}
    </svg>
    <div style={{display:'flex',gap:9,alignItems:'center',fontSize:13,margin:'9px 0',flexWrap:'wrap'}}>
      <strong>기준 대비 변화</strong>
      <span>{new Date(ref.ts).toLocaleString('ko-KR',{hour12:false})}</span>
      <button type="button" style={button} disabled={sample.tables.includes(null)} onClick={save}>현재 배치를 기준으로</button>
      {ref.ts!==initial.ts&&<button type="button" style={button} onClick={()=>{localStorage.removeItem(key);setRef(initial)}}>초기 기준 복원</button>}
    </div>
    <div style={{display:'grid',gridTemplateColumns:'repeat(3,minmax(0,1fr))',gap:6}}>
      {sample.tables.map((box,i)=>{
        const d=box && change(box,ref.tables[i])
        const state=!d?'보류':d.moved&&d.rotated?'이동 + 회전':d.moved?'이동':d.rotated?'회전':'유지'
        return <div key={i} style={{padding:'7px 9px',background:'var(--bg)',borderRadius:7,fontSize:13,lineHeight:1.55}}>
          <b>T{i+1}</b> <strong style={{color:state==='유지'?'#67e3ae':'#f4cc81'}}>{state}</strong>
          {d&&box?<><div>{d.distance.toFixed(1)} px · {signed(d.angle)}°</div>
            <div style={{color:'var(--muted)'}}>x {signed(d.dx)} · y {signed(d.dy)} · 축 {signed(box[4])}°</div></>:<div>위치 확인 불가</div>}
        </div>
      })}
    </div>
    <p style={{fontSize:12,color:'var(--muted)',marginBottom:0}}>640×360 · 오른쪽 / 아래 / 시계 방향 + · 6 px 또는 6°부터 표시<br/>
      정사각형 축 기준 ±45° · {sample.mode==='recheck'?'장면 재확인':sample.mode==='unaligned'?'기준점 부족':sample.mode==='full'?'전체 탐색':sample.mode==='local'?'부분 탐색':'변화 검사'} {sample.ms.toFixed(1)} ms · 두 영상 수신 및 판정 {sample.pair_ms?.toFixed(1)} ms</p>
  </>
}

import { Equipment73 } from './Equipment73'
import { TablePose } from './TablePose'
import { useEffect, useState } from 'react'

type Status = {
  devices: {kind: string, name: string, state: string, error: string, age: number}[]
  cameras: string[]
  streams?: Record<string, {live:boolean, width:number, height:number, last_at:number|null, seats:number|null}>
  tables: {table_id: number, occupied_seats: number, seats: number}[]
  lab: string
  control: boolean
  monitoring?: boolean
}

const card = { background: 'var(--panel)', padding: '4px 24px 12px', borderRadius: 12 }
const link = { color: '#8ab8ff', marginRight: 24 }

export function Hardware() {
  const [status, setStatus] = useState<Status | null>()
  useEffect(() => {
    let active = true
    let timer: number
    async function poll() {
      try {
        const res = await fetch('http://127.0.0.1:8181/status', {signal: AbortSignal.timeout(1500)})
        if (!res.ok) throw Error()
        const value = await res.json()
        if (active) setStatus(value)
      } catch {
        if (active) setStatus(null)
      }
      if (active) timer = window.setTimeout(poll, 1000)
    }
    void poll()
    return () => { active = false; clearTimeout(timer) }
  }, [])

  if (!status) return <p style={{margin: 32}} role="status">{status === null ? '장비 상태 서비스에 연결할 수 없습니다.' : '장비 조회 중…'}</p>
  const lab = 'http://127.0.0.1:5174'
  return <main style={{padding:'16px 32px', overflow:'auto', fontSize:15}}>
    <h1 style={{fontSize:24}}>실장비 수신 현황</h1>
    <Equipment73 detail />
    <p style={{color:'var(--muted)'}}>최근 3초 동안 받은 ROS 2 상태만 표시합니다. 시뮬레이션 주문과 제어 명령은 이 화면으로 전달되지 않습니다.</p>
    <div style={{display:'grid', gridTemplateColumns:'1fr 1fr', gap:12, marginTop:14}}>
      {['robot', 'arm'].map(kind => {
        const items = status.devices.filter(d => d.kind === kind)
        return <section key={kind} style={card}>
          <h2>{kind === 'robot' ? '이동 로봇' : '로봇팔'} · {items.length}대</h2>
          {items.length === 0 && <p style={{color:'#f4cc81'}}>상태 메시지 미수신</p>}
          {items.map(d => <p key={d.name}><b>{d.name}</b> · {d.state} {d.error} · {d.age}초 전</p>)}
        </section>
      })}
      {(['C920', 'LKZC'] as const).map(id => {
        const stream = status.streams?.[id]
        const time = stream?.last_at
        const live = stream?.live && time && Math.abs(Date.now()/1000-time)<3
        const seat = id === 'C920'
        return <section key={id} style={card}>
          <div style={{display:'flex',alignItems:'center',justifyContent:'space-between'}}>
            <h2 style={{fontSize:19}}>{seat ? '좌석 점유' : '천장 위치'} · {id}</h2>
            <strong style={{color:live?'#67e3ae':'#f4cc81'}}>{live?'영상 수신 중':'영상 미수신'}</strong>
          </div>
          {!seat && live && time ? <TablePose time={time}/> : <div style={{height:222,background:'#0b0e14',borderRadius:8,display:'grid',placeItems:'center'}}>
            {live ? <img alt={id+' 실시간 미리보기'} src={lab+'/preview/'+id+'?t='+time}
              style={{height:222,width:'100%',objectFit:'contain'}} />
              : <span>{status.cameras.some(name=>name.includes(id))?'USB 연결됨 · 프레임 대기 중':'USB 연결 확인 필요'}</span>}
          </div>}
          <p style={{fontSize:14,color:'var(--muted)'}}>
            {stream && time ? stream.width+' × '+stream.height+' · 마지막 수신 '+new Date(time*1000).toLocaleTimeString('ko-KR',{hour12:false}) : '수신 시각 없음'}
          </p>
          {seat ? <>
            {status.lab==='OK' && <>
              <a style={link} href={lab+'/live'} target="_blank" rel="noreferrer">좌석별 판정 ↗</a>
              <a style={link} href={lab+'/camera/C920/live?slot=A'} target="_blank" rel="noreferrer">영역 설정 ↗</a>
              <a style={link} href={lab+'/setup/lab'} target="_blank" rel="noreferrer">Lab 보정 ↗</a>
            </>}
            <span>{!live ? '점유 판정 불가' : !stream?.seats ? '좌석 미설정' : '실제 카메라 · '+stream.seats+'석 등록'}</span>
            <div style={{display:'grid',gridTemplateColumns:'repeat(6,1fr)',gap:6,marginTop:12}}>
              {[2,2,4,4,2,2].map((capacity,index)=>{
                const number=index+1
                const table=status.tables.find(t=>t.table_id===number)
                const ready=live && status.lab==='OK' && table && table.seats===capacity
                return <span key={number} style={{background:'var(--bg)',padding:'8px 0',borderRadius:6,textAlign:'center',color:ready?'#ccd9e8':'#f4cc81'}}>
                  T{number} <b>{ready ? table.occupied_seats+'/'+capacity : '보류'}</b>
                </span>
              })}
            </div>
          </> : null}
        </section>
      })}
      <section style={{...card, gridColumn:'1 / -1'}}>
        <h2>실물 관제 · ROS 73</h2>
        {status.control ? <a style={link} href="http://127.0.0.1:8180/admin" target="_blank" rel="noreferrer">실장비 제어 화면 열기 ↗</a>
          : status.monitoring
            ? <a style={link} href="http://127.0.0.1:8180/admin" target="_blank" rel="noreferrer">실물 관제 열기 · 조회 전용 ↗</a>
            : <p>실물 관제 데이터 수신 대기 중</p>}
      </section>
    </div>
  </main>
}

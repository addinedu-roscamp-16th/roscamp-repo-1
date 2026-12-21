from pathlib import Path
d=Path('src/admin')
p=d/'AdminApp.tsx'
s=p.read_text().replace("  const { connected, now, ov } = useAdmin()", "  const { connected, now, ov, run, busy } = useAdmin()\n  const live = getDataMode() === 'server'\n  const globalOp = (kind: 'GO_HOME'|'E_STOP'|'RESUME') => ({kind, target_id: 'ALL'})")
s=s.replace('          <Header />','          <Header />').replace('              <Route path="alarms"', '''              {getDataMode() === 'server' && <Route path="ros" element={<RosPanel />} />}
              {getDataMode() === 'server' && <Route path="settings" element={<RosPanel settings />} />}
              <Route path="alarms"''')
s=s.replace('function Header() {','''function RosPanel({settings = false}: {settings?:boolean}) {
  const {connected, ov} = useAdmin()
  if (!connected || !ov.ros_connected) return <p role="status">ROS 2 연결을 기다리고 있습니다.</p>
  return <iframe key={settings ? 'settings' : 'monitor'} title={settings ? 'ROS 설정' : 'ROS 상세 관제'}
    style={{width:'100%', flex:1, border:0}} src={`http://127.0.0.1:8080/admin#${settings ? 'settings' : 'monitor'}`} />
}

function Header() {''')
s=s.replace('      </nav>', '''        {live && <NavLink to="/admin/ros" className={nav}>ROS 상세</NavLink>}
        {live && <NavLink to="/admin/settings" className={nav}>설정</NavLink>}
      </nav>''')
s=s.replace('        {!tables && (','''        {live && <>
          <span style={{color:'#f4cc81'}}>시뮬레이션</span>
          {(['GO_HOME',ov.all_stopped ? 'RESUME' : 'E_STOP'] as const).map(kind=>{
            const op=globalOp(kind)
            const label=kind==='GO_HOME'?'전체 홈 복귀':kind==='RESUME'?'전체 재개':'전체 비상 정지'
            return <button key={kind} disabled={!ros||busy(op)} className={kind==='E_STOP'?s.dangerBtn:s.outBtn}
              style={{width:'auto',margin:0,padding:'5px 10px'}} onClick={()=>{
                if(window.confirm('시뮬레이션에서 '+label+' 명령을 보낼까요?')) void run(op,label+' 요청이 처리됐습니다')
              }}>{label}</button>
          })}
        </>}
        {!tables && (''').replace('<span className={s.user}>admin</span>',"{!live && <span className={s.user}>admin</span>}")
p.write_text(s)
p=d/'TablesOrders.tsx';s=p.read_text().replace('상태 변경 시 중복 배정 여부를 먼저 검사합니다',"""점유 관측 · {ov.tables.filter(t => (t.occupancy?.occupied ?? 0)>0).length}개 테이블""")
s=s.replace('          {chip}',"          {t.ros_state === 'CLOSED' ? '사용 중지' : chip}").replace('        <span className={s.muted}>{line2}</span>',"""        <span className={s.muted}>{line2}</span>
        {t.ros_state && <span style={{color:t.occupancy?.occupied ? C.green : C.muted}}>
          {t.occupancy ? `점유 ${t.occupancy.occupied}명 · ${t.occupancy.age.toFixed(1)}초 전` : '점유 정보 없음'}
          {t.seat_wait && ' · 착석 확인 중'}</span>}""")
s=s.replace('      {cleaning ? (',"""      {t.ros_state ? (
        <button className={s.outBtn} disabled={offline || !ov.ros_connected || t.status==='ASSIGNED' || busy(set('AVAILABLE')) || busy(set('CLEANING'))}
          onClick={()=>{
            const action=cleaning ? '사용 재개' : v ? '이용 종료' : '사용 중지'
            if(window.confirm(t.table_id+'번 테이블 '+action+' 요청을 보낼까요?'))
              void run(set(cleaning?'AVAILABLE':'CLEANING'), t.table_id+'번 '+action+' 요청이 처리됐습니다')
          }}>
          {cleaning ? (t.ros_state==='CLOSED'?'사용 재개':'정리 완료') : v ? '이용 종료' : '사용 중지'}
        </button>
      ) : cleaning ? (""")
s=s.replace("  const first = waiting[0]","  const first = waiting[0]\n  const count = ov.slots ? Object.values(ov.slots).reduce((a,b)=>a+b,0) : waiting.length").replace("toneStyle(waiting.length ?", "toneStyle(count ?").replace("waiting.length ? `음식 대기 ${waiting.length}`","count ? `음식 대기 ${count}`")
s=s.replace('최근 30분 동안 끝난 주문이 없어요','완료된 주문이 없어요').replace('<div>{itemsText(selected)}</div>',"""<div>{itemsText(selected)}</div>
              {selected.ros_order_id && <div>ROS 주문 #{selected.ros_order_id}</div>}""").replace('                {hhmm(o.created_at)}',"""                {o.amount != null && o.amount.toLocaleString('ko-KR')+'원 · '}
                {new Date(o.created_at).toLocaleDateString('ko-KR',{month:'numeric',day:'numeric'})} {hhmm(o.created_at)}""")
s=s.replace('c ? `${c.step}/${c.steps} ${armStateText(a.state)} (남은 ${mmss(c.remaining_sec)})`', 'c ? c.phase || `${c.step}/${c.steps} ${armStateText(a.state)} (남은 ${mmss(c.remaining_sec)})`')
p.write_text(s)
p=d/'labels.ts';s=p.read_text().replace("  IDLE: ['대기', 'gray'],","  MOVING: ['이동', 'blue'],\n  COLLECTING: ['회수', 'amber'],\n  IDLE: ['대기', 'gray'],").replace("return '충전대 대기'","return '대기 중'").replace("  const o = ov.orders.find((x) => x.order_id === task.order_id)", """  if (task.task_type === 'COLLECT') return task.table_id + '번 식기 회수'
  if (task.task_type === 'MOVE') return '이동 중'
  const o = ov.orders.find((x) => x.order_id === task.order_id)""",1)
s=s.replace("  if (entity === 'ORDER') return orderText({ status: st } as AdminOrder)", "  if (entity === 'ORDER') return orderText({ status: st } as AdminOrder) ?? st")
p.write_text(s)
p=d/'Monitoring.tsx';s=p.read_text().replace('        ? `${c.step}/','        ? c.phase || `${c.step}/').replace('c ? mmss(c.remaining_sec)', 'c && c.remaining_sec >= 0 ? mmss(c.remaining_sec)').replace("t.task_type === 'GUIDE' ? '안내' : '서빙'", "t.task_type === 'GUIDE' ? '안내' : t.task_type === 'COLLECT' ? '회수' : t.task_type === 'MOVE' ? '이동' : '서빙'").replace('Number(a.task_id) - Number(b.task_id)','a.task_id.localeCompare(b.task_id)').replace("t.state === 'RECOVERY_WAIT').length","['RECOVERY_WAIT','ON_HOLD'].includes(t.state)).length")
s=s.replace("r.state === 'ARRIVED' || busy(req('REASSIGN'))","task.state !== 'ON_HOLD' || busy(req('REASSIGN'))")
p.write_text(s)

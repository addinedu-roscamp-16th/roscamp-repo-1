import { useCallback, useEffect, useRef, useState } from 'react'
import { useAdmin } from './context'
import s from './admin.module.css'

type Snapshot = {
  source: 'REAL' | 'SIM'
  run_id: string
  observed_at: number
  stopped: boolean
  kept: string[]
}

const path = '/api/admin/fleet-stop'
const stopText = '모든 AMR 과 조리 팔을 비상 정지할까요? 진행 중인 임무와 조리는 보류됩니다.'
const resumeText = '전체 비상 정지로 세운 로봇을 풀고 그때 보류된 로봇 임무를 재개할까요? 그 전에 따로 정지·보류된 것은 그대로 둡니다. 조리는 자동으로 재개하지 않습니다(팔 자세·주걱·접시 확인 뒤 조리 임무를 재시도).'

export function FleetStop() {
  const { notify } = useAdmin()
  const [state, setState] = useState<Snapshot | null>(null)
  const [pending, setPending] = useState(false)
  const busy = useRef(false)
  const generation = useRef(0)
  const refresh = useCallback(async () => {
    const id = ++generation.current
    try {
      const res = await fetch(path, { cache: 'no-store', signal: AbortSignal.timeout(2600) })
      if (!res.ok) throw new Error()
      const data: Snapshot = await res.json()
      if (!data.run_id || !['REAL', 'SIM'].includes(data.source) || typeof data.stopped !== 'boolean'
          || !Array.isArray(data.kept) || !Number.isFinite(data.observed_at)) throw new Error()
      if (id === generation.current) setState(data)
      return data
    } catch {
      if (id === generation.current) setState(null)
      return null
    }
  }, [])

  useEffect(() => {
    let active = true
    let timer: ReturnType<typeof setTimeout>
    async function tick() {
      if (!busy.current) await refresh()
      if (active) timer = setTimeout(tick, 800)
    }
    void tick()
    return () => { active = false; clearTimeout(timer); generation.current++ }
  }, [refresh])

  async function send(command: 'ESTOP' | 'RESUME') {
    if (!state || busy.current) return
    const stop = command === 'ESTOP'
    const label = state.source === 'REAL' ? '실물' : '시뮬레이션'
    const kept = !stop && state.kept.length ? '\n재개 뒤 유지: ' + state.kept.join(', ') : ''
    if (!window.confirm('[' + label + '] ' + (stop ? stopText : resumeText) + kept)) return
    busy.current = true
    generation.current++
    setPending(true)
    try {
      const { run_id, source, observed_at } = state
      const post = (token?: string) => fetch(path, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json', ...(token ? { 'X-Admin-Token': token } : {}) },
        body: JSON.stringify({ command, run_id, source, observed_at }),
        signal: AbortSignal.timeout(8500),
      })
      let res = await post()
      let result = await res.json()
      if (res.status === 403 && result.detail?.need_token) {
        const token = window.prompt('관리자 토큰을 입력하세요')
        if (!token) return
        res = await post(token)
        result = await res.json()
      }
      if (!res.ok || result.ok !== true) {
        notify(result.detail?.message || (typeof result.detail === 'string' && result.detail) || 'FMS 명령 거절', 'error')
        return
      }
      for (let i = 0; i < 6; i++) {
        const next = await refresh()
        if (!next || next.run_id !== run_id || next.source !== source) break
        if (next.observed_at > observed_at && next.stopped === stop) {
          notify(stop ? 'FMS 전체 정지 상태 확인' : 'FMS 전체 정지 해제 확인 · 조리는 별도 재시도')
          return
        }
        await new Promise(resolve => setTimeout(resolve, 300))
      }
      notify('명령 접수 후 FMS 상태 변경을 확인하지 못했습니다.', 'error')
    } catch {
      notify('명령 결과 미확인 · FMS에서 상태를 확인하세요.', 'error')
    } finally {
      busy.current = false
      setPending(false)
      void refresh()
    }
  }

  return <div className={s.fleetControls} aria-label="전체 로봇 제어" role="group">
    <span>{state ? state.source === 'REAL' ? '실물' : '시뮬레이션' : 'FMS 수신 없음'}</span>
    <button className={s.stopAll} disabled={!state || pending} onClick={() => send('ESTOP')}>
      {state?.stopped ? '전체 비상 정지 중' : '전체 비상 정지'}
    </button>
    {state?.stopped && <button className={s.resumeAll} disabled={pending} onClick={() => send('RESUME')}>전체 재개</button>}
    {state?.stopped && state.kept.length > 0 &&
      <span className={s.kept} title={state.kept.join(', ')}>재개 뒤 유지: {state.kept.join(', ')}</span>}
  </div>
}

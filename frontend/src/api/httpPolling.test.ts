import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest'
import { createHttpAdminApi } from './adminHttp'
import { createHttpApi } from './httpApi'

const json = (body: unknown, status = 200) => new Response(JSON.stringify(body), { status })

describe('v0.3 HTTP 상태 갱신', () => {
  beforeEach(() => vi.useFakeTimers())
  afterEach(() => {
    vi.useRealTimers()
    vi.unstubAllGlobals()
  })

  it('방문이 사라지면 화면에 알리고 조회를 중지한다', async () => {
    const fetch = vi.fn().mockResolvedValueOnce(json({ visit_id: 'v1', version: 1, status: 'ASSIGNED' }))
      .mockResolvedValueOnce(json({}, 404))
    vi.stubGlobal('fetch', fetch)
    const onEvent = vi.fn()
    const onMissing = vi.fn()
    createHttpApi().subscribe([{ visit_id: 'v1' }], onEvent, onMissing)

    await vi.advanceTimersByTimeAsync(0)
    expect(onEvent).toHaveBeenCalledTimes(1)
    expect(fetch.mock.calls[0][0]).toBe('/api/visits/v1/status')
    await vi.advanceTimersByTimeAsync(1999)
    expect(fetch).toHaveBeenCalledTimes(1)
    await vi.advanceTimersByTimeAsync(1)
    expect(onMissing).toHaveBeenCalledWith('v1')
    await vi.advanceTimersByTimeAsync(4000)
    expect(fetch).toHaveBeenCalledTimes(2)
  })

  it('테이블 스냅샷이 바뀌면 전달하고 화면을 닫으면 조회를 중지한다', async () => {
    const fetch = vi.fn().mockResolvedValueOnce(json([{ table_id: 3, visit_id: null }]))
      .mockResolvedValueOnce(json([{ table_id: 3, visit_id: 'v1' }]))
    vi.stubGlobal('fetch', fetch)
    const onEvent = vi.fn()
    const stop = createHttpApi().subscribe([{ table_id: 3 }], onEvent)
    await vi.advanceTimersByTimeAsync(2000)
    expect(fetch.mock.calls.map(([path]) => path)).toEqual(['/api/tables', '/api/tables'])
    expect(onEvent).toHaveBeenLastCalledWith(expect.objectContaining({ data: { table_id: 3, visit_id: 'v1' } }))
    stop()
    await vi.advanceTimersByTimeAsync(4000)
    expect(fetch).toHaveBeenCalledTimes(2)
  })

  it('관리자 조회에 실패하면 마지막 데이터를 유지하고 다음 조회에서 복구한다', async () => {
    const fetch = vi.fn().mockResolvedValueOnce(json({ version: 1 }))
      .mockRejectedValueOnce(new TypeError('offline'))
      .mockResolvedValueOnce(json({ version: 2 }))
    vi.stubGlobal('fetch', fetch)
    const onData = vi.fn()
    const onConnection = vi.fn()
    const stop = createHttpAdminApi().subscribeOverview(onData, onConnection)
    await vi.advanceTimersByTimeAsync(2000)
    expect(onData.mock.calls).toEqual([[{ version: 1 }]])
    expect(onConnection).toHaveBeenLastCalledWith(false)
    await vi.advanceTimersByTimeAsync(2000)
    expect(onData).toHaveBeenLastCalledWith({ version: 2 })
    expect(onConnection).toHaveBeenLastCalledWith(true)
    stop()
  })
})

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

// [수정 2026-12-11] 작업 지시 45 B-17: 오류 본문의 message 를 ApiError 에 담음
describe('HTTP 오류 이유 문구', () => {
  afterEach(() => vi.unstubAllGlobals())

  it('error.message 가 있으면 serverMessage 로, 없으면 null', async () => {
    const fetch = vi.fn()
      .mockResolvedValueOnce(json({ error: { code: 'VISIT_NOT_ALLOWED', message: '자리에 앉으신 것이 확인된 뒤 주문할 수 있습니다.' } }, 409))
      .mockResolvedValueOnce(json({ error: { code: 'VISIT_NOT_ALLOWED' } }, 409))
    vi.stubGlobal('fetch', fetch)
    const api = createHttpApi()
    const req = { visit_id: '1', table_id: 1, items: [{ menu_id: 2, qty: 1 }], request_key: 'k' }
    await expect(api.createOrder(req)).rejects.toMatchObject({
      code: 'VISIT_NOT_ALLOWED', status: 409, serverMessage: '자리에 앉으신 것이 확인된 뒤 주문할 수 있습니다.',
    })
    await expect(api.createOrder(req)).rejects.toMatchObject({ code: 'VISIT_NOT_ALLOWED', serverMessage: null })
  })
})

// [수정 2026-12-11] 작업 지시 46(T-106): GET /menu 의 image_url 을 그대로 넘김
describe('HTTP 메뉴', () => {
  afterEach(() => vi.unstubAllGlobals())

  it('image_url 을 그대로 전달한다', async () => {
    const menu = [
      { menu_id: 1, name: '치킨', is_available: true, price: null, image_url: '/menu/chicken.webp' },
      { menu_id: 2, name: '볶음밥', is_available: true, price: null, image_url: '/menu/fried-rice.webp' },
    ]
    const fetch = vi.fn().mockResolvedValueOnce(json(menu))
    vi.stubGlobal('fetch', fetch)
    await expect(createHttpApi().getMenu(3)).resolves.toEqual(menu)
    expect(fetch.mock.calls[0][0]).toBe('/api/menu?table_id=3')
  })
})

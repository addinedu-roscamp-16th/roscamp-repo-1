import type {
  AdminApi,
  AdminOverview,
  EventLogRow,
  OperationAccepted,
  OperationStatus,
  ReplayFrame,
} from './adminContract'
import { ApiError, type ApiErrorCode } from './contract'
import { poll } from './poll'

/**
 * 관리자 화면 ↔ 실제 Web Service. VITE_API_MODE=http 일 때 씁니다.
 * WEB-07/08/09 는 I/F 목록 경로 그대로, 이력·Replay 는 [제안] 경로입니다.
 */
export function createHttpAdminApi(base = '/api'): AdminApi {
  async function call<T>(method: string, path: string, body?: unknown, signal?: AbortSignal): Promise<T> {
    let res: Response
    try {
      res = await fetch(base + path, {
        method,
        signal,
        headers: body === undefined ? undefined : { 'Content-Type': 'application/json' },
        body: body === undefined ? undefined : JSON.stringify(body),
      })
    } catch {
      throw new ApiError('NETWORK')
    }
    if (!res.ok) {
      let code: ApiErrorCode = 'UNKNOWN'
      try {
        const j = (await res.json()) as { error?: { code?: string } }
        if (j.error?.code) code = j.error.code as ApiErrorCode
      } catch {
        /* 본문 없음 */
      }
      throw new ApiError(code, res.status)
    }
    return (await res.json()) as T
  }
  const range = (q: { from: string; to: string }) =>
    `from=${encodeURIComponent(q.from)}&to=${encodeURIComponent(q.to)}`

  return {
    getOverview: () => call<AdminOverview>('GET', '/admin/overview'),
    requestOperation: (req) => call<OperationAccepted>('POST', '/admin/operations', req),
    getOperation: (id) => call<OperationStatus>('GET', `/admin/operations/${encodeURIComponent(id)}`),
    getEvents: (q) => call<EventLogRow[]>('GET', `/admin/events?${range(q)}`),
    getReplay: (q) => call<ReplayFrame[]>('GET', `/admin/replay?${range(q)}`),

    subscribeOverview(onData, onConnection) {
      return poll(async (active, signal) => {
        try {
          const overview = await call<AdminOverview>('GET', '/admin/overview', undefined, signal)
          if (!active()) return
          onData(overview)
          onConnection?.(true)
        } catch {
          if (active()) onConnection?.(false)
        }
      })
    },
  }
}

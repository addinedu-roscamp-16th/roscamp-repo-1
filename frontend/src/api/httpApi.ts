import {
  ApiError,
  type ApiErrorCode,
  type CreateOrderResponse,
  type CreateVisitResponse,
  type DiningTable,
  type EndVisitResponse,
  type FrybotApi,
  type MenuItem,
  type ServerEvent,
  type Topic,
  type VisitSnapshot,
} from './contract'
import { poll } from './poll'

/**
 * 실제 Web Service(FastAPI) 연결. VITE_API_MODE=http 일 때 씁니다.
 * 경로는 I/F 목록 그대로이고, 개발 서버가 /api 를 백엔드로 넘깁니다(vite.config.ts).
 */
export function createHttpApi(base = '/api'): FrybotApi {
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
      // [수정 2026-12-11] 작업 지시 45 B-17: 서버의 이유 문구(error.message)도 받음
      let message: string | null = null
      try {
        const j = (await res.json()) as { error?: { code?: string; message?: string } }
        if (j.error?.code) code = j.error.code as ApiErrorCode
        if (typeof j.error?.message === 'string' && j.error.message) message = j.error.message
      } catch {
        /* 본문 없음 */
      }
      throw new ApiError(code, res.status, message)
    }
    return res.status === 204 ? (undefined as T) : ((await res.json()) as T)
  }

  return {
    createVisit: (req) => call<CreateVisitResponse>('POST', '/visits', req),
    getVisit: (id) => call<VisitSnapshot>('GET', `/visits/${encodeURIComponent(id)}/status`),
    getMenu: (tableId) => call<MenuItem[]>('GET', tableId == null ? '/menu' : `/menu?table_id=${tableId}`),
    createOrder: (req) => call<CreateOrderResponse>('POST', '/orders', req),
    endVisit: (id, request_key) =>
      call<EndVisitResponse>('POST', `/visits/${encodeURIComponent(id)}/end`, { request_key }),
    getTables: (signal) => call<DiningTable[]>('GET', '/tables', undefined, signal),
    callStaff: (source, table_id) => call<void>('POST', '/staff-calls', { source, table_id: table_id ?? null }),

    subscribe(topics: Topic[], onEvent: (e: ServerEvent) => void, onVisitMissing?: (visitId: string) => void) {
      const finished = new Set<string>()
      const versions = new Map<string, number>()
      const hasTables = topics.some((topic) => 'table_id' in topic)
      const stop = poll(async (active, signal) => {
        const tables = hasTables ? call<DiningTable[]>('GET', '/tables', undefined, signal) : null
        await Promise.allSettled(topics.map(async (topic) => {
          if ('table_id' in topic) {
            const table = (await tables)?.find((row) => row.table_id === topic.table_id)
            if (active() && table) onEvent({ type: 'table', version: 0, data: table })
            return
          }
          const id = topic.visit_id
          if (finished.has(id)) return
          try {
            const visit = await call<VisitSnapshot>('GET', `/visits/${encodeURIComponent(id)}/status`, undefined, signal)
            if (!active()) return
            if (visit.status === 'END_OF_USE') finished.add(id)
            if (visit.version > (versions.get(id) ?? -1)) {
              versions.set(id, visit.version)
              onEvent({ type: 'visit', version: visit.version, data: visit })
            }
          } catch (error) {
            if (active() && error instanceof ApiError && error.status === 404) {
              finished.add(id)
              onVisitMissing?.(id)
            }
          }
        }))
        if (active() && !hasTables && topics.every((topic) => 'visit_id' in topic && finished.has(topic.visit_id))) stop()
      })
      return stop
    },
  }
}

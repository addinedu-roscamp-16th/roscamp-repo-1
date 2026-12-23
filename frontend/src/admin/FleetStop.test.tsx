import { fireEvent, render, screen, waitFor } from '@testing-library/react'
import { afterEach, expect, it, vi } from 'vitest'
import { FleetStop } from './FleetStop'

const notify = vi.fn()
vi.mock('./context', () => ({ useAdmin: () => ({ notify }) }))
const state = { run_id: 'run_test', source: 'SIM', observed_at: 100, stopped: true, kept: ['pinky2'] }
const response = (data: unknown, status = 200) => new Response(JSON.stringify(data), { status })

afterEach(() => {
  vi.unstubAllGlobals()
  vi.restoreAllMocks()
  notify.mockReset()
})

it('수신 실패 시 재개를 숨기고 정지 확인을 표시하지 않는다', async () => {
  vi.stubGlobal('fetch', vi.fn().mockRejectedValue(new Error('offline')))
  render(<FleetStop />)
  expect(await screen.findByText('FMS 수신 없음')).toBeVisible()
  expect(screen.getByRole('button', { name: '전체 비상 정지' })).toBeDisabled()
  expect(screen.queryByText('전체 재개')).toBeNull()
})

it('유지 목록을 표시하고 재개 거절 시 정지 상태를 유지한다', async () => {
  const fetch = vi.fn(async (_: string, req: RequestInit) =>
    req.method === 'POST' ? response({ detail: '거절됨' }, 409) : response(state))
  vi.stubGlobal('fetch', fetch)
  vi.spyOn(window, 'confirm').mockReturnValue(true)
  render(<FleetStop />)
  expect(await screen.findByText('재개 뒤 유지: pinky2')).toBeVisible()
  fireEvent.click(screen.getByText('전체 재개'))
  await waitFor(() => expect(notify).toHaveBeenCalledWith('거절됨', 'error'))
  expect(screen.getByText('전체 비상 정지 중')).toBeVisible()
  expect(fetch.mock.calls.filter(([, req]) => req.method === 'POST')).toHaveLength(1)
})

it('전송 중 중복 입력을 막고 새 상태에서만 정지를 확인한다', async () => {
  let stopped = false
  const fetch = vi.fn(async (_: string, req: RequestInit) => {
    if (req.method === 'POST') {
      stopped = true
      return response({ ok: true })
    }
    return response({ ...state, stopped, observed_at: stopped ? 101 : 100 })
  })
  vi.stubGlobal('fetch', fetch)
  vi.spyOn(window, 'confirm').mockReturnValue(true)
  render(<FleetStop />)
  const button = await screen.findByText('전체 비상 정지')
  await waitFor(() => expect(button).toBeEnabled())
  fireEvent.click(button)
  fireEvent.click(button)
  expect(await screen.findByText('전체 재개')).toBeVisible()
  expect(fetch.mock.calls.filter(([, req]) => req.method === 'POST')).toHaveLength(1)
  expect(notify).toHaveBeenCalledWith('FMS 전체 정지 상태 확인')
})

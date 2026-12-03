import { act, render, screen, within } from '@testing-library/react'
import { afterEach, describe, expect, it, vi } from 'vitest'
import { ApiCheck } from './ApiCheck'

const json = (status: number, body: unknown) => Promise.resolve(new Response(JSON.stringify(body), { status }))

describe('백엔드 연결 점검', () => {
  afterEach(() => vi.unstubAllGlobals())

  it('있는 것은 됨, 없는 것은 아직 없음, 칸이 빠지면 모양 다름', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn((url: string) => {
        if (url === '/api/health') return json(200, { ok: true, ros_connected: true })
        if (url === '/api/menu') return json(200, [{ menu_id: 1, name: '치킨', is_available: true }]) // price 빠짐
        if (url === '/api/tables') return json(200, [])
        return json(404, {})
      }),
    )
    render(<ApiCheck />)
    const step = (name: string) => screen.getByRole('listitem', { name })
    expect(await within(step('1단계 서버 켜짐')).findByText('됨 · 모양 맞음')).toBeInTheDocument()
    expect(await within(step('2단계 메뉴')).findByText(/MenuItem 와 다름: \[0\]\.price 칸이 빠졌어요/)).toBeInTheDocument()
    expect(await within(step('3단계 테이블 목록')).findByText('됨 · 테이블 0개 · 모양 맞음')).toBeInTheDocument()
    expect(await within(step('9단계 관리자 현황')).findByText('아직 없음')).toBeInTheDocument()
    // 접수는 로봇이 움직일 수 있어 자동으로 보내지 않음
    expect(within(step('4단계 입구 접수')).getByText('화면에서 확인')).toBeInTheDocument()
    expect(within(step('4단계 입구 접수')).getByRole('link', { name: '목업에서 보기' })).toHaveAttribute('href', '/mock/kiosk')
  })

  it('5초마다 진단을 갱신하고 연결 실패와 복구를 표시한다', async () => {
    vi.useFakeTimers()
    let available = true
    const fetchHealth = vi.fn(() => available
      ? json(200, { ok: true, schema_version: 1 })
      : Promise.reject(new TypeError('offline')))
    vi.stubGlobal('fetch', vi.fn((url: string) => url === '/api/health' ? fetchHealth() : json(404, {})))
    const view = render(<ApiCheck />)
    try {
      await act(() => vi.advanceTimersByTimeAsync(0))
      const health = within(screen.getByRole('listitem', { name: '1단계 서버 켜짐' }))
      expect(health.getByText('됨 · 모양 맞음')).toBeInTheDocument()
      available = false
      await act(() => vi.advanceTimersByTimeAsync(4999))
      expect(fetchHealth).toHaveBeenCalledTimes(1)
      await act(() => vi.advanceTimersByTimeAsync(1))
      expect(health.getByText('서버 꺼짐')).toBeInTheDocument()
      available = true
      await act(() => vi.advanceTimersByTimeAsync(5000))
      expect(health.getByText('됨 · 모양 맞음')).toBeInTheDocument()
    } finally {
      view.unmount()
      vi.useRealTimers()
    }
  })

  it('서버가 꺼져 있으면 서버 꺼짐', async () => {
    vi.stubGlobal('fetch', vi.fn(() => Promise.reject(new TypeError('fail'))))
    render(<ApiCheck />)
    expect(await within(screen.getByRole('listitem', { name: '1단계 서버 켜짐' })).findByText('서버 꺼짐')).toBeInTheDocument()
  })
})

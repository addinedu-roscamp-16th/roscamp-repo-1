/** 조회가 끝난 뒤 다음 조회를 예약해 요청이 겹치지 않게 합니다. */
export function poll(read: (active: () => boolean, signal: AbortSignal) => Promise<void>, interval = 2000) {
  const controller = new AbortController()
  const active = () => !controller.signal.aborted
  let timer: ReturnType<typeof setTimeout>
  const tick = async () => {
    try {
      await read(active, controller.signal)
    } finally {
      if (active()) timer = setTimeout(() => void tick(), interval)
    }
  }
  void tick()
  return () => {
    controller.abort()
    clearTimeout(timer)
  }
}

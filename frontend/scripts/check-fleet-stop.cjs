// Only use with an isolated SIM FMS. Never post to a hardware session.
const { chromium } = require('playwright-core')
const assert = require('node:assert/strict')
const base = 'http://127.0.0.1:15177'
const path = '/api/admin/fleet-stop'
async function check() {
  const initial = await (await fetch(base + path)).json()
  assert.equal(initial.source, 'SIM')
  assert.equal(initial.stopped, false)
  const browser = await chromium.launch({ executablePath: '/usr/bin/google-chrome', headless: true })
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 } })
    page.setDefaultTimeout(9000)
    const commands = []
    await page.route('**/*', route => {
      const req = route.request()
      if (req.method() === 'POST') {
        const body = req.postDataJSON()
        if (req.url() !== base + path || body.source !== 'SIM' || body.run_id !== initial.run_id)
          return route.abort()
        commands.push(body.command)
      }
      return route.continue()
    })
    const button = name => page.getByRole('button', {name, exact:true})
    await page.goto(base + '/admin')
    await page.getByRole('group', {name:'전체 로봇 제어'}).getByText('시뮬레이션').waitFor()
    assert.equal(await button('전체 재개').count(), 0)
    page.once('dialog', d => d.dismiss())
    await button('전체 비상 정지').click()
    assert.deepEqual(commands, [])
    page.once('dialog', d => d.accept())
    await button('전체 비상 정지').click()
    await button('전체 재개').waitFor()
    assert.equal((await (await fetch(base + path)).json()).stopped, true)
    await page.reload()
    await button('전체 재개').waitFor()
    page.once('dialog', d => d.dismiss())
    await button('전체 재개').click()
    assert.deepEqual(commands, ['ESTOP'])
    page.once('dialog', d => d.accept())
    await button('전체 재개').press('Enter')
    await button('전체 비상 정지').waitFor()
    assert.equal((await (await fetch(base + path)).json()).stopped, false)
    assert.deepEqual(commands, ['ESTOP','RESUME'])
    for (const sub of ['/tables','/alarms']) {
      await page.goto(base + '/admin' + sub)
      await button('전체 비상 정지').waitFor()
    }
    await page.goto(base + '/mock/admin')
    assert.equal(await button('전체 비상 정지').count(), 0)
    console.log('PASS SIM', initial.run_id, commands)
  } finally { await browser.close() }
}
check().catch(error => { console.error(error); process.exitCode = 1 })

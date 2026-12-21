import {chromium} from 'playwright-core';
const b=await chromium.launch({executablePath:'/usr/bin/google-chrome',chromiumSandbox:true});
try{
await Promise.all(['admin','admin/tables','admin/alarms','admin/settings','admin/ros','kiosk','table/6'].map(async path=>{
 const p=await b.newPage({viewport:{width:1440,height:900}});
 if(process.env.PREVIEW)await p.route('http://127.0.0.1:5173/api/**',async route=>{const resp=await route.fetch({url:route.request().url().replace(':5173',':18026')});await route.fulfill({response:resp})})
 p.on('pageerror',e=>console.log('ERROR',path,e.message));p.on('response',r=>{if(r.status()>=400)console.log(path,r.status(),r.url().slice(0,120))})
 await p.goto('http://127.0.0.1:5173/'+path);await p.waitForTimeout(2200);
 console.log(path,(await p.locator('body').innerText()).replace(/\s+/g,' ').slice(0,260),p.frames().length);
 if(path==='admin/tables'){await p.getByRole('button',{name:'완료',exact:true}).click({timeout:3000});console.log('orders',await p.getByRole('button',{name:/주문 .* 상세/}).count())}
 await p.screenshot({path:'../migration/'+path.replace('/','-')+'.png'})
}));}finally{await b.close()}

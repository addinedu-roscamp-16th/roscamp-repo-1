import {chromium} from 'playwright-core';
const b=await chromium.launch({executablePath:'/usr/bin/google-chrome',chromiumSandbox:true});
await Promise.all(['http://127.0.0.1:5173/admin','http://localhost:8080/admin'].map(async (url,i)=>{
const p=await b.newPage({viewport:{width:1440,height:900}});const endpoints=new Set();p.on('request',r=>{if(r.url().includes('/api/')&&['xhr','fetch'].includes(r.resourceType()))endpoints.add(r.url().split('?')[0])});
for(const path of ['','tables','alarms',...(i?['settings']:[])]){
await p.goto(url+(path?(i?'#':'/')+path:''));await p.waitForTimeout(1350);
const key=(i?'8080':'5173')+'-'+(path||'admin');await p.screenshot({path:'../compare/'+key+'.png'});console.log(key,(await p.locator('body').innerText()).replace(/\s+/g,' ').slice(0,475));}
console.log(url,[...endpoints]);}));await b.close()

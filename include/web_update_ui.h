#pragma once

// The Frogdash PCB build's web page (main_pcb.cpp, PCB_FROGDASH=1), from the board's own
// Wi-Fi: the dash does the tuning and arming, so this page only shows the state and installs
// firmware from a phone (WaterMethPCBFrogDash.bin), the other way in beside the dash's CAN
// update. Same look and font as the stand-alone build's page (web_ui.h).
namespace web_update_ui {

const char kPage[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#0c0d0e"><title>Water/meth controller</title>
<style>
@font-face{font-family:Barlow;font-weight:600;font-display:swap;src:url(/f/b6.woff2) format('woff2')}
@font-face{font-family:Barlow;font-weight:800;font-display:swap;src:url(/f/b8.woff2) format('woff2')}
:root{color-scheme:dark;--f:Barlow,"Arial Narrow",system-ui,sans-serif;--acc:#f2a900;--line:#2d3034;--dim:#999ea4}
*{box-sizing:border-box}body{margin:0;background:#111213;color:#e4e5e6;font:15px/1.45 system-ui,sans-serif}
header{background:#0c0d0e;border-bottom:1px solid var(--line);padding:calc(8px + env(safe-area-inset-top)) 12px 8px}
h1{font:800 17px/1.1 var(--f);margin:0;text-transform:uppercase;letter-spacing:.04em}.sub{color:var(--dim);font:600 12px var(--f);letter-spacing:.04em}
main{max-width:640px;margin:auto;padding:8px}
.grid{display:grid;grid-template-columns:1fr 1fr;background:#0b0b0c;margin-bottom:8px}
.ro{container-type:inline-size;background:#8b8e91;color:#191a1b;border:2px solid #0b0b0c;aspect-ratio:1.6;display:flex;flex-direction:column;justify-content:center;align-items:center;min-width:0;overflow:hidden}
.ro b{font:800 30cqw/.9 var(--f);white-space:nowrap}.ro span{font:800 8.8cqw/1.1 var(--f);margin-top:3cqw}
.ro.on{background:#5f8f3c}.ro.w{background:#9a922c}.ro.a{background:#902b2b}.ro.x{background:#26282b;color:#6f7378}
.card{background:#1b1c1e;border:1px solid var(--line);border-radius:3px;padding:12px 13px;margin-bottom:8px}
h2{font:800 14px/1.2 var(--f);margin:-12px -13px 10px;padding:8px 13px;text-transform:uppercase;letter-spacing:.08em;background:#232528;border-bottom:1px solid var(--line)}
.note{color:var(--dim);font-size:13px;margin:8px 0}.warn{color:#d6c13a}
input{width:100%;min-height:44px;background:#0d0e0f;color:#e4e5e6;border:1px solid #3a3e43;border-radius:2px;padding:9px 10px;font:600 17px var(--f)}
input[type=file]{font:14px system-ui;color:var(--dim)}
button{width:100%;margin-top:8px;min-height:44px;background:var(--acc);border:1px solid var(--acc);color:#1a1300;border-radius:2px;font:800 15px var(--f);text-transform:uppercase;letter-spacing:.06em}
button.s{background:#2c2f33;border-color:#42464c;color:#e4e5e6}
</style></head><body>
<header><h1>Water/meth controller</h1><div class="sub" id="sub">Frogdash build</div></header>
<main>
<div class="grid" id="grid"></div>
<div class="card"><h2>Firmware</h2><p class="note">Tuning and arming are on the dash. Install <b>WaterMethPCBFrogDash.bin</b> here, or from the dash over CAN: any other image is checked and refused. Not while injecting. Running build <b id="build">-</b>.</p>
<input type="file" id="fw" accept=".bin"><button id="upload">Install</button><p class="note" id="upnote"></p></div>
<div class="card"><h2>Wi-Fi</h2><p class="note" id="wifinote"></p><input id="pass" type="password" autocomplete="new-password" placeholder="New password, 8 to 63 characters"><button class="s" id="setpass">Set password</button>
<p class="note">On for 15 minutes after power-up, and while a phone stays connected.</p></div>
</main>
<script>
const $=id=>document.getElementById(id),f=(v,d=1)=>v===null||v===undefined||isNaN(v)?'--':Number(v).toFixed(d);
const ro=(l,v,c='')=>`<div class="ro ${c}"><b>${v}</b><span>${l}</span></div>`;
async function poll(){try{const s=await(await fetch('/api/info')).json();
 $('sub').textContent=s.ssid+' · 192.168.4.1 · Frogdash build';$('build').textContent=s.build;
 $('grid').innerHTML=ro('State',s.can_update?'UPDATE':s.injecting?'SPRAY':s.armed?'ARMED':'OFF',s.can_update?'w':s.injecting?'on':s.armed?'w':'')
  +ro('Boost (PSI)',s.map_ok?f(s.boost_psi):'--',s.map_ok?'':'x')+ro('Pump Duty (%)',f(s.duty,0),s.duty>0?'on':'')+ro('Dash',s.dash?'OK':'--',s.dash?'':'a');
 $('wifinote').innerHTML=s.wifi_default?'<span class="warn">Still on the default password "watermeth": set your own.</span>':'Your own password is set.';
 if(s.upload)$('upnote').textContent=s.upload;if(s.on_trial)$('upnote').textContent='New firmware on trial: kept once it has run a minute.'}catch(e){$('sub').textContent='No connection'}
 setTimeout(poll,500)}
$('upload').onclick=async()=>{const file=$('fw').files[0];if(!file)return;$('upnote').textContent='Installing...';const body=new FormData();body.append('fw',file);
 const r=await fetch('/update',{method:'POST',body}).catch(()=>null);const j=r?await r.json().catch(()=>({})):{};
 $('upnote').textContent=j.ok?'Installed: the board restarts into it, and keeps it once it has run a minute.':'Refused: '+(j.problem||'no answer')};
$('setpass').onclick=async()=>{const r=await fetch('/api/wifi',{method:'POST',body:new URLSearchParams({password:$('pass').value})}).catch(()=>null);
 const j=r?await r.json().catch(()=>({})):{};$('wifinote').textContent=j.ok?'Password set: used from the next power-up.':(j.problem||'no answer');if(j.ok)$('pass').value=''};
poll();
</script></body></html>)HTML";

}  // namespace web_update_ui

#pragma once

// The stand-alone PCB build's web page, served from the board's own Wi-Fi access point
// (main_pcb.cpp, PCB_FROGDASH=0). Tabs:
//   Live         state, arm/disarm, gauges (boost, line pressure, flow, pump), test spray
//   Tuning       when and how much to spray (meth_tune.h, the pulse or PWM drive)
//   Nozzle       the nozzle (rating, or measured with a test spray at a known pressure),
//                the mix, and the fluid count against the tank
//   Hardware     the pressure input (line pressure transducer or MAP sensor), the solenoid
//                valve, the pump's current, the tank switch
//   Engine       where engine data comes from (OBD-II or an ECU's broadcast)
//   Diagnostics  trouble codes with freeze frames (diag.h), the watchdogs (watchdogs.h)
//   System       tune profiles, settings backup, Wi-Fi, firmware
// Every setting's name, label, unit and limits come from the board (/api/meta,
// standalone_settings.h); the page only groups them. A setting the page does not group
// still shows, under Tuning's "Other".
//
// Phones first: it is used from a phone in the car. Live is TunerStudio-style readouts (the
// number fills the tile, the tile's colour is the alarm), two a row on a phone, four on a wide
// screen; the state is read about four times a second; every control at least 44 px
// tall; text inputs at 16 px so iOS does not zoom in on them; the tabs scroll sideways.
// tools/web_ui_preview.py builds the page with a simulated controller for GitHub Pages.
namespace web_ui {

const char kPage[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#0c0d0e"><title>Water/meth controller</title>
<style>
@font-face{font-family:Barlow;font-weight:600;font-display:swap;src:url(/f/b6.woff2) format('woff2')}
@font-face{font-family:Barlow;font-weight:800;font-display:swap;src:url(/f/b8.woff2) format('woff2')}
:root{color-scheme:dark;--bg:#111213;--panel:#1b1c1e;--panel2:#232528;--line:#2d3034;--line2:#3a3e43;--text:#eceded;--dim:#b2b7bc;--faint:#7d838a;--acc:#f2a900;--ok:#6fae45;--warn:#d6c13a;--bad:#e0483e;
 --ro:#8b8e91;--ro-on:#5f8f3c;--ro-w:#9a922c;--ro-a:#902b2b;--ro-x:#26282b;--ink:#191a1b;--f:Barlow,"Arial Narrow",system-ui,sans-serif}
*{box-sizing:border-box}html,body{margin:0;background:var(--bg);color:var(--text);font:16px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;-webkit-text-size-adjust:100%;-webkit-tap-highlight-color:transparent}
header{position:sticky;top:0;z-index:5;background:#0c0d0e;border-bottom:1px solid var(--line);padding:env(safe-area-inset-top) 0 0}
.top{display:flex;align-items:center;gap:10px;padding:8px 12px}.top h1{font:800 18px/1.1 var(--f);margin:0;text-transform:uppercase;letter-spacing:.04em}
.top .sub{color:var(--dim);font:600 13px/1.3 var(--f);letter-spacing:.04em;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}.top>div{min-width:0}
.pill{margin-left:auto;padding:4px 9px;border-radius:2px;font:800 13px/1.2 var(--f);letter-spacing:.06em;background:var(--panel2);border:1px solid var(--line2);white-space:nowrap}
nav{display:flex;overflow-x:auto;scrollbar-width:none;border-top:1px solid var(--line)}nav.r{-webkit-mask-image:linear-gradient(90deg,#000 80%,transparent);mask-image:linear-gradient(90deg,#000 80%,transparent)}nav.l{-webkit-mask-image:linear-gradient(90deg,transparent,#000 20%);mask-image:linear-gradient(90deg,transparent,#000 20%)}nav.l.r{-webkit-mask-image:linear-gradient(90deg,transparent,#000 15%,#000 85%,transparent);mask-image:linear-gradient(90deg,transparent,#000 15%,#000 85%,transparent)}nav::-webkit-scrollbar{display:none}
nav button{flex:none;background:none;border:0;border-bottom:3px solid transparent;border-radius:0;color:var(--dim);padding:10px 12px 8px;min-height:46px;font:800 15px/1 var(--f);text-transform:uppercase;letter-spacing:.06em;white-space:nowrap;cursor:pointer}
nav button.on{color:var(--text);border-bottom-color:var(--acc);background:#18191b}nav .dot{display:inline-block;width:7px;height:7px;background:var(--bad);margin-left:6px;vertical-align:middle}
main{max-width:900px;margin:auto;padding:8px 8px 24px}.tab{display:none}.tab.on{display:block}
.card{background:var(--panel);border:1px solid var(--line);border-radius:3px;padding:12px 14px;margin-bottom:10px}
.card h2{font:800 16px/1.2 var(--f);margin:-12px -14px 10px;padding:10px 14px;color:var(--text);text-transform:uppercase;letter-spacing:.08em;background:var(--panel2);border-bottom:1px solid var(--line)}
.card h3{font:800 15px/1.2 var(--f);margin:16px 0 4px;color:var(--acc);text-transform:uppercase;letter-spacing:.06em}
/* Live: TunerStudio-style readouts. The number fills its tile; the tile's colour is the alarm. */
.status{display:flex;gap:4px;margin-bottom:4px}
.ro{container-type:inline-size;position:relative;background:var(--ro);color:var(--ink);border:2px solid #0b0b0c;display:flex;flex-direction:column;justify-content:center;align-items:center;text-align:center;min-width:0;overflow:hidden;aspect-ratio:2;padding:2px 4px}
.ro b{font:800 31cqw/.9 var(--f);font-variant-numeric:tabular-nums;letter-spacing:-.02em;white-space:nowrap}
.ro span{font:800 9.6cqw/1.1 var(--f);white-space:nowrap;overflow:hidden;text-overflow:ellipsis;max-width:100%;margin-top:3cqw}
.ro.on{background:var(--ro-on)}.ro.w{background:var(--ro-w)}.ro.a{background:var(--ro-a)}.ro.x{background:var(--ro-x);color:#6f7378}
.status .ro{flex:1;aspect-ratio:auto;min-height:84px;align-items:flex-start;text-align:left;padding:8px 12px}.status .ro b{font-size:13cqw;letter-spacing:0;text-transform:uppercase}.status .ro span{font-size:6.6cqw;margin:2px 0 0;white-space:normal;text-align:left}
.gauges{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:0;margin-bottom:8px;background:#0b0b0c}
.arm{flex:none;width:34%;min-height:84px;border-radius:0;font:800 22px/1 var(--f);text-transform:uppercase;letter-spacing:.06em;border:2px solid #0b0b0c}
.fault{color:#ffd9d7;background:#3a1514;border:1px solid #6e2622;border-radius:3px;padding:8px 11px;margin-bottom:4px;font-weight:600;font-size:14px}.fault:empty{display:none}
.tiles{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:6px}
.t{background:var(--panel2);border:1px solid var(--line);border-radius:2px;padding:7px 10px}.t span{display:block;color:var(--dim);font:800 13px/1.2 var(--f);text-transform:uppercase;letter-spacing:.06em}.t b{font:800 23px/1.2 var(--f);font-variant-numeric:tabular-nums;overflow-wrap:anywhere}
.row{display:grid;grid-template-columns:minmax(0,1fr) minmax(104px,34%);gap:12px;align-items:center;padding:11px 0;border-top:1px solid var(--line)}
.row:first-child{border-top:0}.lab{display:inline}
.q{display:inline-grid;place-items:center;width:22px;height:22px;min-height:0;padding:0;margin:0 0 0 7px;border-radius:50%;background:#2c2f33;border:1px solid #4a4f55;color:var(--dim);font:800 13px/1 var(--f);vertical-align:1px;position:relative}
.q:after{content:'';position:absolute;inset:-11px}.q.on{background:var(--acc);border-color:var(--acc);color:#1a1300}
.help{background:#141517;border:1px solid var(--line);border-left:3px solid var(--acc);padding:4px 12px;margin:0 0 10px;font-size:15px;line-height:1.5}
.help p{margin:7px 0}.help b{display:block;font:800 12px/1.3 var(--f);text-transform:uppercase;letter-spacing:.07em;color:var(--acc)}.row small{display:block;color:var(--faint);font:600 13px/1.3 var(--f);letter-spacing:.03em;margin-top:2px}
input,select{width:100%;min-height:44px;background:#0d0e0f;color:var(--text);border:1px solid var(--line2);border-radius:2px;padding:9px 10px;font:600 17px var(--f);font-variant-numeric:tabular-nums}
select{-webkit-appearance:none;appearance:none;padding-right:28px;font:600 16px var(--f);background-image:linear-gradient(45deg,transparent 50%,var(--dim) 50%),linear-gradient(135deg,var(--dim) 50%,transparent 50%);background-position:calc(100% - 15px) 50%,calc(100% - 10px) 50%;background-size:5px 5px;background-repeat:no-repeat}
input[type=file]{padding:8px;font:14px system-ui;color:var(--dim)}
input:focus,select:focus{outline:2px solid var(--acc);outline-offset:-1px;border-color:transparent}
.btns{display:flex;flex-wrap:wrap;gap:6px;margin-top:12px}.btns button{flex:1 1 auto}
button{background:#2c2f33;color:var(--text);border:1px solid #42464c;border-radius:2px;padding:9px 14px;min-height:44px;font:800 15px/1.1 var(--f);text-transform:uppercase;letter-spacing:.06em;cursor:pointer;touch-action:manipulation}
button:active{filter:brightness(1.25)}button.p{background:var(--acc);border-color:var(--acc);color:#1a1300}button.d{background:#5a1c1a;border-color:#8a2d29;color:#ffe1de}
button.ok{background:#2c4a1d;border-color:#4d7a33;color:#e6ffd9}button.sm{padding:6px 12px;font-size:13px;min-height:38px}
.arm.p{background:var(--ro-on);border-color:#0b0b0c;color:var(--ink)}.arm.d{background:var(--ro-a);border-color:#0b0b0c;color:var(--ink)}
.note{color:var(--dim);font-size:14.5px;margin:8px 0;line-height:1.5}.note.cut{display:-webkit-box;-webkit-box-orient:vertical;-webkit-line-clamp:2;overflow:hidden}.more{background:none;border:0;min-height:0;padding:0 0 6px;color:var(--acc);font:800 13px/1.2 var(--f);letter-spacing:.06em}.bad{color:var(--bad)}.ok{color:var(--ok)}.warn{color:var(--warn)}.acc{color:var(--acc)}
.seg{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:0;border:1px solid var(--line2)}
.seg button{border:0;border-right:1px solid var(--line2);background:#16171a;color:var(--dim);font-size:14px;padding:8px 4px}.seg button:last-child{border-right:0}.seg button.on{background:var(--acc);color:#1a1300}
.bar{height:10px;background:#0d0e0f;border:1px solid var(--line2)}.bar i{display:block;height:100%;background:var(--acc)}
.code{border:1px solid var(--line);border-left:5px solid var(--faint);border-radius:2px;padding:9px 11px;margin-bottom:6px;background:var(--panel2)}
.code.s2{border-left-color:var(--bad)}.code.s1{border-left-color:var(--warn)}.code .h{display:flex;gap:8px;align-items:baseline;flex-wrap:wrap}.code .id{font:800 17px var(--f)}
.code .now{font:800 11px/1.4 var(--f);letter-spacing:.08em;color:var(--ink);background:var(--warn);padding:0 6px}.code .ff{color:var(--dim);font-size:12px;margin-top:4px}
.slots{display:grid;grid-template-columns:1fr;gap:6px}.slot{background:var(--panel2);border:1px solid var(--line);border-radius:2px;padding:10px}
.savebar{position:sticky;bottom:0;z-index:6;display:flex;align-items:center;gap:10px;margin:0 auto;max-width:900px;padding:8px 12px calc(8px + env(safe-area-inset-bottom));background:#2a2200;border-top:2px solid var(--acc)}
.savebar span{flex:1;font:800 15px var(--f);text-transform:uppercase;letter-spacing:.05em;color:var(--acc)}.savebar button{min-width:120px}
#toast{position:fixed;left:50%;bottom:calc(76px + env(safe-area-inset-bottom));transform:translateX(-50%);max-width:calc(100% - 24px);background:#2c2f33;border:1px solid var(--line2);border-left:4px solid var(--acc);padding:10px 14px;display:none;z-index:9;font:600 15px var(--f)}
.logbar{display:flex;gap:10px;align-items:center;flex-wrap:wrap}.logbar button{flex:0 0 auto;min-width:130px}#logrec.on{background:var(--bad);border-color:var(--bad);color:#fff}
#logrec.on:before{content:'';display:inline-block;width:9px;height:9px;border-radius:50%;background:#fff;margin-right:8px;vertical-align:1px;animation:blink 1s steps(2) infinite}@keyframes blink{50%{opacity:0}}
.chk{display:flex;align-items:center;gap:8px;font:600 15px var(--f);text-transform:uppercase;letter-spacing:.04em;color:var(--dim);min-height:44px;cursor:pointer}.chk input{width:22px;height:22px;min-height:0;accent-color:var(--acc)}
.pill.rec{color:var(--bad)!important;border-color:var(--bad)}
.armbar{display:block;width:100%;min-height:0;border:0;border-radius:0;padding:8px 12px;background:var(--warn);color:var(--ink);font:800 14px/1.2 var(--f);letter-spacing:.08em;text-transform:uppercase;text-align:center}
.cpwarn{background:#2a2200;border:1px solid #5c4a00;border-left:4px solid var(--acc);padding:8px 11px;margin:8px 0;font-size:14.5px;line-height:1.45}.cpwarn b{color:var(--acc)}
.g2{display:grid!important;grid-template-columns:1fr 1fr}.pick{display:grid;grid-template-columns:1fr 1fr;gap:0 10px}.pick .chk{font-size:14px;min-height:40px}
.ver{font:800 15px var(--f);letter-spacing:.03em}
.hide{display:none!important}
@media (max-width:359px){.row{grid-template-columns:1fr;gap:6px}}
@media (min-width:700px){.gauges{grid-template-columns:repeat(4,minmax(0,1fr))}.tiles{grid-template-columns:repeat(4,minmax(0,1fr))}.slots{grid-template-columns:repeat(2,1fr)}.btns button{flex:0 0 auto}main{padding:12px}.status .ro b{font-size:7cqw}.status .ro span{font-size:2.4cqw}.arm{width:22%}}
</style></head><body>
<header><div class="top"><div><h1>Water/meth controller</h1><div class="sub"><span id="ssid"></span> · <span id="v12">--</span></div></div><span class="pill" id="pill">...</span></div>
<nav id="nav"></nav><button class="armbar hide" id="armbar">Armed · tap to disarm</button></header>
<main>
<section class="tab" id="t-live">
 <div class="status"><div class="ro" id="stbox"><b id="state">...</b><span id="hold"></span></div><button class="arm p" id="arm">Arm</button></div>
 <div class="fault" id="fault"></div>
 <div class="gauges" id="gauges"></div>
 <div class="card"><div class="btns" style="margin-top:0"><button id="test">Test spray 3 s</button><button class="d" id="stop">Stop</button><button class="hide" id="clear">Clear faults</button><button id="tilesbtn">Tiles</button></div></div>
 <div class="card hide" id="tilepick"><h2>Tiles on this page</h2><div class="pick" id="tilechk"></div><div class="btns"><button class="p" id="tiledone">Done</button><button id="tileall">Show all</button></div></div>
 <div class="card"><h2>Data log</h2><div class="logbar"><button id="logrec">Record</button><label class="chk"><input type="checkbox" id="logauto"> Auto: each boost pull</label></div>
 <p class="cpwarn hide">You are in the Wi-Fi <b>sign-in window</b>: downloads and uploads do not work here. Open <b>http://192.168.4.1</b> in Safari or Chrome (stay on this Wi-Fi).</p><p class="note" id="lognote">Records every reading (4 a second) on this phone while the page is open and the screen on.</p>
 <div class="btns"><button id="logmsl">Download .msl</button><button id="logcsv">Download CSV</button><button class="d" id="logclear">Clear</button></div></div>
</section>
<section class="tab" id="t-tune">
 <div class="card"><h2>Pump drive</h2><div id="g-drive"></div></div>
 <div class="card"><h2>When to spray</h2><div id="g-when"></div></div>
 <div class="card"><h2>How much</h2><div id="g-much"></div></div>
 <div class="card"><h2>Hot air</h2><div id="g-hot"></div></div>
 <div class="card"><h2>Limits</h2><div id="g-limits"></div></div>
 <div class="card" id="c-other"><h2>Other</h2><div id="g-other"></div></div>
</section>
<section class="tab" id="t-nozzle">
 <div class="card"><h2>Nozzle</h2><div id="g-nozzle"></div>
 <h3>From its rating</h3>
 <div class="row"><span>Nozzle rating<small>ML/MIN, as marked</small></span><select id="nzsize"><option>60</option><option>100</option><option>175</option><option>250</option><option>375</option><option>475</option><option>625</option><option>750</option><option>1000</option></select></div>
 <div class="row"><span>How many nozzles</span><select id="nzcount"><option>1</option><option>2</option><option>3</option><option>4</option></select></div>
 <div class="btns"><button id="nzuse">Use the rating</button></div>
 <h3>Better: measure it</h3>
 <p class="note">Disarmed, engine off: put the nozzle in a cup, run a <b>test spray</b>, weigh what it caught (water: 1 g is 1 ml). With a line pressure transducer the board also records the pressure during the test, so the flow can be worked out from the pressure while driving.</p>
 <div class="row"><span>Test length</span><select id="nzsecs"><option>3</option><option>5</option></select></div>
 <div class="btns"><button id="nztest">Run test spray</button></div>
 <div class="row"><span>Caught in the test<small>G (grams)</small></span><input id="nzgrams" inputmode="decimal"></div>
 <p class="note" id="nzpsi"></p>
 <div class="btns"><button class="p" id="nzmeasured">Use the measurement</button></div></div>
 <div class="card"><h2>Mix</h2><div id="g-mix"></div><div class="seg" style="margin-top:8px"><button data-mix="0">Water only</button><button data-mix="30">30 % methanol</button><button data-mix="50">50 / 50</button></div>
 <p class="note">More methanol is more cooling and more fuel; above about 50 % it is a fire risk. In winter some methanol keeps it from freezing.</p></div>
 <div class="card"><h2>Fluid</h2><div class="tiles" id="fluid"></div><div class="bar" style="margin-top:10px"><i id="tankbar" style="width:0"></i></div><div id="g-tank" style="margin-top:6px"></div>
 <div class="btns"><button class="ok" id="refilled">Tank filled</button></div>
 <p class="note">The count adds up the flow while the valve is open: from line pressure when the nozzle was measured at a known pressure, otherwise from the nozzle figure. Kept through power cycles.</p></div>
</section>
<section class="tab" id="t-hw">
 <div class="card"><h2>Pressure input</h2>
 <div class="seg" id="pin"><button data-p="line">Line pressure transducer</button><button data-p="map">MAP sensor</button><button data-p="none">Nothing</button></div>
 <p class="note" id="pinnote"></p>
 <div id="p-line"><div class="row"><span>Transducer range<small>0.5-4.5 V, between the pump and the nozzle</small></span><select id="lrange"><option value="100">100 PSI</option><option value="150">150 PSI</option><option value="200">200 PSI</option><option value="250">250 PSI</option><option value="300">300 PSI</option><option value="c">Other</option></select></div><div id="g-line"></div></div>
 <div id="p-map"><div id="g-map"></div></div></div>
 <div class="card"><h2>Solenoid valve</h2><div id="g-valve"></div><p class="note">A normally closed valve at the nozzle end of the line. It opens only while the pump runs and shuts the moment it stops, so nothing dribbles after a pulse, and a pump switch that fails shorted still cannot spray. With a lead time, after a stop the pump builds pressure against the shut valve first, so the first of the spray is fine mist, not a dribble. Between pulses the shut valve holds the pressure, so no lead is needed there.</p><div class="tiles" id="valvetiles"></div></div>
 <div class="card"><h2>Pump current</h2><div id="g-amps"></div><div class="tiles" id="amptiles"></div><p class="note">Measured on every pass (0.1 V per amp). The board stops the pump on a short (over 25 A), over the limit for 0.3 s, no current after 0.6 s (not connected), or current with the pump off (switch stuck on). The typical figure is this pump's own at full drive: a clogging filter or nozzle draws more, a worn pump less.</p></div>
 <div class="card"><h2>Tank switch</h2><div id="g-tankswitch"></div></div>
</section>
<section class="tab" id="t-engine">
 <div class="card"><h2>Engine data on CAN</h2><p class="note" id="source"></p><div id="g-engine"></div></div>
</section>
<section class="tab" id="t-diag">
 <div class="card"><h2>Bench test</h2>
 <div class="btns g2" style="margin-top:0"><button id="bvalve">Valve: shut</button><button id="bpump">Pump: off</button><button id="bprime">Prime the line</button><button class="d" id="boff">All off</button></div>
 <div class="seg" id="bduty" style="margin-top:8px;grid-template-columns:repeat(4,minmax(0,1fr))"><button data-d="25">25 %</button><button data-d="50">50 %</button><button data-d="75">75 %</button><button data-d="100" class="on">100 %</button></div>
 <p class="cpwarn hide" id="b12">No 12 V: the board is on USB alone. The pump and valve need 12 V on pins 4/9.</p>
 <div class="tiles" id="btiles" style="margin-top:8px"></div><p class="note" id="bwhy"></p>
 <p class="note">For checking the wiring with the car off: switch the valve and the pump on their own or together, and watch the pump current, line pressure and supply. Only disarmed, with the engine stopped and no fault. Each switch-on stays on for 30 SEC at most (press again to carry on); the board's own current, supply and tank checks still stop it. Under 100 % the pump runs on PWM. <b>Prime the line</b> runs the pump flat out with the valve open (nozzle in a cup) until the line pressure holds steady, 10 SEC at most, to push the air out of a new line.</p></div>
 <div class="card"><h2>Pump and line checks</h2><div class="tiles" id="health"></div><p class="note" id="healthnote"></p>
 <div class="btns"><button id="relearn">Relearn pump current</button></div>
 <p class="note">Three checks that warn before a part fails (codes P26-P29); none of them stops injection. <b>Key-on</b>: shortly after power-up, engine stopped, the pump runs for at most 1.2 s against the shut valve (nothing sprays) and the line pressure must build. <b>Line holds</b>: after each stop the shut valve must hold the pressure; losing over half of it in 1.5 s, three times running, is a leaking valve or fitting. <b>Pump current</b>: its usual current at full drive is learned over the first 30 s of spraying, then each drive is compared with it: 30 % more is a clogging filter or nozzle, 30 % less a worn pump or air in the line. Relearn after fitting a new pump or nozzle. The first two need a line pressure transducer.</p></div>
 <div class="card"><h2>Trouble codes</h2><p class="note" id="codesnote"></p><div id="codes"></div>
 <div class="btns"><button id="clear2">Clear faults</button><button class="d" id="clearcodes">Clear codes</button></div>
 <p class="note">Codes are kept through power cycles with the readings at the moment each was last set. <b>Clear faults</b> lets the pump run again after a latched fault; <b>Clear codes</b> empties this list.</p></div>
 <div class="card"><h2>Watchdogs</h2><div class="tiles" id="wd"></div><p class="note">Each watches one thing on its own: the task watchdog on both cores; the pump keeper on the other core (pump and valve off if control stops setting them for 0.25 s); the outputs read back each pass; the pump's on-time kept to the longest spray (the spray budget); the CAN task's heartbeat; the settings checked every second; memory; and the crash hook that switches the outputs off before a restart.</p></div>
</section>
<section class="tab" id="t-sys">
 <div class="card"><h2>Tune profiles</h2><p class="note">Each profile keeps how the system sprays: all of the tuning, the pump drive, the nozzle's pressure, the valve lead and the line pressure limits. Not the wiring, engine data or arming. Loading one keeps it.</p><div class="slots" id="slots"></div></div>
 <div class="card"><h2>Backup</h2><p class="cpwarn hide">You are in the Wi-Fi <b>sign-in window</b>: downloads and uploads do not work here. Open <b>http://192.168.4.1</b> in Safari or Chrome (stay on this Wi-Fi).</p><p class="note">Every setting as a file, to keep or to put on another board.</p><div class="btns"><button id="export">Download settings</button></div><div class="row"><span>Restore from a file</span><input type="file" id="import" accept=".json"></div><p class="note" id="importnote"></p>
 <div class="btns"><button id="revert">Undo unsaved changes</button><button class="d" id="defaults">All defaults</button></div></div>
 <div class="card"><h2>Wi-Fi</h2><p class="note" id="wifinote"></p><div id="g-wifi"></div>
 <div class="row"><span>New password<small>8 to 63 characters, used from the next power-up</small></span><input id="pass" type="password" autocomplete="new-password"></div>
 <div class="btns"><button id="setpass">Set password</button><button class="hide" id="boardpass">Back to watermeth</button></div></div>
 <div class="card"><h2>Firmware</h2><div class="tiles"><div class="t"><span>Running</span><b class="ver" id="build"></b></div><div class="t"><span>This file</span><b class="ver" id="fwver">--</b></div></div>
 <p class="note">Only the <b>WaterMethPCBStandalone</b> image: any other is checked and refused. Not while injecting.</p><p class="cpwarn hide">You are in the Wi-Fi <b>sign-in window</b>: downloads and uploads do not work here. Open <b>http://192.168.4.1</b> in Safari or Chrome (stay on this Wi-Fi).</p>
 <input type="file" id="fw" accept=".bin"><p class="note" id="fwnote"></p><div class="btns"><button id="upload">Install</button></div><p class="note" id="upnote"></p></div>
 <div class="card"><h2>Since start-up</h2><p class="note" id="since"></p></div>
</section>
</main><div class="savebar hide" id="savebar"><span id="unsaved">Unsaved changes</span><button class="p" id="save">Save settings</button></div><div id="toast"></div>
<script>
const $=id=>document.getElementById(id);let meta=null,last=null,info={},codesSeen=-1,tab='live';
const TABS=[['live','Live'],['tune','Tune'],['nozzle','Nozzle'],['hw','Hardware'],['engine','Engine'],['diag','Diag'],['sys','System']];
const GROUPS={drive:['pump_drive'],when:['start_psi','full_psi','min_rpm','early_rpm','min_air_c'],
 much:['cycle_ms','on_start_ms','on_full_ms','ramp_ms','pwm_min_pct','pwm_max_pct'],hot:['hot_from_c','hot_full_c'],
 limits:['max_spray_s','rest_s','max_dose_pct','overboost_assist','engine_l'],nozzle:['nozzle_ml_min','nozzle_rated_psi'],mix:['meth_pct'],tank:['tank_l'],
 line:['line_min_psi','line_max_psi'],map:['map_sensor','map_at_05v','map_at_45v','baro'],valve:['valve_lead_ms'],amps:['pump_amps_max'],
 tankswitch:['tank_switch_closed_when_low','tank_protection'],engine:['source','ecu','base_id','bitrate','listen_only'],wifi:['wifi_always']};
const HIDDEN=['armed','map_from','line_sensor_psi'];
const PULSE_ONLY=['cycle_ms','on_start_ms','on_full_ms','ramp_ms'],PWM_ONLY=['pwm_min_pct','pwm_max_pct'];
const KPA=0.1450377;   // PSI per kPa: every pressure is shown in PSI
const UNITS={psi:'PSI',rpm:'RPM',ms:'MS',s:'SEC',C:'°F',L:'L',A:'A','%':'%','kbit/s':'KBIT/S',kPa:'PSI'};
const cToF=c=>c*1.8+32;
// The board keeps kPa and °C; the page shows PSI and °F. to: board to shown; from: shown to board.
function conv(s){if(s.unit==='kPa')return{to:x=>+(x*KPA).toFixed(1),from:x=>(x/KPA).toFixed(1)};
 if(s.unit==='C'){const off=/0 = off/.test(s.label);return{to:x=>off&&+x===0?0:Math.round(cToF(x)),from:x=>off&&+x===0?0:((x-32)/1.8).toFixed(1)}}return null}
const unitOf=s=>UNITS[s.unit]!==undefined?UNITS[s.unit]:s.unit.toUpperCase();
const HELP={"pump_drive":["How the pump is driven. Full-on pulses: the pump runs at full pressure for part of each cycle, and the share it runs rises with boost. PWM: the pump runs all the time at a duty that rises with boost.","Full-on pulses for an ordinary diaphragm pump (most kits). PWM only for a pump made for it.","Pulses give the best atomisation from a normal pump, because the nozzle always sees full pressure. PWM on a pump not made for it gives a weak, dribbling spray at low duty."],"start_psi":["Boost at which spraying begins. Below it the pump stays off; it stops again a little under this figure.","3 to 6 PSI on most street setups; 1 to 3 PSI for an early, gentle start.","Lower: sprays sooner, more fluid used in light-boost driving. Higher: saves fluid, but the first part of every pull gets none."],"full_psi":["Boost at which spraying reaches its most (the full-boost on-time or duty). Between start and full boost it rises in a straight line.","Your peak boost, or 1 to 2 PSI under it: e.g. 18 for an 18 PSI tune.","Lower: full spray earlier in the pull (richer and cooler mid-range). Higher: a slower ramp, less fluid at part boost. Overboost protection sits 3.5 and 5 PSI above this figure."],"min_rpm":["Engine speed below which the board will not spray, however much boost. Keeps it from spraying while lugging at low RPM.","2000 to 3000 RPM. 0 turns the check off.","Lower: sprays in low-RPM boost (more chance of puddling, quench on a small engine). Higher: nothing until the engine is well into its power band."],"early_rpm":["Above this engine speed, with the throttle wide open but not yet in boost, spraying starts early, before the turbo spools.","3000 to 4500 RPM; 0 = off. The throttle must be open (manifold near atmospheric): coasting at high RPM never triggers it.","Lower: sprays earlier in every hard pull (more fluid used). Higher or off: spraying waits for start boost."],"min_air_c":["Air before the nozzle colder than this blocks spraying. Cold dense air needs no cooling, and water in cold air can hurt combustion.","0 (off) for most; 40 to 60 °F if you drive in winter. Needs the pre-injection temperature sensor.","Higher: no spraying on cool days. 0: sprays at any air temperature."],"cycle_ms":["Length of one pulse cycle (full-on pulses only). The pump runs for part of each cycle and rests for the rest.","3000 to 5000 MS (3 to 5 seconds).","Shorter: steadier flow but more pump starts (more wear on the motor). Longer: fewer starts, but the flow comes in bigger lumps. The pump always runs at least 0.5 s and rests at least 0.5 s, or runs continuously."],"on_start_ms":["How long the pump runs in each cycle at start boost (full-on pulses).","About a quarter of the cycle: 1000 MS in a 4000 MS cycle. At least 500 MS.","Higher: more fluid at low boost. Lower: less, but under 500 MS the pump cannot run at all."],"on_full_ms":["How long the pump runs in each cycle at full boost. Equal to the cycle length means continuous spraying at full boost.","Half the cycle to all of it: 2000 to 4000 MS in a 4000 MS cycle.","Higher: more fluid at full boost (richer and cooler; too much can misfire or slow the car). Lower: less fluid at the top. Tune it with the nozzle size to reach your target share of fuel."],"ramp_ms":["How much longer each cycle's pump run may be than the one before, so the spray builds up over a few cycles instead of all at once.","250 to 1000 MS; 0 = jumps straight to the full on-time.","Lower: a gentler start into a pull (less risk of a sudden misfire). Higher or 0: full spray sooner."],"pwm_min_pct":["PWM drive: the pump's duty at start boost, which must be the lowest at which the nozzle still sprays properly.","20 to 35 % for most PWM pumps; check the spray pattern at this duty.","Too low: the nozzle dribbles instead of misting. Higher: more fluid at low boost."],"pwm_max_pct":["PWM drive: the pump's duty at full boost.","50 to 100 %, to suit the nozzle and how much fluid you want at the top.","Higher: more fluid at full boost. Lower: less."],"hot_from_c":["Air before the nozzle hotter than this adds spraying, even at low boost: the on-time rises from the start-boost figure here to the full-boost one at the next setting.","130 to 160 °F if you want heat-soak protection; 0 = off. Needs the pre-injection temperature sensor.","Lower: sprays more often on hot days. 0: temperature never adds spray."],"hot_full_c":["Air temperature at which hot air asks for the full-boost on-time.","180 to 200 °F; must be above the setting above.","Lower: reaches full spray sooner as the intake heats. Higher: a gentler rise."],"max_spray_s":["Longest the board will spray without a break. A spray budget: it fills while spraying and drains while not.","10 to 20 SEC: longer than any real pull, shorter than a stuck sensor would run.","Higher: long pulls (track, towing) keep spraying. Lower: protects the engine and the tank if something reads boost wrongly, but may cut a long pull short."],"rest_s":["After the longest spray, how long it rests before it may spray again.","5 to 10 SEC; 0 = no time limit at all.","Higher: more protection, a longer gap after a very long pull. 0: the time limit is off."],"max_dose_pct":["The most fluid allowed, as a share of the engine's estimated fuel flow (from RPM, manifold pressure and the engine size). A safety cap against too much water at low airflow.","10 to 20 % of fuel for water/meth; 0 = off (needs engine speed from CAN).","Lower: never over-sprays at part throttle, but may hold back at full load. Higher: more freedom, more risk of a drowned misfire."],"overboost_assist":["When boost goes 3.5 PSI past full boost (overboost: a stuck wastegate, a boost leak in reverse), spray at about 85 % regardless of the curve, for extra cooling and fuel.","Yes if you want the extra protection. At 5 PSI past full boost the board latches an overboost fault and stops until it is cleared.","Yes: overboost brings heavy spray. No: the normal curve only."],"engine_l":["Engine size, so the dose limit can estimate fuel flow.","Your engine's displacement: e.g. 2.3 L, 5.0 L.","Set it right: smaller than the real engine makes the dose limit too tight; larger lets more fluid through."],"meth_pct":["How much methanol is in the tank, by volume (the rest water). Used for the flow and dose figures.","0 (water only), 30 or 50 %. Above about 50 % is a fire risk.","More methanol: more fuel and cooling, more octane; less freezing in winter."],"nozzle_ml_min":["The nozzle's flow, all nozzles together, at full pump pressure: the base of every flow and fluid figure.","As marked on the nozzle (e.g. 175 or 375 ML/MIN), or better, measured with a test spray into a cup.","It changes no spraying, only the figures: flow, the fluid count and the dose limit. Set it right for those to be right."],"nozzle_rated_psi":["The line pressure when the nozzle flow was measured. With a line pressure transducer, the board then works the flow out from the pressure while driving.","Filled in by the measured test spray; 0 = not known.","Wrong: flow from pressure is off. 0: flow comes from the nozzle figure alone."],"tank_l":["Tank size, for the fluid count (how much is left).","Your tank: e.g. 1 to 5 L. 0 = no fluid count.","Only the count: set it, then press Tank filled after a refill."],"map_sensor":["Which MAP sensor is on the pressure input, when manifold pressure comes from a sensor instead of CAN.","The one fitted; 'Your own two points' for any other, with its pressure at 0.5 V and 4.5 V below.","Wrong sensor: boost reads wrong, so spraying starts at the wrong boost."],"map_at_05v":["Your own MAP sensor: the pressure it reads at 0.5 V (absolute).","From the sensor's data sheet: often 1 to 3 PSI.","Sets the bottom of the sensor's scale: wrong, and every boost reading is off."],"map_at_45v":["Your own MAP sensor: the pressure it reads at 4.5 V (absolute).","From the data sheet: about 29 PSI for a 2-bar, 44 for a 3-bar sensor.","Sets the top of the scale: wrong, and boost reads high or low."],"baro":["Air pressure where you are, used for boost when nothing measures it (boost = manifold minus this).","14.7 PSI at sea level; about 12.2 at 5000 ft. The board learns it from the sensor at key-on when it can.","Too high: boost reads low (spraying starts late). Too low: boost reads high."],"line_min_psi":["Line pressure must reach at least this while spraying; less means a leak, an empty tank or a dead pump, and the board stops with a fault.","About half your normal line pressure: e.g. 60 PSI for a 150 PSI pump. 0 = no check.","Higher: catches problems sooner but may false-trip. Lower: fewer trips, later warning."],"line_max_psi":["Line pressure above this means a blocked nozzle or filter; the board stops with a fault.","A little over normal: e.g. 200 PSI for a 150 PSI pump. 0 = no check.","Lower: catches a clog sooner but may false-trip. Higher: later warning."],"valve_lead_ms":["After a stop, the pump builds pressure against the shut valve this long before the valve opens, so the first of the spray is fine mist, not a dribble.","50 to 150 MS; 0 = the valve opens with the pump.","Longer: a cleaner first spray, a little later. Between pulses no lead is needed (the shut valve holds the pressure)."],"pump_amps_max":["Pump current limit: over it for 0.3 s at full drive and the board stops the pump (a short over 25 A stops it at once).","About 1.5 times the pump's own full-drive current (shown as Typical on the Hardware tab), at most 10 A.","Lower: protects a weak pump or wiring, may trip on a cold start. Higher: fewer trips, less protection."],"tank_switch_closed_when_low":["Which way the tank level switch works: does it close when the tank is low, or when it is full?","As your switch: most float switches close when low.","Wrong: the board thinks the tank is empty when it is full."],"tank_protection":["A low tank stops spraying (and sets a code), so the pump never runs dry.","Yes, if a tank switch is fitted.","No: the pump keeps running on an empty tank (it can overheat), and the engine loses its spray without warning."],"source":["Where engine speed and manifold pressure come from on CAN: an ECU's own broadcast, or by asking the car over OBD-II.","OBD-II for most cars; ECU broadcast for an aftermarket ECU (MegaSquirt, Haltech, ...); Nothing with a MAP sensor alone.","Nothing: no engine speed, so no RPM gate and no dose limit."],"ecu":["Which ECU's broadcast to read, when the source is an ECU's CAN broadcast.","Your ECU.","Wrong: no engine data, or wrong data."],"base_id":["The CAN ID the ECU's broadcast starts at, if you changed it in the ECU.","0 = the ECU's default (most setups).","Wrong: nothing heard from the ECU."],"bitrate":["The CAN bus speed.","0 = the ECU's own (most setups); OBD-II cars are 500 KBIT/S.","Wrong: nothing heard, and the bus errors."],"listen_only":["Only listen to the ECU, never acknowledge or send anything on its bus.","Yes for an ECU broadcast on a working car bus. OBD-II needs No (it must ask). CAN firmware updates need No.","No: the board joins the bus (needed if it is the only other node, or to ask OBD-II)."],"wifi_always":["Keep the board's Wi-Fi on all the time. Otherwise it goes off 15 minutes after power-up unless a phone is connected.","No (off after 15 minutes) for the car; Yes while tuning on the bench.","Yes: the page is always there, the access point always visible."]};
const SOURCES=['Nothing (a MAP sensor only)','An ECU\'s CAN broadcast','OBD-II (most cars)','OBD-II, 29-bit IDs'];
function toast(t){const e=$('toast');e.textContent=t;e.style.display='block';clearTimeout(e._t);e._t=setTimeout(()=>e.style.display='none',2600)}
async function post(url,data){const r=await fetch(url,{method:'POST',body:new URLSearchParams(data)}).catch(()=>null);const j=r?await r.json().catch(()=>({ok:0,problem:'no answer'})):{ok:0,problem:'no connection'};if(!j.ok)toast(j.problem||'refused');return j}
function choices(s){if(s.name==='source')return SOURCES;if(s.name==='pump_drive')return['Full-on pulses','PWM'];
 if(s.name==='ecu')return meta.ecus.map(e=>e.label+(e.status==='car'?'':' (from its document)'));if(s.name==='map_sensor')return[...meta.maps,'Your own two points'];
 if(s.max===1&&s.min===0)return['No','Yes'];return null}
// A converted range on round figures (°F to 5, PSI to 0.5 or 1), inside the board's own limits.
function limits(s,cv){const lo=s.min/s.div,hi=s.max/s.div;if(!cv)return`${+lo.toFixed(3)}-${+hi.toFixed(3)}`;
 const off=s.unit==='C'&&/0 = off/.test(s.label)&&lo===0,a=cv.to(off?0.1:lo),b=cv.to(hi),st=s.unit==='C'?5:b-a>20?1:0.5;
 const up=x=>+(Math.ceil(x/st-1e-9)*st).toFixed(1),dn=x=>+(Math.floor(x/st+1e-9)*st).toFixed(1);return off?`off, or up to ${dn(b)}`:`${up(a)}-${dn(b)}`}
function field(s){if(!s)return'';const c=choices(s),cv=conv(s);const lim=c?'':limits(s,cv);const help=`<small>${[unitOf(s),lim].filter(Boolean).join(' · ')}</small>`;
 const input=c?`<select data-name="${s.name}">${c.map((t,i)=>`<option value="${i}">${t}</option>`).join('')}</select>`:`<input data-name="${s.name}"${cv?' data-conv="1"':''} inputmode="decimal" type="text">`;
 const label=c?s.label.replace(/\s*\([^)]*\d[^)]*\)\s*$/,''):s.label;  // a choice list shows its own options: drop "(0 ..., 1 ...)"
 const h=HELP[s.name],q=h?`<button class="q" data-help="${s.name}" aria-label="What is this?" aria-expanded="false">?</button>`:'';
 return `<div class="row" data-row="${s.name}"><span><span class="lab">${label}${q}</span>${help}</span>${input}</div>`
  +(h?`<div class="help hide" id="h-${s.name}" data-row="${s.name}"><p><b>What it is</b>${h[0]}</p><p><b>Typical</b>${h[1]}</p><p><b>Changing it</b>${h[2]}</p></div>`:'')}
const set=(name,value)=>post('/api/set',{name,value}).then(j=>{const i=info[name];if(j.ok){const x=j.applied/(i?i.div:1);toast((i?i.label:name)+': '+(i&&conv(i)?conv(i).to(x):x)+(i&&unitOf(i)?' '+unitOf(i):''));poll()}return j});
function build(){meta.tune.concat(meta.own).forEach(s=>info[s.name]=s);const used=new Set(HIDDEN);
 for(const [g,names] of Object.entries(GROUPS)){const el=$('g-'+g);if(!el)continue;el.innerHTML=names.map(n=>{used.add(n);return field(info[n])}).join('')}
 const other=Object.keys(info).filter(n=>!used.has(n));$('g-other').innerHTML=other.map(n=>field(info[n])).join('');$('c-other').classList.toggle('hide',!other.length);
 $('ssid').textContent=meta.ssid;$('build').textContent=meta.build;
 document.addEventListener('click',e=>{const b=e.target.closest('[data-help]');if(!b)return;e.preventDefault();const p=$('h-'+b.dataset.help),open=p.classList.toggle('hide');b.classList.toggle('on',!open);b.setAttribute('aria-expanded',String(!open))});
 document.querySelectorAll('[data-name]').forEach(e=>e.addEventListener('change',()=>set(e.dataset.name,e.dataset.conv?conv(info[e.dataset.name]).from(parseFloat(e.value)):e.value)));
 $('nav').innerHTML=TABS.map(([k,t])=>`<button data-tab="${k}">${t}${k==='diag'?'<span class="dot hide" id="diagdot"></span>':''}</button>`).join('');
 document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>show(b.dataset.tab));
 const nv=$('nav'),edge=()=>{nv.classList.toggle('l',nv.scrollLeft>4);nv.classList.toggle('r',nv.scrollLeft+nv.clientWidth<nv.scrollWidth-4)};nv.addEventListener('scroll',edge,{passive:true});addEventListener('resize',edge);
 document.querySelectorAll('.note').forEach(n=>{if(n.textContent.length<170)return;n.classList.add('cut');const m=document.createElement('button');m.className='more';m.type='button';m.textContent='More';
  m.onclick=()=>{const c=n.classList.toggle('cut');m.textContent=c?'More':'Less'};n.after(m)});
 tilePicker();show('live');edge();setTimeout(edge,400)}
function show(k){if(!TABS.some(t=>t[0]===k))k='live';tab=k;history.replaceState(null,'','#'+k);document.querySelectorAll('.tab').forEach(t=>t.classList.toggle('on',t.id==='t-'+k));
 document.querySelectorAll('[data-tab]').forEach(b=>{b.classList.toggle('on',b.dataset.tab===k);if(b.dataset.tab===k){const n=$('nav');n.scrollTo({left:b.offsetLeft-(n.clientWidth-b.offsetWidth)/2,behavior:'smooth'})}});if(k==='diag')loadCodes();if(k==='sys')loadSlots();armBar()}
// Armed, on any tab but Live (which has its own button): a bar under the tabs to disarm.
function armBar(){$('armbar').classList.toggle('hide',!(last&&last.armed&&tab!=='live'))}
const f=(v,d=1)=>v===null||v===undefined||isNaN(v)?'-':Number(v).toFixed(d);
// A readout tile, TunerStudio style: c is '' (normal), 'on' (working), 'w' (warning), 'a' (alarm), 'x' (no reading).
const ro=(label,value,c='')=>`<div class="ro ${c}"><b>${value}</b><span>${label}</span></div>`;
const lvl=(x,warn,alarm)=>x>=alarm?'a':x>=warn?'w':'';
// The Live tiles, in order; the ones hidden with Tiles are kept on this phone.
const TILES=[['boost','Boost'],['rpm','Engine speed'],['pre','Pre-injection temp'],['post','Post-injection temp'],['line','Line pressure'],['flow','Flow'],
 ['duty','Pump duty'],['amps','Pump current'],['supply','Supply'],['tank','Tank left'],['on','Pulse on-time'],['used','Used this drive'],['codes','Fault codes'],['spray','Spray time']];
let tilesHidden=JSON.parse(localStorage.getItem('tileshide')||'[]');
function tilePicker(){$('tilechk').innerHTML=TILES.map(([k,t])=>`<label class="chk"><input type="checkbox" data-tile="${k}"${tilesHidden.includes(k)?'':' checked'}> ${t}</label>`).join('');
 document.querySelectorAll('[data-tile]').forEach(c=>c.onchange=()=>{tilesHidden=TILES.map(t=>t[0]).filter(k=>!document.querySelector(`[data-tile="${k}"]`).checked);
  localStorage.setItem('tileshide',JSON.stringify(tilesHidden));if(last)render(last)})}
const tile=(l,v,c='')=>`<div class="t"><span>${l}</span><b class="${c}">${v}</b></div>`;
function render(s){last=s;logSample(s);const v=s.values,st=s.state;
 $('state').textContent=st;$('stbox').className='ro '+(st==='fault'?'a':st==='spraying'||st==='pump test'?'on':st==='armed'?'w':'');
 $('pill').textContent=st.toUpperCase();$('pill').style.color=st==='fault'?'var(--bad)':st==='not armed'?'var(--dim)':st==='armed'?'var(--warn)':'var(--ok)';
 $('hold').textContent=st==='armed'||st==='not armed'?s.hold:st==='fault'?'see below':'';$('fault').textContent=s.fault;
 $('arm').textContent=s.armed?'Disarm':'Arm';$('arm').className='arm '+(s.armed?'d':'p');armBar();
 {const e=$('v12'),x=s.supply_v;e.textContent=x<6?'NO 12 V (USB only)':f(x)+' V';e.className=x<6||x<10.5||x>16.5?'bad':x<11.5||x>15.5?'warn':'ok'}

 const left=s.flow.left_ml,line=v.map_from!=1&&v.line_sensor_psi>0,amax=v.pump_amps_max||10,sv=s.supply_v;
 const T={boost:ro('Boost (PSI)',s.map_ok?f(s.boost_psi):'--',!s.map_ok?'x':s.boost_psi>(v.full_psi||20)*1.15?'w':s.boost_psi>=v.start_psi?'on':''),
  rpm:ro('Engine Speed (RPM)',s.rpm_ok?s.rpm:'--',s.rpm_ok?'':'x'),
  pre:ro(s.pre_c===null&&s.ecu_iat!==null?'Intake Temp (°F)':'Pre-Inj Temp (°F)',s.pre_c===null?(s.ecu_iat===null?'--':f(cToF(s.ecu_iat),0)):f(cToF(s.pre_c),0),s.pre_c===null&&s.ecu_iat===null?'x':lvl(s.pre_c===null?s.ecu_iat:s.pre_c,v.hot_from_c||45,v.hot_full_c||70)),
  post:ro('Post-Inj Temp (°F)',s.post_c===null||s.post_c===undefined?'--':f(cToF(s.post_c),0),s.post_c===null||s.post_c===undefined?'x':s.pre_c!==null&&s.post_c<s.pre_c-2?'on':''),
  line:line?ro('Line Pressure (PSI)',s.line_psi===null?'--':f(s.line_psi,0),s.line_psi===null?'x':s.line_psi>v.line_max_psi||(s.duty>0&&s.line_psi<v.line_min_psi&&s.on_ms!==0)?'a':s.line_psi>v.line_max_psi*0.9?'w':s.duty>0?'on':''):'',
  flow:ro('Flow (ML/MIN)',f(s.flow.ml_min,0),s.flow.ml_min>0?'on':''),
  duty:ro(v.pump_drive==1?'Pump PWM (%)':'Pump Duty (%)',f(s.duty,0),s.duty>0?'on':''),amps:ro('Pump Current (A)',f(s.amps,1),lvl(s.amps,amax*0.8,amax)),
  supply:ro('Supply (V)',sv<6?'USB':f(sv),sv<10.5||sv>16.5?'a':sv<11.5||sv>15.5?'w':''),
  tank:ro('Tank Left (L)',s.tank_low?'LOW':left>=0?f(left/1000,2):'--',s.tank_low?'a':left>=0&&left<s.flow.tank_ml*0.15?'w':left>=0?'':'x'),
  on:v.pump_drive==1?'':ro('Pulse On (MS)',s.on_ms?s.on_ms:'0',s.on_ms?'on':''),used:ro('Used This Drive (ML)',f(s.flow.drive_ml,0)),
  codes:ro('Fault Codes',s.codes.faults+s.codes.warnings,s.codes.faults?'a':s.codes.warnings?'w':''),
  spray:ro('Spray Time (SEC)',f(s.wd.run_ms/1000,1),s.wd.run_ms>s.wd.run_limit_ms*0.8?'w':'')};
 const tiles=TILES.map(t=>t[0]).filter(k=>T[k]&&!tilesHidden.includes(k)).map(k=>T[k]);
 if(tiles.length%2)tiles.push('<div class="ro x"></div>');   // An even count: the grid never ends on a hole
 $('gauges').innerHTML=tiles.join('');
 const pwm=v.pump_drive==1;document.querySelectorAll('.row[data-row]').forEach(r=>{const n=r.dataset.row;if(PULSE_ONLY.includes(n)||PWM_ONLY.includes(n)){const off=PWM_ONLY.includes(n)!==pwm;r.classList.toggle('hide',off);if(off){const h=$('h-'+n);if(h)h.classList.add('hide')}}});
 $('savebar').classList.toggle('hide',!s.unsaved);$('clear').classList.toggle('hide',!s.fault);
 const c=s.can;$('source').innerHTML=!c.up?'<span class="bad">CAN not running.</span>':c.bus_off?'<span class="bad">CAN bus-off: check CAN H / CAN L and the speed.</span>'
  :(v.source==0?'No engine data on CAN: a MAP sensor alone, so no engine-speed gate and no dose limit.':c.frames?`<span class="ok">Hearing the engine: ${c.frames} frames, last ${c.age_ms} ms ago.</span>`
  :'<span class="warn">Nothing heard from the engine yet. Check the wiring, the ECU and the CAN speed; for OBD-II, the ignition must be on.</span>')+` ${c.kbit} kbit/s${c.listen?', listening only':''}.`
  +(v.source>=2&&v.map_from==0&&!s.map_ok&&s.rpm_ok?' <span class="warn">The car answers but gives no manifold pressure: fit a MAP sensor and choose it under Hardware.</span>':'');
 const mode=v.map_from==1?'map':v.line_sensor_psi>0?'line':'none';document.querySelectorAll('#pin [data-p]').forEach(b=>b.classList.toggle('on',b.dataset.p===mode));
 $('p-line').classList.toggle('hide',mode!=='line');$('p-map').classList.toggle('hide',mode!=='map');
 if(document.activeElement!==$('lrange'))$('lrange').value=[100,150,200,250,300].includes(v.line_sensor_psi)?String(v.line_sensor_psi):'c';
 $('pinnote').innerHTML=mode==='line'?(s.line_psi===null?'<span class="warn">No reading from the transducer: check its wiring (5 V, signal, ground).</span>':`Reading ${f(s.line_psi,0)} PSI. Pressure checks and the flow from pressure are on.`)
  :mode==='map'?'Manifold pressure from the sensor; engine speed still from CAN. No line pressure checks.':'No sensor on the pressure input: no line pressure checks, and flow is taken from the nozzle figure.';
 $('nzpsi').innerHTML=s.flow.test_psi!==null?`Line pressure in the last test: <b>${f(s.flow.test_psi,0)} PSI</b>. It is stored with the measurement.`:(mode==='line'?'The last test\'s line pressure shows here once one has run.':'');
 $('fluid').innerHTML=tile('Flow now',f(s.flow.ml_min,0)+' ML/MIN')+tile('Used since filled',f(s.flow.used_ml/1000,2)+' L')+tile('Left',left>=0?f(left/1000,2)+' L':'set the tank size',left>=0&&left<s.flow.tank_ml*0.15?'warn':'')+tile('This drive',f(s.flow.drive_ml,0)+' ml');
 $('tankbar').style.width=(left>=0&&s.flow.tank_ml>0?Math.round(100*left/s.flow.tank_ml):0)+'%';
 $('valvetiles').innerHTML=tile('Valve',s.valve_open?'OPEN':'shut',s.valve_open?'ok':'')+tile('Pump',f(s.duty,0)+' %');
 {const b=s.bench||{on:0,pump:0,valve:0,left_s:0},pon=b.on&&b.pump>0,von=b.on&&b.valve;
  $('bvalve').textContent='Valve: '+(von?'OPEN':'shut');$('bvalve').classList.toggle('ok',!!von);
  $('bpump').textContent='Pump: '+(pon?'ON '+b.pump+' %':'off');$('bpump').classList.toggle('ok',!!pon);
  $('bprime').textContent=b.on&&b.prime?'Priming...':'Prime the line';$('bprime').classList.toggle('ok',!!(b.on&&b.prime));$('b12').classList.toggle('hide',s.supply_v>=6);
  const L=b.last;
  $('btiles').innerHTML=b.on||!L?tile('Pump current',f(s.amps,2)+' A')+tile('Line pressure',s.line_psi===null?'--':f(s.line_psi,0)+' PSI')
   +tile('Supply',s.supply_v<6?'USB only':f(s.supply_v,1)+' V',s.supply_v<11?'bad':'')+tile('Time left',b.on?b.left_s+' SEC':'--')
   :tile('Last: pump peak / end',f(L.amps_peak,2)+' / '+f(L.amps_end,2)+' A')+tile('Last: line peak / end',L.psi_peak===null?'--':f(L.psi_peak,0)+' / '+f(L.psi_end,0)+' PSI')
   +tile('Last: lowest supply',f(L.v_min,1)+' V',L.v_min<11?'bad':'')+tile('Last: ran',f(L.s,1)+' SEC');
  $('bwhy').innerHTML=!b.on&&L?`Last run ended: <b>${L.why}</b>. Switch something on for live readings.`:'';}
 {const h=s.health;if(h){const ko={passed:'ok','no pressure':'bad',running:'warn'}[h.keyon]||'';
  $('health').innerHTML=tile('Key-on check',h.keyon==='passed'?`OK ${h.keyon_psi} PSI`:h.keyon==='no pressure'?`NO PRESSURE (${h.keyon_psi})`:h.keyon==='not run'?'not run':h.keyon,ko)
   +tile('Line holds',h.leak?'LEAKING':h.hold_checks?`OK (${h.hold_from}→${h.hold_to} PSI)`:'not yet',h.leak?'bad':h.hold_checks?'ok':'')
   +tile('Pump usual',h.usual_a===null?`learning ${h.learn_s}/30 s`:h.usual_a+' A')
   +tile('This drive',h.drive_a===null?'--':h.drive_a+' A',h.trend==1||h.trend==2?'warn':'');
  $('healthnote').innerHTML=h.trend==1?'<span class="warn">The pump draws over 30 % more than usual: check the filter and nozzle.</span>':h.trend==2?'<span class="warn">The pump draws over 30 % less than usual: a worn pump, or air in the line.</span>':h.keyon==='not run'?'The key-on check did not run this time: no line sensor, the engine was running, or something else was.':''}}
 $('amptiles').innerHTML=tile('Now',f(s.amps,2)+' A')+tile('Typical at full',s.amps_avg===null?'not yet':f(s.amps_avg,2)+' A')+tile('Peak',f(s.amps_peak,2)+' A');
 const w=s.wd;$('wd').innerHTML=tile('Watchdog fault',w.fault||'none',w.fault?'bad':'ok')+tile('CAN task',w.task_ok?'running':'STOPPED',w.task_ok?'ok':'bad')
  +tile('Late passes',w.late+' (worst '+w.worst_ms+' ms)')+tile('Keeper trips',w.keeper,w.keeper?'warn':'')+tile('Spray budget',f(w.run_ms/1000,1)+' / '+f(w.run_limit_ms/1000,0)+' s')
  +tile('Memory',Math.round(w.heap/1024)+' KB (min '+Math.round(w.heap_min/1024)+')',w.heap_min<24576?'warn':'')+tile('Stack left',w.stack_loop+' / '+w.stack_can+' B');
 const k=s.codes;$('diagdot').classList.toggle('hide',!(k.faults||k.warnings));
 $('codesnote').textContent=(k.faults||k.warnings)?`${k.faults} fault(s) and ${k.warnings} warning(s) present now.`:'Nothing present now.';
 if(tab==='diag'&&k.events!==codesSeen)loadCodes();
 $('wifinote').innerHTML=s.wifi_default?'<span class="warn">Still on the default password <b>watermeth</b>: set your own below.</span> The page is at http://192.168.4.1.':'Your own password is set. The page is at http://192.168.4.1.';
 $('boardpass').classList.toggle('hide',!!s.wifi_default);
 $('since').textContent=`Up ${s.uptime_s} s (power-up ${k.power_ups}); last reset: ${s.reset}; crashes this ignition cycle: ${s.crashes}; pump faults: ${s.trips}.`;
 if(s.upload)$('upnote').textContent=s.upload;
 document.querySelectorAll('[data-name]').forEach(e=>{if(document.activeElement===e)return;const x=v[e.dataset.name];if(x!==undefined)e.value=e.dataset.conv?String(conv(info[e.dataset.name]).to(x)):String(x)})}
async function poll(){const c=new AbortController(),t=setTimeout(()=>c.abort(),1500);
 try{const r=await fetch('/api/state',{signal:c.signal});render(await r.json())}catch(e){$('state').textContent='no connection';$('stbox').className='ro x';$('pill').textContent='OFFLINE';$('pill').style.color='var(--warn)'}clearTimeout(t)}
// About four readings a second: the next asks only once the last has answered, so a slow link never piles up requests.
async function loop(){const t=Date.now();if(!document.hidden)await poll();setTimeout(loop,Math.max(60,250-(Date.now()-t)))}
async function loadCodes(){try{const j=await(await fetch('/api/codes')).json();codesSeen=last?last.codes.events:-1;
 $('codes').innerHTML=j.codes.length?j.codes.map(c=>`<div class="code s${c.severity}"><div class="h"><span class="id">${c.id}</span><span>${c.text}</span>${c.active?'<span class="now">NOW</span>':''}</div>
 <div class="note">${c.action}. Seen ${c.count}×; first at power-up ${c.first[0]} ${c.first[1]} s, last at power-up ${c.last[0]} ${c.last[1]} s.</div>
 <div class="ff">At the last: boost ${f(c.freeze.boost_psi)} PSI · ${c.freeze.rpm} RPM · pump ${c.freeze.duty} % ${f(c.freeze.amps,2)} A · line ${f(c.freeze.line_psi,0)} PSI · ${f(c.freeze.supply_v,2)} V · air ${Math.round(cToF(c.freeze.air_c))} °F</div></div>`).join('')
 :'<p class="note ok">No codes stored.</p>'}catch(e){}}
async function loadSlots(){try{const j=await(await fetch('/api/profiles')).json();
 $('slots').innerHTML=j.map((p,i)=>`<div class="slot"><input value="${p.name.replace(/"/g,'')}" maxlength="20" id="sn${i}"><div class="note">${p.used?`start ${p.start_psi} · full ${p.full_psi} PSI · ${p.meth_pct} % meth · ${p.drive==1?'PWM':'pulses'}`:'empty'}</div>
 <div class="btns"><button class="sm" data-save="${i}">Save current</button>${p.used?`<button class="sm p" data-load="${i}">Load</button>`:''}</div></div>`).join('');
 document.querySelectorAll('[data-save]').forEach(b=>b.onclick=async()=>{const i=b.dataset.save;if((await post('/api/profile',{op:'save',slot:i,name:$('sn'+i).value})).ok){toast('Profile saved');loadSlots()}});
 document.querySelectorAll('[data-load]').forEach(b=>b.onclick=async()=>{const i=b.dataset.load;if((await post('/api/profile',{op:'load',slot:i})).ok){toast('Profile loaded and kept');poll()}})}catch(e){}}
$('arm').onclick=()=>post('/api/action',{a:last&&last.armed?'disarm':'arm'}).then(poll);
let bduty=100;
function bench(pump,valve){post('/api/bench',{pump:pump?bduty:0,valve:valve?1:0}).then(poll)}
$('bvalve').onclick=()=>{const b=last&&last.bench||{};bench(b.on&&b.pump>0,!(b.on&&b.valve))};
$('bpump').onclick=()=>{const b=last&&last.bench||{};bench(!(b.on&&b.pump>0),b.on&&b.valve)};
$('boff').onclick=()=>bench(false,false);
$('bprime').onclick=()=>{const b=last&&last.bench||{};if(b.on&&b.prime){bench(false,false);return}post('/api/bench',{prime:1}).then(poll)};
$('relearn').onclick=()=>{if(confirm('Forget the pump\'s usual current and learn it again over the next 30 s of spraying?'))post('/api/action',{a:'relearn'}).then(j=>{if(j.ok)toast('Learning the pump\'s current again');poll()})};
$('armbar').onclick=()=>post('/api/action',{a:'disarm'}).then(poll);
$('tilesbtn').onclick=()=>{$('tilepick').classList.toggle('hide');tilePicker()};$('tiledone').onclick=()=>$('tilepick').classList.add('hide');
$('tileall').onclick=()=>{tilesHidden=[];localStorage.setItem('tileshide','[]');tilePicker();if(last)render(last)};
$('bduty').onclick=e=>{const d=e.target.dataset.d;if(!d)return;bduty=+d;$('bduty').querySelectorAll('button').forEach(x=>x.classList.toggle('on',x===e.target));const b=last&&last.bench||{};if(b.on&&b.pump>0)bench(true,b.valve)};
$('test').onclick=()=>post('/api/action',{a:'test',s:3}).then(poll);$('stop').onclick=()=>post('/api/action',{a:'stop'}).then(poll);
$('clear').onclick=$('clear2').onclick=()=>post('/api/action',{a:'clear'}).then(j=>{if(j.ok)toast('Faults cleared');poll()});
$('clearcodes').onclick=()=>{if(confirm('Clear every stored code?'))post('/api/action',{a:'clear_codes'}).then(()=>{loadCodes();poll()})};
$('save').onclick=()=>post('/api/action',{a:'save'}).then(j=>{if(j.ok)toast('Saved (written once away from boost)');poll()});
$('revert').onclick=()=>post('/api/action',{a:'revert'}).then(j=>{if(j.ok)toast('Back to the saved settings');poll()});
$('defaults').onclick=()=>{if(confirm('Every setting back to its default? (Save settings keeps it.)'))post('/api/action',{a:'defaults'}).then(poll)};
$('refilled').onclick=()=>post('/api/action',{a:'refilled'}).then(j=>{if(j.ok)toast('Fluid count reset');poll()});
$('nzuse').onclick=()=>set('nozzle_ml_min',Number($('nzsize').value)*Number($('nzcount').value));
$('nztest').onclick=()=>post('/api/action',{a:'test',s:$('nzsecs').value}).then(poll);
$('nzmeasured').onclick=async()=>{const g=parseFloat($('nzgrams').value);if(!(g>0)){toast('Enter the grams caught');return}
 await set('nozzle_ml_min',Math.round(g/Number($('nzsecs').value)*60));if(last&&last.flow.test_psi!==null)await set('nozzle_rated_psi',Math.round(last.flow.test_psi))};
document.querySelectorAll('[data-mix]').forEach(b=>b.onclick=()=>set('meth_pct',b.dataset.mix));
document.querySelectorAll('#pin [data-p]').forEach(b=>b.onclick=async()=>{const p=b.dataset.p;
 if(p==='map'){await set('map_from',1);return}await set('map_from',0);
 if(p==='none')await set('line_sensor_psi',0);else if(!last||!last.values.line_sensor_psi)await set('line_sensor_psi',250)});
$('lrange').onchange=()=>{const x=$('lrange').value;if(x==='c'){const y=prompt('Transducer range, PSI at 4.5 V');if(y)set('line_sensor_psi',y)}else set('line_sensor_psi',x)};
$('setpass').onclick=()=>post('/api/wifi',{password:$('pass').value}).then(j=>{if(j.ok){toast('Password set: used from the next power-up');$('pass').value=''}});
$('boardpass').onclick=()=>{if(confirm('Go back to the default password "watermeth" from the next power-up?'))post('/api/wifi',{board:1}).then(j=>{if(j.ok)toast('Back to watermeth from the next power-up')})};
$('export').onclick=()=>{if(!last)return;const v={...last.values};delete v.armed;const blob=new Blob([JSON.stringify({format:'watermeth-pcb-settings',version:1,values:v},null,1)],{type:'application/json'});
 const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download='watermeth-settings.json';a.click()};
$('import').onchange=async e=>{const file=e.target.files[0];if(!file)return;let j;try{j=JSON.parse(await file.text())}catch(x){$('importnote').textContent='Not a settings file.';return}
 if(!j||j.format!=='watermeth-pcb-settings'||!j.values){$('importnote').textContent='Not a settings file from this board.';return}
 // A MAP sensor preset last: setting its two points by hand marks the sensor "your own".
 const entries=Object.entries(j.values).sort((a,b)=>(a[0]==='map_sensor')-(b[0]==='map_sensor'));
 let n=0,bad=0;for(const[k,x]of entries){if(k==='armed'||!info[k])continue;const r=await post('/api/set',{name:k,value:x});r.ok?n++:bad++;$('importnote').textContent=`Restoring... ${n}`}
 $('importnote').textContent=`Restored ${n} settings${bad?`, ${bad} refused`:''}. Save settings keeps them.`;poll()};
// A firmware file's own version (its WMFW-VERSION text) and board mark, read before installing.
const verNums=v=>(v||'').split(/[ +]/)[0].split('.').map(Number);
function verCmp(a,b){const x=verNums(a),y=verNums(b);for(let i=0;i<3;i++){if((x[i]||0)!==(y[i]||0))return(x[i]||0)-(y[i]||0)}return 0}
let fwInfo=null;
$('fw').onchange=async()=>{const file=$('fw').files[0];fwInfo=null;$('fwver').textContent='--';$('fwnote').textContent='';if(!file)return;
 const text=new TextDecoder('latin1').decode(await file.arrayBuffer()),m=/WMFW-VERSION=([0-9.+]+ [0-9a-z+]+)/.exec(text);
 const mine=text.includes('WMPCB-REVD-STANDALONE-IMAGE');fwInfo={ver:m?m[1]:null,mine};$('fwver').textContent=m?m[1]:'unknown';
 $('fwnote').innerHTML=!mine?'<span class="bad">Not firmware for this board: the board will refuse it.</span>':!m?'<span class="warn">An older file with no version in it.</span>'
  :m[1]===meta.build?'<span class="warn">The same firmware as running.</span>':verCmp(m[1],meta.build)<0?'<span class="warn">Older than the running firmware.</span>':'<span class="ok">Ready to install.</span>'};
$('upload').onclick=async()=>{const file=$('fw').files[0];if(!file)return;
 if(fwInfo&&fwInfo.mine&&fwInfo.ver&&(fwInfo.ver===meta.build||verCmp(fwInfo.ver,meta.build)<0)&&!confirm(`Install ${fwInfo.ver} over the running ${meta.build}?`))return;
 $('upnote').textContent='Installing...';const body=new FormData();body.append('fw',file);
 const r=await fetch('/update',{method:'POST',body}).catch(()=>null);const j=r?await r.json().catch(()=>({})):{};
 $('upnote').textContent=j.ok?'Installed: the board restarts into it, and keeps it once it has run a minute.':'Refused: '+(j.problem||'no answer')};
// ---- Data log: on the phone, from the readings the page already gets (4 a second) ----
// Record / Stop by hand, or Auto: every boost pull, with the 5 s before it and 5 s after.
// Downloads as a MegaLogViewer / TunerStudio .msl (tab-separated, names then units) or CSV.
const LOGCOLS=[['Time','s',r=>r.t.toFixed(2)],['Boost','PSI',r=>f(r.boost)],['RPM','RPM',r=>r.rpm],['PreInjTemp','F',r=>f(r.pre,0)],['PostInjTemp','F',r=>f(r.post,0)],
 ['LinePressure','PSI',r=>f(r.line,0)],['Flow','ml/min',r=>f(r.flow,0)],['PumpDuty','%',r=>f(r.duty,0)],['PumpCurrent','A',r=>f(r.amps,2)],['Valve','',r=>r.valve],
 ['OnTime','ms',r=>r.on],['Supply','V',r=>f(r.supply,2)],['TankLeft','L',r=>f(r.tank,2)],['Spraying','',r=>r.spray],['State','',r=>r.state]];
const LOGMAX=14400;   // An hour at 4 a second
let logRows=[],logOn=false,logT0=0,logStart=null,logPre=[],logAfter=0,logAuto=localStorage.getItem('logauto')==='1';
function logRow(s,t){const v=s.values,c=x=>x===null||x===undefined?null:cToF(x);
 return{t,boost:s.map_ok?s.boost_psi:null,rpm:s.rpm_ok?s.rpm:'',pre:c(s.pre_c===null?s.ecu_iat:s.pre_c),post:c(s.post_c),line:s.line_psi,flow:s.flow.ml_min,duty:s.duty,amps:s.amps,
  valve:s.valve_open?1:0,on:s.on_ms||0,supply:s.supply_v,tank:s.flow.left_ml>=0?s.flow.left_ml/1000:null,spray:s.state==='spraying'||s.state==='pump test'?1:0,state:s.state}}
function logStartNow(){if(!logRows.length){logT0=logPre.length?logPre[0].ms:Date.now();logStart=new Date(logT0)}logOn=true;
 for(const r of logPre)logRows.push(Object.assign({},r,{t:(r.ms-logT0)/1000}));logPre=[];logShow()}
function logStopNow(){logOn=false;logAfter=0;logShow()}
function logSample(s){const now=Date.now(),spraying=s.state==='spraying'||s.state==='pump test';
 if(logAuto){if(spraying){logAfter=now+5000;if(!logOn)logStartNow()}else if(logOn&&logAfter&&now>logAfter)logStopNow()}
 if(logOn){if(logRows.length>=LOGMAX){logStopNow();toast('Log full (an hour): download it, then clear');return}logRows.push(logRow(s,(now-logT0)/1000))}
 else if(logAuto){const r=logRow(s,0);r.ms=now;logPre.push(r);while(logPre.length&&now-logPre[0].ms>5000)logPre.shift()}
 if(logOn&&logRows.length%4===0)logShow()}
function logShow(){const n=logRows.length,secs=n?logRows[n-1].t:0;$('logrec').textContent=logOn?'Stop':'Record';$('logrec').classList.toggle('on',logOn);
 $('pill').classList.toggle('rec',logOn);
 $('lognote').textContent=n?`${logOn?'Recording':logAuto?'Waiting for boost':'Stopped'}: ${n} rows, ${Math.floor(secs/60)}:${String(Math.floor(secs%60)).padStart(2,'0')} of log.`
  :logAuto?'Waiting for boost: each pull is recorded with the 5 s before it and 5 s after.':'Records every reading (4 a second) on this phone while the page is open and the screen on.';
 ['logmsl','logcsv','logclear'].forEach(id=>$(id).disabled=!n)}
function logFile(ext,text){const d=logStart||new Date(),z=x=>String(x).padStart(2,'0');const a=document.createElement('a');
 a.href=URL.createObjectURL(new Blob([text],{type:'text/plain'}));a.download=`watermeth-${d.getFullYear()}${z(d.getMonth()+1)}${z(d.getDate())}-${z(d.getHours())}${z(d.getMinutes())}.${ext}`;a.click()}
$('logrec').onclick=()=>{if(logOn){logAuto=false;$('logauto').checked=false;localStorage.setItem('logauto','0');logStopNow()}else logStartNow()};
$('logauto').checked=logAuto;$('logauto').onchange=e=>{logAuto=e.target.checked;localStorage.setItem('logauto',logAuto?'1':'0');if(!logAuto&&logOn&&logAfter)logStopNow();logShow()};
$('logmsl').onclick=()=>{const out=['"Water/meth controller log"',`"Capture Date: ${(logStart||new Date()).toString()}"`,'',LOGCOLS.map(c=>c[0]).join('\t'),LOGCOLS.map(c=>c[1]).join('\t')];
 for(const r of logRows)out.push(LOGCOLS.map(c=>{const x=c[2](r);return x==='-'||x===null?'':x}).join('\t'));logFile('msl',out.join('\n')+'\n')};
$('logcsv').onclick=()=>{const out=[LOGCOLS.map(c=>c[0]+(c[1]?` (${c[1]})`:'')).join(',')];
 for(const r of logRows)out.push(LOGCOLS.map(c=>{const x=c[2](r);return x==='-'||x===null?'':x}).join(','));logFile('csv',out.join('\n')+'\n')};
$('logclear').onclick=()=>{if(logRows.length&&!confirm('Clear the log? Download it first to keep it.'))return;logRows=[];logStart=null;logOn=false;logShow()};
logShow();
// The phone's Wi-Fi sign-in window (iPhone's has no "Safari" in its name; Android's is a "wv" web view)
// cannot download or upload files: say so where it matters.
{const ua=navigator.userAgent;if((/iPhone|iPad|iPod/.test(ua)&&!/Safari\//.test(ua))||/; wv\)/.test(ua)||/CaptiveNetworkSupport/.test(ua))
 document.querySelectorAll('.cpwarn:not(#b12)').forEach(e=>e.classList.remove('hide'))}
fetch('/api/meta').then(r=>r.json()).then(m=>{meta=m;build();loop()});
</script></body></html>)HTML";

} // namespace web_ui

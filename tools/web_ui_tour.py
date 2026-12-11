"""Records a phone-sized tour of the PCB web page (preview/index.html, simulated board) as a .webm.

    python tools/web_ui_tour.py preview/index.html tour.webm     # Needs playwright and Chrome
"""
import shutil
import sys
import time
from pathlib import Path

from playwright.sync_api import sync_playwright

PAGE = Path(sys.argv[1]).resolve().as_uri()
OUT = Path(sys.argv[2]).resolve()
W, H = 390, 844

OVERLAY = r"""
(() => {
 const st=document.createElement('style');st.textContent=`
 #cap{position:fixed;left:10px;right:10px;bottom:46px;z-index:100;background:#000d;color:#fff;border-left:4px solid #f2a900;
  padding:10px 14px;font:800 17px/1.25 Barlow,sans-serif;letter-spacing:.03em;text-transform:uppercase;transition:opacity .3s;opacity:0;pointer-events:none}
 #cap small{display:block;font:600 13px/1.35 Barlow,sans-serif;text-transform:none;letter-spacing:.01em;color:#ccc;margin-top:3px}
 .tap{position:fixed;z-index:101;width:44px;height:44px;margin:-22px 0 0 -22px;border-radius:50%;background:#f2a90066;border:3px solid #f2a900;pointer-events:none;animation:tap .6s ease-out forwards}
 @keyframes tap{from{transform:scale(.4);opacity:1}to{transform:scale(1.4);opacity:0}}`;
 document.head.appendChild(st);const c=document.createElement('div');c.id='cap';document.body.appendChild(c);
 window.__cap=(t,s)=>{c.innerHTML=t+(s?`<small>${s}</small>`:'');c.style.opacity=t?1:0};
 window.__tap=(x,y)=>{const d=document.createElement('div');d.className='tap';d.style.left=x+'px';d.style.top=y+'px';document.body.appendChild(d);setTimeout(()=>d.remove(),700)};
})();
"""


def main():
    vid_dir = OUT.parent / 'raw'
    shutil.rmtree(vid_dir, ignore_errors=True)
    with sync_playwright() as p:
        browser = p.chromium.launch(channel='chrome')
        ctx = browser.new_context(viewport={'width': W, 'height': H}, device_scale_factor=2, is_mobile=True, has_touch=True,
                                  record_video_dir=str(vid_dir), record_video_size={'width': W, 'height': H})
        page = ctx.new_page()
        # The simulated engine runs on Date.now: an offset lets the tour skip ahead to the next boost pull.
        page.add_init_script("(()=>{const real=Date.now.bind(Date);window.__off=0;window.__t0=real();Date.now=()=>real()+window.__off})()")
        page.goto(PAGE)
        page.evaluate("localStorage.clear()")
        page.reload()
        page.wait_for_selector('#gauges .ro')
        page.evaluate(OVERLAY)

        def cap(t, s=''):
            page.evaluate("([t,s])=>__cap(t,s)", [t, s])

        def wait(s):
            page.wait_for_timeout(int(s * 1000))

        def tap(sel):
            el = page.locator(sel).first
            el.scroll_into_view_if_needed()
            b = el.bounding_box()
            page.evaluate("([x,y])=>__tap(x,y)", [b['x'] + b['width'] / 2, b['y'] + b['height'] / 2])
            wait(0.25)
            el.click()

        def scroll_to(sel, block='start'):
            page.evaluate("([s,b])=>document.querySelector(s).scrollIntoView({behavior:'smooth',block:b})", [sel, block])
            wait(0.9)

        def top():
            page.evaluate("scrollTo({top:0,behavior:'smooth'})")
            wait(0.8)

        def pull_in(seconds):
            # The simulated engine pulls to full boost when (t mod 30) reaches 14: start one `seconds` from now.
            page.evaluate("s=>{const t=(Date.now()-__t0)/1000;let d=((14-s)-(t%30))%30;if(d<0)d+=30;__off+=d*1000}", seconds)

        def tab(name):
            tap(f'[data-tab="{name}"]')
            wait(0.4)

        # 1. Live
        wait(0.8)
        cap('Water/meth controller', 'The board\'s own web page, from your phone over its Wi-Fi')
        wait(3)
        cap('Live readouts', 'TunerStudio-style tiles, about 4 readings a second. The colour is the alarm.')
        wait(3.5)
        scroll_to('#gauges .ro:nth-child(9)', 'center')
        cap('Everything in PSI and °F', 'Line pressure, flow, pump current, supply, tank, faults')
        wait(3)
        scroll_to('#logrec', 'center')
        cap('Data log on the phone', 'Auto mode records every boost pull, with 5 s before and after')
        wait(1.2)
        tap('#logauto')
        wait(2)
        top()
        pull_in(2.5)
        cap('Waiting for boost...', 'Armed: sprays from the start boost set in Tuning')
        wait(4.2)
        cap('Boost pull', 'Spraying: boost, pump, flow and line pressure light up green')
        wait(5)
        scroll_to('#gauges .ro:nth-child(5)', 'center')
        cap('Boost pull', 'Pre-injection vs post-injection temperature: the spray cools the charge')
        wait(4.5)
        scroll_to('#logrec', 'center')
        cap('Logged', 'Download as a MegaLogViewer / TunerStudio .msl, or CSV')
        wait(3.5)

        # 2. Tuning with help
        top()
        tab('tune')
        cap('Tuning', 'Every setting with its unit and limits')
        wait(2.5)
        scroll_to('[data-row="start_psi"]', 'start')
        tap('[data-help="start_psi"]')
        cap('Built-in help on every setting', 'What it is, typical values, and what changing it does')
        wait(4.5)
        tap('[data-help="start_psi"]')
        wait(0.5)
        inp = '[data-name="full_psi"]'
        tap(inp)
        page.fill(inp, '16')
        page.press(inp, 'Enter')
        page.locator(inp).blur()
        cap('Change a value', 'Applied at once; Save keeps it through power cycles')
        wait(2.5)
        tap('#save')
        wait(2)
        scroll_to('#g-much', 'start')
        cap('How much to spray', 'Full-on pulses or PWM, on-time per cycle, ramp, limits')
        wait(3)

        # 3. Nozzle & fluid
        top()
        tab('nozzle')
        cap('Nozzle & fluid', 'Size the nozzle from its rating, or measure it with a test spray')
        wait(3.5)
        scroll_to('#fluid', 'center')
        cap('Fluid count', 'Methanol mix, and how much is left in the tank')
        wait(3)

        # 4. Hardware
        top()
        tab('hw')
        cap('Hardware', 'Line pressure transducer or MAP sensor, solenoid valve, pump current')
        wait(3.5)
        scroll_to('#amptiles', 'center')
        cap('Pump protection', 'Short, over-current, open and stuck-on checks, measured every pass')
        wait(3.5)

        # 5. Diagnostics
        top()
        tab('diag')
        cap('Diagnostics', 'Trouble codes with freeze frames, kept through power cycles')
        wait(4)
        scroll_to('#wd', 'center')
        cap('Watchdogs', 'Independent safety checks on both cores')
        wait(3)

        # 6. System
        top()
        tab('sys')
        cap('Tune profiles', 'Street, track, race, winter: save and load in one tap')
        wait(3.5)
        scroll_to('#fw', 'center')
        cap('Firmware updates', 'From the phone over Wi-Fi, or over CAN; the wrong image is refused')
        wait(4)

        # 7. Back to Live for one more pull
        top()
        tab('live')
        pull_in(1.5)
        cap('Back to Live', '')
        wait(3)
        cap('Water/meth controller PCB', 'Rev D · XIAO ESP32-S3 · stand-alone or Frogdash CAN')
        wait(5)
        cap('')
        wait(0.5)

        video = page.video.path()
        ctx.close()
        browser.close()
    shutil.move(video, OUT)
    shutil.rmtree(vid_dir, ignore_errors=True)
    print(OUT, OUT.stat().st_size, 'bytes')


if __name__ == '__main__':
    main()

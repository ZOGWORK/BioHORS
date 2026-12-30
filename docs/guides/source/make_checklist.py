"""Builds docs/guides/Daniel-Checklist.pdf (A4): tick boxes by subsystem, hardware then TeleOp then auto. Page numbers come
from make_guide.py, so run both after changing either. python3 docs/guides/source/make_checklist.py [msedge|chrome]"""
import sys
import make_guide as g

NUM = {t: i for i, (_, t, _, _) in enumerate(g.pages, 2)}
def pg(start):   # the guide page whose title starts with this
    hits = [n for t, n in NUM.items() if t.startswith(start)]
    assert len(hits) == 1, (start, hits)
    return str(hits[0])
K, T, B = g.K, g.table, '<span class="blank"></span>'
def tick(t): return f'<div class="i"><u></u><div>{t}</div></div>'
def raw(t): return ('RAW', t)
def tip(t): return raw(f'<div class="tip">{t}</div>')
def stop(t): return raw(f'<div class="stop">{t}</div>')
def tab(*a): return raw(T(*a))
def card(name, *items, pic=None, port='', see=()):
    head = f'<h3>{name}<span>{port}{" | " if port and see else ""}{"guide p. " + ", ".join(pg(s) for s in see) if see else ""}</span></h3>'
    body = ''.join(i[1] if isinstance(i, tuple) else tick(i) for i in items)
    return f'<div class="card">{head}<div class="{"pic" if pic else ""}"><div>{body}</div>{g.img(pic) if pic else ""}</div></div>'
P = []
def page(part, title, c, *cards): P.append((part, title, c, ''.join(k[1] if isinstance(k, tuple) else k for k in cards)))
HW, TE, AU, FI = ('1  HARDWARE', '#2dd4bf'), ('2  TELEOP SOFTWARE', '#fbbf24'), ('3  AUTO SOFTWARE', '#c4b5fd'), ('4  FINISH', '#7dd3fc')   # on dark gray
n12 = '&nbsp;&nbsp;&nbsp;&nbsp;/ 12'; n10 = '&nbsp;&nbsp;&nbsp;&nbsp;/ 10'

# ------------------------------------------------------------ hardware
page(HW[0], 'Before anything else', HW[1],
  stop('<b>Battery OUT for every wiring check.</b> Safety glasses always.'),
  card('Laptop', 'Git, Android Studio and AdvantageScope installed', 'Code cloned: <code>https://github.com/ZOGWORK/BioHORS.git</code>', 'Tests ran: <b>BUILD SUCCESSFUL</b>', 'Two batteries charged', see=('Set up your laptop 1', 'Set up your laptop 2')),
  card('Power and hubs', 'Main switch, battery plug and fuse are tight', 'Battery not swollen, no cuts in its wires', 'Cables between the Control Hub and Expansion Hub do not move when tugged', 'Every plug tugged gently. None move', pic='c_back', see=('Wiring check 1', 'Wiring check 2')),
  card('Robot configuration', 'Driver Station: Configure Robot. Every name is spelled exactly like on these pages', 'Every port matches the real wire', f'<code>shooter2</code> is really in: {B}'))
page(HW[0], 'Drive, odometry, intake, transfer', HW[1],
  card('Drive (4 wheels)', '<code>frontLeft</code> Control 0', '<code>backLeft</code> Control 3', '<code>frontRight</code> Expansion 1', '<code>backRight</code> Expansion 2', 'Each wheel turns freely by hand. No loose screws', 'No hair in the small rollers', pic='c_under', port='4 motors'),
  card('Odometry (Pinpoint)', 'Both pod wheels touch the floor and spring back', 'They spin freely, no hair', 'Pinpoint board and pod cables are tight', port='<code>pinpoint</code> Control I2C 1'),
  card('Intake', 'Rollers turn smoothly by hand', '<b>Biasing:</b> left and right green rollers lean opposite ways, so both push to the <b>middle</b>', 'A pollen pushed in by hand from left, middle and right does not catch', pic='c_intake_top', port='<code>intake</code> Expansion 3', see=('Intake biasing',)),
  card('Transfer', 'Belts and rollers tight, nothing rubs', 'A pollen moves up by hand without jamming', port='<code>transfer</code> Control 2'))
page(HW[0], 'Shooter, gate, turret, hood', HW[1],
  card('Shooter', 'Wheel spins freely and does not wobble', 'Wheel screws and both motors are tight', 'Both motors: power plug <b>and</b> thin encoder plug, same port number', pic='c_shooter', port='<code>shooter</code> Expansion 0, <code>shooter2</code> Control 1 ?'),
  card('Gate', 'Gate moves without rubbing', 'Servo screw tight. Plug the right way round', port='<code>gate</code> Expansion servo 4'),
  card('Turret', 'Gears fully meshed, no missing teeth', 'Turned slowly by hand, both ways: no wire pulls or gets caught', 'Servo screw tight', pic='c_turret', port='<code>turretServo</code> Control servo 4'),
  card('Hood', 'Gear tight on the servo', 'Hood sits <b>just above</b> its bottom stop, not pressed on it', 'Servo plug pushed all the way in (it gave trouble on 29 December)', stop('<b>Never run Hood Sweep with the hood gear on.</b>'), pic='c_hood_down', port='<code>hoodServo</code> Expansion servo 1', see=('What the hood does',)))
page(HW[0], 'Flower bar, lights, Systems Check', HW[1],
  card('Flower bar', 'Both arms move together, not twisted', 'Both servo screws tight', pic='c_flower', port='<code>flowerLeft</code> Control servo 0, <code>flowerRight</code> Expansion servo 5'),
  card('Lights', 'Both lights fixed on, wires tied down', port='<code>light</code> Control servo 2'),
  card('Newest code on the robot', 'Android Studio: branch <code>main</code>, Git, <b>Pull</b>', 'USB in, no OpMode running, green <b>Run</b> arrow', '<b>Practice Auto</b> now shows in the list of autos', see=('Before you start', 'Set up your laptop 2')),
  card('Systems Check: robot on blocks, no pollen, battery 12.5 V or more', tab(['Part', 'What should happen', 'OK', '!!'], ['Pinpoint', 'READY', '', ''], ['Intake', 'pulls in', '', ''], ['Transfer', 'pulls up', '', ''], ['Shooter', 'spins to about 1500 rpm', '', ''], ['Gate', 'opens, then shuts', '', ''], ['Turret', 'left, right, forward', '', ''], ['Flower bar', 'down, then up', '', ''], ['Lights', 'change colour, then off', '', '']), 'Screen says <b>ALL OK</b>. The hood is not in this check', see=('Systems Check',)),
  card('Finished hardware?', 'Everything above is ticked. If not, fix it before you go on'))

# ------------------------------------------------------------ teleop
page(TE[0], 'The buttons', TE[1],
  tip('Gamepad 1, <b>🐝 Comp TeleOp</b>. Try each one once and tick it. Keep this page next to the driver.'),
  card('Before PLAY', f'{K("dpad left")} RED, {K("dpad right")} BLUE'),
  card('Drive and collect', 'Left stick: drive. Right stick: turn', f'{K("right trigger")} Hold: collect pollen', f'{K("left trigger")} Hold 2 seconds: push pollen out', f'{K("A")} Flower bar down, again: up', pic='c_robot'),
  card('Shoot', f'{K("Y")} Shoot everything aboard, again: stop', f'{K("dpad down")} Shooter off, again: on', f'{K("dpad left")} {K("dpad right")} Wheel a little slower or faster'),
  card('Turret and position', f'{K("X")} Hold in the corner: "I am here". Lights go blue', f'{K("X")} Double-tap: MANUAL, turret locked forward. Again: back to normal', f'{K("left bumper")} {K("right bumper")} Nudge the turret', pic='c_turret'),
  card('Screen', f'{K("back")} Show or hide the details, like the Hood line'),
  card('Only in V3 Testing TeleOp (for practice)', f'{K("B")} Open or shut the gate', f'{K("left trigger")} Pushes pollen out at once, no 2 seconds'))
page(TE[0], 'Shooter: tune it first', TE[1],
  stop('<b>On blocks, no pollen, hands clear.</b> One person keeps a hand on STOP.'),
  card('Motor directions', 'Run <b>Shooter Live Tuning</b>', f'Hold {K("dpad left")}: <code>shooter</code> throws pollen <b>out</b>', f'Hold {K("dpad right")}: <code>shooter2</code> turns the wheel the <b>same way</b>', f'{K("X")}: both together. No "MOTORS FIGHT". {K("B")} stops', pic='c_shooter', see=('Which way',)),
  card('Auto-tune', 'Full battery. Run <b>V2 Shooter Tuner</b>. It says <b>Tuning BOTH motors</b>', 'PLAY, hands off, under 2 minutes. <b>PASS</b>', 'Photo of the whole screen. <b>Do not restart the robot yet</b>', tip(f'FAIL? Fix what it says and run it again. Still FAIL: tune by hand, guide p. {pg("Hand tuning 1")} to {pg("Hand tuning 3")}.'), see=('Auto-tune',)),
  card('Save the numbers', 'New branch, not <code>main</code>. Paste the block into <code>MechanismConstants</code>', 'Every digit matches the photo. Installed on the robot', tab(['', 'kF', 'kP', 'kD', 'bangBang', 'ffReference'], ['Was', '1.0', '0.02', '0.000602', '100', '1889.1'], ['Now', '', '', '', '', '']), see=('Save the tuned',)),
  card('Real pollen: the dip', 'On the floor, aimed at the hive. Shoot 4, three times. All 4 land in the same place', tab(['Volley', '1', '2', '3'], ['Lowest rpm', '', '', '']), see=('Hand tuning 3',)))
page(TE[0], 'Drive, odometry, turret', TE[1],
  tip('Run <b>🐝 Comp TeleOp</b>. In INIT press ' + K('dpad left') + ' for RED. One person drives, one watches the screen.'),
  card('Drive', 'Left stick: forward, back, left and right all go the right way', 'Right stick: turns the right way', 'Let go of the sticks: it stops and does not roll', 'No wheel is slower or noisier than the others', pic='c_side'),
  card('Odometry: where am I?', 'Push it into the RED north-west corner: back on the side wall, left side on the far wall', 'Hold ' + K('X') + ' until the lights go <b>blue</b>', 'Distance says about <b>75 in</b>', f'Drive somewhere. Tape measure: {B} in. Screen: {B} in. Within 2 in', see=('Test 1',)),
  card('Turret', 'Drive around slowly: it keeps pointing at the hive', 'Spin the robot: no wire pulls, no gears click', f'{K("left bumper")} and {K("right bumper")} nudge it a little', f'Double-tap {K("X")}: MANUAL, the turret locks forward. Double-tap again to leave', pic='c_turret'))
page(TE[0], 'Hood and the lookup table', TE[1],
  card('Hood follows the distance', f'Press {K("back")} to see the Hood line', 'Drive slowly from 70 in to 40 in: the screen goes from 25 to 15 degrees', 'The <b>real</b> hood goes <b>up</b> as you get closer', pic='c_hood_up', see=('Test 1',)),
  card('Set the two ends', 'Panels, <b>TurretHoodFlower</b>. Change by 0.005 at a time. Buzzing means STOP', tab(['', 'Was', 'Now'], ['Down, at 70 in: <code>hoodPositionAt25Deg</code>', '0.5', ''], ['Up, at 40 in: <code>hoodPositionAt15Deg</code>', '0.467', '']), see=('Test 2',)),
  card('Shoot 12 pollen from each distance', f'Stop fully, 4 pollen, <b>green</b> light, {K("Y")}. Three times each', tab(['Try', 'What I changed', '40 in', '52 in', '70 in'], *[[n, 'nothing yet' if n == 1 else '', n12, n12, n12] for n in (1, 2, 3, 4)]), tip('Write S for short and L for long next to the misses.'), see=('Test 3',)),
  card('Fix the table', tip('<b>All</b> short: <code>shotTableSpeedScale</code> 1.02. <b>All</b> long: 0.98.<br><b>One</b> distance short: that row\'s <code>RPM</code> +30. Long: -30.'), 'One change at a time. 10 of 12 or better at all three', f'Final <code>shotTableSpeedScale</code>: {B}', see=('Fix the table',)))
page(TE[0], 'Intake, gate, flower bar, lights', TE[1],
  card('Intake and transfer', f'Hold {K("right trigger")}: both run, and the transfer never shuts off by itself', f'Hold {K("left trigger")} for 2 seconds: pushes pollen out', tab(['Pollen starts at', 'Clean pickups', 'Stuck where?'], ['Left edge', n10, ''], ['Middle', n10, ''], ['Right edge', n10, ''], ['4 at once', '&nbsp;&nbsp;&nbsp;&nbsp;/ 5', '']), tip('Goal: 9 of 10 from every spot, and 5 of 5 with four.'), pic='c_intake', see=('Intake biasing',)),
  card('Gate', f'{K("Y")}: opens for the volley and shuts after it', 'Shut: no pollen leaks into the wheel', f'V3 Testing TeleOp only: {K("B")} opens and shuts it'),
  card('Flower bar', f'{K("A")}: down. {K("A")} again: up', 'Down is the right height for the flower, and does not hit the floor', f'Panels <code>flowerBarDown</code>: was 0.22, now {B} (higher number = higher bar)', pic='c_flower'),
  card('Lights', 'Purple normally. <b>Green</b> only with 4 pollen and ready to shoot', 'After a volley: two green blinks', 'Last 10 seconds: purple and yellow, time to park'),
  card('All together: 2 minutes of practice', 'Collect 4, drive, shoot 4. Five times in a row with no problem', f'Pollen in: {B} of 20'))

# ------------------------------------------------------------ auto
page(AU[0], 'Subsystems in auto', AU[1],
  card('Odometry', 'Laptop: <code>http://192.168.43.1:10158</code>, 4. Tests, <b>Pose Test</b>', tab(['Push it by hand', 'Should be', 'Got'], ['Forward 48 in', 'x 47 to 49', ''], ['Left 48 in', 'y 47 to 49', ''], ['10 full turns', 'back within 1 in', '']), see=('First: does',)),
  card('Drive', 'Same page: <b>Line Test</b>, 48 in, 3 m of free space', 'Stops within about 1 inch, no wiggling. Press STOP to end it', see=('First: does',)),
  card('Start spot', 'Back flat on the audience wall, facing the hive. Outline marked with tape', 'Run <b>Choose Alliance</b> before every auto', pic='c_top'),
  card('Practice Auto, on blocks', 'Turret aims at the hive in INIT', 'Shooter starts at PLAY. Gate opens to shoot', 'Intake turns on before the garden', 'STOP stops everything at once', see=('First runs',)),
  card('Practice Auto, on the floor, slow', '<code>FAST</code> 0.30 and <code>SWEEP</code> 0.20, installed', 'Drives the right path and touches nothing', '4 preloads: ' + B + ' of 4 go in', tip('All short or all long? Panels, <b>Shots</b>, <code>autoRpm</code>: change by 30. The hood does not move in auto.'), 'Parks by itself', see=('First runs', 'Where the robot can shoot')))
page(AU[0], 'Make my own auto', AU[1],
  card('Draw it', 'Zenith open, BioHORS folder open, new auto with my name', 'Shooting spots are inside the green area. No red problems', tab(['Point', 'x', 'y', 'heading', 'What happens there'], ['START', '-13', '-63.4', '90', 'shoot 4 preloads'], *[['', '', '', '', ''] for _ in range(6)]), see=('The visualizer', 'Draw your route', 'Where the robot can shoot')),
  card('Code it', 'Copied <code>PracticeAuto</code> to <code>DanielAuto</code>, changed its name', 'My points are in. My steps are in, each with a name', tab(['Subsystem', 'Block', 'I used it'], ['Drive', '<code>drive(speed, POINT)</code>', ''], ['Shooter and gate', '<code>shoot(4)</code>', ''], ['Turret', '<code>aimAtOtherCell()</code>', ''], ['Intake and transfer', '<code>intakeOn()</code> / <code>intakeOff()</code>', ''], ['Flower bar', '<code>flowerBar(true)</code> / <code>(false)</code>', ''], ['At a place or time', '<code>when(near(..))</code> / <code>when(matchTime(..))</code>', '']), 'Total time under 26 seconds', see=('The code', 'Make your own', 'Do something', 'Time budget')),
  card('Simulator', 'Copied the test, changed the names, ran it', 'RED and BLUE both pass, with no contacts', 'Watched it in AdvantageScope', see=('Test it in',)))
page(AU[0], 'My auto on the real robot', AU[1],
  stop('<b>Hand on STOP. Nobody inside the field.</b> Go up one step at a time.'),
  card('Build up', 'On blocks: steps come in the right order', 'Slow (0.30), no pollen: the path is right', 'Slow, with pollen: shots and pickups are right', pic='route', see=('First runs',)),
  card('Runs: change one thing, then run it twice', tab(['Run', 'Side', 'Speed', 'Battery', 'Pollen in', 'Tips', 'Parked', 'What went wrong (step name)'], *[[n, a, s, '', '', '', '', ''] for n, a, s in [(1, 'RED', '0.50'), (2, 'RED', '0.50'), (3, 'RED', '0.70'), (4, 'RED', '0.70')] + [(n, 'RED', '0.85') for n in range(5, 10)] + [(n, 'BLUE', '0.85') for n in range(10, 15)]]), 'RED: 5 runs in a row at 0.85, all parked', 'BLUE: 5 runs in a row at 0.85, all parked', see=('When the auto',)))

# ------------------------------------------------------------ finish
page(FI[0], 'Save it, clean it, done', FI[1],
  card('Save my work', 'Every good Panels number is typed into the code', 'All tests pass. Commit, push, pull request open', 'Link sent to Sushil', see=('Save your work',)),
  card('Clean every subsystem: battery OUT', tab(['Subsystem', 'How', 'Clean', 'Screws OK'], ['Shooter, hood', 'brush, then cloth with a little alcohol', '', ''], ['Turret', 'brush between the teeth', '', ''], ['Intake, transfer', 'hair out with tweezers, wipe', '', ''], ['Gate, flower bar', 'wipe, look for cracks', '', ''], ['Drive wheels', 'hair out, every small roller turns', '', ''], ['Odometry pods', 'no hair, spin free, spring back', '', ''], ['Hubs, wires', 'canned air, <b>dry only</b>', '', ''], ['Camera', 'lens cloth only', '', ''], ['Bottom, floor', 'brush, sweep', '', '']), stop('Alcohol goes on the <b>cloth</b>, never on the robot. No WD-40. No water near wires.'), see=('Clean the robot 1', 'Clean the robot 2')),
  card('Last check', 'Dried for 5 minutes. Systems Check again: no <b>!!</b> lines', 'Battery out and charging, with someone nearby'),
  card('What I could not finish, and why', raw('<div class="line"></div>' * 4), f'Photos of all these pages sent to Sushil. Date: {B}'))

CSS = g.CSS.split('.page{')[0].replace('8.5in 11in', 'A4') + '''html,body{background:#3f444a}body{font-size:15px;line-height:1.3}.page{width:794px;height:1122px;padding:30px 38px 34px;position:relative;overflow:hidden;break-after:page;background:#3f444a;color:#f4f5f6}.page:last-child{break-after:auto}
.bar{background:var(--c);color:#1c1e21;border-radius:9px;padding:7px 14px;display:flex;justify-content:space-between;align-items:center;margin-bottom:9px}.bar b{font-size:14px;letter-spacing:.04em}h1{font-size:23px;margin:0}
.card{background:#4b5158;border:2px solid var(--c);border-radius:9px;padding:6px 11px 7px;margin-bottom:8px}h3{font-size:17px;margin:0 0 3px;display:flex;justify-content:space-between;align-items:baseline;gap:10px}h3 span{font-size:12px;font-weight:500;color:#d3d7dc;text-align:right}
.pic{display:grid;grid-template-columns:1fr 175px;gap:12px;align-items:center}.pic img{border-radius:7px;display:block;background:#c3c8ce}
.i{display:flex;gap:9px;margin:4px 0;align-items:flex-start}.i u{flex:none;width:19px;height:19px;border:2.5px solid var(--c);border-radius:4px;background:#eceef0}.blank{display:inline-block;width:78px;background:#eceef0;border-radius:4px;height:1.35em;vertical-align:middle}
table{border-collapse:collapse;width:100%;margin:5px 0;font-size:13.5px}th{background:#2f3338;text-align:left}td,th{border:1.5px solid #8b929b;padding:3px 7px;height:26px}code{font:600 .88em Menlo,Consolas,monospace;color:#ffe08a;background:#2a2d31;border-radius:3px;padding:0 3px;overflow-wrap:anywhere}kbd{font:700 .85em "Helvetica Neue",Arial;border:1.5px solid #777;border-bottom-width:3px;border-radius:4px;padding:0 5px;white-space:nowrap;background:#eceef0;color:#1c1e21}
.stop{background:#c81e1e;color:#fff;border-radius:7px;padding:6px 11px;margin:5px 0 8px}.tip{background:#2f3338;border:1.5px solid #8b95a1;border-radius:7px;padding:5px 10px;margin:5px 0}.line{background:#eceef0;border-radius:4px;height:27px;margin:5px 0}.foot{position:absolute;left:38px;right:38px;bottom:12px;display:flex;justify-content:space-between;font-size:11px;color:#c3c8ce}
.order{display:grid;grid-template-columns:repeat(4,1fr);gap:9px;margin:14px 0}.order div{color:#1c1e21;border-radius:9px;padding:10px 12px;font-size:14px}.order b{font-size:17px;display:block}td.w{background:#eceef0;color:#1c1e21}.hero{position:relative;margin:8px 0}.hero img{border-radius:12px;display:block}.hero svg{position:absolute;inset:0;width:100%}'''

def build(browser):
    cover = ('<div class="page" style="--c:#fbbf24"><div class="in"><h1 style="font-size:46px;margin:6px 0 2px">Robot checklist</h1><p style="font-size:18px;margin:4px 0 0">Daniel, HORS 33950</p>'
             + '<div class="hero">' + g.img('c_robot') + '<svg viewBox="0 0 1200 882">' + ''.join(
                 f'<path d="M{x} {y}L{tx} {ty}" stroke="#fff" stroke-width="4"/><circle cx="{x}" cy="{y}" r="8" fill="#fff"/><rect x="{tx-w/2}" y="{ty-24}" width="{w}" height="48" rx="9" fill="#23262a"/><text x="{tx}" y="{ty+10}" text-anchor="middle" font-size="30" font-weight="700" fill="#fff">{t}</text>'
                 for t, x, y, tx, ty, w in (('Shooter', 545, 200, 760, 70, 150), ('Hood', 480, 300, 210, 130, 120), ('Turret', 470, 405, 150, 300, 130), ('Flower bar', 960, 290, 1050, 170, 190), ('Intake', 830, 610, 1020, 700, 130), ('Drive', 520, 740, 700, 820, 120))) + '</svg></div>'
             + '<div class="order">' + ''.join(f'<div style="background:{c}"><b>{t}</b>{s}</div>' for (t, c), s in ((HW, 'every part, by hand'), (TE, 'tune it, then drive it'), (AU, 'practice, then my own'), (FI, 'save and clean'))) + '</div>'
             + '<div class="tip" style="font-size:16px;border:2.5px dashed #fbbf24"><b>Don\'t just drive it.</b> Go in order and tick each box with a pen. "guide p. 13" means page 13 of the PDF guide: read that page first. Fill in every blank.</div>'
             + '<div class="stop" style="font-size:16px"><b>Before every test:</b> safety glasses on, say "CLEAR?", one hand on STOP.</div><p>Stuck for 15 minutes? Send Sushil a photo of the screen and the box you are on.</p></div></div>')
    n = len(P) + 1
    assert n % 2 == 0, 'printed front and back: an odd count leaves a white side'
    doc = cover + ''.join(f'<div class="page" style="--c:{c}"><div class="in"><div class="bar"><h1>{t}</h1><b>{p}</b></div>{b}</div><div class="foot"><span>HORS 33950 checklist for Daniel</span><span>{i} / {n}</span></div></div>' for i, (p, t, c, b) in enumerate(P, 2))
    out = g.HERE.parent / 'Daniel-Checklist.pdf'
    from playwright.sync_api import sync_playwright
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel=browser); q = b.new_page(viewport={'width': 794, 'height': 1123})
        q.set_content(f'<!doctype html><meta charset="utf-8"><title>Robot checklist for Daniel</title><style>{CSS}</style>{doc}', wait_until='load')
        # Cells to write in are light, so a pen shows.
        q.evaluate("document.querySelectorAll('td').forEach(t=>{if(/^\\s*(\\/ ?\\d+)?\\s*$/.test(t.textContent.replace(/\u00a0/g,' ')))t.className='w'})")
        print('zoom per page:', q.evaluate('''()=>[...document.querySelectorAll('.page')].map(p=>{const e=p.querySelector('.in');let z=1.35;const f=()=>{e.style.zoom=z;return e.lastElementChild.getBoundingClientRect().bottom-p.getBoundingClientRect().top<=1086};while(z>.6&&!f())z-=.01;return z.toFixed(2)})'''))
        q.pdf(path=str(out), format='A4', print_background=True, prefer_css_page_size=True); b.close()
    print(out, out.stat().st_size // 1024, 'KB')

if __name__ == '__main__': build(sys.argv[1] if len(sys.argv) > 1 else 'msedge')

#!/usr/bin/env python3
"""Snake-only slalom controller (v14).
Run: python3 slalom_v14.py [number_of_posts]
Also accepts: python3 slalom_v14.py run snake [number_of_posts]
Arduino protocol: P,angle -> R,angle,distance or NONE (115200 baud).
Coordinates: cm; positive heading and bearing point right. Physical servo sign is reversed.
Requires serial, smbus2, numpy. Logs in test_results/snake.
Experimental hardware controller: use a clear supervised test course and physical stop.
"""
import math
import json
import os
import signal
import struct
import subprocess
import sys
import time
from datetime import datetime

import serial
from smbus2 import SMBus


# =========================================================
# HARDWARE
# =========================================================
ARDUINO_PORT = "/dev/ttyACM0"
BAUD = 115200
MOTOR_ADDR = 0x26
SPEED_REG = 0x06

# Your measured calibration (from the earlier draft)
COUNTS_PER_CM = (85.0, 85.0, 85.0, 85.0)          # measured: 5 forward runs
COUNTS_PER_90 = (1437.0, 1437.0, 1437.0, 1437.0)      # measured: 3 x 360 deg turns

# Speeds (board units). Start slow while debugging.
DRIVE_SPEED = 1000
SLOW_SPEED = 100

# =========================================================
# GEOMETRY  --  MEASURE THE ROBOT ITEMS WITH A RULER
# =========================================================
POST_SPACING = 92.0      # centre-to-centre, posts in a straight line
POST_RADIUS = 5.3         # poles are 10.6 cm across
ROBOT_HALF_WIDTH = 7.0    # centre line (left/right divide) to the outside of a tyre
ROBOT_RADIUS = 15.0       # robot centre to its farthest corner (what matters when spinning in place)
SENSOR_FWD = 12.0         # robot centre to the servo pivot, measured forward
MARGIN = 15.0             # extra safety gap, used for lanes AND for the semicircle corners (sim: 10 is thin, 15 is comfortable)

LATERAL = POST_RADIUS + ROBOT_HALF_WIDTH + MARGIN   # lane offset from a post's centre
LOOP_R = POST_RADIUS + ROBOT_RADIUS + MARGIN   # robot-centre radius around the post
ARC_TRACK = 19.9          # effective wheel track inferred from the latest 32.9 cm radius test
ARC_SPEED = 400            # base motor command for the continuous turnaround
ARC_COAST_DEG = 1.5        # stop commanding this many degrees before the 180-degree target

# =========================================================
# SCANNING
# =========================================================
SERVO_LIMIT = 80          # must match ANGLE_LIMIT in the Arduino sketch
SIDE_SWEEP_LIMIT = 45     # servo scans only 0..+45 or 0..-45
SIDE_SWEEP_STEP = 3       # 16 samples rather than 24, including both endpoints
SERVO_DIRECTION = -1     # +1 if P,+angle physically looks right; -1 if reversed
FORWARD_CHECK_READINGS = 3
FORWARD_BUFFER_CM = 10.0  # allowance beyond the intended leg, not a measured braking distance
SERVO_BRAKE_CM = 30.0     # ramp down to SLOW_SPEED over the last 30 cm
VERIFY_GEOMETRY_MARGIN = 2.0
MIN_SCAN_RANGE = 55.0     # sonar is unreliable closer than this
MAX_SCAN_RANGE = 200.0    # first post must be nearer than this
RANGE_TOL = 30.0          # later posts: accept +/- this around the expected distance
CLUSTER_TOL = 6.0         # readings within this of the closest one belong to the post
MAX_CLUSTER_DEG = 45      # wider than this is probably a wall, not a post
# Localization tuning: provisional standard deviations, not measured sensor specs.
LOC_RANGE_SIGMA = 5.0          # cm
LOC_BEARING_SIGMA = 6.0        # deg; larger at sweep boundaries
LOC_FIRST_X_SIGMA = 4.0        # cm
LOC_FIRST_Y_SIGMA = 5.0        # cm; start is assumed aligned to post 1
LOC_SPACING_SIGMA = 4.0        # cm per gap, soft prior
LOC_LINE_SIGMA = 3.0           # cm per gap, soft prior
LOC_GATE = 9.21                # 2-D normalized innovation gate (~99% Gaussian)
LOC_CONFIRM_TOL = 10.0          # cm agreement with scan cluster
LOC_MAX_RANGE_WINDOW = 50.0     # max range deviation for association
LOC_MAX_POSE_SHIFT = 35.0       # reject excessive single-observation correction
LOC_MAX_HEADING_SHIFT = 30.0    # degrees
ARC_COUNTS_PER_90 = COUNTS_PER_90  # calibrate separately for curved motion

# Rolling controls. These are provisional, not measured limits.
SNAKE_CRUISE = 650
SNAKE_CURVE_SPEED = 450
SNAKE_FIRST_APPROACH_SPEED = 450
SNAKE_ARC_RECOVERY_SPEED = 250
SNAKE_ARC_RECOVERY_LIMIT = 2
SNAKE_ARC_PREVIEW_CM = 5.0
SNAKE_NEAR_POST_SPEED = 450  # cap near mapped posts even between pings
SNAKE_SCAN_SPEED = 300  # provisional ceiling; also bounded by latency and curvature
SNAKE_PIVOT_SPEED = 300
SNAKE_LOOKAHEAD = 14.0
SNAKE_MAX_RATIO = 0.85
SNAKE_APEX_TOL = 2.0
SNAKE_APEX_Y_TOL = 5.0
SNAKE_STOP_TOL = 6.0
SNAKE_ACCEL = 450.0
SNAKE_BRAKE_CM = 25.0
SNAKE_PING_TIMEOUT = 0.8
SNAKE_FRONT_MAX_AGE = 1.4
SNAKE_PING_MAX_TRAVEL = 10.0
SNAKE_PING_MAX_TURN = 10.0
SNAKE_ASSUMED_BRAKE = 35.0  # cm/s^2, must be measured before raising speed
SNAKE_SCAN_MAX_VELOCITY = 20.0  # cm/s absolute cap, latency/curvature usually lower
SNAKE_SCAN_RTT_FLOOR = 0.45     # s, observed side reply max ~0.44 s
SNAKE_SCAN_RTT_RESERVE = 0.05   # s, extra timing allowance
SNAKE_SCAN_TRAVEL_BUDGET = 9.0  # cm, retain 10 cm hard acceptance limit
SNAKE_SCAN_TURN_BUDGET = 8.0    # deg, retain 10 degree hard acceptance limit
SNAKE_CLOSE_SPEED = 180         # crawl when a mapped post is inside the horizon
SNAKE_CLOSE_RELEASE_CM = 75.0  # hysteresis: avoid accelerating back into the same echo
SNAKE_RANGE_RESERVE = 5.0       # cm additional speed governor buffer
SNAKE_ECHO_MATCH_TOL = 16.0     # cm, conservative map association
SNAKE_ECHO_MATCH_ANGLE = 22.0   # deg, wide observed sonar beam
SNAKE_RECHECK_LIMIT = 2         # bounded pause/recheck for unexplained echoes
SNAKE_SEARCH_TURN = 35.0       # maximum chassis search offset from initial heading
SNAKE_SEARCH_PIVOT_MARGIN = 3.0 # extra mapped clearance for a search pivot
SNAKE_TARGET_SWEEP_HALF = 12
SNAKE_TARGET_SWEEP_STEP = 4

# =========================================================
# SAFETY
# =========================================================
MOVE_TIMEOUT = 30.0
STALL_TIMEOUT = 1.5
SETTLE = 0.7

# The wheels coast after a stop command, so we stop COMMANDING early. TUNE these by watching
# "asked" vs "drove/turned" in the printouts: coast too big -> raise it; too small -> lower it.
TURN_COAST_DEG = 1.5        # tuned from the square test: turns ran ~0.65 deg long with 1.0
DRIVE_COAST_CM = 0.3        # tuned from the square test (PWM-0 stop leaves almost no coast)
TURN_TOL = 7.0           # heading errors smaller than this are steered out while driving, not turned out
STEER_GAIN = 8.0         # speed units of steering per degree of heading error
ARRIVE_TOL = 4.0         # "close enough" to a waypoint (cm)
SAMPLE = 0.03


# =========================================================
# TEST RECORDING  (text file)
# =========================================================
TEST_RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_results")

STATS = {}                    # seconds spent driving / turning / scanning (filled by @track)
RECORDER = None               # the Recorder while a test is being logged
WAITED = [0.0]                # seconds spent waiting for your keyboard
RUN_START = [None, 0.0]       # [time the robot was told to go, WAITED at that moment]


def track(key):
    """Decorator: add the running time of the wrapped function to STATS[key]."""
    def decorate(fn):
        def inner(*args, **kwargs):
            t = time.monotonic()
            try:
                return fn(*args, **kwargs)
            finally:
                STATS[key] = STATS.get(key, 0.0) + time.monotonic() - t
        inner.__name__ = fn.__name__
        inner.__doc__ = fn.__doc__
        return inner
    return decorate


class Recorder:
    """Stands in for the screen: shows text as usual AND writes it to a file, each line stamped
    with the seconds since the file was opened."""

    def __init__(self, path):
        self.path = path
        self.file = open(path, "w", buffering=1)
        self.console = sys.stdout
        self.t0 = time.monotonic()
        self.line_start = True

    def write(self, text):
        self.console.write(text)
        for part in text.splitlines(keepends=True):
            if self.line_start:
                self.file.write(f"[{time.monotonic() - self.t0:7.1f}s] ")
            self.file.write(part)
            self.line_start = part.endswith("\n")
        return len(text)

    def flush(self):
        self.console.flush()
        self.file.flush()

    def log_only(self, text):
        """Write to the file only (no time stamp, not shown on screen)."""
        self.file.write(text)
        self.line_start = text.endswith("\n")


def ask(prompt):
    """input(), but the prompt and what you typed are also saved in the log file."""
    print(prompt, end="", flush=True)
    t = time.monotonic()
    try:
        answer = input()
    finally:
        WAITED[0] += time.monotonic() - t
    if RECORDER:
        RECORDER.log_only(answer + "\n")
    return answer


def start_timer():
    """Call when the robot is told to go: run time is measured from here, not counting keyboard waits."""
    RUN_START[0], RUN_START[1] = time.monotonic(), WAITED[0]
    print("--- test running ---")


def git_info():
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        commit = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=here,
                                         stderr=subprocess.DEVNULL, text=True).strip()
        dirty = subprocess.check_output(["git", "status", "--porcelain", "--untracked-files=no"], cwd=here,
                                        stderr=subprocess.DEVNULL, text=True).strip()
        return commit + (" (plus uncommitted changes)" if dirty else "")
    except Exception:
        return "unknown"


def parameter_lines():
    """Every ALL_CAPS setting in this file, so a log shows exactly what the robot was running with."""
    return [f"  {name} = {value!r}" for name, value in sorted(globals().items())
            if name.isupper() and isinstance(value, (int, float, str, bool, tuple))]


def start_recording(mode, name=None):
    folder = os.path.join(TEST_RESULTS_DIR, mode)
    os.makedirs(folder, exist_ok=True)
    now = datetime.now()
    name = name or mode
    path = os.path.join(folder, f"{name}_{now.strftime('%Y-%m-%d_%H-%M-%S')}.txt")
    rec = Recorder(path)
    rec.log_only(
        f"TEST: {mode}\n"
        f"COMMAND: python3 {' '.join(sys.argv)}\n"
        f"STARTED: {now.strftime('%Y-%m-%d %H:%M:%S')}\n"
        f"CODE VERSION (git): {git_info()}\n\n"
        "PARAMETERS:\n" + "\n".join(parameter_lines()) + "\n\n"
        + "-" * 60 + "\nOUTPUT (each line stamped with seconds since this file was opened):\n")
    return rec


def finish_recording(rec, outcome, ended=None):
    ended = time.monotonic() if ended is None else ended
    print("-" * 60)
    print(f"RESULT: {outcome}")
    if RUN_START[0] is not None:
        run_time = ended - RUN_START[0] - (WAITED[0] - RUN_START[1])
        print(f"RUN TIME (from the go signal, not counting keyboard waits): {run_time:.1f} s")
    print(f"TOTAL TIME (whole session incl. waiting): {ended - rec.t0:.1f} s")
    if STATS:
        parts = ", ".join(f"{k} {v:.1f} s" for k, v in sorted(STATS.items()))
        print(f"TIME BREAKDOWN: {parts}   (rolling includes concurrent sonar and any initial forward checks; categories may overlap)")
    rec.file.close()


# =========================================================
# MOTORS AND ENCODERS (from your draft)
# =========================================================
DIAGNOSTICS = None
DIAGNOSTIC_HTML = '<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Slalom diagnostic replay</title><style>\n*{box-sizing:border-box}body{font:14px system-ui,sans-serif;background:#f4f6f8;color:#182738;margin:0;padding:20px}main{max-width:1400px;margin:auto}h1{font-size:24px;margin:0 0 5px}p{margin:7px 0 14px;color:#526274}button,select{font:inherit;padding:6px 10px;border:1px solid #b9c6d3;background:white;border-radius:6px}button{cursor:pointer}.controls{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin-bottom:10px}.panel{background:white;border:1px solid #d8e0e8;border-radius:10px;padding:12px;margin-bottom:12px}.layout{display:grid;grid-template-columns:minmax(0,2.2fr) minmax(260px,1fr);gap:12px}canvas{width:100%;display:block;touch-action:none}#map{height:540px}#chart{height:220px}#time{flex:1;min-width:150px}.legend{display:flex;flex-wrap:wrap;gap:12px;font-size:12px;color:#536473}.key{display:inline-block;width:12px;height:3px;vertical-align:middle;margin-right:4px}pre{font:12px ui-monospace,monospace;white-space:pre-wrap;overflow-wrap:anywhere;line-height:1.5;margin:4px 0}#details{max-height:500px;overflow:auto}#event{max-width:100%;width:100%}h2{font-size:16px;margin:0 0 8px}#status{font-weight:650}small{color:#596b7b}@media(max-width:800px){.layout{grid-template-columns:1fr}#map{height:420px}}\n</style></head><body><main><h1>Slalom diagnostic replay — 2D</h1><p>Top-down map of the robot\'s estimated floor position (cm). Use the time slider or timeline to replay the run. Echo endpoints are approximate beam projections, not confirmed obstacle coordinates.</p><div class="panel controls"><button id="play">Play</button><button id="reset">Reset view</button><input id="time" type="range" min="0" step="any" value="0"><strong id="clock"></strong><label><input type="checkbox" id="all" checked> Full trajectory</label><label><input type="checkbox" id="echo" checked> Recent echoes</label></div><div class="layout"><section class="panel"><canvas id="map"></canvas><div class="legend"><span><i class="key" style="background:#2670ca"></i>Estimated path (fast)</span><span><i class="key" style="background:#d78c28"></i>Slow / stopped</span><span><i class="key" style="background:#22a16c"></i>Planned curve</span><span><i class="key" style="background:#d64945"></i>Braking arc / stop</span><span><i class="key" style="background:#aa64bf"></i>Sonar rays</span></div><small>Drag to pan; scroll to zoom. Dashed centreline and grid are in cm. Circles show mapped posts and required centre clearance.</small></section><section class="panel"><h2>Decision inspector</h2><select id="event"><option value="">Jump to an event…</option></select><p id="status"></p><pre id="details"></pre></section></div><section class="panel"><h2>Speed, sonar and safety timeline</h2><canvas id="chart"></canvas><div class="legend"><span><i class="key" style="background:#2670ca"></i>Motor command</span><span><i class="key" style="background:#aa64bf"></i>Forward range (cm)</span><span><i class="key" style="background:#d64945"></i>Stopping horizon (cm)</span><span><i class="key" style="background:#d78c28"></i>Configured near-range threshold</span></div><small>Click timeline to inspect a particular moment. Left scale: motor command; right scale: distance (cm).</small></section></main><script>\n(() => {\n\nconst rows=__TRACE_DATA__;\nconst settings=rows.find(r=>r.kind===\'metadata\')?.settings||{};\nconst samples=rows.filter(r=>[\'sample\',\'motion\',\'decision\'].includes(r.kind)&&r.pose);\nconst states=rows.filter(r=>r.pose&&r.kind!==\'ping\');\nconst pings=rows.filter(r=>r.kind===\'ping\'&&r.pose);\nconst plans=rows.filter(r=>r.kind===\'plan\');\nconst decisions=rows.filter(r=>r.kind===\'decision\');\nconst events=rows.filter(r=>r.kind===\'event\');\nconst end=Math.max(0.01,...rows.map(r=>r.t));\nconst slider=document.getElementById(\'time\');slider.max=end;slider.value=end;\nlet panX=0,panY=0,zoom=1,playing=false,last=0;\nconst map=document.getElementById(\'map\'),chart=document.getElementById(\'chart\');\nconst eventSelect=document.getElementById(\'event\');\nfor(const e of events){const o=document.createElement(\'option\');o.value=String(e.t);o.textContent=e.t.toFixed(2)+\' s — \'+e.reason;eventSelect.append(o)}\nfunction prior(arr,t){let lo=0,hi=arr.length;while(lo<hi){let m=(lo+hi)>>1;if(arr[m].t<=t+0.00001)lo=m+1;else hi=m}return arr[lo-1]}\nconst pts=states.flatMap(r=>[r.pose,...(r.posts||[])]);let minX=Math.min(0,...pts.map(p=>p[0]))-35,maxX=Math.max(100,...pts.map(p=>p[0]))+35,minY=Math.min(-60,...pts.map(p=>p[1]))-20,maxY=Math.max(60,...pts.map(p=>p[1]))+20;const cx=(minX+maxX)/2,cy=(minY+maxY)/2;\nfunction canvas(c){const rect=c.getBoundingClientRect(),d=devicePixelRatio||1;c.width=Math.max(1,rect.width*d);c.height=Math.max(1,rect.height*d);const g=c.getContext(\'2d\');g.scale(d,d);return[g,rect.width,rect.height]}\nfunction draw(){const t=+slider.value;document.getElementById(\'clock\').textContent=t.toFixed(2)+\' / \'+end.toFixed(2)+\' s\';const state=prior(states,t)||states[0],decision=prior(decisions,t),ev=prior(events,t),plan=prior(plans,t);const[g,w,h]=canvas(map);g.clearRect(0,0,w,h);let sc=Math.min((w-70)/(maxX-minX),(h-65)/(maxY-minY))*zoom;\nfunction project(x,y){return[w/2+(x-cx)*sc+panX,h/2+(y-cy)*sc+panY]}\nfunction line(a,b,color,width=1,dash=[]){g.beginPath();g.setLineDash(dash);g.strokeStyle=color;g.lineWidth=width;g.moveTo(...a);g.lineTo(...b);g.stroke();g.setLineDash([])}\nfunction circle(p,r,color,stroke=false){g.beginPath();g.arc(p[0],p[1],r,0,2*Math.PI);if(stroke){g.strokeStyle=color;g.lineWidth=1;g.stroke()}else{g.fillStyle=color;g.fill()}}\nfunction text(p,s,color=\'#44566a\'){g.fillStyle=color;g.font=\'12px system-ui\';g.fillText(s,p[0]+5,p[1]-5)}\nfor(let x=Math.ceil(minX/50)*50;x<=maxX;x+=50){line(project(x,minY,0),project(x,maxY,0),\'#e0e6ed\');text(project(x,maxY,0),x+\' cm\')}\nfor(let y=Math.ceil(minY/25)*25;y<=maxY;y+=25){line(project(minX,y),project(maxX,y),\'#e0e6ed\');text(project(minX,y),y+\' cm\')}line(project(minX,0,0),project(maxX,0,0),\'#aab8c6\',1,[4,4]);\nconst full=document.getElementById(\'all\').checked;let prev=null;for(const r of samples){if(!full&&r.t>t)break;if(prev){const speed=r.command??(r.wheels?Math.abs((r.wheels[0]+r.wheels[1])/2):0);const color=r.t>t?\'#ced8e4\':speed<220?\'#d78c28\':\'#2670ca\';line(project(prev.pose[0],prev.pose[1],prev.t),project(r.pose[0],r.pose[1],r.t),color,2.1)}prev=r}\nif(state){for(let i=0;i<(state.posts||[]).length;i++){let p=state.posts[i],q=project(p[0],p[1],t),col=p[2]?\'#e29a39\':\'#a9b2be\';circle(q,((settings.ROBOT_RADIUS??15)+(settings.POST_RADIUS??5.3)+(settings.VERIFY_GEOMETRY_MARGIN??2)+0.5)*sc,\'#e5b2af\',true);circle(q,(settings.POST_RADIUS??5.3)*sc,col);text(q,\'P\'+(i+1)+(p[2]?\'\':\' (prior)\'))}\nif(plan&&plan.phase===state.phase)for(let i=1;i<plan.points.length;i++)line(project(...plan.points[i-1],t),project(...plan.points[i],t),\'#22a16c\',2,[4,3]);\nconst special=events.filter(e=>e.preview&&Math.abs(e.t-t)<0.12).at(-1);const preview=special||((decision&&decision.phase===state.phase&&t-decision.t<0.3)?decision:null);if(preview?.preview)for(let i=1;i<preview.preview.length;i++)line(project(...preview.preview[i-1],t),project(...preview.preview[i],t),\'#d64945\',2.7);\nif(document.getElementById(\'echo\').checked){const recent=pings.filter(p=>p.t<=t+0.01&&p.t>=t-1.5);for(const p of recent){if(p.range_cm==null)continue;const a=p.pose[2]*Math.PI/180,b=(p.pose[2]+p.angle_deg)*Math.PI/180;const sx=p.pose[0]+(settings.SENSOR_FWD||12)*Math.cos(a),sy=p.pose[1]+(settings.SENSOR_FWD||12)*Math.sin(a);const ex=sx+p.range_cm*Math.cos(b),ey=sy+p.range_cm*Math.sin(b);line(project(sx,sy,p.t),project(ex,ey,p.t),p.range_cm<=(settings.MIN_SCAN_RANGE||55)?\'#d64945\':\'#aa64bf\',1.3,[3,2]);circle(project(ex,ey,p.t),3,\'#aa64bf\')}}\nfor(const e of events){if(e.t>t||!e.pose)continue;if(e.before_pose)line(project(...e.before_pose.slice(0,2),e.t),project(...e.pose.slice(0,2),e.t),\'#22a16c\',2);if(/failed|triggered|error:|stopped/i.test(e.reason))circle(project(...e.pose.slice(0,2),e.t),4,\'#d64945\')}\nconst p=state.pose,a=p[2]*Math.PI/180,q=project(p[0],p[1],t);circle(q,(settings.ROBOT_RADIUS??15)*sc,\'#182738\',true);circle(q,4,\'#182738\');line(q,project(p[0]+20*Math.cos(a),p[1]+20*Math.sin(a)),\'#182738\',2.5);text(q,\'Cart\');}\nconst recentEvent=ev&&t-ev.t<0.25?ev:null;const currentDecision=decision&&state&&decision.phase===state.phase?decision:null;let out=[];if(state){out.push(\'Phase: \'+state.phase,`Pose: x=${state.pose[0].toFixed(1)} cm  y=${state.pose[1].toFixed(1)} cm  h=${state.pose[2].toFixed(1)}°`);if(state.sigma)out.push(\'EKF σ: \'+state.sigma.map(v=>v.toFixed(1)).join(\' / \')+\' (cm, cm, deg)\');out.push(\'Wheel commands: \'+(state.wheels||[]).join(\' / \'));}if(currentDecision){out.push(\'\\nLast rolling decision (\'+currentDecision.t.toFixed(2)+\' s)\');for(const [k,v] of Object.entries(currentDecision)){if([\'command\',\'desired\',\'velocity_cm_s\',\'front_cm\',\'horizon_cm\',\'matched_post\',\'gap_cm\',\'required_cm\',\'curvature\',\'preview_cm\',\'localized\',\'stopping\'].includes(k))out.push(k+\': \'+(typeof v===\'number\'?v.toFixed(2):String(v)))}out.push(\'\\nSpeed limits (board units):\');for(const[k,v]of Object.entries(currentDecision.caps||{}))out.push(k+\': \'+v.toFixed(1))}if(ev){out.push(\'\\nLast event @ \'+ev.t.toFixed(2)+\' s: \'+ev.reason);for(const[k,v]of Object.entries(ev)){if([\'t\',\'kind\',\'phase\',\'pose\',\'posts\',\'sigma\',\'wheels\',\'reason\',\'preview\'].includes(k))continue;out.push(k+\': \'+JSON.stringify(v))}}const ping=prior(pings,t);if(ping)out.push(\'\\nLast sonar reply @ \'+ping.t.toFixed(2)+\' s\',`angle ${ping.angle_deg}°  range ${ping.range_cm??\'NONE\'} cm`,ping.mode+(ping.rtt_s!==undefined?\' | RTT \'+ping.rtt_s.toFixed(3)+\' s\':\'\'));document.getElementById(\'status\').textContent=recentEvent?.reason||state?.phase||\'No samples\';document.getElementById(\'details\').textContent=out.join(\'\\n\');drawChart(t)}\nfunction drawChart(t){const[g,w,h]=canvas(chart),l=47,r=w-47,b=h-30,u=12;const X=t=>l+(r-l)*t/end;const maxCmd=Math.max(700,...decisions.map(d=>d.command||0)),maxDist=Math.max(100,Math.min(500,Math.max(100,...samples.map(d=>d.front_cm||0))));const Y=(v,max)=>b-(b-u)*v/max;g.font=\'11px system-ui\';for(let i=0;i<=4;i++){let a=i/4,y=Y(a,1);g.strokeStyle=\'#e0e6ed\';g.beginPath();g.moveTo(l,y);g.lineTo(r,y);g.stroke();g.fillStyle=\'#556577\';g.fillText(Math.round(a*maxCmd),3,y+4);g.fillText(Math.round(a*maxDist),r+5,y+4)}for(const [key,max,col] of [[\'command\',maxCmd,\'#2670ca\'],[\'front_cm\',maxDist,\'#aa64bf\'],[\'horizon_cm\',maxDist,\'#d64945\']]){g.beginPath();g.strokeStyle=col;g.lineWidth=1.5;let lastPhase=null;for(const d of (key===\'command\'?decisions:samples.filter(r=>r.kind===\'sample\'))){if(d[key]==null){lastPhase=null;continue}const x=X(d.t),y=Y(Math.min(max,d[key]),max);if(lastPhase!==d.phase)g.moveTo(x,y);else g.lineTo(x,y);lastPhase=d.phase}g.stroke()}g.strokeStyle=\'#d78c28\';g.setLineDash([4,4]);g.beginPath();g.moveTo(l,Y(settings.MIN_SCAN_RANGE||55,maxDist));g.lineTo(r,Y(settings.MIN_SCAN_RANGE||55,maxDist));g.stroke();g.setLineDash([]);g.strokeStyle=\'#182738\';g.beginPath();g.moveTo(X(t),u);g.lineTo(X(t),b);g.stroke();for(let i=0;i<=5;i++){g.fillStyle=\'#556577\';g.fillText((end*i/5).toFixed(1)+\'s\',X(end*i/5)-10,b+17)}}\nslider.oninput=draw;eventSelect.onchange=()=>{if(eventSelect.value!==\'\'){slider.value=eventSelect.value;draw()}};document.getElementById(\'reset\').onclick=()=>{panX=0;panY=0;zoom=1;draw()};document.getElementById(\'all\').onchange=draw;document.getElementById(\'echo\').onchange=draw;document.getElementById(\'play\').onclick=e=>{playing=!playing;e.target.textContent=playing?\'Pause\':\'Play\';if(playing){if(+slider.value>=end-.01)slider.value=0;last=performance.now();requestAnimationFrame(tick)}};function tick(now){if(!playing)return;slider.value=Math.min(end,+slider.value+(now-last)/1000);last=now;draw();if(+slider.value>=end-.01){playing=false;document.getElementById(\'play\').textContent=\'Play\'}else requestAnimationFrame(tick)}let drag=null;map.onpointerdown=e=>{drag=[e.clientX,e.clientY];map.setPointerCapture(e.pointerId)};map.onpointermove=e=>{if(!drag)return;panX+=e.clientX-drag[0];panY+=e.clientY-drag[1];drag=[e.clientX,e.clientY];draw()};map.onpointerup=()=>drag=null;map.onpointercancel=()=>drag=null;map.addEventListener(\'wheel\',e=>{e.preventDefault();zoom=Math.max(.3,Math.min(4,zoom*Math.exp(-e.deltaY*.001)));draw()},{passive:false});chart.onclick=e=>{const w=chart.getBoundingClientRect().width;slider.value=Math.max(0,Math.min(end,(e.offsetX-47)/(w-94)*end));draw()};window.addEventListener(\'resize\',draw);draw();\n\n})();\n</script></body></html>\n'


class DiagnosticRecorder:
    """Record an estimated space-time map, without additional sensor requests."""
    def __init__(self, path):
        self.path = os.path.splitext(path)[0] + "_trace.jsonl"
        self.html = os.path.splitext(path)[0] + "_map.html"
        self.file = open(self.path, "w", buffering=65536)
        self.t0 = time.monotonic()
        self.pose = None
        self.phase = "initial scan"
        self.plan = None
        self.target = None
        self.wheels = [0, 0]
        self.last_flush = self.t0
        self.failed = False
        self.write("metadata", settings={name: globals()[name] for name in (
            "POST_SPACING", "POST_RADIUS", "ROBOT_RADIUS", "SENSOR_FWD",
            "MIN_SCAN_RANGE", "VERIFY_GEOMETRY_MARGIN", "SNAKE_ASSUMED_BRAKE",
            "SNAKE_FRONT_MAX_AGE", "SNAKE_ARC_PREVIEW_CM", "SNAKE_LOOKAHEAD",
            "SNAKE_CRUISE", "SNAKE_CURVE_SPEED", "SNAKE_CLOSE_SPEED", "SNAKE_SCAN_SPEED",
            "SNAKE_SCAN_MAX_VELOCITY", "SNAKE_SCAN_RTT_FLOOR", "LATERAL", "LOOP_R")})

    def write(self, kind, **fields):
        if self.failed:
            return
        try:
            now = time.monotonic()
            row = {"t": round(now-self.t0, 4), "kind": kind, "phase": self.phase, **fields}
            self.file.write(json.dumps(row, allow_nan=False, separators=(",", ":"))+"\n")
            if kind == "event" or now-self.last_flush > 1:
                self.file.flush()
                self.last_flush = now
        except Exception as exc:
            self.failed = True
            print("WARNING: diagnostic recording failed:", exc)

    def snapshot(self, pose=None, override=None):
        pose = pose or self.pose
        if pose is None:
            return {}
        out = {"pose": list(override or (pose.x, pose.y, pose.h)), "wheels": self.wheels[:]}
        if pose.filter is not None:
            f = pose.filter
            out["posts"] = [[*f.post(i), i in f.seen] for i in range(f.count)]
            out["sigma"] = [math.sqrt(max(0.,float(f.P[0,0]))), math.sqrt(max(0.,float(f.P[1,1]))), math.degrees(math.sqrt(max(0.,float(f.P[2,2]))))]
        return out

    def finish(self, outcome):
        self.write("event", reason=outcome, **self.snapshot())
        self.file.close()
        # Rendering happens only after motor shutdown. No plotting package needed.
        rows = []
        with open(self.path) as source:
            for line in source:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    continue
        payload = json.dumps(rows, separators=(",", ":")).replace("<", "\\u003c")
        with open(self.html, "w") as out:
            out.write(DIAGNOSTIC_HTML.replace("__TRACE_DATA__", payload))
        print("Diagnostic trace:", self.path)
        print("Interactive 2D map:", self.html)


def diag(kind, pose=None, override=None, **fields):
    """Diagnostics are observational; a logging error must not affect motion."""
    if DIAGNOSTICS is not None and not DIAGNOSTICS.failed:
        try:
            DIAGNOSTICS.write(kind, **DIAGNOSTICS.snapshot(pose, override), **fields)
        except Exception as exc:
            DIAGNOSTICS.failed = True
            print("WARNING: diagnostic sample failed:", exc)


def diag_phase(name, pose=None):
    if DIAGNOSTICS is not None:
        DIAGNOSTICS.phase = name
        DIAGNOSTICS.plan = None
        DIAGNOSTICS.target = None
        diag("event", pose, reason=name)


def diag_plan(point, span, end, direction, pose):
    if DIAGNOSTICS is not None:
        diag("plan", pose, points=[list(point(i/40)) for i in range(41)], target=list(end), direction=direction)


def diag_preview(pose, curvature, length):
    a = math.radians(pose.h)
    out = []
    for i in range(25):
        d = length*i/24
        if abs(curvature)<1e-8:
            dx,dy=d*math.cos(a),d*math.sin(a)
        else:
            dx=(math.sin(a+curvature*d)-math.sin(a))/curvature
            dy=(math.cos(a)-math.cos(a+curvature*d))/curvature
        out.append([pose.x+dx,pose.y+dy])
    return out


def set_motors(bus, speeds):
    data = []
    for s in speeds:
        data.extend(struct.pack(">h", int(s)))
    bus.write_i2c_block_data(MOTOR_ADDR, SPEED_REG, data)


STOP_WITH_PWM_ZERO = True   # also write PWM 0 on stop, as your repo's demo does on Ctrl+C
PWM_REG = 0x07


def stop(bus):
    if STOP_WITH_PWM_ZERO:
        bus.write_i2c_block_data(MOTOR_ADDR, PWM_REG, [0] * 8)
    set_motors(bus, (0, 0, 0, 0))
    if DIAGNOSTICS is not None:
        if any(DIAGNOSTICS.wheels):
            DIAGNOSTICS.wheels = [0, 0]
            diag("event", reason="Motor stop command")
        else:
            DIAGNOSTICS.wheels = [0, 0]


def drive(bus, left, right):
    set_motors(bus, (left, left, right, right))
    if DIAGNOSTICS is not None:
        DIAGNOSTICS.wheels = [int(left), int(right)]


def read_encoders(bus):
    counts = []
    for motor in range(4):
        reg = 0x20 + 2 * motor
        high = bus.read_i2c_block_data(MOTOR_ADDR, reg, 2)
        low = bus.read_i2c_block_data(MOTOR_ADDR, reg + 1, 2)
        counts.append(struct.unpack(">i", bytes(high + low))[0])
    return counts


def encoder_delta(a, b):
    return [((b[i] - a[i] + 2**31) % 2**32) - 2**31 for i in range(4)]


def distance_travelled(a, b):
    """Average distance moved in cm (negative = reversed)."""
    d = encoder_delta(a, b)
    return sum(d[i] / COUNTS_PER_CM[i] for i in range(4)) / 4.0


def heading_change(a, b):
    """Degrees turned since `a` (+ = right)."""
    d = encoder_delta(a, b)
    signs = (1, 1, -1, -1)
    return sum(signs[i] * d[i] * 90.0 / COUNTS_PER_90[i] for i in range(4)) / 4.0


# =========================================================
# POSE: where the robot thinks it is (dead reckoning)
# =========================================================
class Pose:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.h = 0.0
        self.filter = None

    def motion(self, ds, dh, kind="straight", local_delta=None):
        """Update pose from measured displacement; optional local arc integration."""
        if local_delta is None:
            a = math.radians(dh / 2.0)
            local_delta = (ds * math.cos(a), ds * math.sin(a))
        a = math.radians(self.h)
        lx, ly = local_delta
        dx = lx * math.cos(a) - ly * math.sin(a)
        dy = lx * math.sin(a) + ly * math.cos(a)
        if self.filter is not None:
            self.filter.predict(dx, dy, dh, ds, kind)
        else:
            self.x += dx
            self.y += dy
            self.h += dh


def wrap(angle):
    """Wrap an angle into -180..+180 so we always turn the short way."""
    return (angle + 180.0) % 360.0 - 180.0


class LandmarkFilter:
    """Joint EKF: [robot x,y,h(rad), post1 x,y, ...].

    The starting pose defines the world frame. Post spacing and alignment are
    uncertain priors, not hard constraints. Only verified range/bearing scans
    are observations. Cross-covariances prevent treating repeat observations
    of the same uncertain landmark as independent absolute fixes.
    """
    def __init__(self, pose, first, count):
        try:
            import numpy as np
        except ImportError as exc:
            raise RuntimeError("Install NumPy for servo run: sudo apt install python3-numpy") from exc
        self.np = np
        self.pose = pose
        self.count = count
        self.state = np.zeros(3 + 2 * count)
        self.state[:3] = [pose.x, pose.y, math.radians(pose.h)]
        self.P = np.zeros((len(self.state), len(self.state)))
        self.P[:3, :3] = np.diag([0.01, 0.01, math.radians(0.1)**2])
        for i in range(count):
            j = 3 + 2*i
            self.state[j:j+2] = [first[0] + i*POST_SPACING, first[1]]
            for k in range(count):
                m = 3 + 2*k
                # Common first-post uncertainty plus uncertain spacing increments.
                self.P[j,m] = LOC_FIRST_X_SIGMA**2 + min(i,k)*LOC_SPACING_SIGMA**2
                self.P[j+1,m+1] = LOC_FIRST_Y_SIGMA**2 + min(i,k)*LOC_LINE_SIGMA**2
        self.seen = {0}
        self.sync()

    def sync(self):
        self.pose.x, self.pose.y = map(float, self.state[:2])
        self.pose.h = math.degrees(float(self.state[2]))

    def post(self, index):
        j = 3 + 2*index
        return tuple(map(float, self.state[j:j+2]))

    def predict(self, dx, dy, dh, ds, kind):
        np = self.np
        F = np.eye(len(self.state))
        F[0,2], F[1,2] = -dy, dx
        self.state[:3] += [dx, dy, math.radians(dh)]
        self.P = F @ self.P @ F.T
        # Allow actual motion to differ from encoder motion. Turns/arc have
        # extra uncertainty for lateral skid and curved-wheel calibration.
        if kind == "rolling":
            # Variance accrues with travel/rotation, not with the number of loop samples.
            pos_std = math.sqrt(0.45*abs(ds)+0.10*abs(dh))
            heading_std = math.sqrt(0.20*abs(ds)+0.20*abs(dh))
        elif kind == "arc":
            pos_std = 4.0 + 0.10*abs(ds)
            heading_std = 4.0 + 0.10*abs(dh)
        elif kind == "turn":
            pos_std = 0.7 + 0.012*abs(dh)
            heading_std = 1.0 + 0.06*abs(dh)
        else:
            pos_std = 1.0 + 0.06*abs(ds)
            heading_std = 1.0 + 0.035*abs(ds) + 0.06*abs(dh)
        self.P[:3,:3] += np.diag([pos_std**2, pos_std**2, math.radians(heading_std)**2])
        self.sync()

    def measurement(self, index):
        np = self.np
        j = 3 + 2*index
        x,y,h = self.state[:3]
        c,t = math.cos(h), math.sin(h)
        dx = self.state[j] - x - SENSOR_FWD*c
        dy = self.state[j+1] - y - SENSOR_FWD*t
        r = math.hypot(dx,dy)
        if r <= POST_RADIUS:
            raise RuntimeError("Invalid landmark geometry")
        H = np.zeros((2,len(self.state)))
        # Differentiate sensor-to-post vector wrt robot x,y,h and landmark x,y.
        J = np.zeros((2,len(self.state)))
        J[0,0], J[1,1] = -1.0,-1.0
        J[0,2], J[1,2] = SENSOR_FWD*t,-SENSOR_FWD*c
        J[0,j], J[1,j+1] = 1.0,1.0
        H[0] = np.array([dx/r,dy/r]) @ J
        H[1] = np.array([-dy/r**2,dx/r**2]) @ J
        H[1,2] -= 1.0
        return r-POST_RADIUS, wrap(math.degrees(math.atan2(dy,dx)-h)), H

    def innovation(self, index, dist, bearing, edge=False, range_only=False, noise_scale=1.0):
        np = self.np
        er, eb, H = self.measurement(index)
        R = np.diag([LOC_RANGE_SIGMA**2, math.radians(LOC_BEARING_SIGMA*(1.7 if edge else 1.0))**2])
        residual = np.array([dist-er, math.radians(wrap(bearing-eb))])
        R *= noise_scale**2
        if range_only:
            residual,H,R = residual[:1],H[:1,:],R[:1,:1]
        S = H @ self.P @ H.T + R
        score = float(residual @ np.linalg.solve(S,residual))
        return residual,H,R,S,score

    def observe(self, index, dist, bearing, edge=False, range_only=False, noise_scale=1.0):
        np = self.np
        residual,H,R,S,score = self.innovation(index,dist,bearing,edge,range_only,noise_scale)
        gate = 6.63 if range_only else LOC_GATE
        bearing_text = 'bearing not used' if range_only else f'bearing residual {math.degrees(residual[1]):+.1f} deg'
        print(f"  localization P{index+1}: range residual {residual[0]:+.1f} cm, {bearing_text}, gate {score:.2f}/{gate}")
        diag("event", self.pose, reason=f"EKF P{index+1} candidate", range_cm=dist, bearing_deg=bearing, range_only=range_only, gate_score=score, gate_limit=gate, residual_cm=float(residual[0]))
        if score > gate:
            print("  rejected: inconsistent with predicted landmark")
            diag("event", self.pose, reason="EKF rejected: inconsistent with predicted landmark")
            return False
        # Reject ambiguous matches with another mapped or predicted course post.
        for other in range(self.count):
            if other == index:
                continue
            try:
                er,eb,_ = self.measurement(other)
            except RuntimeError:
                continue  # predicted other post is too close for a range/bearing model
            if MIN_SCAN_RANGE <= er <= MAX_SCAN_RANGE and abs(wrap(bearing-eb)) <= 25 and abs(dist-er) <= LOC_MAX_RANGE_WINDOW:
                _,_,_,_,other_score = self.innovation(other,dist,bearing,edge,range_only,noise_scale)
                if other_score <= gate and other_score < score + 2.0:
                    print(f"  rejected: ambiguous with P{other+1}")
                    diag("event", self.pose, reason=f"EKF rejected: ambiguous with P{other+1}")
                    return False
        K = np.linalg.solve(S,H @ self.P).T
        delta = K @ residual
        if math.hypot(*delta[:2]) > LOC_MAX_POSE_SHIFT or abs(math.degrees(delta[2])) > LOC_MAX_HEADING_SHIFT:
            print("  rejected: single pose correction exceeds limit")
            diag("event", self.pose, reason="EKF rejected: single pose correction exceeds limit")
            return False
        proposed = self.state + delta
        # Reject corrections that would put the cart inside a mapped post or
        # reverse the order of the posts along the course.
        for k in self.seen | {index}:
            j = 3 + 2*k
            if math.hypot(*(proposed[j:j+2]-proposed[:2])) < ROBOT_RADIUS+POST_RADIUS:
                print("  rejected: corrected pose overlaps a post")
                diag("event", self.pose, reason="EKF rejected: corrected pose overlaps a post")
                return False
        for k in range(self.count-1):
            j = 3+2*k
            if not 0.5*POST_SPACING <= proposed[j+2]-proposed[j] <= 1.5*POST_SPACING:
                print("  rejected: implausible post spacing")
                diag("event", self.pose, reason="EKF rejected: implausible post spacing")
                return False
        old_pose = self.state[:3].copy()
        old_post = self.post(index)
        self.state = proposed
        A = np.eye(len(self.state))-K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T  # Joseph form
        self.P = (self.P+self.P.T)/2
        self.seen.add(index)
        self.sync()
        diag("event", self.pose, reason=f"EKF P{index+1} accepted ({'range only' if range_only else 'range and bearing'})", before_pose=[float(old_pose[0]),float(old_pose[1]),math.degrees(float(old_pose[2]))], correction=[float(delta[0]),float(delta[1]),math.degrees(float(delta[2]))])
        print(f"  pose correction: dx={delta[0]:+.1f} cm dy={delta[1]:+.1f} cm dh={math.degrees(delta[2]):+.1f} deg")
        print(f"  pose: ({old_pose[0]:.1f}, {old_pose[1]:.1f}, {math.degrees(old_pose[2]):.1f} deg) -> "
              f"({self.pose.x:.1f}, {self.pose.y:.1f}, {self.pose.h:.1f} deg)")
        px,py=self.post(index)
        print(f"  map P{index+1}: ({old_post[0]:.1f}, {old_post[1]:.1f}) -> ({px:.1f}, {py:.1f})")
        print(f"  pose sigma: x={math.sqrt(max(0,self.P[0,0])):.1f} cm y={math.sqrt(max(0,self.P[1,1])):.1f} cm h={math.degrees(math.sqrt(max(0,self.P[2,2]))):.1f} deg")
        print("  map: " + "; ".join(f"P{k+1}=({self.post(k)[0]:.1f},{self.post(k)[1]:.1f})" for k in sorted(self.seen)))
        return True


class Watchdog:
    """Aborts a movement that takes too long or stops making progress."""
    def __init__(self):
        self.start = self.last = time.monotonic()
        self.best = 0.0

    def check(self, progress):
        now = time.monotonic()
        if now - self.start > MOVE_TIMEOUT:
            raise RuntimeError("Movement timeout")
        if progress > self.best + 0.2:
            self.best = progress
            self.last = now
        if now - self.last > STALL_TIMEOUT:
            raise RuntimeError("Motors stalled")


# =========================================================
# MOVES: rotate in place, drive straight, go to a point
# =========================================================
@track("turning")
def turn_by(bus, pose, angle):
    """Rotate in place by `angle` degrees (+ = right). Stops commanding early to allow for coasting."""
    if abs(angle) < 1.0:
        return
    direction = 1 if angle > 0 else -1
    target = abs(angle)
    lead = min(TURN_COAST_DEG, target / 2)
    start = read_encoders(bus)
    watch = Watchdog()
    try:
        while True:
            enc = read_encoders(bus)
            turned = direction * heading_change(start, enc)
            dh = direction*turned
            ds = distance_travelled(start, enc)
            a = math.radians(pose.h+dh/2)
            diag("motion", pose, override=(pose.x+ds*math.cos(a),pose.y+ds*math.sin(a),pose.h+dh), motion="pivot")
            remaining = target - turned
            if remaining <= lead:
                break
            watch.check(turned)
            speed = SLOW_SPEED if remaining < 25 else SNAKE_PIVOT_SPEED
            drive(bus, direction * speed, -direction * speed)
            time.sleep(SAMPLE)
    finally:
        stop(bus)
    time.sleep(SETTLE)
    actual = heading_change(start, read_encoders(bus))
    if pose.filter is not None:
        pose.motion(distance_travelled(start, read_encoders(bus)), actual, "turn")
    else:
        pose.h += actual
    diag("motion", pose, motion="pivot settled")
    print(f"  turned {actual:+.1f} deg (asked {angle:+.1f})")


def turn_to(bus, pose, heading):
    """Face world heading `heading`, unless we are already within TURN_TOL of it."""
    error = wrap(heading - pose.h)
    if abs(error) > TURN_TOL:
        turn_by(bus, pose, error)


@track("driving")
def drive_straight(bus, pose, cm, aim=None, max_speed=None):
    """Drive `cm` (negative = reverse) while steering toward world heading `aim`.

    Steering uses the encoder heading estimate, so a small heading error at the start
    is curved out smoothly while driving instead of by a jerky corrective turn.
    """
    if abs(cm) < 1.0:
        return
    if aim is None:
        aim = pose.h
    speed_limit = DRIVE_SPEED if max_speed is None else min(DRIVE_SPEED, max_speed)
    sign = 1 if cm > 0 else -1
    target = abs(cm)
    lead = min(DRIVE_COAST_CM, target / 2)
    start = read_encoders(bus)
    watch = Watchdog()
    try:
        while True:
            now = read_encoders(bus)
            done = sign * distance_travelled(start, now)
            dh = heading_change(start,now)
            a = math.radians(pose.h+dh/2)
            diag("motion", pose, override=(pose.x+sign*done*math.cos(a),pose.y+sign*done*math.sin(a),pose.h+dh), motion="straight recovery")
            remaining = target - done
            if remaining <= lead:
                break
            watch.check(done)
            if max_speed is not None:
                # Guarded legs: progressive braking, retaining the existing slow speed.
                fraction = max(0.0, min(1.0, (remaining - 5.0) / (SERVO_BRAKE_CM - 5.0)))
                speed = sign * (min(SLOW_SPEED, speed_limit) +
                                fraction * (speed_limit - min(SLOW_SPEED, speed_limit)))
            else:
                speed = sign * (min(SLOW_SPEED, speed_limit) if remaining < 15 else speed_limit)
            error = wrap(pose.h + heading_change(start, now) - aim)   # + = pointing too far right
            limit = 0.5 * abs(speed)
            fix = max(-limit, min(limit, STEER_GAIN * error))
            drive(bus, speed - fix, speed + fix)
            time.sleep(SAMPLE)
    finally:
        stop(bus)
    time.sleep(SETTLE)
    end = read_encoders(bus)
    actual = distance_travelled(start, end)
    drift = heading_change(start, end)
    pose.motion(actual, drift)
    diag("motion", pose, motion="straight settled")
    print(f"  drove {actual:+.1f} cm (asked {cm:+.1f}); now ({pose.x:.0f}, {pose.y:.0f}) h={pose.h:.0f}")


    


# =========================================================
# SCANNER: talks to the Arduino
# =========================================================
class Scanner:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=2)
        time.sleep(2.5)                 # opening the port resets the Uno
        self.ser.reset_input_buffer()
        self.look(0)                    # also proves the link works

    def look(self, angle):
        """Point the servo at `angle` (+ = right); return one distance in cm or None."""
        if SERVO_DIRECTION not in (-1, 1):
            raise ValueError("SERVO_DIRECTION must be +1 or -1")
        commanded = SERVO_DIRECTION * int(round(angle))
        if abs(commanded) > SERVO_LIMIT:
            raise ValueError("Servo angle outside configured limit")
        self.ser.write(f"P,{commanded}\n".encode("ascii"))
        for _ in range(5):
            line = self.ser.readline().decode("ascii", errors="ignore").strip()
            if not line:
                raise RuntimeError("Arduino did not answer")
            parts = line.split(",")
            if parts[0] == "R" and len(parts) == 3:
                # Ignore a delayed reply to a different angle.
                if float(parts[1]) != commanded:
                    continue
                if parts[2] == "NONE":
                    diag("ping", angle_deg=angle, range_cm=None, mode="stationary")
                    return None
                distance = float(parts[2])
                if not math.isfinite(distance) or distance <= 0:
                    raise RuntimeError("Invalid sonar distance")
                diag("ping", angle_deg=angle, range_cm=distance, mode="stationary")
                return distance
        raise RuntimeError("No valid reply from Arduino")


def sweep_side(scanner, side, step=SIDE_SWEEP_STEP):
    """Search from straight ahead toward the expected side only; include 45 degrees."""
    if side not in (-1, 1) or step <= 0:
        raise ValueError("Invalid scan side or step")
    limit = min(SIDE_SWEEP_LIMIT, SERVO_LIMIT)
    angles = list(range(0, limit + 1, step))
    if angles[-1] != limit:
        angles.append(limit)
    readings = []
    print(f"  servo sweep: 0 to {side * limit:+d} deg (physical {'RIGHT' if side == 1 else 'LEFT'}; Arduino endpoint {SERVO_DIRECTION * side * limit:+d})")
    for angle in angles:
        angle *= side
        d = scanner.look(angle)
        text = "--" if d is None else f"{d:.1f} cm"
        print(f"    {angle:+4d} deg  {text}")
        readings.append((angle, d))
    scanner.look(0)
    return readings


@track("scanning")
def forward_clear(scanner, travel):
    """Check actual forward direction while stopped, not the end of a side sweep.

    A farther echo beyond the planned leg is allowed. NONE is only a missing
    echo, not proof of clearance. Reject every close return, including those
    below the reliable ranging interval.
    """
    limit = max(MIN_SCAN_RANGE, travel + max(0.0, ROBOT_RADIUS - SENSOR_FWD)
                + FORWARD_BUFFER_CM)
    readings = [scanner.look(0) for _ in range(FORWARD_CHECK_READINGS)]
    blocked = any(d is not None and d <= limit for d in readings)
    values = ", ".join("NONE" if d is None else f"{d:.1f}" for d in readings)
    print(f"  forward 0 deg: [{values}] cm, check range {limit:.1f} cm -> "
          f"{'BLOCKED' if blocked else 'no blocking echo'}")
    return not blocked


def segment_clear(pose, travel, heading, obstacles):
    """Conservative straight-segment check against estimated post centres."""
    a = math.radians(heading)
    ux, uy = math.cos(a), math.sin(a)
    need = ROBOT_RADIUS + POST_RADIUS + VERIFY_GEOMETRY_MARGIN
    for px, py in obstacles:
        dx, dy = px - pose.x, py - pose.y
        t = max(0.0, min(travel, dx * ux + dy * uy))
        if math.hypot(dx - t * ux, dy - t * uy) < need:
            return False
    return True


def guarded_go_to(bus, pose, x, y, scanner, obstacles=()):
    """Small stopped correction at the turnaround, with geometry and sonar guards."""
    print(f"  guarded turnaround alignment to ({x:.0f}, {y:.0f})")
    for _ in range(3):
        dx,dy=x-pose.x,y-pose.y
        dist=math.hypot(dx,dy)
        if dist<ARRIVE_TOL:
            return
        aim=math.degrees(math.atan2(dy,dx))
        if not segment_clear(pose,0.,pose.h,obstacles):
            raise RuntimeError('Insufficient clearance for turnaround alignment pivot')
        for _ in range(2):
            error=wrap(aim-pose.h)
            if abs(error)<=2.5:
                break
            turn_by(bus,pose,error)
        if abs(wrap(aim-pose.h))>2.5:
            raise RuntimeError('Unable to align before forward check')
        if not forward_clear(scanner,dist) or not segment_clear(pose,dist,pose.h,obstacles):
            raise RuntimeError('Turnaround alignment path blocked; stopped')
        drive_straight(bus,pose,dist,pose.h,max_speed=SNAKE_CLOSE_SPEED)
    if math.hypot(x-pose.x,y-pose.y)>=ARRIVE_TOL:
        raise RuntimeError('Turnaround alignment waypoint not reached')


def find_post(readings, d_lo, d_hi):
    """Return (distance_cm, bearing_deg) of the post in a sweep, or None."""
    FAR = 1e9
    raw = [d if (d is not None and d_lo <= d <= d_hi) else FAR for _, d in readings]
    smooth = []                                  # 3-point median: ignores a lone wild reading
    for i in range(len(raw)):
        window = sorted(raw[max(0, i - 1): i + 2])
        smooth.append(window[len(window) // 2])
    if not smooth or min(smooth) >= FAR:
        return None
    best = min(smooth)
    cluster = [i for i, d in enumerate(smooth) if d <= best + CLUSTER_TOL]
    angles = [readings[i][0] for i in cluster]
    if max(angles) - min(angles) > MAX_CLUSTER_DEG:
        return None                              # too wide to be a post
    return best, sum(angles) / len(angles)


def post_position(pose, dist, bearing):
    """Turn (distance, bearing) seen from the robot into the post centre in world x, y."""
    r = dist + POST_RADIUS                       # sonar sees the near surface; we want the centre
    b = math.radians(bearing)
    fwd = SENSOR_FWD + r * math.cos(b)
    right = r * math.sin(b)
    h = math.radians(pose.h)
    return (pose.x + fwd * math.cos(h) - right * math.sin(h),
            pose.y + fwd * math.sin(h) + right * math.cos(h))


def expected_view(pose, ex, ey):
    """Where (distance, bearing) should a post at world (ex, ey) appear from here?"""
    h = math.radians(pose.h)
    dx, dy = ex - pose.x, ey - pose.y
    fwd = dx * math.cos(h) + dy * math.sin(h)
    right = -dx * math.sin(h) + dy * math.cos(h)
    fwd -= SENSOR_FWD
    return math.hypot(fwd, right) - POST_RADIUS, math.degrees(math.atan2(right, fwd))


@track("scanning")
def locate_first_post(scanner, pose):
    """The first post is straight ahead at the start line: use three stationary pings."""
    valid = []
    for i in range(3):
        distance = scanner.look(0)
        text = "--" if distance is None else f"{distance:.1f} cm"
        print(f"  forward reading {i + 1}/3: {text}")
        if distance is not None and MIN_SCAN_RANGE <= distance <= MAX_SCAN_RANGE:
            valid.append(distance)
        time.sleep(0.05)

    if len(valid) < 2:
        raise RuntimeError(
            f"First post not reliably detected straight ahead ({len(valid)}/3 valid readings). "
            "Check alignment and sonar; no wide search was attempted."
        )

    valid.sort()
    # Anchor the map only on a pair of mutually consistent first-post pings.
    groups = [[d for d in valid if abs(d-v) <= LOC_CONFIRM_TOL] for v in valid]
    valid = max(groups, key=len)
    if len(valid) < 2 or max(valid)-min(valid) > LOC_CONFIRM_TOL:
        raise RuntimeError("First post readings inconsistent; cannot initialize map")
    distance = (valid[len(valid) // 2] if len(valid) % 2 else
                (valid[len(valid) // 2 - 1] + valid[len(valid) // 2]) / 2.0)
    x, y = post_position(pose, distance, 0.0)
    print(f"  POST 1 at {distance:.1f} cm straight ahead -> world ({x:.1f}, {y:.1f})")
    return x, y


class PostNotFound(RuntimeError):
    """Valid communications but no acceptable landmark observation."""


@track("scanning")
def locate_post(scanner, pose, scan_side, post_index):
    """Full expected-side sweep, opposite-side fallback, and confirmed EKF update."""
    dist, centre = expected_view(pose, *pose.filter.post(post_index))
    d_lo = max(MIN_SCAN_RANGE, dist - LOC_MAX_RANGE_WINDOW)
    d_hi = min(MAX_SCAN_RANGE, dist + LOC_MAX_RANGE_WINDOW)
    print(f"  expecting P{post_index+1} near {dist:.0f} cm, bearing {centre:+.0f} deg")
    for i, side in enumerate((scan_side, -scan_side)):
        print(f"  {'planned' if i == 0 else 'opposite-side fallback'} scan: {'RIGHT' if side == 1 else 'LEFT'}")
        readings = sweep_side(scanner, side, SIDE_SWEEP_STEP)
        found = find_post(readings, d_lo, d_hi)
        if found is None:
            continue
        dist, bearing = found
        nearby = [(a,d) for a,d in readings if d is not None and d_lo <= d <= d_hi
                  and abs(d-dist) <= CLUSTER_TOL and abs(a-bearing) <= MAX_CLUSTER_DEG/2]
        if not any(0 < abs(a-b) <= SIDE_SWEEP_STEP+0.1 for a,_ in nearby for b,_ in nearby):
            print("  rejected: no adjacent consistent raw returns")
            continue
        confirm = [scanner.look(bearing) for _ in range(3)]
        scanner.look(0)
        valid = sorted(d for d in confirm if d is not None and d_lo <= d <= d_hi and abs(d-dist) <= LOC_CONFIRM_TOL)
        if len(valid) < 2 or max(valid)-min(valid) > LOC_CONFIRM_TOL:
            print("  rejected: repeat sonar readings inconsistent")
            continue
        edge = any(abs(a) <= SIDE_SWEEP_STEP or abs(a) >= SIDE_SWEEP_LIMIT-SIDE_SWEEP_STEP for a,_ in nearby)
        if pose.filter.observe(post_index,sum(valid)/len(valid),bearing,edge):
            return pose.filter.post(post_index)
    raise PostNotFound("Post not found on either servo side")


def _closest(points, posts):
    """Smallest distance from any sampled point on a path to any post centre."""
    return min(math.hypot(x - px, y - py) for x, y in points for px, py in posts)


@track("driving")
def continuous_arc(bus, pose, post_x, post_y, side, radius=None):
    """Drive a continuous 180-degree arc around a known post.

    side is +1 for the outbound right-hand lane and -1 for the left-hand lane.
    Integrate the measured arc without snapping to its ideal endpoint.
    """
    if radius is None:
        radius = LOOP_R

    target_angle = -180.0 * side
    direction = 1 if target_angle > 0 else -1
    ratio = ARC_TRACK / (2.0 * radius)
    left_speed = round(ARC_SPEED * (1.0 + direction * ratio))
    right_speed = round(ARC_SPEED * (1.0 - direction * ratio))

    print(f"  continuous 180-degree arc: radius {radius:.1f} cm, "
          f"effective track {ARC_TRACK:.1f} cm")
    print(f"  motor commands: left {left_speed}, right {right_speed}; "
          f"base speed {ARC_SPEED}")

    start = read_encoders(bus)
    previous = start
    arc_heading = lx = ly = 0.0

    def arc_angle(a,b):
        d=encoder_delta(a,b)
        return sum(sign*d[i]*90.0/ARC_COUNTS_PER_90[i] for i,sign in enumerate((1,1,-1,-1)))/4.0

    def integrate(current):
        nonlocal previous,arc_heading,lx,ly
        dh=arc_angle(previous,current)
        ds=distance_travelled(previous,current)
        mid=math.radians(arc_heading+dh/2)
        lx+=ds*math.cos(mid)
        ly+=ds*math.sin(mid)
        arc_heading+=dh
        previous=current

    watch = Watchdog()
    target = abs(target_angle)
    lead = min(ARC_COAST_DEG, target / 2.0)
    try:
        while True:
            current = read_encoders(bus)
            integrate(current)
            a=math.radians(pose.h)
            diag("motion", pose, override=(pose.x+lx*math.cos(a)-ly*math.sin(a),pose.y+lx*math.sin(a)+ly*math.cos(a),pose.h+arc_heading), motion="turnaround")
            turned = direction * arc_angle(start,current)
            remaining = target - turned
            if remaining <= lead:
                break
            watch.check(turned)
            drive(bus, left_speed, right_speed)
            time.sleep(SAMPLE)
    finally:
        stop(bus)

    time.sleep(SETTLE)
    end = read_encoders(bus)
    integrate(end)
    actual = arc_heading
    pose.motion(distance_travelled(start,end), actual, "arc", (lx,ly))
    diag("motion", pose, motion="turnaround settled")
    print(f"  arc heading change {actual:+.1f} deg (target {target_angle:+.1f}); "
          f"encoder endpoint ({pose.x:.1f}, {pose.y:.1f}), no ideal-position reset")


# =========================================================
# ROLLING SLALOM
# =========================================================
class RollingSonar:
    """One outstanding Arduino request, polled without blocking the motor loop."""
    def __init__(self, scanner):
        self.scanner = scanner
        self.ser = scanner.ser
        self.old_timeout = self.ser.timeout
        self.old_write_timeout = self.ser.write_timeout
        self.pending = None
        self.buf = b''
        self.active = False
        self.front_time = None
        self.front_distance = None
        self.front_pose = None
        self.worst_rtt = 0.0
        self.side_since_front = 0

    def resume(self):
        self.ser.timeout = 0
        self.ser.write_timeout = 0.2
        self.buf = b''
        self.pending = None
        self.active = True
        self.front_time = None
        self.front_distance = None
        self.front_pose = None
        self.side_since_front = 0

    def request(self, angle, pose, target=None):
        if self.pending is not None:
            raise RuntimeError('Overlapping sonar requests')
        angle = int(round(angle))
        commanded = angle * SERVO_DIRECTION
        if abs(angle) > SIDE_SWEEP_LIMIT:
            raise RuntimeError('Rolling sonar angle outside limit')
        self.ser.write(f'P,{commanded}\n'.encode('ascii'))
        self.pending = (angle, commanded, target, time.monotonic(), (pose.x, pose.y, pose.h))

    def poll(self, pose):
        if self.pending is None:
            return None
        angle, cmd, target, sent, before = self.pending
        n = self.ser.in_waiting
        if n:
            self.buf += self.ser.read(n)
        if len(self.buf) > 1024:
            raise RuntimeError('Rolling sonar framing error')
        while b'\n' in self.buf:
            raw, self.buf = self.buf.split(b'\n', 1)
            parts = raw.decode('ascii', errors='ignore').strip().split(',')
            if len(parts) != 3 or parts[0] != 'R':
                continue
            if float(parts[1]) != cmd:
                continue
            d = None if parts[2] == 'NONE' else float(parts[2])
            if d is not None and (not math.isfinite(d) or d <= 0):
                raise RuntimeError('Invalid rolling sonar range')
            now = time.monotonic()
            if now - sent > SNAKE_PING_TIMEOUT:
                raise RuntimeError('Rolling sonar reply too late; stopped')
            self.pending = None
            self.worst_rtt = max(self.worst_rtt, now-sent)
            if target is None:
                self.side_since_front = 0
            else:
                self.side_since_front += 1
            ping_pose = ( (before[0]+pose.x)/2, (before[1]+pose.y)/2, before[2]+wrap(pose.h-before[2])/2 )
            diag("ping", pose, override=ping_pose, angle_deg=angle, range_cm=d, mode="rolling forward" if target is None else "rolling side", target_post=None if target is None else target+1, rtt_s=now-sent, request_pose=list(before), reply_pose=[pose.x,pose.y,pose.h], travel_cm=math.hypot(pose.x-before[0],pose.y-before[1]), turn_deg=abs(wrap(pose.h-before[2])))
            if target is None:
                # Use request time as conservative age, not time the reply arrived.
                self.front_time, self.front_distance = sent, d
            elif d is not None and d <= MIN_SCAN_RANGE:
                raise RuntimeError(f'Rolling side echo {d:.1f} cm; stopped')
            mid = Pose()
            mid.x = (before[0] + pose.x)/2
            mid.y = (before[1] + pose.y)/2
            mid.h = before[2] + wrap(pose.h-before[2])/2
            span = math.hypot(pose.x-before[0], pose.y-before[1])
            rotation = abs(wrap(pose.h-before[2]))
            if target is None:
                self.front_pose = mid
            return angle, target, d, mid, span, rotation
        if time.monotonic() - sent > SNAKE_PING_TIMEOUT:
            raise RuntimeError('Rolling sonar timeout; stopped')
        return None

    def pause(self, pose):
        """Call only with motors stopped. Drain pending request before blocking scans."""
        try:
            while self.pending is not None:
                self.poll(pose)
                time.sleep(0.01)
        finally:
            self.restore()

    def restore(self):
        if self.active:
            self.ser.timeout = self.old_timeout
            self.ser.write_timeout = self.old_write_timeout
            self.active = False


class MovingObservation:
    """Range evidence from distinct pings, using their estimated acquisition poses.

    Try the predicted bearing and nearby angles first, skip occluded rays,
    and reuse an unambiguous forward ping when it is looking at the target.
    Require two agreeing observations (at least one deliberate side ping).
    Without bracketed beam edges, never use the servo angle as a precise bearing.
    """
    def __init__(self, index):
        self.index = index
        self.samples = []
        self.used = set()
        self.offsets = (0, -8, 8, -16, 16, -24, 24, -4, 4)
        self.done = False

    def visible(self, pose, angle, target_r, landmark_filter=None):
        landmark_filter = landmark_filter if landmark_filter is not None else pose.filter
        for k in range(landmark_filter.count):
            if k == self.index:
                continue
            r,b = expected_view(pose,*landmark_filter.post(k))
            if r < target_r-15 and abs(wrap(angle-b)) < 24:
                return False
        return True

    def angle(self, pose, advance=True):
        if self.done or self.index is None:
            return None
        r,b,_ = pose.filter.measurement(self.index)
        if not 65 <= r <= 180 or abs(b) > SIDE_SWEEP_LIMIT:
            return None
        lo,hi = (-SIDE_SWEEP_LIMIT,0) if b < 0 else (0,SIDE_SWEEP_LIMIT)
        for i,off in enumerate(self.offsets):
            if i in self.used:
                continue
            angle = max(lo,min(hi,round(b+off)))
            if not self.visible(pose,angle,r):
                continue
            if advance:
                self.used.add(i)
            return angle
        return None

    def add(self, result, pose):
        angle, index, d, mid, span, rotation = result
        if self.done or self.index is None or index not in (None,self.index):
            return False
        if span > SNAKE_PING_MAX_TRAVEL or rotation > SNAKE_PING_MAX_TURN:
            if index is not None:
                print(f'  moving ping discarded: motion during ping {span:.1f} cm / {rotation:.1f} deg')
            return False
        er,eb = expected_view(mid,*pose.filter.post(self.index))
        offset = wrap(angle-eb)
        front = index is None
        # A forward reading is only useful for localization if it is closely
        # aligned with the expected target; safety checks still use it as usual.
        if not 60 <= er <= 190 or abs(offset) > (12 if front else 28):
            return False
        if not self.visible(mid,angle,er,pose.filter):
            return False
        valid = d is not None and MIN_SCAN_RANGE <= d <= MAX_SCAN_RANGE and abs(d-er) <= RANGE_TOL
        if valid:
            # Reject alternate landmark matches including farther posts.
            for k in range(pose.filter.count):
                if k == self.index:
                    continue
                r,b = expected_view(mid,*pose.filter.post(k))
                if abs(d-r) <= SNAKE_ECHO_MATCH_TOL and abs(wrap(angle-b)) <= SNAKE_ECHO_MATCH_ANGLE:
                    return False
        if front and (not valid or abs(d-er)>15):
            return False
        residual = d-er if valid else None
        self.samples.append((offset,residual,mid.x,mid.y,front))
        print(f'  moving P{self.index+1}: {"front" if front else "side"} {angle:+d}, range {d}, predicted {er:.1f}, offset {offset:+.1f}')
        good = [v for v in self.samples if v[1] is not None]
        groups = [[v for v in good if abs(v[1]-r[1]) <= LOC_CONFIRM_TOL/2] for r in good]
        if not groups:
            return False
        cluster = max(groups,key=len)
        if len(cluster)<2 or all(v[4] for v in cluster):
            return False
        angles = [v[0] for v in cluster]
        spatial = max(math.hypot(v[2]-w[2],v[3]-w[3]) for v in cluster for w in cluster)
        if max(angles)-min(angles)<7 and spatial<8:
            return False
        early = len(cluster)==2
        if early and (max(abs(a) for a in angles)>18 or max(abs(v[1]) for v in cluster)>15):
            return False
        bad = [v[0] for v in self.samples if v[1] is None and not v[4]]
        bracketed = (not early and not any(v[4] for v in cluster) and
                     any(a < min(angles) for a in bad) and any(a > max(angles) for a in bad))
        if not bracketed and not early and len(self.used)<5:
            return False
        residuals = sorted(v[1] for v in cluster)
        rr = (residuals[(len(residuals)-1)//2]+residuals[len(residuals)//2])/2
        rb = sum(angles)/len(angles)
        er,eb,_ = pose.filter.measurement(self.index)
        distance = er+rr
        if not MIN_SCAN_RANGE <= distance <= MAX_SCAN_RANGE:
            return False
        accepted = pose.filter.observe(self.index,distance,wrap(eb+rb),edge=True,
                                       range_only=not bracketed,noise_scale=2.4 if early else 1.7)
        if accepted:
            self.done = True
            print(f'  moving localization accepted for P{self.index+1} ({"range + bearing" if bracketed else "range only"})')
        else:
            self.samples.clear()
        return accepted


def snake_path(start, end, heading, direction):
    """Smooth cubic with a horizontal end tangent, in course coordinates."""
    x0,y0 = start
    x1,y1 = end
    span = direction*(x1-x0)
    if span <= 0:
        raise RuntimeError('Snake target not ahead along course')
    base = 0 if direction == 1 else 180
    err = wrap(heading-base)
    if abs(err) > 65:
        raise RuntimeError('Snake heading too far from course direction')
    m0 = direction*math.tan(math.radians(err))
    # Cubic Hermite, slope is dy per positive course progress.
    def point(u):
        u = max(0., min(1., u))
        y = (2*u**3-3*u**2+1)*y0+(u**3-2*u**2+u)*span*m0+(-2*u**3+3*u**2)*y1
        return x0+direction*span*u, y
    return point, span


def snake_obstacles(pose):
    # Include both seen landmarks and the soft-prior locations of unseen posts.
    return [pose.filter.post(i) for i in range(pose.filter.count)]


def snake_plan(pose, end, direction):
    point, span = snake_path((pose.x,pose.y),end,pose.h,direction)
    obstacles = snake_obstacles(pose)
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN
    # Dense sampling with an extra 0.5 cm allowance for between-sample distance.
    steps = max(100, math.ceil(span*4))
    gap = _closest([point(i/steps) for i in range(steps+1)],obstacles)
    if gap < need+0.5:
        raise RuntimeError(f'Snake planned curve too close: {gap:.1f} cm vs {need+0.5:.1f}; stopped')
    return point, span, pose.x


def snake_lookahead(point, span, x0, pose, direction):
    progress = max(0., direction*(pose.x-x0))
    # Look ahead beyond the apex on its tangent. Avoid shrinking the pursuit
    # distance to zero, which would command a sharp turn at the waypoint.
    u = (progress+SNAKE_LOOKAHEAD)/span
    tx,ty = point(u)
    if u > 1:
        tx += direction*(u-1)*span
    a = math.radians(pose.h)
    dx,dy = tx-pose.x,ty-pose.y
    forward = dx*math.cos(a)+dy*math.sin(a)
    lateral = -dx*math.sin(a)+dy*math.cos(a)
    if forward <= 1:
        raise RuntimeError('Snake pursuit target not forward; stopped')
    curvature = 2*lateral/max(1.,dx*dx+dy*dy)
    return curvature, progress


def snake_arc_gap(pose, curvature, length, obstacles):
    """Exact closest mapped centre to a finite straight segment or circular arc.

    Avoid repeated discretized path sampling inside the speed-limit search.
    """
    a = math.radians(pose.h)
    ca, sa = math.cos(a), math.sin(a)
    length = max(0., length)
    if abs(curvature) < 1e-8:
        return min((math.hypot(px-pose.x-t*ca, py-pose.y-t*sa)
                    for px,py in obstacles
                    for t in (max(0.,min(length,(px-pose.x)*ca+(py-pose.y)*sa)),)), default=math.inf)
    k = curvature
    cx,cy = pose.x-sa/k, pose.y+ca/k
    radius = abs(1/k)
    sweep = k*length
    ex = pose.x+(math.sin(a+sweep)-sa)/k
    ey = pose.y+(ca-math.cos(a+sweep))/k
    start_angle = math.atan2(pose.y-cy,pose.x-cx)
    gap=math.inf
    for px,py in obstacles:
        gap=min(gap,math.hypot(px-pose.x,py-pose.y),math.hypot(px-ex,py-ey))
        angle=math.atan2(py-cy,px-cx)
        progress=((angle-start_angle) if k>0 else (start_angle-angle))%(2*math.pi)
        if progress <= abs(sweep)+1e-12:
            gap=min(gap,abs(math.hypot(px-cx,py-cy)-radius))
    return gap


def snake_arc_clear(pose, curvature, length, obstacles):
    return snake_arc_gap(pose,curvature,length,obstacles) >= (ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5)


def arc_check_length(velocity):
    return max(10.,velocity*0.5+5.,velocity*0.15+velocity**2/(2*SNAKE_ASSUMED_BRAKE)+3.)


def arc_speed_limit(pose, curvature, obstacles, velocity, command):
    """Proactively reduce speed before the braking arc becomes unsafe.

    Do not increase speed on the basis of an uncalibrated model. A five cm
    preview reserve is additional to the unchanged hard braking-arc check.
    """
    if not snake_arc_clear(pose,curvature,10.+SNAKE_ARC_PREVIEW_CM,obstacles):
        return SLOW_SPEED
    # Conservative provisional conversion, using observed speed if greater.
    cm_per_command = max(1./12., velocity/max(command,1.) if command>=SLOW_SPEED else 0.)
    lo,hi = 0.,SNAKE_CRUISE*cm_per_command
    for _ in range(10):
        mid=(lo+hi)/2
        if snake_arc_clear(pose,curvature,arc_check_length(mid)+SNAKE_ARC_PREVIEW_CM,obstacles):
            lo=mid
        else:
            hi=mid
    return min(SNAKE_CRUISE,max(SLOW_SPEED,lo/cm_per_command))


def recovery_plan(bus, pose, end, direction):
    """Replan at rest. Try bounded heading changes only with pivot clearance."""
    def checked_plan(candidate):
        trial = Pose()
        trial.x,trial.y,trial.h,trial.filter = pose.x,pose.y,candidate,pose.filter
        try:
            plan = snake_plan(trial,end,direction)
            k,_ = snake_lookahead(*plan,trial,direction)
        except RuntimeError:
            return None
        if abs(k*ARC_TRACK/2)>SNAKE_MAX_RATIO or not snake_arc_clear(trial,k,10.,snake_obstacles(trial)):
            return None
        return plan
    if not snake_arc_clear(pose,0.,0.,snake_obstacles(pose)):
        raise RuntimeError("Recovery pose inside mapped clearance boundary; stopped")
    plan=checked_plan(pose.h)
    if plan is not None:
        return plan
    origin=pose.h
    # Choose the smallest feasible rotation; no blind translation or reversal.
    for offset in (10.,-10.,20.,-20.):
        candidate=origin+offset
        if checked_plan(candidate) is None:
            continue
        search_pivot(bus,pose,candidate)
        plan=checked_plan(pose.h)
        if plan is not None:
            return plan
        # The actual encoder-reported pivot did not yield a safe path.
        break
    raise RuntimeError('No safe recovery curve from stopped pose; stopped')


def rolling_integrate(bus, pose, previous):
    current = read_encoders(bus)
    ds = distance_travelled(previous,current)
    dh = sum(sign*d*90/c for sign,d,c in zip((1,1,-1,-1),encoder_delta(previous,current),ARC_COUNTS_PER_90))/4
    pose.motion(ds,dh,'rolling')
    return current, ds


def rolling_stop(bus, pose, previous, sonar, observation=None, stop_target=None):
    stop(bus)
    # Account for the actual coast before changing the reference pose.
    results = []
    until = time.monotonic()+SETTLE
    while time.monotonic() < until:
        previous,_ = rolling_integrate(bus,pose,previous)
        diag("motion", pose, motion="coast/settle")
        if sonar.active:
            result = sonar.poll(pose)
            if result is not None:
                results.append(result)
        time.sleep(SAMPLE)
    previous,_ = rolling_integrate(bus,pose,previous)
    diag("motion", pose, motion="settled")
    # Drain any outstanding ping; the chassis is stopped.
    while sonar.pending is not None:
        result = sonar.poll(pose)
        if result is not None:
            results.append(result)
        time.sleep(0.01)
    sonar.pause(pose)
    if stop_target is not None and math.hypot(pose.x-stop_target[0],pose.y-stop_target[1]) > SNAKE_STOP_TOL:
        raise RuntimeError("Snake stopped outside apex tolerance")
    if observation is not None:
        for result in results:
            observation.add(result,pose)
    return previous


def scan_velocity_limit(sonar, curvature):
    """Budget motion during a ping; do not relax validation of actual motion."""
    latency = max(SNAKE_SCAN_RTT_FLOOR, sonar.worst_rtt) + SNAKE_SCAN_RTT_RESERVE
    translation_limit = SNAKE_SCAN_TRAVEL_BUDGET / latency
    yaw_per_cm = abs(math.degrees(curvature))
    rotation_limit = SNAKE_SCAN_TURN_BUDGET / (latency * yaw_per_cm) if yaw_per_cm > 1e-6 else math.inf
    return min(SNAKE_SCAN_MAX_VELOCITY, translation_limit, rotation_limit)


def stopping_horizon(v):
    return max(MIN_SCAN_RANGE, v*SNAKE_FRONT_MAX_AGE + v*v/(2*SNAKE_ASSUMED_BRAKE) + 15.)


def speed_for_echo(distance, velocity, command):
    """Reduce the motor command proactively using the existing braking model.

    The measured velocity/command ratio is local and provisional. Never use
    this to increase a command or to permit travel inside the blind region.
    """
    if distance is None:
        return DRIVE_SPEED
    if distance <= MIN_SCAN_RANGE:
        return 0.
    a = SNAKE_ASSUMED_BRAKE
    t = SNAKE_FRONT_MAX_AGE
    room = max(0., distance-15.-SNAKE_RANGE_RESERVE)
    allowed_v = max(0., math.sqrt((a*t)**2+2*a*room)-a*t)
    # At standstill start from SLOW_SPEED, rather than guessing a high speed.
    units_per_cm_s = command/max(velocity,1.) if command > 0 else 12.
    units_per_cm_s = max(8.,min(18.,units_per_cm_s))
    return min(DRIVE_SPEED, max(SLOW_SPEED, allowed_v*units_per_cm_s))


def matching_front_post(sonar, pose):
    """Unique association only, using pose at ping midpoint, not current pose."""
    if sonar.front_pose is None or sonar.front_distance is None:
        return None
    d = sonar.front_distance
    if not MIN_SCAN_RANGE < d <= MAX_SCAN_RANGE:
        return None
    candidates = []
    for k in range(pose.filter.count):
        r,b = expected_view(sonar.front_pose,*pose.filter.post(k))
        if abs(r-d)<=SNAKE_ECHO_MATCH_TOL and abs(b)<=SNAKE_ECHO_MATCH_ANGLE:
            candidates.append(k)
    return candidates[0] if len(candidates)==1 and candidates[0] in pose.filter.seen else None


def stationary_front_sample(scanner, sonar, pose):
    """Refresh front evidence with the chassis stopped, before resuming."""
    vals = [scanner.look(0) for _ in range(FORWARD_CHECK_READINGS)]
    known = [d for d in vals if d is not None]
    distance = min(known) if known else None
    print(f'  stationary forward recheck: {vals}')
    if distance is not None and distance <= MIN_SCAN_RANGE:
        raise RuntimeError('Forward obstacle remains within unreliable near range; stopped')
    sonar.resume()
    sonar.front_time = time.monotonic()
    sonar.front_distance = distance
    mid = Pose()
    mid.x,mid.y,mid.h = pose.x,pose.y,pose.h
    sonar.front_pose = mid
    sonar.request(0,pose)


@track("scanning")
def targeted_fix(scanner, pose, index):
    """Fast stationary range-only fix at predicted bearing; full sweep if missed.

    Use range-only because the observed broad echo need not bracket its centre.
    Keep the full existing association and innovation checks.
    """
    r,b,_ = pose.filter.measurement(index)
    if not MIN_SCAN_RANGE<=r<=MAX_SCAN_RANGE or abs(b)>SIDE_SWEEP_LIMIT:
        return False
    side = -1 if b<0 else 1
    # Restrict to expected side, start at the predicted bearing.
    lo,hi = (-SIDE_SWEEP_LIMIT,0) if side<0 else (0,SIDE_SWEEP_LIMIT)
    angles = sorted(set(max(lo,min(hi,round(b+a))) for a in
                        (0,-SNAKE_TARGET_SWEEP_STEP,SNAKE_TARGET_SWEEP_STEP,-2*SNAKE_TARGET_SWEEP_STEP,2*SNAKE_TARGET_SWEEP_STEP,-SNAKE_TARGET_SWEEP_HALF,SNAKE_TARGET_SWEEP_HALF)),
                    key=lambda a:abs(a-b))
    good = []
    for angle in angles:
        d = scanner.look(angle)
        if d is not None and MIN_SCAN_RANGE<=d<=MAX_SCAN_RANGE and abs(d-r)<=RANGE_TOL:
            good.append((angle,d))
        # At least three adjacent or nearby consistent readings, then confirm.
        if len(good)>=3:
            group = [v for a,v in good if abs(a-angle)<=12 and abs(v-d)<=LOC_CONFIRM_TOL/2] if d is not None else []
            if len(group)>=3 and max(group)-min(group)<=LOC_CONFIRM_TOL/2:
                best = sorted(group)[len(group)//2]
                confirm = [scanner.look(angle)]
                if all(v is not None and MIN_SCAN_RANGE<=v<=MAX_SCAN_RANGE and abs(v-best)<=LOC_CONFIRM_TOL/2 for v in confirm):
                    scanner.look(0)
                    if pose.filter.observe(index,(best+sum(confirm))/(1+len(confirm)),angle,edge=True,range_only=True,noise_scale=1.8):
                        print(f'  targeted stationary localization P{index+1} accepted (range only)')
                        return True
                    return False
    scanner.look(0)
    return False


def search_pivot(bus, pose, heading):
    # A pivot sweeps the entire chassis. Never pivot when the mapped clearance
    # is already marginal, or blindly translate while searching for a post.
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+SNAKE_SEARCH_PIVOT_MARGIN
    if any(math.hypot(pose.x-px,pose.y-py)<need for px,py in snake_obstacles(pose)):
        raise RuntimeError('Insufficient mapped clearance for search pivot; stopped')
    error = wrap(heading-pose.h)
    if abs(error)>2.5:
        turn_by(bus,pose,error)


def recover_post(bus, scanner, pose, index, direction, side, prefer_full=False):
    """After reaching a post apex: targeted scan, both sides, bounded chassis search."""
    if not prefer_full and targeted_fix(scanner,pose,index):
        return
    try:
        locate_post(scanner,pose,side,index)
        return
    except PostNotFound:
        pass
    origin = pose.h
    _,bearing,_ = pose.filter.measurement(index)
    # Turn toward the predicted post first; then try the other direction.
    sign = -1 if bearing<0 else 1
    if abs(bearing)<5:
        sign = side
    for offset in (sign*SNAKE_SEARCH_TURN,-sign*SNAKE_SEARCH_TURN):
        print(f'  post search recovery: chassis toward {origin+offset:+.1f} deg')
        search_pivot(bus,pose,origin+offset)
        _,b,_ = pose.filter.measurement(index)
        scan_side = -1 if b<0 else 1
        try:
            locate_post(scanner,pose,scan_side,index)
            break
        except PostNotFound:
            if targeted_fix(scanner,pose,index):
                break
            continue
    else:
        raise PostNotFound('Post not found after both servo sides and bounded chassis turns; stopped')
    # Rejoin the tangent so the next cubic is not forced into a tight turn.
    base = 0. if direction==1 else 180.
    if abs(wrap(base-pose.h))>15:
        search_pivot(bus,pose,base)


@track("rolling")
def rolling_segment(bus, scanner, sonar, pose, endpoint, direction, next_index,
                    must_stop, previous, command):
    """Move to a post apex and search for the following post concurrently."""
    end = endpoint()
    print(f'  snake toward ({end[0]:.1f},{end[1]:.1f}), look ahead for {"none" if next_index is None else "P"+str(next_index+1)}')
    point,span,x0 = snake_plan(pose,end,direction)
    diag_plan(point,span,end,direction,pose)
    distance_limit = span*2+80
    obs = MovingObservation(next_index)
    if not sonar.active:
        stationary_front_sample(scanner,sonar,pose)
    watch = Watchdog()
    total = 0.
    last = time.monotonic()
    # A rolling handoff is not a start from rest. Use a conservative initial
    # velocity estimate until the next encoder samples refine it.
    velocity = command/12. if command else 0.
    last_log = last
    rechecks = 0
    close_logged = False
    arc_recoveries = 0
    first_approach = direction == 1 and len(pose.filter.seen) == 1
    # Prefer frequent front pings; bounded two-side bursts only with ample freshness. At most one request in flight.
    while True:
        previous,ds = rolling_integrate(bus,pose,previous)
        now = time.monotonic()
        dt = max(0.001, now-last)
        last = now
        total += max(0.,ds)
        velocity = 0.7*velocity+0.3*max(0.,ds/dt)
        result = sonar.poll(pose)
        if result is not None and next_index is not None:
            if obs.add(result,pose):
                end = endpoint()
                if direction*(end[0]-pose.x) > ARRIVE_TOL:
                    point,span,x0 = snake_plan(pose,end,direction)
                    diag_plan(point,span,end,direction,pose)
                else:
                    # The correction moved us to the apex; stop or advance only
                    # if both coordinate and clearance checks agree below.
                    pass
        # Record the exact pre-check state, even if the next condition aborts.
        diag("sample", pose, velocity_cm_s=velocity, command=command, front_cm=sonar.front_distance,
             front_age_s=None if sonar.front_time is None else now-sonar.front_time,
             horizon_cm=stopping_horizon(velocity), target=list(end), remaining_cm=direction*(end[0]-pose.x),
             next_post=None if next_index is None else next_index+1, localized=obs.done)
        # Check freshness and close echoes before allowing a rolling handoff.
        if now-sonar.front_time > SNAKE_FRONT_MAX_AGE:
            raise RuntimeError('No fresh forward sonar report; stopped')
        if sonar.front_distance is not None and sonar.front_distance <= MIN_SCAN_RANGE:
            stop(bus)  # stop before doing any extra diagnostic calculations
            # Diagnostic-only preview of the check the controller never reached.
            try:
                k,_ = snake_lookahead(point,span,x0,pose,direction)
                length = arc_check_length(velocity)
                diag("event", pose, reason="Near-range rule triggered BEFORE arc clearance check", front_cm=sonar.front_distance,
                     threshold_cm=MIN_SCAN_RANGE, horizon_cm=stopping_horizon(velocity), velocity_cm_s=velocity,
                     gap_cm=snake_arc_gap(pose,k,length,snake_obstacles(pose)), required_cm=ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5,
                     curvature=k, preview_cm=length, preview=diag_preview(pose,k,length), hypothetical=True)
            except Exception:
                diag("event", pose, reason="Near-range rule triggered; preview unavailable", front_cm=sonar.front_distance, threshold_cm=MIN_SCAN_RANGE)
            raise RuntimeError(f'Forward echo {sonar.front_distance:.1f} cm in unreliable near range; stopped')
        remain = direction*(end[0]-pose.x)
        lateral_error = abs(end[1]-pose.y)
        stopping = must_stop or (next_index is not None and not obs.done)
        if remain <= SNAKE_APEX_TOL:
            if lateral_error > SNAKE_APEX_Y_TOL or remain < -SNAKE_APEX_Y_TOL:
                raise RuntimeError(f'Snake missed apex: forward {remain:.1f}, lateral {lateral_error:.1f}; stopped')
            if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
                raise RuntimeError('Insufficient estimated clearance at apex')
            if stopping:
                previous = rolling_stop(bus,pose,previous,sonar,obs,stop_target=end)
                command = 0.
                if not segment_clear(pose,0.,pose.h,snake_obstacles(pose)):
                    raise RuntimeError("Insufficient estimated clearance after final observation")
            diag("event", pose, reason="Apex reached: stationary" if stopping else "Apex reached: rolling handoff", localized=obs.done, target=list(end))
            print(f'  snake apex reached ({pose.x:.1f},{pose.y:.1f}), heading {pose.h:.1f}; {"stopped" if stopping else "rolling"}')
            return previous, command, obs.done
        # Curved-path clearance and forward echoes work together. Never waive
        # the blind-range stop or accept a communication failure as clearance.
        horizon = stopping_horizon(velocity)
        d = sonar.front_distance
        matched = matching_front_post(sonar,pose)
        close = d is not None and d <= max(horizon + SNAKE_RANGE_RESERVE,
                                           SNAKE_CLOSE_RELEASE_CM if close_logged else 0.)
        if d is not None and d <= horizon and matched is None:
            if rechecks >= SNAKE_RECHECK_LIMIT:
                raise RuntimeError('Unexplained forward echo persists after rechecks; stopped')
            diag("event", pose, reason="Unexplained forward echo: pause/recheck", front_cm=d, horizon_cm=horizon, velocity_cm_s=velocity)
            print(f'  unexplained forward echo {d:.1f} cm / horizon {horizon:.1f}; pausing to reassess')
            previous = rolling_stop(bus,pose,previous,sonar)
            rechecks += 1
            stationary_front_sample(scanner,sonar,pose)
            command,velocity = 0.,0.
            end = endpoint()
            if direction*(end[0]-pose.x)>SNAKE_APEX_TOL:
                point,span,x0 = snake_plan(pose,end,direction)
                diag_plan(point,span,end,direction,pose)
            last = time.monotonic()
            watch.last = last
            continue
        watch.check(total)
        if total > distance_limit:
            raise RuntimeError('Snake segment distance limit; stopped')
        curvature,_ = snake_lookahead(point,span,x0,pose,direction)
        ratio = curvature*ARC_TRACK/2
        if abs(ratio) > SNAKE_MAX_RATIO:
            raise RuntimeError(f'Snake curvature too tight ({ratio:.2f}); stopped')
        # Check at least the distance needed to brake from the measured speed.
        check_length = arc_check_length(velocity)
        obstacles = snake_obstacles(pose)
        gap = snake_arc_gap(pose,curvature,check_length,obstacles)
        need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5
        if gap < need:
            # Stop before attempting a new trajectory; never shorten the hard
            # braking horizon simply to make an unsafe check pass.
            print(f'  arc warning: gap {gap:.1f}/{need:.1f} cm, preview {check_length:.1f} cm, velocity {velocity:.1f} cm/s, curvature {curvature:+.4f}, pose ({pose.x:.1f},{pose.y:.1f},{pose.h:.1f})')
            diag("event", pose, reason="Predicted arc clearance failed", gap_cm=gap, required_cm=need, curvature=curvature, preview_cm=check_length, preview=diag_preview(pose,curvature,check_length), velocity_cm_s=velocity)
            if arc_recoveries >= SNAKE_ARC_RECOVERY_LIMIT:
                raise RuntimeError('Predicted rolling arc too close after bounded recovery; stopped')
            previous = rolling_stop(bus,pose,previous,sonar)
            arc_recoveries += 1
            command,velocity = 0.,0.
            end = endpoint()
            if direction*(end[0]-pose.x)<=SNAKE_APEX_TOL:
                raise RuntimeError('Arc recovery stopped too near or beyond apex; stopped')
            point,span,x0 = recovery_plan(bus,pose,end,direction)
            diag_plan(point,span,end,direction,pose)
            previous = read_encoders(bus)  # possible recovery pivot already integrated
            stationary_front_sample(scanner,sonar,pose)
            last = time.monotonic()
            watch.last = last
            print(f'  arc recovery {arc_recoveries}/{SNAKE_ARC_RECOVERY_LIMIT}: checked new curve, cap {SNAKE_ARC_RECOVERY_SPEED}')
            continue
        desired = min(SNAKE_CRUISE, SNAKE_CURVE_SPEED if abs(ratio)>0.18 else SNAKE_CRUISE)
        caps = {"cruise/curve": desired}
        if first_approach:
            desired = min(desired,SNAKE_FIRST_APPROACH_SPEED)
        if arc_recoveries:
            desired = min(desired,SNAKE_ARC_RECOVERY_SPEED)
        caps["initial/recovery"] = desired
        arc_cap = arc_speed_limit(pose,curvature,obstacles,velocity,command)
        caps["arc preview"] = arc_cap
        desired = min(desired,arc_cap)
        if min(math.hypot(pose.x-px,pose.y-py) for px,py in snake_obstacles(pose)) < 100:
            desired = min(desired,SNAKE_NEAR_POST_SPEED)
        caps["near mapped post"] = desired
        # Slow only when an actual side measurement is possible/in flight.
        scan_angle = obs.angle(pose,advance=False) if not obs.done else None
        side_pending = sonar.pending is not None and sonar.pending[2] is not None
        scan_v_limit = scan_velocity_limit(sonar, curvature)
        if scan_angle is not None or side_pending:
            desired = min(desired,SNAKE_SCAN_SPEED)
            if command >= SLOW_SPEED and velocity > 1.0:
                # Avoid raising the command beyond the estimated motion budget.
                # Limit the command ratio to prevent exaggerated changes at low speed.
                units_per_cm_s = max(8., min(18., command/velocity))
                desired = min(desired, max(SLOW_SPEED, scan_v_limit*units_per_cm_s))
        caps["side scan"] = desired
        echo_cap = speed_for_echo(d,velocity,command)
        caps["forward echo"] = echo_cap
        desired = min(desired,echo_cap)
        if close and matched is not None:
            # The echo agrees with one observed post and the planned and local
            # swept arcs have passed clearance checks. Decelerate, do not abort.
            # Subtract displacement since the ping midpoint for the immediate
            # braking check (the longer governor horizon already covers age).
            travelled = (math.hypot(pose.x-sonar.front_pose.x,pose.y-sonar.front_pose.y)
                         if sonar.front_pose is not None else 0.)
            if d-travelled <= velocity*0.15+velocity**2/(2*SNAKE_ASSUMED_BRAKE)+15.:
                diag("event", pose, reason="Immediate braking clearance failed", front_cm=d, travelled_since_ping_cm=travelled, velocity_cm_s=velocity, matched_post=matched+1, gap_cm=gap, required_cm=need)
                raise RuntimeError('Insufficient immediate braking clearance; stopped')
            desired = min(desired,SNAKE_CLOSE_SPEED)
            if not close_logged:
                print(f'  mapped P{matched+1} forward echo {d:.1f} cm / horizon {horizon:.1f}; slowing along checked curve')
                close_logged = True
        else:
            close_logged = False
        caps["matched close echo"] = desired
        if stopping:
            fraction = max(0.,min(1.,(remain-SNAKE_APEX_TOL)/SNAKE_BRAKE_CM))
            desired = min(desired,SLOW_SPEED+fraction*(desired-SLOW_SPEED))
        caps["apex braking"] = desired
        command = min(desired,command+SNAKE_ACCEL*dt) if command else min(desired,SLOW_SPEED)
        left,right = command*(1+ratio),command*(1-ratio)
        scale = min(1.,DRIVE_SPEED/max(left,right,1.))
        drive(bus,left*scale,right*scale)
        diag("decision", pose, command=command, desired=desired, caps=caps, velocity_cm_s=velocity,
             front_cm=d, horizon_cm=horizon, matched_post=None if matched is None else matched+1,
             close=close, gap_cm=gap, required_cm=need, curvature=curvature, preview_cm=check_length,
             preview=diag_preview(pose,curvature,check_length), target=list(end), stopping=stopping,
             next_post=None if next_index is None else next_index+1, localized=obs.done,
             scan_velocity_limit_cm_s=scan_v_limit)
        if sonar.pending is None:
            # When a fresh, comfortably distant front echo and measured serial
            # latency allow it, take two adjacent side pings before looking forward.
            # Reserve time for BOTH the next side reply and the following front reply.
            # Otherwise retain the original one-side/one-front schedule.
            time_budget = now-sonar.front_time + 2*(sonar.worst_rtt+0.08)
            can_burst = (sonar.side_since_front == 1 and sonar.worst_rtt > 0
                         and time_budget < SNAKE_FRONT_MAX_AGE-0.10
                         and d is not None and d > max(100.,horizon+30.)
                         and not close)
            angle = obs.angle(pose) if (result is not None and (result[1] is None or can_burst)
                                        and velocity <= scan_v_limit
                                        and command <= SNAKE_SCAN_SPEED) else None
            if angle is not None:
                sonar.request(angle,pose,next_index)
            else:
                sonar.request(0,pose)
        if now-last_log >= 1.0:
            print(f'  rolling ({pose.x:.1f},{pose.y:.1f}) h={pose.h:.1f} speed={command:.0f} front={sonar.front_distance}')
            last_log = now
        time.sleep(SAMPLE)


def run_snake(bus, scanner, count):
    """Servo-guided rolling out-and-back course."""
    if count < 1:
        raise ValueError('Number of posts must be positive')
    pose = Pose()
    if DIAGNOSTICS is not None:
        DIAGNOSTICS.pose = pose
    diag("motion", pose, motion="start")
    first = locate_first_post(scanner,pose)
    pose.filter = LandmarkFilter(pose,first,count)
    diag("event", pose, reason="Initial post map")
    sides = [1 if k%2==0 else -1 for k in range(count)]
    print(f'  snake localization enabled; soft {POST_SPACING:g} cm course map')
    sonar = RollingSonar(scanner)
    previous = read_encoders(bus)
    command = 0.
    moving_fixes = 0
    stationary_fixes = 0

    def apex(k,side,radius):
        x,y = pose.filter.post(k)
        return x,y+side*radius

    def stationary_fix(index, direction, side, prefer_full=False):
        nonlocal previous,command,stationary_fixes
        stationary_fixes += 1
        diag_phase(f"Stationary localization P{index+1}",pose)
        print(f'  stationary localization P{index+1} (fallback or after turnaround)')
        # The stopped cart should be close to its course tangent. Only pivot
        # when the conservative footprint clearance is adequate.
        base = 0 if direction==1 else 180
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Not enough clearance for stationary recovery')
        recover_post(bus,scanner,pose,index,direction,side,prefer_full)
        if abs(wrap(base-pose.h))>45:
            search_pivot(bus,pose,base)
        previous = read_encoders(bus)
        command = 0.

    def leg(k,side,direction,radius,next_index,stop_at_end=False):
        nonlocal previous,command,moving_fixes,stationary_fixes
        diag_phase(f"{'Outbound' if direction==1 else 'Return'} P{k+1}",pose)
        if k not in pose.filter.seen:
            raise RuntimeError(f'Cannot approach unconfirmed P{k+1}')
        previous,command,found = rolling_segment(bus,scanner,sonar,pose,lambda:apex(k,side,radius),direction,next_index,stop_at_end,previous,command)
        if next_index is not None:
            if found:
                if command > 0:
                    moving_fixes += 1
                else:
                    stationary_fixes += 1
            else:
                heading_sigma = math.degrees(math.sqrt(max(0.,pose.filter.P[2,2])))
                stationary_fix(next_index,direction,-side*direction,prefer_full=heading_sigma>12.)

    try:
        for k in range(count):
            print(f'\nSNAKE POST {k+1}/{count} (outbound)')
            last = k==count-1
            leg(k,sides[k],1,LOOP_R if last else LATERAL,None if last else k+1,last)
        # Preserve the measured/calibrated arc and stationary relocalization here.
        diag_phase("Final turnaround",pose)
        px,py = pose.filter.post(count-1)
        ax,ay = apex(count-1,sides[-1],LOOP_R)
        if math.hypot(pose.x-ax,pose.y-ay)>ARRIVE_TOL:
            guarded_go_to(bus,pose,ax,ay,scanner,obstacles=snake_obstacles(pose))
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Turnaround start too close to pivot')
        for _ in range(3):
            if abs(wrap(-pose.h))<=2.5:
                break
            turn_by(bus,pose,wrap(-pose.h))
        if abs(wrap(-pose.h))>2.5:
            raise RuntimeError('Could not align for turnaround')
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Turnaround start too close to post')
        continuous_arc(bus,pose,px,py,sides[-1],LOOP_R)
        print('\nSNAKE RETURN')
        if not segment_clear(pose,0,pose.h,snake_obstacles(pose)):
            raise RuntimeError('Turnaround endpoint too close to pivot')
        turn_to(bus,pose,180.)
        if count>1:
            stationary_fix(count-2,-1,-sides[-1],prefer_full=True)
        previous = read_encoders(bus)
        command = 0.
        for k in range(count-2,-1,-1):
            print(f'\nSNAKE POST {k+1}/{count} (returning)')
            leg(k,-sides[k],-1,LATERAL,k-1 if k>0 else None,False)
        diag_phase("Home",pose)
        previous,command,_ = rolling_segment(bus,scanner,sonar,pose,lambda:(0.,0.),-1,None,True,previous,command)
        diag_phase("Final heading",pose)
        for _ in range(3):
            if abs(wrap(-pose.h))<=3:
                break
            turn_by(bus,pose,wrap(-pose.h))
        if abs(wrap(-pose.h))>3:
            raise RuntimeError('Final heading not reached')
        print(f'\nDONE. Estimated position ({pose.x:.1f}, {pose.y:.1f}), heading {pose.h:.1f}')
    finally:
        try:
            stop(bus)
        finally:
            sonar.restore()
        print(f'SNAKE FIXES: {moving_fixes} moving, {stationary_fixes} stationary (includes post-turnaround fix)')


def check_geometry():
    """Check nominal snake transitions, not the removed diagonal route."""
    need = ROBOT_RADIUS+POST_RADIUS+VERIFY_GEOMETRY_MARGIN+0.5
    gaps=[]
    for start,end in ((LATERAL,-LATERAL),(LATERAL,-LOOP_R),(LOOP_R,-LATERAL)):
        point,_=snake_path((0.,start),(POST_SPACING,end),0.,1)
        gaps.append(_closest([point(i/400) for i in range(401)],[(0.,0.),(POST_SPACING,0.)]))
    print("Snake controller v15 (2D diagnostics; adaptive scan speed)")
    print(f"Snake lane {LATERAL:.1f} cm; nominal minimum centre distance {min(gaps):.1f} cm; required {need:.1f} cm")
    print(f"Turnaround radius {LOOP_R:.1f} cm; radial footprint clearance {LOOP_R-ROBOT_RADIUS-POST_RADIUS:.1f} cm")
    if min(gaps+[LOOP_R])<need:
        raise RuntimeError('Nominal snake geometry has insufficient clearance')


def main():
    global RECORDER, DIAGNOSTICS
    args=[a for a in sys.argv[1:] if a not in ('run','snake')]
    if len(args)>1 or any(not a.isdecimal() for a in args):
        raise SystemExit('Usage: python3 slalom_v15.py [number_of_posts]')
    signal.signal(signal.SIGHUP,lambda s,f:sys.exit(0))
    signal.signal(signal.SIGTERM,lambda s,f:sys.exit(0))
    rec=RECORDER=start_recording('snake')
    sys.stdout=rec
    outcome='completed'
    try:
        with SMBus(1) as bus:
            scanner=None
            try:
                stop(bus)
                check_geometry()
                num=int(args[0]) if args else int(ask('Number of posts [4]: ') or 4)
                if num<1:
                    raise ValueError('Number of posts must be positive')
                scanner=Scanner(ARDUINO_PORT)
                ask('Robot on the start line, facing post 1. Press Enter to go (Ctrl+C stops)...')
                start_timer()
                try:
                    DIAGNOSTICS = DiagnosticRecorder(rec.path)
                except OSError as exc:
                    print("WARNING: cannot open diagnostic trace:", exc)
                run_snake(bus,scanner,num)
            finally:
                try:
                    stop(bus)
                    print('Motors stopped')
                finally:
                    if scanner is not None:
                        scanner.ser.close()
    except KeyboardInterrupt:
        outcome='stopped by user (Ctrl+C)'
        print('MANUAL STOP')
    except SystemExit:
        outcome='terminated by signal'
        raise
    except Exception as error:
        outcome=f'error: {error}'
        print('ERROR:',error)
        diag("event", reason=str(error))
    finally:
        ended = time.monotonic()
        if DIAGNOSTICS is not None:
            try:
                DIAGNOSTICS.finish(outcome)
            except Exception as exc:
                print("WARNING: diagnostic export failed:", exc)
            finally:
                DIAGNOSTICS = None
        try:
            finish_recording(rec,outcome,ended)
        finally:
            sys.stdout=rec.console
            RECORDER=None
        print(f'Log saved to {os.path.relpath(rec.path)}')


if __name__=='__main__':
    main()

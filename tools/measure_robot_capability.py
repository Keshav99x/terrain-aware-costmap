"""Measure TurtleBot 3 Waffle climbing capability in Gazebo Harmonic.

Usage: python3 tools/measure_robot_capability.py ROBOT_MODEL.sdf OUT_DIR [WHEEL_SLIP1]
ROBOT_MODEL.sdf is the expanded waffle <model name="rover"> element: run
`xacro gz_waffle.sdf.xacro namespace:=`, rename the model to "rover" and
replace package://nav2_minimal_tb3_sim/ URIs with file:// paths.
Results (4 Dec 2026, slip1 = 0): ramps pass 10 deg, fail 15-30 deg;
steps pass 1 cm, fail 2-6 cm.

Each trial spawns the robot in front of a ramp (angle) or a step (height) with
the Mars terrain friction (mu 0.82 / 0.74), drives forward at 0.25 m/s, and
records whether the robot gets past the feature.
"""
import os
import re
import subprocess
import sys
import time
import math

ROBOT = sys.argv[1]          # expanded waffle SDF (model element only)
OUT = sys.argv[2]
SLIP1 = sys.argv[3] if len(sys.argv) > 3 else "0.0"

SURFACE = """<surface><friction><ode><mu>0.82</mu><mu2>0.74</mu2></ode></friction>
<contact><ode><kp>1000000</kp><kd>1</kd></ode></contact></surface>"""


def world(feature):
    kind, value = feature
    if kind == "ramp":
        angle = math.radians(value)
        length = 3.0
        cx = 0.6 + (length / 2) * math.cos(angle)
        cz = (length / 2) * math.sin(angle) - 0.05 * math.cos(angle)
        obstacle = f"""<model name="ramp"><static>true</static><pose>{cx} 0 {cz} 0 {-angle} 0</pose>
<link name="l"><collision name="c"><geometry><box><size>{length} 2 0.1</size></box></geometry>{SURFACE}</collision></link></model>"""
        goal_x = 0.6 + 1.0 * math.cos(angle)   # 1 m up the slope
    else:
        h = value
        obstacle = f"""<model name="step"><static>true</static><pose>2.1 0 {h/2} 0 0 0</pose>
<link name="l"><collision name="c"><geometry><box><size>3 2 {h}</size></box></geometry>{SURFACE}</collision></link></model>"""
        goal_x = 0.85
    robot = open(ROBOT).read()
    robot = robot.replace("<slip1>0.035</slip1>", f"<slip1>{SLIP1}</slip1>")
    robot = re.sub(r"(<model name=\"rover\">\s*<pose>)[^<]*(</pose>)", r"\g<1>0 0 0.02 0 0 0\g<2>", robot)
    return f"""<?xml version="1.0"?><sdf version="1.9"><world name="cap">
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>{SURFACE}</collision></link></model>
{obstacle}
{robot}
</world></sdf>""", goal_x


def pose(partition):
    env = dict(os.environ, GZ_PARTITION=partition)
    text = subprocess.run(["gz", "topic", "-e", "-t", "/world/cap/pose/info", "-n", "1"],
                          capture_output=True, text=True, timeout=10, env=env).stdout
    m = re.search(r'name: "rover"\s*id: \d+\s*position \{(.*?)\}', text, re.S)
    if not m:
        return None
    g = lambda k: float(re.search(k + r": ([-\d.e]+)", m.group(1)).group(1)) if k + ":" in m.group(1) else 0.0
    return g("x"), g("y"), g("z")


def trial(feature, index):
    sdf, goal_x = world(feature)
    path = f"{OUT}/trial_{index}.sdf"
    open(path, "w").write(sdf)
    partition = f"cap{os.getpid()}_{index}"
    env = dict(os.environ, GZ_PARTITION=partition)
    sim = subprocess.Popen(["gz", "sim", "-s", "-r", path], env=env,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(5)
    pub = subprocess.Popen(
        ["bash", "-c", "for i in $(seq 1 80); do gz topic -t /cmd_vel -m gz.msgs.Twist "
                       "-p 'linear: {x: 0.25}' >/dev/null 2>&1; sleep 0.15; done"], env=env)
    best = -1.0
    end = time.time() + 22
    last = None
    while time.time() < end:
        p = pose(partition)
        if p:
            best = max(best, p[0]); last = p
        time.sleep(1.0)
    pub.kill(); sim.kill(); sim.wait()
    return best >= goal_x, best, goal_x, last


features = [("ramp", a) for a in (10, 15, 20, 25, 30)] + [("step", h) for h in (0.01, 0.02, 0.03, 0.045, 0.06)]
for i, f in enumerate(features):
    ok, best, goal, last = trial(f, i)
    print(f"{f[0]:4} {f[1]:>6}: {'PASS' if ok else 'FAIL'}  furthest x={best:.2f} (needed {goal:.2f}) last={last}", flush=True)

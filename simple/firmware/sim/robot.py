"""The 8-servo robot in MuJoCo, from geometry.json. Millimetres and grams there; x forward, y left, z up from the belly.
lift_out/lift_side: from the hip axis to the lift axis, along the leg and across it; lift_z: height of the lift axis above the belly.
Currents: an estimate from data-sheet figures, not a measurement (an idle servo 10 mA, a stalled one 0.75 A, a fast one 0.12 A more)."""
import json
import os
import subprocess
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
STALL_NM, NOLOAD = 1.8 * 0.0980665, np.radians(60) / 0.10          # MG90S at 4.8 V, as listed
IDLE_A, NOLOAD_A, STALL_A = 0.010, float(os.environ.get("MOVING_A", 0.12)), float(os.environ.get("STALL_A", 0.75))
LEGS = ["FL", "FR", "RL", "RR"]
SX, SY = [1, 1, -1, -1], [1, -1, 1, -1]


def geometry():
    return json.loads((HERE / "geometry.json").read_text())


def trace(move, seconds=8, gait=()):
    rows = subprocess.run([HERE / "build/trace", move, str(seconds), *map(str, gait)], capture_output=True, text=True, check=True).stdout.splitlines()
    a = np.array([[float(x) for x in r.split()] for r in rows])
    return a[:, 1:], a[:, 0] > 0


def varied(k):
    """Robot 0 is as designed on a middling floor; the others differ in weight, servo strength, grip and trims (2 degrees out)."""
    if k == 0:
        return 1.0, 1.0, 0.8, np.zeros(8)
    r = np.random.default_rng(2000 + k)
    return r.uniform(0.92, 1.12), r.uniform(0.7, 1.15), r.uniform(0.35, 1.1), r.normal(0, 2, 8)


def build(g, mass=1.0, stall=STALL_NM, grip=0.8):
    mm = lambda *v: " ".join(f"{x / 1000:.6f}" for x in v)
    b, L, r = g["body_box"], g["leg_length"], g["tip_radius"]
    kg = {k: v * mass / 1000 for k, v in g["grams"].items()}
    legs, act = "", ""
    for n, sx, sy in zip(LEGS, SX, SY):
        # the upper leg's own frame at hip 0: it points straight to the side
        out, across = sy * g["lift_out"], sx * g["lift_side"]
        hip_axis, lift_axis = f"0 0 {-sy}", f"{sy} 0 0"
        legs += f"""
   <body name="{n}_upper" pos="{mm(sx * g['hip_x'], sy * g['hip_y'], g['lift_z'])}">
    <joint name="{n}_HIP" axis="{hip_axis}"/>
    <geom type="box" pos="{mm(across - sx * 10, out * .75, 0)}" size="{mm(7, 12, 14)}" mass="{kg['upper']:.5f}" contype="0" conaffinity="0"/>
    <body name="{n}_lower" pos="{mm(across, out, 0)}">
     <joint name="{n}_LIFT" axis="{lift_axis}"/>
     <geom type="capsule" fromto="{mm(0, 0, -5, 0, 0, -(L - 12))}" size="0.004" mass="{kg['lower']:.5f}" contype="0" conaffinity="0"/>
     <geom type="box" pos="{mm(-sx * 8, 0, 0)}" size="{mm(11, 6, 11)}" mass="{kg['lift_servo']:.5f}" contype="0" conaffinity="0"/>
     <geom name="{n}_tip" type="cylinder" fromto="{mm(-g['tip_width'] / 2, 0, -(L - r), g['tip_width'] / 2, 0, -(L - r))}" size="{r / 1000}" mass="0.0005"/>
    </body>
   </body>"""
        for j in ("HIP", "LIFT"):
            act += f'<position name="{n}_{j}" joint="{n}_{j}" kp="{stall / 0.09}" kv="0.01" forcerange="{-stall} {stall}"/>'
    com, B = g["body_com"], kg["body"]
    I = [B * (b[1] ** 2 + b[2] ** 2) / 12e6, B * (b[0] ** 2 + b[2] ** 2) / 12e6, B * (b[0] ** 2 + b[1] ** 2) / 12e6]
    xml = f"""<mujoco><option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/><compiler angle="radian"/>
 <default><joint damping="{stall / NOLOAD}" armature="0.0001" frictionloss="0.008"/><geom friction="{grip} 0.005 0.0001"/></default>
 <worldbody><geom type="plane" size="9 9 .1" friction="0.01 0.005 0.0001"/><body name="body" pos="0 0 0.02"><freejoint/>
  <inertial pos="{mm(*com)}" mass="{B}" diaginertia="{I[0]} {I[1]} {I[2]}"/>
  <geom name="belly" type="box" pos="{mm(0, 0, b[2] / 2)}" size="{mm(b[0] / 2, b[1] / 2, b[2] / 2)}" mass="0"/>{legs}
 </body></worldbody><actuator>{act}</actuator></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    order = [m.actuator(f"{n}_{j}").id for j in ("HIP", "LIFT") for n in LEGS]       # motion.h's order
    return m, np.array(order)


def run(g, q, during, k=0, keep=False):
    kg, strength, grip, trim = varied(k)
    stall = STALL_NM * strength
    m, order = build(g, kg, stall, grip)
    d = mujoco.MjData(m)
    q = np.radians(q + trim)
    inv = np.argsort(order)
    d.qpos[7:] = d.ctrl[:] = q[0][inv]
    d.qpos[2] = 0.0005
    mujoco.mj_step(m, d, 300)
    belly = m.geom("belly").id
    up, amps, share, touch, pose, frames = [], [], [], [], [], []
    for row in q:
        d.ctrl[:] = row[inv]
        a, s, t0 = 0.0, 0.0, 0
        for _ in range(20):
            mujoco.mj_step(m, d)
            t = np.abs(d.actuator_force) / stall
            a += (IDLE_A + STALL_A * t + NOLOAD_A * np.minimum(np.abs(d.qvel[6:]) / NOLOAD, 1)).sum() / 20
            s = np.maximum(s, t)
        t0 = any(belly in d.contact[c].geom for c in range(d.ncon))
        w, x, y, z = d.qpos[3:7]
        up.append(1 - 2 * (x * x + y * y)); amps.append(a); share.append(s); touch.append(t0)
        pose.append([*d.qpos[:3], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))])
        if keep: frames.append(d.qpos.copy())
    up, amps, share, touch, pose = map(np.array, (up, amps, share, touch, pose))
    i = np.nonzero(during)[0]
    a, b = i[len(i) // 4], i[-1]
    T, yaw = (b - a) * 0.02, np.unwrap(pose[:, 3])
    step = pose[b, :2] - pose[a, :2]
    h = yaw[a]
    out = dict(up=float(up.min()), mean=float(amps[i].mean()), peak=float(amps[i].max()), peak100=float(np.convolve(amps, np.ones(5) / 5, "same")[i].max()), top=float(amps.max()),
               all_mean=float(amps.mean()), belly=float(touch[i].mean()), stall=float(share[i].max()), hard=float(share[i].mean(0).max()),
               forward=float(step @ [np.cos(h), np.sin(h)] / T * 1000), left=float(step @ [-np.sin(h), np.cos(h)] / T * 1000),
               turn=float(np.degrees(yaw[b] - yaw[a]) / T), yaw=float(np.degrees(np.ptp(yaw[i]))), pitch=np.degrees(pose[i, 4]).round(1),
               grams=float(m.body_mass.sum() * 1000 / kg))
    if keep: out |= dict(frames=np.array(frames), model=m, amps=amps, yaws=np.degrees(yaw), pose=pose)
    return out

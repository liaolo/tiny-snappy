"""Record Snappy v1's own movements from its simulator: its trained policies (gym/runs/*/policy.onnx) and planners
drive its own CAD-generated MuJoCo model, and the joint angles it actually reaches are saved to motion/raw/*.npz.

    .venv/bin/python motion/record.py            (needs .work/snappy built: see motion/README.md)
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SNAPPY = HERE.parent / ".work" / "snappy"
CRAB = SNAPPY / "robots" / "crab-hd1910-hang"
RAW = HERE / "raw"
sys.path[:0] = [str(SNAPPY / "gym"), str(HERE), str(CRAB / "analysis")]
from config import JOINTS  # noqa: E402
from robogym.robot import load_robot  # noqa: E402
from robogym.skills import OnnxSkill  # noqa: E402
from robogym.tasks import Env, load_task  # noqa: E402

RUNS = {"walk": "crab-hang3-walk-stride13-7v4-s0", "up": "crab-hang2-walk-claws-up-smooth2-s0",
        "dance": "crab-hang3-crab-dance-late2-7v4-s0", "swing": "crab-hang3-arms-up-swing-late2-7v4-s0",
        "getup": "crab-hang2-getup-calm-s0"}
# these follow a reference motion that the repo's own planners make first (motion/README.md): (policy, reference)
TRICKS = {"salute": ("crab-hang2-salute2-ref-s0", "salute2"), "jump": ("crab-hang2-jump-ref-s0", "jump"),
          "backflip": ("crab-hang2-backflip2-ref-s0", "backflip2"),
          "barrel_roll": ("crab-hang2-barrel-roll2-ref-s0", "barrel_roll2")}


def nominal(env):
    sim, bam = env.sim, env.robot.bam
    if bam is not None:
        sim.bam_vin[:], sim.bam_kp[:], sim.bam_fscale[:] = bam.vin, bam.kp_fw, 1.0
        sim.bam_lag[:] = bam.delay_steps(env.robot.sim_dt)


def play(robot, run, command, seconds, start=None):
    """One nominal robot under a policy. Returns joint angles, targets, base pose and gait phase per 20 ms step."""
    skill = OnnxSkill(SNAPPY / "gym" / "runs" / RUNS.get(run, run), robot)
    task = load_task(skill.task)
    task = dict(task, episode_s=1e4, disturb={})
    env = Env(robot, task, 1, seed=1, evaluate=True, auto_reset=False)
    nominal(env)
    if start is None:
        obs = env.reset()
        q = np.asarray(env.sim.qpos).copy()
        q[0, robot.qpos_adr] = robot.home
        start = q[0]
    obs = env.reset_to(np.asarray(start)[None])
    env.set_commands(np.asarray(command, float)[None])
    obs = env.observe()
    rows = {k: [] for k in ("q", "target", "base", "phase", "torque")}
    for _ in range(int(seconds / robot.dt)):
        rows["phase"].append(float(env.phase[0]))
        obs, _, term, _ = env.step(skill.act(obs[0])[None])
        env.set_commands(np.asarray(command, float)[None])
        rows["q"].append(np.asarray(env.sim.joint_pos[0]).copy())
        rows["target"].append(np.asarray(env.sim.target[0]).copy())
        rows["base"].append(np.asarray(env.sim.qpos[0, robot.base_qpos:robot.base_qpos + 7]).copy())
        rows["torque"].append(np.asarray(env.torque[0]).copy())
    out = {k: np.array(v) for k, v in rows.items()}
    out["qpos_end"] = np.asarray(env.sim.qpos[0]).copy()
    out["clock_hz"], out["dt"] = env.clock_hz, robot.dt
    env.close()
    return out


def up_axis(base):
    return 1 - 2 * (base[:, 4] ** 2 + base[:, 5] ** 2)


def main():
    RAW.mkdir(exist_ok=True)
    robot = load_robot(str(SNAPPY / "gym" / "robots" / "crab-hd1910-hang.toml"), n_variants=1)
    assert robot.joints == JOINTS, robot.joints
    save = {}
    walk = {"stand": [0, 0, 0], "forward": [1.2, 0, 0], "backward": [-0.8, 0, 0], "left": [0, 0, 0.7], "right": [0, 0, -0.7],
            "side_left": [0, 0.8, 0], "side_right": [0, -0.8, 0]}   # body heights/s, rad/s: about 60 % of its fastest,
    # as the tiny limbs are chunkier than Snappy's and long strides make them touch (motion/check_clash.py)
    for name, cmd in walk.items():
        save[name] = play(robot, "walk", cmd, 16)
    save["claws_up"] = play(robot, "up", [0, 0, 0], 4)
    up_pose = save["claws_up"]["qpos_end"]
    save["claws_down"] = play(robot, "walk", [0, 0, 0], 4, start=up_pose)
    for name, cmd in {"up_forward": [1.0, 0, 0], "up_left": [0, 0, 0.6], "up_right": [0, 0, -0.6]}.items():
        save[name] = play(robot, "up", cmd, 16, start=up_pose)
    save["dance"] = play(robot, "dance", [0, 0, 0], 16, start=up_pose)
    save["swing"] = play(robot, "swing", [0, 0, 0], 16, start=up_pose)
    from robogym.evaluate import start_poses
    from robogym.starts import load_reference
    save["getup"] = play(robot, "getup", [0, 0, 0], 6, start=start_poses(robot, "back", 1)[0])
    for name, (run, ref) in TRICKS.items():
        try:
            q = load_reference(robot, ref)
        except Exception as why:                     # noqa: BLE001  (not made yet, or made for another build of the CAD)
            print(f"{name}: left out, {type(why).__name__}: {str(why)[:160]}")
            continue
        save[name] = play(robot, run, [0, 0, 0], (len(q) - 1) * robot.dt + 0.6, start=q[0])
        if name != "salute":
            # The policy was trained on its authors' copy of the reference, which the repo doesn't carry, and stumbles on
            # ours; the planner's own run in the same simulator does the trick, so that is what is kept.
            print(f"{name}: the policy ends with its up-axis at {up_axis(save[name]['base'])[-1]:.2f} "
                  f"(lowest {up_axis(save[name]['base']).min():.2f}); keeping the planner's run instead")
            save[name] = dict(q=q[:, robot.qpos_adr], target=q[:, robot.qpos_adr], dt=robot.dt, clock_hz=0.0,
                              base=q[:, robot.base_qpos:robot.base_qpos + 7])
    for name, d in save.items():
        b = d["base"]
        up = up_axis(b)
        T = len(b) * float(d["dt"])
        print(f"{name:11s} {T:4.0f}s moved x {b[-1, 0] - b[0, 0]:+.2f} y {b[-1, 1] - b[0, 1]:+.2f} m, min up-axis "
              f"{up.min():.2f}, end {up[-1]:.2f}, base z end {b[-1, 2] * 1000:.0f}, highest {b[:, 2].max() * 1000:.0f} mm")
        np.savez(RAW / f"{name}.npz", **d)
    from crouch_planner import NumpyKin, plan_getup, plan_sitdown
    kin = NumpyKin(str(CRAB / "analysis" / "crouch_planner.npz"))
    for name, made in {"rise": plan_getup(kin, kin.placed), "sit": plan_sitdown(kin)}.items():
        plan, seconds = made[0], made[1]
        q = np.array([plan(t) for t in np.arange(0, seconds + 1e-9, robot.dt)]) if callable(plan) else np.asarray(plan)
        print(name, q.shape, seconds)
        np.savez(RAW / f"{name}.npz", q=q, target=q, dt=robot.dt, clock_hz=0.0)
    (RAW / "robot.json").write_text(json.dumps({"home": robot.home.tolist(), "limits": robot.limits.tolist()}))


if __name__ == "__main__":
    main()

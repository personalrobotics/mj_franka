"""One joint-target sequence and one controller configuration, run by mj_franka's shipped Panda
controller in native MuJoCo and through franky (docs/hardware.md#the-franky-frontend).

    python examples/franky_panda.py                       # offline: no robot, no franky
    python examples/franky_panda.py --hardware HOST       # the Panda at HOST: MOVES THE ARM

Offline, the default, it:
  1. runs the sequence natively: Controller on the packaged Panda, with MuJoCo's position servos.
     For every 1 ms period it records the observation (q, dq, Coriolis), the reference (ctrl) and
     the torque (actuator force + Coriolis feedforward).
  2. replays those observations through the franky frontend (franky_io.FrankyRun on
     franky_offline). The reference and the torque it publishes must equal the native ones in
     every period: the reference bitwise, the torque within 1e-12 N*m.
Exits 1 on a difference, naming the first differing field and period.

--hardware HOST runs the same session on the robot through franky (pip install franky-control).
The arm must already be at the home pose, within 0.01 rad per joint; otherwise the session is
refused and nothing moves. It writes the session trace and the frontend's per-period record to
--out (franky_panda.npz).
"""

import argparse
import sys

import mujoco
import numpy as np

import mj_franka
from mj_franka import franky_io, franky_offline, hardware

HOME = np.array([0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853])  # the model's "home" keyframe
TICKS, HOLD = 200, 50  # 2 s out and back, then 0.5 s holding the home pose
AMPLITUDE = np.array([0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3])  # rad
TOLERANCE = 1e-12  # N*m: the torque agreement the hardware ctest declares


def targets():
    """The sequence, one target per 10 ms tick: each joint leaves home and returns along
    A sin^2(pi t / 2 s). Peak joint speed 0.47 rad/s (joint 1); the last target is home."""
    t = np.arange(1, TICKS + 1) / TICKS
    return np.ascontiguousarray(HOME + np.outer(np.sin(np.pi * t) ** 2, AMPLITUDE))


def config():
    """The controller configuration both frontends use: the hardware defaults, which are the
    packaged Panda's position servos (checked in native())."""
    return hardware.Config()


def session(cfg=None):
    """A session queued with the sequence and the hold."""
    s = hardware.Session(cfg or config())
    if not s.submit(targets()):
        sys.exit("FAIL: the targets did not fit in the session's queue")
    s.finish(HOLD)
    return s


def native():
    """Step 1: the sequence on the packaged Panda in MuJoCo, through the controller's embedding
    path. Returns the per-period observations, references and torques."""
    model = mj_franka.models.load("panda")
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    cfg = config()
    acts = [model.actuator(f"actuator{j}").id for j in range(1, 8)]
    dadr = [model.joint(f"joint{j}").dofadr[0] for j in range(1, 8)]
    qadr = [model.joint(f"joint{j}").qposadr[0] for j in range(1, 8)]
    if (list(model.actuator_gainprm[acts, 0]) != list(cfg.stiffness)
            or list(-model.actuator_biasprm[acts, 2]) != list(cfg.damping)
            or list(model.actuator_forcerange[acts, 1]) != list(cfg.max_servo_torque)):
        sys.exit("FAIL: the hardware configuration is not the packaged Panda's servo")
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    controller = mj_franka.Controller(panda)
    controller.reset(data.qpos[qadr].copy())
    seq = targets()
    out = {k: [] for k in ("q", "dq", "coriolis", "q_ref", "tau")}
    for k in range(TICKS + HOLD + 1):
        controller.begin_tick(data, seq[min(k, TICKS - 1)])
        for _ in range(cfg.steps_per_tick):
            mujoco.mj_step1(model, data)
            out["q"].append(data.qpos[qadr].copy())
            out["dq"].append(data.qvel[dadr].copy())
            out["coriolis"].append(data.qfrc_bias[dadr] - data.qfrc_gravcomp[dadr])
            controller.after_step1(data)
            out["q_ref"].append(data.ctrl[acts].copy())
            mujoco.mj_step2(model, data)
            if controller.after_step2(data):
                sys.exit("FAIL: the reflex stopped the native run")
            out["tau"].append(data.actuator_force[acts] + data.qfrc_applied[dadr])
        controller.limit_use(data)
    return {k: np.array(v) for k, v in out.items()}


def first_difference(got, want, tolerance=None):
    """The first period whose fields differ, as (field, period, size), or None. q_ref must match
    bitwise; tau within the tolerance."""
    n = min(len(got["q_ref"]), len(want["q_ref"]))
    if len(got["q_ref"]) != len(want["q_ref"]):
        return ("periods", n, abs(len(got["q_ref"]) - len(want["q_ref"])))
    ref = np.flatnonzero((got["q_ref"] != want["q_ref"]).any(axis=1))
    err = np.abs(got["tau"] - want["tau"]).max(axis=1)
    tau = np.flatnonzero(err > (TOLERANCE if tolerance is None else tolerance))
    found = [("q_ref", int(ref[0]), float(np.abs(got["q_ref"][ref[0]] - want["q_ref"][ref[0]])
                                         .max()))] if len(ref) else []
    if len(tau):
        found.append(("tau", int(tau[0]), float(err[tau[0]])))
    return min(found, key=lambda f: f[1]) if found else None


def offline(rec, s=None, **robot_options):
    """Step 2: the recorded observations through the franky frontend, offline, on session s
    (default: session()). Returns the session, the frontend, the robot and, per running period,
    the reference and the torque published before transport."""
    obs = {k: rec[k] for k in ("q", "dq", "coriolis")}
    s = session() if s is None else s
    robot = franky_offline.Robot(franky_offline.Replay(obs), **robot_options)
    run = franky_io.FrankyRun(robot, s, franky=franky_offline)
    run.run()
    trace, cycles = s.drain(), run.cycles()
    running = cycles["running"]
    return s, run, robot, {"q_ref": trace["q_ref"], "tau": cycles["published"][running],
                           "trace": trace, "cycles": cycles}


def on_hardware(host, out):
    import franky  # only here: the package and the offline run never need it

    s = session()
    run = franky_io.FrankyRun(franky.Robot(host), s, franky=franky)
    status = run.run()
    trace, cycles = s.drain(), run.cycles()
    np.savez(out, status=int(status), refusal=s.refusal, dropped_rows=s.dropped_rows,
             targets=targets(), hold_ticks=HOLD,
             **{f"trace_{k}": v for k, v in trace.items()},
             **{f"cycles_{k}": v for k, v in cycles.items()})
    print(f"{status.name}: {s.refusal or 'no error'}; {len(trace['step'])} session periods, "
          f"{len(cycles['time'])} callbacks; written to {out}")
    return status == hardware.Status.FINISHED


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--hardware", metavar="HOST",
                    help="run on the Panda at HOST through franky (moves the arm)")
    ap.add_argument("--out", default="franky_panda.npz", help="hardware trace (with --hardware)")
    args = ap.parse_args()
    if args.hardware:
        sys.exit(0 if on_hardware(args.hardware, args.out) else 1)

    rec = native()
    s, run, robot, got = offline(rec)
    periods = (TICKS + HOLD) * config().steps_per_tick + 1
    if s.status != hardware.Status.FINISHED or len(got["q_ref"]) != periods:
        sys.exit(f"FAIL: the franky frontend ended {s.status.name} after "
                 f"{len(got['q_ref'])} session periods, expected FINISHED after {periods}")
    # The session's last period is its end, past the native recording's ticks.
    diff = first_difference({k: got[k][:-1] for k in ("q_ref", "tau")},
                            {k: rec[k][:periods - 1] for k in ("q_ref", "tau")})
    if diff:
        sys.exit(f"FAIL: the franky frontend's {diff[0]} differs from native MuJoCo's at period "
                 f"{diff[1]} by {diff[2]:.3e}")
    tau_err = np.abs(got["tau"][:-1] - rec["tau"][:periods - 1]).max()
    print(f"native MuJoCo and the franky frontend (offline): {periods - 1} periods, reference "
          f"bitwise, torque within {tau_err:.1e} N*m; the session finished after its "
          f"{HOLD}-tick hold")


if __name__ == "__main__":
    main()

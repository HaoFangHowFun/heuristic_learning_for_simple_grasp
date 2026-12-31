"""Preflight and evaluation. Load only trusted experiment code."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import time
import traceback

import mujoco as mj
import numpy as np

from lift import DT, HEIGHT, MAX_STEPS, ROOT, SUBSTEPS, WRIST, InvalidAction, Lift

LOCK = ROOT / "environment.json"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def manifest(env):
    m = env.model
    files = [ROOT / f for f in ("scene.xml", "lift.py", "run.py", "replay.py", "requirements.txt")]
    files += sorted((ROOT / "meshes").glob("*.STL"))
    return {
        "sha256": {str(f.relative_to(ROOT)): digest(f) for f in files},
        "mujoco": mj.__version__, "numpy": np.__version__,
        "dt": DT, "substeps": SUBSTEPS, "max_steps": MAX_STEPS, "lift_m": HEIGHT,
        "wrist": WRIST, "compensation": "qfrc_bias[:6] before norm limits",
        "qpos0": m.qpos0.tolist(), "qvel0": env.data.qvel.tolist(),
        "ctrl0": env.data.ctrl.tolist(), "gravity": m.opt.gravity.tolist(),
        "cube_mass": float(m.body_mass[env.body]), "cube_half_sizes": m.geom_size[env.cube].tolist(),
        "contact": {m.geom(i).name: {field: getattr(m.geom(i), field).tolist()
                     for field in ("friction", "solref", "solimp", "priority", "condim")}
                    for i in (env.cube, env.table)},
        "body_order": [m.body(i).name for i in range(m.nbody)],
        "geom_order": [m.geom(i).name or f"geom_{i}" for i in range(m.ngeom)],
        "finger_order": [{"actuator": m.actuator(i).name,
                          "joint": m.joint(int(m.actuator_trnid[i, 0])).name,
                          "range": m.actuator_ctrlrange[i].tolist()} for i in range(m.nu)]}


def verified_env():
    env = Lift()
    expected = json.loads(LOCK.read_text())
    current = manifest(env)
    if current != expected:
        diff = [key for key in current.keys() | expected.keys() if current.get(key) != expected.get(key)]
        raise RuntimeError(f"Environment mismatch: {diff}")
    return env


def check(env):
    def require(cond, detail):
        if not cond:
            raise RuntimeError(detail)

    zero = np.zeros(28)
    initial = env.data.qpos.copy()
    require(env.on_table and all(set(c[:2]) == {env.table, env.cube} for c in env.contacts),
            "Unexpected initial contacts")
    require(abs(env.z0 - 0.025) < 1e-10, "Cube height")
    for _ in range(100):
        env.step(zero)
    drift = np.linalg.norm(env.data.qpos[:3] - initial[:3])
    load = sum(c[8] if c[1] == env.cube else -c[8] for c in env.contacts)
    require(drift < 1e-4 and abs(load - 0.981) < 1e-3 and env.on_table, "Hover or support")
    for _ in range(100):
        command = zero.copy()
        command[2] = 0.25
        env.step(command)
    for _ in range(50):
        env.step(zero)
    travel = env.data.qpos[2] - initial[2]
    require(abs(travel - 0.25) < 0.001 and env.status == "running"
            and env.on_table and env.max_lift < 1e-5, "Unloaded travel")
    steps = env.steps
    require(np.array_equal(env.reset()["qpos"], initial) and env.steps == 0, "Reset")
    print(f"OK | {steps} physics steps | drift {drift:.3g} m | table {load:.6f} N | "
          f"unloaded wrist travel {travel:.6f} m | reset OK")


class Trace:
    """Store the initial state and every integrated state, including the terminal one."""
    def __init__(self):
        self.frames = []
        self.contacts = []
        self.offsets = [0]
        self.columns = ("qpos", "qvel", "ctrl", "qfrc_applied")
        self.widths = None

    def record(self, env):
        state = [getattr(env.data, k) for k in self.columns]
        state += [env.wrist.pose, env.wrist.twist, np.array([env.data.time, env.height, env.fz, env.on_table])]
        if self.widths is None:
            self.widths = np.cumsum([len(x) for x in state[:-1]])
        self.frames.append(np.concatenate(state))
        self.contacts.append(env.contacts)
        self.offsets.append(self.offsets[-1] + len(env.contacts))

    def save(self, out, commands):
        fields = self.columns + ("wrist_pose", "wrist_twist", "metrics")
        arrays = dict(zip(fields, np.split(np.stack(self.frames), self.widths, axis=1)))
        np.savez_compressed(out / "trajectory.npz", **arrays, contacts=np.concatenate(self.contacts),
                 offsets=self.offsets, commands=np.array(commands).reshape(-1, 28),
                 environment=digest(LOCK))


def load_policy(path):
    sys.path.insert(0, str(path.resolve().parent))
    spec = importlib.util.spec_from_file_location("submitted_policy", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.Policy()


def evaluate(env, path, out, decisions):
    out.mkdir(parents=True, exist_ok=False)
    start = time.monotonic()
    trace = Trace()
    trace.record(env)
    commands = []
    info = dict(policy=str(path), environment=digest(LOCK), decision_limit=decisions,
                python=sys.version.split()[0], error=None)
    phase = "policy_error"
    try:
        info["policy_sha256"] = digest(path)
        policy = load_policy(path)
        obs = env.observe()
        for _ in range(decisions):
            phase = "policy_error"
            action = policy.act(obs)
            phase = "invalid_action"
            try:
                command = env._validate(action)
            except InvalidAction:
                info["rejected_action"] = repr(action)[:2048]
                raise
            commands.append(command)
            phase = "simulation_error"
            obs = env.step(command, trace.record)
            if env.status != "running":
                break
        if env.status == "running":
            env.status = "partial"
    except Exception:
        env.status = phase
        info["error"] = traceback.format_exc()
    info.update(status=env.status, steps=env.steps, decisions=len(commands),
                elapsed_s=time.monotonic() - start, z0_m=env.z0, max_lift_m=env.max_lift,
                last_valid_time_s=float(trace.frames[-1][-4]), final_lift_m=env.height,
                hand_force_z_N=env.fz, on_table=env.on_table,
                warnings=env.data.warning.number.tolist(), final_contacts=env.contacts.tolist())
    trace.save(out, commands)
    (out / "run.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    sub.add_parser("check")
    run = sub.add_parser("evaluate")
    run.add_argument("policy", type=Path)
    run.add_argument("--out", type=Path, required=True)
    run.add_argument("--decisions", type=int, default=MAX_STEPS // SUBSTEPS)
    args = parser.parse_args()
    env = verified_env()
    if args.mode == "check":
        check(env)
        return
    if not 1 <= args.decisions <= MAX_STEPS // SUBSTEPS:
        parser.error("Expected 1 to 1500 decisions")
    info = evaluate(env, args.policy, args.out, args.decisions)
    print(json.dumps(info, indent=2))
    if info["error"]:
        sys.exit(1)


if __name__ == "__main__":
    main()

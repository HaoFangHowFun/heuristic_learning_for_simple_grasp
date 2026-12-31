"""Render recorded states without importing the policy or re-running control."""
import argparse
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np

from run import LOCK, digest, verified_env

FPS = 25
WIDTH, HEIGHT = 800, 480


def framing(m, d, poses):
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for q in poses:
        d.qpos[:] = q
        mj.mj_kinematics(m, d)
        low = np.minimum(low, d.xpos[1:].min(0))
        high = np.maximum(high, d.xpos[1:].max(0))
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    camera.lookat[:] = (low + high) / 2
    camera.azimuth, camera.elevation = 118, -19
    camera.distance = max(0.63, 1.50 * np.linalg.norm(high - low) + 0.12)
    return camera


def render(env, poses, output, still):
    m, d = env.model, env.data
    camera = "overview" if still else framing(m, d, poses)
    args = ["ffmpeg", "-v", "error", "-n", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-"]
    args += ["-frames:v", "1"] if still else ["-c:v", "libx264", "-pix_fmt", "yuv420p",
                                             "-crf", "17", "-movflags", "+faststart"]
    with mj.Renderer(m, height=HEIGHT, width=WIDTH) as renderer:
        with subprocess.Popen(args + [str(output)], stdin=subprocess.PIPE) as ff:
            for pose in poses:
                d.qpos[:] = pose
                mj.mj_forward(m, d)
                renderer.update_scene(d, camera=camera)
                ff.stdin.write(renderer.render().tobytes())
        if ff.returncode:
            raise RuntimeError("ffmpeg failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--run", type=Path, help="run directory (omit to render the initial PNG)")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output file already exists")
    env = verified_env()
    if args.run is None:
        render(env, [env.data.qpos.copy()], args.output, True)
        return
    with np.load(args.run / "trajectory.npz", allow_pickle=False) as data:
        if data["environment"].item() != digest(LOCK):
            parser.error("Trajectory belongs to a different environment")
        q = data["qpos"]
        stride = round(1 / (env.model.opt.timestep * FPS))
        ids = list(range(0, len(q), stride))
        if ids[-1] != len(q) - 1:
            ids.append(len(q) - 1)
        render(env, q[ids], args.output, False)


if __name__ == "__main__":
    main()

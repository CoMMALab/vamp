"""Measure how pointcloud updates in one thread delay a fast planning loop in another.

Run with `python scripts/pointcloud_rate_benchmark.py --points 100000 --camera_hz 10 --loop_hz 1000`.
"""

import argparse
import sys
import threading
import time

import numpy as np
import vamp

START = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785], dtype = np.float32)
GOAL = np.array([2.35, 1.0, 0.0, -0.8, 0.0, 2.5, 0.785], dtype = np.float32)
SPHERES = np.array(
    [
        [0.55, 0, 0.25], [0.35, 0.35, 0.25], [0, 0.55, 0.25], [-0.55, 0, 0.25], [0.35, -0.35, 0.8],
        [0, 0.55, 0.8], [-0.35, 0.35, 0.8]
        ]
    )


def make_frame(rng, n):
    """Noisy points on a table, a wall, and a cage of spheres."""
    k = n // 3
    m = n - 2 * k
    table = np.c_[rng.uniform(0.3, 1.2, k), rng.uniform(-0.8, 0.8, k), np.full(k, -0.1)]
    wall = np.c_[np.full(k, 1.2), rng.uniform(-0.8, 0.8, k), rng.uniform(-0.1, 1.2, k)]
    directions = rng.normal(size = (m, 3))
    directions /= np.linalg.norm(directions, axis = 1, keepdims = True)
    cage = SPHERES[rng.integers(len(SPHERES), size = m)] + 0.15 * directions
    return (np.r_[table, wall, cage] + rng.normal(0, 0.002, (n, 3))).astype(np.float32)


def build_environment(points):
    env = vamp.Environment()
    env.add_cuboid(vamp.Cuboid([0, 0, -0.3], [0, 0, 0], [0.5, 0.5, 0.1]))
    filtered, _ = vamp.filter_pointcloud(points, 0.02, 1.4, [0.0, 0.0, 0.3], [-1.5] * 3, [1.5] * 3, True)
    env.add_pointcloud(filtered, *vamp.panda.min_max_radii(), 0.01)
    return env


def run_loop(name, tick, hz, seconds):
    """Call `tick` at `hz` and report how late each call finished."""
    period = 1 / hz
    latencies = []
    begin = time.perf_counter()
    i = 0
    while i * period < seconds:
        due = begin + i * period
        while time.perf_counter() < due:
            pass
        tick(i)
        now = time.perf_counter()
        latencies.append(1e3 * (now - due))
        # Skip ticks that were missed entirely.
        i = max(i + 1, int((now - begin) / period))

    latencies = np.array(latencies)
    missed = 1 - len(latencies) / (seconds * hz)
    print(
        f"{name:32s} median {np.median(latencies):6.2f} ms   p99 {np.percentile(latencies, 99):6.2f} ms   "
        f"max {latencies.max():6.2f} ms   missed {missed:5.1%}"
        )


def main():
    parser = argparse.ArgumentParser(description = __doc__.splitlines()[0])
    parser.add_argument("--points", type = int, default = 100000, help = "Raw points per frame.")
    parser.add_argument("--camera_hz", type = float, default = 10)
    parser.add_argument("--loop_hz", type = float, default = 1000)
    parser.add_argument("--seconds", type = float, default = 3)
    parser.add_argument("--switch_interval", type = float, help = "Passed to sys.setswitchinterval.")
    args = parser.parse_args()
    if args.switch_interval:
        sys.setswitchinterval(args.switch_interval)

    rng = np.random.default_rng(0)
    frames = [make_frame(rng, args.points) for _ in range(5)]
    latest = build_environment(frames[0])

    settings = vamp.RRTCSettings()
    settings.max_iterations = settings.max_samples = 2000
    sampler = vamp.panda.halton()
    result = vamp.panda.rrtc(START, GOAL, latest, settings, sampler)
    assert result.solved
    waypoints = result.path.numpy().astype(np.float32)
    measured = START + rng.normal(0, 0.002, (1000, 7)).astype(np.float32)

    def check(i):
        env = latest
        path = [measured[i % 1000], *waypoints[1:]]
        return all(vamp.panda.validate_motion(a, b, env) for a, b in zip(path[:-1], path[1:]))

    def replan(i):
        sampler.reset()
        return vamp.panda.rrtc(measured[i % 1000], GOAL, latest, settings, sampler)

    stop = threading.Event()

    def camera():
        nonlocal latest
        i = 0
        while not stop.wait(1 / args.camera_hz):
            i += 1
            latest = build_environment(frames[i % len(frames)])

    run_loop("check path", check, args.loop_hz, args.seconds)
    run_loop("replan", replan, args.loop_hz, args.seconds)
    thread = threading.Thread(target = camera)
    thread.start()
    try:
        run_loop("check path, camera running", check, args.loop_hz, args.seconds)
        run_loop("replan, camera running", replan, args.loop_hz, args.seconds)
    finally:
        stop.set()
        thread.join()


if __name__ == "__main__":
    main()

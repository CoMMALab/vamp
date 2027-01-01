"""Tests for the batched validation bindings.

Run with `pytest tests/test_batch_validation.py` or `python tests/test_batch_validation.py`.
"""

import numpy as np
import vamp

PANDA_START = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785], dtype = np.float32)
PANDA_GOAL = np.array([2.35, 1.0, 0.0, -0.8, 0.0, 2.5, 0.785], dtype = np.float32)


def sphere_cage():
    env = vamp.Environment()
    for center in [[0.55, 0, 0.25], [0.35, 0.35, 0.25], [0, 0.55, 0.25], [-0.55, 0, 0.25], [0.35, -0.35, 0.8],
                   [0, 0.55, 0.8], [-0.35, 0.35, 0.8]]:
        env.add_sphere(vamp.Sphere(center, 0.15))
    return env


def random_motions(robot, n = 2000):
    rng = robot.halton()
    a = np.array([rng.next() for _ in range(n)], dtype = np.float32)
    # Short motions; some leave the joint limits, which exercises check_bounds.
    b = (a + np.random.default_rng(0).normal(0, 0.3, a.shape)).astype(np.float32)
    return a, b


def test_validate_motion_batch_matches_scalar():
    env = sphere_cage()
    for name in vamp.robots:
        robot = getattr(vamp, name)
        a, b = random_motions(robot)

        for check_bounds in (True, False):
            batch = robot.validate_motion_batch(a, b, env, check_bounds = check_bounds)
            scalar = np.array([robot.validate_motion(x, y, env, check_bounds) for x, y in zip(a, b)])
            assert (batch == scalar).all(), f"{name}, check_bounds={check_bounds}"

        # Defaults agree with validate_motion's defaults.
        batch = robot.validate_motion_batch(a, b, env)
        scalar = np.array([robot.validate_motion(x, y, env) for x, y in zip(a, b)])
        assert (batch == scalar).all(), f"{name}, default arguments"


def test_validate_motion_batch_strided_input():
    env = sphere_cage()
    robot = vamp.panda
    a, b = random_motions(robot)
    wide = np.zeros((len(a), 2 * robot.dimension()), dtype = np.float32)
    wide[:, ::2] = a
    assert (robot.validate_motion_batch(wide[:, ::2], b, env) == robot.validate_motion_batch(a, b, env)).all()


def test_validate_motion_batch_mismatched_rows():
    a, b = random_motions(vamp.panda, n = 10)
    try:
        vamp.panda.validate_motion_batch(a, b[:5], sphere_cage())
    except RuntimeError:
        return
    raise AssertionError("expected RuntimeError for mismatched row counts")


def test_planner_batch_matches_scalar():
    env = sphere_cage()
    # The last problem is trivial, so results also have to come back in order.
    starts = np.stack([PANDA_START, PANDA_GOAL, PANDA_START])
    goals = np.stack([PANDA_GOAL, PANDA_START, PANDA_START])

    for name in ("rrtc", "prm", "fcit", "aorrtc", "grrtstar"):
        robot, plan, settings, _ = vamp.configure_robot_and_planner_with_kwargs("panda", name)
        settings.max_iterations = settings.max_samples = 2000
        results = getattr(robot, f"{name}_batch")(starts, goals, env, settings)
        assert len(results) == len(starts)

        for start, goal, result in zip(starts, goals, results):
            expected = plan(start, goal, env, settings, robot.halton())
            assert result.solved and expected.solved, name
            assert result.iterations == expected.iterations, name
            assert (result.path.numpy() == expected.path.numpy()).all(), name

        try:
            getattr(robot, f"{name}_batch")(starts, goals[:1], env, settings)
        except RuntimeError:
            continue
        raise AssertionError(f"expected RuntimeError from {name}_batch for mismatched row counts")


def test_chunk_size():
    env = sphere_cage()
    a, b = random_motions(vamp.panda)
    expected = vamp.panda.validate_motion_batch(a, b, env)
    for chunk_size in (1, 7, 2**31 - 1):
        assert (vamp.panda.validate_motion_batch(a, b, env, chunk_size = chunk_size) == expected).all()

    for chunk_size in (0, -1):
        try:
            vamp.panda.validate_motion_batch(a, b, env, chunk_size = chunk_size)
        except RuntimeError:
            continue
        raise AssertionError(f"expected RuntimeError for chunk_size={chunk_size}")


def attached_sphere_cage():
    env = sphere_cage()
    offset = np.eye(4, dtype = np.float32, order = "F")
    offset[2, 3] = 0.1
    attachment = vamp.Attachment(offset)
    attachment.add_spheres([vamp.Sphere([0, 0, 0], 0.08), vamp.Sphere([0, 0, 0.12], 0.08)])
    env.attach(attachment)
    return env


def pointcloud_cage():
    # Points on the surface of each sphere in the cage.
    directions = np.random.default_rng(0).normal(size = (100, 3))
    directions /= np.linalg.norm(directions, axis = 1, keepdims = True)
    centers = [[s.x, s.y, s.z] for s in sphere_cage().spheres]
    points = np.concatenate([np.array(c) + 0.15 * directions for c in centers])
    env = vamp.Environment()
    env.add_pointcloud(points.tolist(), *vamp.panda.min_max_radii(), 0.02)
    return env


def heightfield_floor():
    env = vamp.Environment()
    env.add_heightfield(vamp._core.make_heightfield([0, 0, -0.1], [20, 20, 1], (64, 64), [0.0] * 64**2))
    return env


def mixed_environments():
    return [vamp.Environment(), sphere_cage(), attached_sphere_cage(), pointcloud_cage(), heightfield_floor()]


def test_motion_batch_environments():
    a, b = random_motions(vamp.panda, n = 5000)
    envs = mixed_environments()
    answers = []
    for env in envs:
        scalar = np.array([vamp.panda.validate_motion(x, y, env) for x, y in zip(a, b)])
        assert (vamp.panda.validate_motion_batch(a, b, env) == scalar).all()
        answers.append(scalar)

    # Each environment has to matter, or the mixed batch below would prove nothing.
    assert all((x != y).any() for i, x in enumerate(answers) for y in answers[:i])

    rows = np.random.default_rng(0).integers(len(envs), size = len(a))
    batch = vamp.panda.validate_motion_batch(a, b, [envs[i] for i in rows])
    assert (batch == np.array(answers)[rows, np.arange(len(a))]).all()


def test_planner_batch_environments():
    envs = mixed_environments()[:4] * 4
    starts = np.repeat(PANDA_START[None], len(envs), axis = 0)
    goals = np.repeat(PANDA_GOAL[None], len(envs), axis = 0)
    for name in ("rrtc", "prm", "fcit", "aorrtc", "grrtstar"):
        robot, plan, settings, _ = vamp.configure_robot_and_planner_with_kwargs("panda", name)
        settings.max_iterations = settings.max_samples = 500
        results = getattr(robot, f"{name}_batch")(starts, goals, envs, settings)
        for env, result in zip(envs, results):
            expected = plan(PANDA_START, PANDA_GOAL, env, settings, robot.halton())
            assert (result.solved, result.iterations) == (expected.solved, expected.iterations), name
            assert not expected.solved or (result.path.numpy() == expected.path.numpy()).all(), name


def test_environment_changes_between_batches():
    a, b = random_motions(vamp.panda)
    env = vamp.Environment()
    assert vamp.panda.validate_motion_batch(a, b, env).any()
    env.add_sphere(vamp.Sphere([0, 0, 0], 5))
    assert not vamp.panda.validate_motion_batch(a, b, env).any()


def test_bad_environments():
    a, b = random_motions(vamp.panda, n = 3)
    env = sphere_cage()
    calls = [
        lambda envs: vamp.panda.validate_motion_batch(a, b, envs),
        lambda envs: vamp.panda.rrtc_batch(a, b, envs, vamp.RRTCSettings())
        ]
    for call in calls:
        for envs in ([], [env] * 2, [env, None, env], None):
            try:
                call(envs)
            except (RuntimeError, TypeError):
                continue
            raise AssertionError(f"expected an error for environments {envs}")


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    for test in tests:
        test()
        print(f"PASS {test.__name__}")
    print(f"{len(tests)} tests passed")

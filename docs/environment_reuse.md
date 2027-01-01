# Planning against changing pointclouds

This guide covers the `environment_reuse` branch: what it changes, how to use it when a camera updates slower
than the robot plans, and the work left to do.

The target setup has two rates:

- A camera produces a new pointcloud at about 10 Hz.
- Between frames, the robot rechecks or replans against the same pointcloud at up to 1 kHz, using new joint
  measurements.

Static geometry (boxes, spheres, a scanned room) rarely changes.

## What is on this branch

**Copies of an environment share pointclouds and heightfields.** VAMP copies the environment on every planning
and validation call. That used to copy the pointclouds too, which took far longer than planning. A CAPT and a
heightfield never change once built, so `Environment::pointclouds` now holds
`std::shared_ptr<const CAPT>`, and `HeightField::data` is a shared pointer as well.

Times on Panda with a 10,000-point cloud and 16 threads:

| Call | Before | After |
|---|---|---|
| `validate` | 19.5 ms | 0.01 ms |
| `rrtc_batch`, 256 problems | 570 ms | 2.6 ms |
| `validate_motion_batch`, 20,000 motions | 22 ms | 0.6 ms |

**Batch functions accept several environments.** `environment` is either one environment or a list with one per
row:

```python
envs = [kitchen] * 100 + [warehouse] * 50
results = vamp.panda.rrtc_batch(starts, goals, envs, settings)
```

There is no cache. Every environment stays fast while it exists, edits such as `add_sphere()` take effect on the
next call, and memory is freed with the last environment that uses a pointcloud.

**C++ API change:** code that adds to `Environment::pointclouds` directly must now pass a
`std::shared_ptr<const CAPT>`.

## How to use it

Build a new environment for each frame, then swap it in once it is finished:

```python
# Camera thread, 10 Hz
def on_frame(points):
    global latest
    env = static_env.copy()  # step 1 below; until then, build a new Environment and add the static shapes
    filtered, _ = vamp.filter_pointcloud(points, min_dist, max_range, origin, workcell_min, workcell_max, True)
    env.add_pointcloud(filtered, r_min, r_max, point_radius)
    latest = env

# Planning thread
def tick(q_measured):
    env = latest  # use one environment for the whole tick
    if not path_is_valid(q_measured, remaining_path, env):
        replan(q_measured, goal, env)
```

Rules:

1. **Never change an environment another thread may be using.** Build a new one and swap it in.
2. **Never call `add_pointcloud` on the same environment every frame.** It adds a cloud and does not replace the
   old one, so old obstacles stay and checks get slower each frame.
3. **Always filter first.** Building a CAPT from 20,000 unfiltered points took 46 ms. Filtering 100,000 raw
   points at 2 cm leaves about 6,000, which build in about 7 ms.
4. **Recheck every tick, but replan only when the path is blocked or the robot is too far from it.** Replanning
   on every tick can alternate between routes. Leave small tracking errors to the joint controller.
5. **Keep the 1 kHz servo loop out of Python,** which can't guarantee timing.

## Work left to do

Both steps are in `src/impl/vamp/bindings/python/environment.cc`. They were prototyped together on top of this
branch: the code below compiled, and the 9 tests in `tests/test_batch_validation.py` passed. They are not
committed.

### 1. Add `Environment.copy()`

Python can't copy an environment today. The copy is independent, but shares its pointclouds and heightfields.

```cpp
.def("copy", [](const vc::Environment<float> &e) { return e; })
```

### 2. Stop frame updates from blocking the planning thread

`filter_pointcloud` and `add_pointcloud` hold the GIL, so the planning thread stops while a frame is processed.
Releasing the GIL is not enough by itself: most of the stall is a hidden conversion.

`filter_pointcloud` has a list overload and a NumPy overload. nanobind tries every overload before it allows
lossy conversions, and a value such as `0.02` is not exact as a `float`. A NumPy call therefore goes through the
list overload first, which converts the array point by point while holding the GIL. On 100,000 points that made
a 4 ms filter take about 38 ms.

Replace both overloads with one function:

```cpp
#include <nanobind/stl/variant.h>

using PointArray = nb::ndarray<const float, nb::shape<-1, 3>, nb::device::cpu>;
pymodule.def(
    "filter_pointcloud",
    [](const std::variant<PointArray, std::vector<collision::Point>> &points,
       float min_dist,
       float max_range,
       const collision::Point &origin,
       const collision::Point &workcell_min,
       const collision::Point &workcell_max,
       bool cull) -> std::pair<std::vector<collision::Point>, std::size_t>
    {
        const nb::gil_scoped_release release;
        const auto start_time = std::chrono::steady_clock::now();
        auto filtered = std::visit(
            [&](const auto &pc)
            {
                return vc::filter_pointcloud(
                    pc, min_dist, max_range, origin, workcell_min, workcell_max, cull);
            },
            points);
        return {std::move(filtered), vamp::utils::get_elapsed_nanoseconds(start_time)};
    });
```

In `add_pointcloud`, release the GIL only while building, and take it back before changing the environment:

```cpp
std::shared_ptr<const vc::CAPT> capt;
{
    const nb::gil_scoped_release release;
    capt = std::make_shared<const vc::CAPT>(pc, r_min, r_max, r_point);
}
e.pointclouds.emplace_back(std::move(capt));
```

With the GIL released, another thread can write to the input array while it is being filtered. If the camera
driver reuses its buffer, copy the frame first.

Measured with a 1 kHz loop, 100,000 raw points at 10 Hz, and 16 CPU cores:

| | Before | After |
|---|---|---|
| Ticks missed | 26% | about 0% |
| Worst path check | 45 ms | 2.4 ms |
| Worst replan | 41 ms | 1.5 ms |

The loop still sees delays of 1 to 2 ms, probably from converting the filtered points to and from Python lists.
Returning the filtered points as a NumPy array, or filtering and building in one call, should reduce them.

### Not covered

- **Planning calls still hold the GIL.** A long batch delays the camera thread. Releasing it there is only safe
  if no thread changes an environment during the call, so rule 1 would become a hard requirement.
- **Removing or replacing a pointcloud in place.** Building a new environment avoids the need.

## Testing on the emulated setup

Start with the synthetic benchmark, which runs a camera thread next to a planning loop:

```bash
pip install -e .
pytest tests/test_batch_validation.py
python scripts/pointcloud_rate_benchmark.py --points 100000 --camera_hz 10 --loop_hz 1000
```

Then run the same checks on the emulated stack:

| Vary | Check |
|---|---|
| Camera rate: 5, 10, 30 Hz | Frame processing finishes before the next frame arrives |
| Raw points: 10,000 to 300,000 | The worst tick time stays within budget, not only the median |
| Planning rate: 50, 200, 1000 Hz | Few or no missed ticks while frames are updating |
| An obstacle that appears mid-path | The path is rejected on the first tick after the new frame is swapped in |
| An obstacle that is removed | It no longer blocks paths, so no old points remain |
| A run of several minutes | Memory stays flat |
| Attached objects | Results match single-threaded calls |

Record the age of the frame used by each plan. A plan is only valid for the frame it was checked against.

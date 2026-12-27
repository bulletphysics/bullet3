# Bullet 4 Quickstart Guide

**Ask your coding agent to build a physics experiment you can check.** Start with
a ball and a floor. Then put a trained policy in control of a cart, train a new
one in C++ and take the Example Browser to the web. The same project gives you
CPU and CUDA physics, native training and inference, and rendering.

For Python, start with the [Metamorphysics Quickstart Guide](https://github.com/bulletphysics/metamorphysics/blob/main/docs/quickstart.md).
For the robotics experiments behind the engine, read [Metamorphysics: A GPU Physics Engine for Real2Sim2Real Robotics](https://arxiv.org/abs/2612.29337).

If you use Bullet 4 in your research, please cite:

```bibtex
@misc{coumans2026metamorphysicsgpuphysicsengine,
      title={Metamorphysics: A GPU Physics Engine for Real2Sim2Real Robotics},
      author={Erwin Coumans and Eric Heiden and Stan Birchfield},
      year={2026},
      eprint={2612.29337},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://arxiv.org/abs/2612.29337},
}
```

The paper's hardware experiments and live parallel robot twin are not included
in this release yet. The examples below run in simulation.

[Agent prompts](#1-brief-your-agent) · [First build](#2-run-a-sample) ·
[Your own program](#3-drop-a-ball-in-your-own-program) · [CUDA](#4-switch-to-cuda) ·
[Rendering](#5-use-the-visualizer-and-path-tracer) · [PPO](#6-train-and-run-a-policy) ·
[Games, Robots & FEM](#7-try-games-robots-and-deformables) · [Web](#run-in-a-web-browser)

## 1. Brief your agent

In a Bullet 4 checkout give the agent a concrete experiment and a success criterion.

> Read AGENTS.md and docs/bullet4quickstart.md. Configure a Release CPU build in
> build-cpu. Run headless_boxes and report how many centers went below the
> floor. Build the drop example in a separate directory. Check the height
> after one second. Show the compiler, CMake flags, exit codes and measurements.
> If CUDA is available repeat in build-cuda, leaving the CPU build intact.

### Pick a reference before writing code

| Goal | Give the agent | What to check |
|---|---|---|
| Port a scene from another engine | [API map](../README.md#physics-features-from-bullet-3-mujoco-physxpeel-box3d-jolt-and-more) and [conventions](agent_gotchas.md) | Centers of mass, joint frames and normals in one known pose |
| Add a viewer | [Example Browser](../examples/browser/README.md) and [samples](../examples/README.md) | Identical initial state, step count and final pose with or without a window |
| Compare simulated robot motions | [Scene format](b4_file_format.md) and [Real2Sim2Real](https://github.com/bulletphysics/metamorphysics/blob/main/docs/real2sim2real.md) | Time-aligned poses from two simulations |
| Port a learning task | [Native PPO](../extras/mmp_ppo/README.md), [Rosetta Stones](https://github.com/bulletphysics/metamorphysics/blob/main/recipes/README.md), [agent skill](https://github.com/bulletphysics/metamorphysics/blob/main/skills/mmp-fast-rl/SKILL.md) | One reset, one policy step and one update on fixed data |

A Rosetta Stone compares two implementations of the same task. Use the skill
to turn that comparison into a test plan. For example, try this follow-up.

> Follow the mmp-fast-rl skill. Map my reference task onto the native CartPole
> training loop. List observation strides, action scaling, reward components,
> termination and timeout semantics. Reproduce one rollout before changing a
> kernel. Return the first mismatch, then compare policy scores and wall time
> on the same hardware and sample budget.

## 2. Run a sample

Use Git, CMake 3.24+, a C++17 compiler and a single-configuration generator.
The desktop examples use platform window and OpenGL development libraries.
The small program in the next chapter only links the physics engine.

```bash
git clone https://github.com/bulletphysics/bullet4.git
cd bullet4
cmake -S . -B build-cpu -DB4_CPU=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-cpu --target headless_boxes bullet4_example_browser test_ppo -j
./build-cpu/examples/headless_boxes
./build-cpu/examples/browser/bullet4_example_browser --list
./build-cpu/examples/browser/bullet4_example_browser --sample CartPole --offline --headless --steps 15
```

Look for zero centers below the floor. In CartPole, look for **PLAY** and an
upright count. That is inference with a pretrained policy. No Python environment
or GPU is required. Add `-DB4_CROSS_PLATFORM_DETERMINISTIC=ON` when configuring
a CPU build to use cross-platform deterministic physics.

## 3. Drop a ball in your own program

From the repository root, create a sibling project with `mkdir ../drop` and
`cd ../drop`. Save the following as `CMakeLists.txt` and `main.cpp`.

```cmake
cmake_minimum_required(VERSION 3.24)
option(B4_CPU "Run on CPU" ON)
if(B4_CPU)
  project(Drop LANGUAGES CXX)
else()
  project(Drop LANGUAGES CXX CUDA)
  set(CMAKE_CUDA_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD 17)
add_subdirectory("../bullet4/src/bullet4" bullet4)
add_executable(drop main.cpp)
target_link_libraries(drop PRIVATE Bullet4)
```

```cpp
#include "bullet4/collision/narrow_phase/config.h"
#include "bullet4/common/status.h"
#include "bullet4/common/vector3.h"
#include "bullet4/rigidbody/gpu_narrow_phase_cuda.h"
#include "bullet4/rigidbody/gpu_rigid_body_pipeline_cuda.h"
#ifdef B4_CPU
#include "bullet4/broadphase/dynamic_bvh_broadphase.h"
#else
#include "bullet4/broadphase/gpu_parallel_linear_bvh_broadphase_cuda.h"
#endif
#include <cmath>
#include <cstdio>

int main() {
    b4_Config cfg;
    cfg.m_maxConvexBodies = 64;
    cfg.m_maxConvexShapes = 16;
    cfg.m_maxBroadphasePairs = 1024;
    cfg.m_maxContactCapacity = 1024;

#ifdef B4_CPU
    b4_DynamicBvhBroadphase broad(0);
#else
    b4_GpuParallelLinearBvhBroadphaseCUDA broad(0);
#endif
    b4_GpuNarrowPhaseCUDA narrow(cfg, 0);
    b4_GpuRigidBodyPipelineCUDA world(&narrow, &broad, cfg, 0);
    const float gravity[] = {0, 0, -9.81f};
    world.setGravity(gravity);
    world.setSolverType(B4_SOLVER_PGS);

    const int plane = narrow.registerPlaneShape(b4_MakeVector3(0, 0, 1), 0);
    const int ball = narrow.registerSphereShape(0.05f);
    if (plane < 0 || ball < 0) return 1;
    const float origin[] = {0, 0, 0}, start[] = {0, 0, 1};
    const float identity[] = {0, 0, 0, 1};
    const int floorId = world.registerPhysicsInstance(0, origin, identity, plane, 0, false);
    const int ballId = world.registerPhysicsInstance(1, start, identity, ball, 1, false);
    if (floorId < 0 || ballId < 0) return 1;

    narrow.writeAllBodiesToGpu();
    broad.writeAabbsToGpu();
    world.writeAllInstancesToGpu();
    for (int i = 0; i < 240; ++i) world.stepSimulation(1.f / 240);

    float p[3], q[4];
    world.getBodyPose(ballId, p, q);
    if (b4_GetLastErrorStatus() != B4_OK) return 1;
    std::printf("Ball center z = %.5f m\n", p[2]);
    return std::abs(p[2] - 0.05f) < 0.005f ? 0 : 1;
}
```

```bash
cmake -S . -B build-cpu -DB4_CPU=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-cpu --target drop -j
./build-cpu/drop
```

A reference run printed `Ball center z = 0.04993 m`. The executable fails if
the center misses the sphere radius by more than 5 mm. Try changing the radius
and predict which check will fail.

### What happens inside the loop?

1. The **broadphase** finds candidate pairs using bounding boxes. Here a CPU
   dynamic tree or a CUDA linear BVH serves the same purpose.
2. The **narrowphase** owns the shapes and bodies. It computes contact points,
   normals and separation. Several bodies can reference one shape.
3. The **pipeline** solves velocity constraints and advances the poses. PGS
   is projected Gauss–Seidel. Mass zero fixes the floor. Quaternions use x, y, z, w.
4. The three upload calls finish registration before stepping on both builds.
   Several shared interfaces retain CUDA in their names. Read back results
   after the loop to keep host synchronization out of each simulation step.

For contact filtering, sensors, joint drives, shape casts and alternatives to PGS
see [the pipeline](../src/bullet4/rigidbody/gpu_rigid_body_pipeline_cuda.h),
[queries](../src/bullet4/query/) and the
[architecture guide](https://github.com/bulletphysics/metamorphysics/blob/main/docs/architecture.md).

## 4. Switch to CUDA

With the CUDA toolkit and a visible GPU, build the same files from `drop/`.

```bash
cmake -S . -B build-cuda -DB4_CPU=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_CUDA_ARCHITECTURES=native
cmake --build build-cuda --target drop -j
./build-cuda/drop
cd ../bullet4
cmake -S . -B build-cuda -DB4_CPU=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-cuda --target headless_boxes bullet4_example_browser test_ppo -j
./build-cuda/examples/headless_boxes
```

The CUDA program also printed 0.04993 m here. Compare within a physical tolerance
when changing solvers and hardware. For cross-compilation set the target
architecture explicitly. Run the remaining commands from the **Bullet 4 root**.
If you skipped the CUDA build and are still in `drop/`, run `cd ../bullet4`.

## 5. Use the visualizer and path tracer

Open the [Example Browser](../examples/browser/README.md). Choose a sample
with `--list` or from the tree (29 built-in samples across Games, Robotics,
Deformables, Complex Shapes & Precision, Massive Scale, and Path Tracer).
CartPole can run while you change the renderer.

```bash
./build-cpu/examples/browser/bullet4_example_browser --sample CartPole --viewer tiny
./build-cuda/examples/browser/bullet4_example_browser --sample CartPole --viewer pathtracer
./build-cuda/examples/browser/bullet4_example_browser --sample "Marble Atrium"
```

Physics demos start in OpenGL 3 rasterization; selecting any scene in the
**Path Tracer** category (built-in procedural `Marble Atrium`, `Hotel Lobby`,
and `Chess Set`, plus runtime-downloaded `Cornell Box 2026`, `Holiday Still Life`,
`Cornell Box`, `Crytek Sponza`, `Mori Knob`, `Fireplace Room`, `Living Room`,
and `Amazon Bistro`) automatically enables `TinyPathTracer` with a live ImGui
download progress bar. **P** switches between OpenGL and `TinyPathTracer` on
supported builds. **Auto upscale** is enabled by default (**T** toggles it);
pass `--scale 0.5` or `--scale 1` to pin a fixed trace resolution, or
`--viewer auto` for a measured startup choice. To inspect exactly the same
motion, record with `--record run.b4rec` and open it with `--replay run.b4rec`.
To open a scene or state sequence use `--b4 scene.b4`.

Bullet 4 owns [OpenGL and the CUDA/Metal path tracers](../examples/visualizer/).
The [browser host](../examples/browser/) provides scene instances, camera controls
and Dear ImGui. Register shapes once, retain the instance IDs and update their
transforms each frame. Metamorphysics exposes the same browser through Python.

## 6. Train and run a policy

Use the native CPU learner first. In a window select **Train Policy** in CartPole
to watch learning. The automated test trains a small tracking policy and checks
that return improves.

```bash
ctest --test-dir build-cpu -R ppo_convergence --output-on-failure
./build-cpu/examples/browser/bullet4_example_browser --sample CartPole
```

On CUDA, train CartPole headlessly with 1,024 environments. The arguments are
iterations, precision selector (0 for TF32) and environment count.

```bash
ctest --test-dir build-cuda -R ppo_convergence --output-on-failure
cmake --build build-cuda --target train_cartpole_bullet4 -j
./build-cuda/examples/cpp_rl/train_cartpole_bullet4 160 0 1024
```

One run reached a best mean episode length of 500 out of 500. Results vary.
The browser has its own policy and training session. The command above runs
an independent trainer.

For your application, link `mmp_ppo`, allocate buffers using the learner's
padded row sizes and call `act`, simulate, then `process` for each step.
Finish the rollout with `returns` and `update`. To replay a policy, restore its
parameters and normalization statistics, set `set_mode(true, false)` and call
`act(0, stream)` with new observations. See the [C++ and C API](../extras/mmp_ppo/README.md)
and [CartPole, MicroDuck, Wuji and Dex](../examples/cpp_rl/README.md).

## 7. Try games, robots and deformables

- **Games & robotics in the Example Browser.** Native builds launch directly into
  [Microduck Downhill Ski](../examples/browser/samples/microduck_ski/README.md)
  (compatible with the [metamorphysics.ai](https://metamorphysics.ai) shared top 10).
  Under **Robotics**, try **Wuji Hand 2**, **NVIDIA Dex**, **Piper ImGui**,
  **Sponge Rub**, **MimicKit DeepMimic** (spin kick), and **CartPole**. See the
  complete [Example Browser catalog](../examples/README.md#example-browser-samples).
- **Robot dynamics.** With a sibling TDS checkout, configure the root with
  `-DB4_TDS_DIR="$PWD/../tiny-differentiable-simulator"`. Build
  `tds_g1_newton` and run
  `./build-cpu/examples/tds_g1_newton --headless --backend cpu --num-worlds 4 --frames 180 --push-at -1`
  in the CPU build. Disabling the push keeps the pelvis near 0.79 m. [tds_bake](../examples/tds_bake/README.md) can specialize
  dynamics for a fixed topology.
- **Soft objects.** Compare [Neo-Hookean and corotational FEM](../src/bullet4/deformable/README.md).
  The [sponge](../examples/sponge/README.md) also offers a fast reduced model.
  Benchmark rollout speed and grasp quality together.

Open a [deformable demo](../examples/README.md#deformable-demos) in the CPU viewer.

```bash
./build-cpu/examples/browser/bullet4_example_browser --sample "Reduced Deformables"
```

Choose **Mode Visualizer** to see individual ways the object can bend.
Then run **Torus Grid Benchmark** and switch between Reduced Modal,
Full Corotated FEM and Full Neo-Hookean FEM. Try **Piper Deformable Grasp**
to see how the choice changes a contact-rich task.

## Run in a web browser

**C++ → WebAssembly.** Activate Emscripten's SDK in your shell. The web build
uses CPU physics and the CPU learner with WebGL 2 and Dear ImGui.

```bash
emcmake cmake -S . -B build-wasm -DCMAKE_BUILD_TYPE=Release
cmake --build build-wasm --target bullet4_example_browser -j
python3 -m http.server 8090 --bind 127.0.0.1 --directory build-wasm/examples/browser
```

Open [the local browser](http://127.0.0.1:8090/bullet4_example_browser.html).
Keep the HTML, JavaScript, WebAssembly and data files together.

**CUDA → WebGPU.** See the [WebGPU recipes](https://github.com/bulletphysics/metamorphysics/blob/main/docs/web.md)
for generated dynamics and agent-translated WGSL task kernels. Ask the agent to
capture a native step, preserve array layouts and compare each dispatch with its
reference before timing a full rollout.

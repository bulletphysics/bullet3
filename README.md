# Bullet 4

**Bullet 4 is an early [4.0.0-alpha](VERSION) release.** APIs and examples may change during the alpha. [Legacy Bullet 3 here](https://github.com/bulletphysics/bullet3-legacy)

**[Bullet 4 Quickstart Guide](docs/bullet4quickstart.md)** · [C++/CUDA samples](examples/README.md) · [Python quickstart](https://github.com/bulletphysics/metamorphysics/blob/main/docs/quickstart.md) · [Paper](https://arxiv.org/abs/2612.29337)

Bullet 4 simulates rigid bodies, articulated robots and deformables on CUDA or a multithreaded CPU.
You can **train a PPO policy and run inference directly in C++** on either backend, without Python or PyTorch.

Check out this 400x training speed-up for [Isaac Lab/UWLab 16M Nut/Bolt threading](https://github.com/metamorphysics/mmp_sgs_uwlab) or a 10x training speed-up for [MimicKit here](https://github.com/metamorphysics/mmp_mimickit).

You can run the new example browser locally or online: [https://metamorphysics.ai/browser](https://metamorphysics.ai/browser).

<img width="1200" height="630" alt="HaXzUEGaIAAe58o" src="https://github.com/user-attachments/assets/d9ebab09-f7d5-4dc9-9ad9-6cd8340de14f" />


| Start here | What it provides |
|---|---|
| [Physics engine](src/bullet4/) | Collision detection, contacts, joints, Featherstone dynamics, classic PGS, TGS, soft-step, DVI and coupled primal Newton. The core avoids STL containers, RTTI and exceptions. |
| [Native PPO](extras/mmp_ppo/README.md) | The `mmp_ppo` target, C API and C++ wrapper for training and inference. |
| [Example Browser](examples/browser/) | Interactive samples, live CartPole training, OpenGL and [TinyPathTracer](examples/visualizer/). |
| [Web browser](docs/bullet4quickstart.md#run-in-a-web-browser) | C++ compiled to WebAssembly, plus agent-assisted CUDA to WebGPU ports in Metamorphysics. |
| [Deformables](src/bullet4/deformable/README.md) | Neo-Hookean and corotational FEM, cloth and [reduced modal demos](examples/README.md#deformable-demos). |
| [Scene I/O](src/bullet4_io/) | A separate library for [.b4 scene and state data](docs/b4_file_format.md), inspired by [Newton Physics](https://github.com/newton-physics/newton). |

[Metamorphysics](https://github.com/bulletphysics/metamorphysics) supplies the Python bindings for Bullet 4, PPO and
[Tiny Differentiable Simulator](https://github.com/bulletphysics/tiny-differentiable-simulator) (TDS).
TDS supplies the C++ dynamics, kernel generator and cooperative Newton kernels.

## Build and run

Use CMake 3.24 or newer and a C++17 compiler. The default build also needs the CUDA toolkit.
Run these commands from the Bullet 4 root with a single-configuration generator.

```bash
cmake -S . -B build-cuda -DCMAKE_BUILD_TYPE=Release
cmake --build build-cuda -j
./build-cuda/examples/browser/bullet4_example_browser --sample CartPole
```

For CPU simulation, training and inference without CUDA, use a separate build directory.
The determinism option applies to CPU physics.

```bash
cmake -S . -B build-cpu -DB4_CPU=ON -DB4_CROSS_PLATFORM_DETERMINISTIC=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-cpu -j
ctest --test-dir build-cpu --output-on-failure
./build-cpu/examples/browser/bullet4_example_browser --sample CartPole --offline --headless --steps 15
```

CartPole starts with a trained policy. In the window, choose **Train Policy** to train a new one and compare snapshots.
For a training test without a viewer, run `ctest --test-dir build-cpu -R ppo_convergence --output-on-failure`.
See [native PPO](extras/mmp_ppo/README.md) for the CUDA test and how to use the library in your own application.

Use `--list` to see available samples, `--b4 scene.b4` to open a scene, or
`--record run.b4rec` and `--replay run.b4rec` for a browser recording.
The [Wuji Hand 2 sample](examples/browser/samples/b4_sample_wuji_hand.cpp) needs the [native evaluator](examples/cpp_rl/README.md)
and policy assets for CUDA policy playback. Its offline fallback demonstrates articulated physics.

- `-DBULLET4_BUILD_EXAMPLES=OFF` skips viewers and examples. `-DBULLET4_BUILD_PPO=OFF` omits the learner and CartPole sample.
- The built-in viewers, including `examples/render_boxes` and `examples/sdf_gear_board --viewer pathtracer` in the build tree,
  use Bullet 4's visualizer. Set `-DB4_TDS_DIR=/absolute/path/to/tiny-differentiable-simulator` for optional
  `tds_g1_boxes` and `tds_g1_newton` examples.

## Physics features from Bullet 3, MuJoCo, PhysX/PEEL, Box3D, Jolt and more

Bullet 4 builds on Bullet 3's GPU pipeline and incorporates solvers, contact methods, UI, and optimizations
inspired by [MuJoCo](https://github.com/google-deepmind/mujoco) (coupled [Primal Newton solver](src/bullet4/rigidbody/primal_newton.md) and its web interface),
[PhysX](https://github.com/NVIDIA-Omniverse/PhysX) (TGS-inspired velocity/position solving), Pierre Terdiman's [PEEL](https://github.com/Pierre-Terdiman/PEEL_PhysX_Edition) (broadphase, midphase, and
solver optimizations), [Box3D](https://github.com/erincatto/box3d) (SoftStep PGS and collision ideas), [Jolt](https://github.com/jrouwe/joltphysics), and many more to list here. Check the linked
headers for supported shapes, solver paths, and conventions when porting a scene.

| Area | Native API |
|---|---|
| Bullet 3 GPU pipeline | Original 2012 OpenCL GPU pipeline by Takahiro Harada, Erwin Coumans, and contributors ([`src/bullet4/`](src/bullet4/)), auto-converted by agents to CUDA (and portable multi-threaded CPU). |
| Collision detection | [Broadphases](src/bullet4/broadphase/) include sweep and prune, linear BVH and a CPU dynamic BVH (with [PEEL](https://github.com/Pierre-Terdiman/PEEL_PhysX_Edition)-inspired optimizations). [Narrowphase](src/bullet4/narrowphase/) includes cached separating axes, GJK/EPA, speculative contacts, Planar Divide & Truncate ([DaT](https://arxiv.org/abs/2604.15513) by Anka Chen et al.), and [SDF-DCD](src/bullet4/narrowphase/kernels/sdf_collision_cuda.cu) (thanks to [Chris Giles](https://github.com/savant117/sdf-dcd-demo)). |
| Solvers & dynamics | [Rigid body & articulated solvers](src/bullet4/rigidbody/) include Featherstone ABA articulations and classic PGS from Bullet 3, SoftStep PGS from [Box3D](https://github.com/erincatto/box3d), TGS inspired by [PhysX](https://github.com/NVIDIA-Omniverse/PhysX), [DVI](src/bullet4/rigidbody/dvi.md) by Milad Rakhsha, coupled [Primal Newton](src/bullet4/rigidbody/primal_newton.md) inspired by [MuJoCo](https://github.com/google-deepmind/mujoco), and [FEM / cloth / reduced modal deformables](src/bullet4/deformable/). |
| Bodies and events | The [rigid body pipeline](src/bullet4/rigidbody/gpu_rigid_body_pipeline_cuda.h) supports kinematics, per-body damping, gravity and locked axes, anisotropic friction, rolling resistance, conveyor surfaces, filters, sensor overlaps and begin/persist/end/hit events. |
| Constraints | The same pipeline provides hinge, slider and spherical limits and springs, soft distance joints, wheels, D6 limits, gear and rack-and-pinion joints, and swing/twist drives. See [joint frames and solver caveats](AGENTS.md). |
| Scene queries | [Spatial queries](src/bullet4/query/spatial_query_cuda.h), batched rays, shape casts and overlaps, plus [standalone shape-pair contacts, distance and time of impact](src/bullet4/query/shape_pair_query_cuda.h). |
| Interactive & web UI | [Example Browser](examples/browser/) (native Dear ImGui + OpenGL 3 / WebAssembly / WebGL 2 / WebGPU, inspired by MuJoCo's web interface) with interactive picking, live PPO training curves, and CUDA/Metal Path Tracer showcase. |

See [integration notes](docs/agent_gotchas.md), [runtime switches](docs/env_vars.md) and
[tests](test/) for implementation details. Python users can check the
[Metamorphysics migration guide](https://github.com/bulletphysics/metamorphysics/blob/main/docs/pybullet_metamorphysics_migration_guide.md)
for the subset exposed on `World`.

## How this code was written

Bullet 4's heritage is primarily Bullet 3's OpenCL GPU pipeline, plus recent learnings from other engines, including MuJoCo, PhysX/PEEL, Box3D, Jolt, [Newton Physics](https://github.com/newton-physics/newton), and many more.

Most of Bullet 4 was written by hand: its GPU pipeline started as Bullet 3's hand-written OpenCL code. The OpenGL viewers and path tracer originated in Tiny Differentiable Simulator (TDS) and now live in Bullet 4.

Large language models were used mainly to translate and clean up code:

- OpenCL to CUDA, and CUDA to WebGPU (WGSL)
- C++ to WebAssembly
- clean-up: build fixes, warnings, naming, comments and documentation

The December 2026 parity and performance work (Box3D, Jolt and PEEL sample parity, and performance rounds 1–4) was done with the help of AI coding agents. Those commits name the agent in a `Co-Authored-By` line.

Thanks to the robotics and game physics communities for decades of open algorithms, benchmarks, and inspiration.

## License

Bullet 4 is primarily licensed under the [Apache License 2.0](LICENSE). Third-party libraries, Bullet 3 heritage components (Zlib), ported algorithms (Box3D, Jolt Physics, MuJoCo Warp, SDF-DCD), bundled sample assets, and optional runtime-downloaded asset licenses are collected in [LICENSES/](LICENSES/README.md).

## Citation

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

// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Cross-platform statically linked CPU evaluator for NVIDIA Dex (Rizon 4s + Sharpa Wave FMB peg insertion).
// Runs the exact pre-trained RL policies (Mode 0: Guarded 3D-Pose LSTM; Mode 1: Upright Assisted MLP),
// baked TDS dynamics, DaT guarded contact, and interactive peg picking on Windows, macOS, Linux CPU, and Wasm.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "dex_bundle.h"
#include "dex_eval_api.h"
#include "dex_npz.h"
#include "dex_tds_api.h"
#include "dex_cpu_shim.h"

namespace dex_cpu_shim {
thread_local dim3 threadIdx{0, 0, 0};
thread_local dim3 blockIdx{0, 0, 0};
thread_local dim3 blockDim{1, 1, 1};
thread_local dim3 gridDim{1, 1, 1};
}  // namespace dex_cpu_shim

extern "C" {
int dex_rand_task(int op, void* ptr, void* st);
void dex_rand_build_grid(void** ptr, int num, void* st);
int dex_upright_task(int op, void* ptr, void* st);
void dex_upright_build_grid(void** ptr, int num, void* st);
}

namespace {

constexpr float kNormEps = 1.0e-2f;
constexpr int kRandOa = 332;
constexpr int kRandOPa = 336;
constexpr int kRandH = 1024;
constexpr int kRandK = kRandH + kRandOPa;  // 1360
constexpr int kUpOa = 168;
constexpr int kActDim = 29;

struct DexTaskArgs {
  void* arrays[18];
  int N;
  int objects;
  int seed;
  int limit;
  float jitter;
  void* teacher;
  void* labels;
  void* textures;
};

struct DexPickState {
  int world = -1;
  float tx = 0.f, ty = 0.f, tz = 0.f;
  float ox = 0.f, oy = 0.f;
  float dt = 1.0f / 60.0f;
  float anchor[4] = {0.f, 0.f, 0.f, 0.f};
};

// Process-wide cache for baked SDF grids (grid80 / grid40) and models from fmb_geometry.bin
// so restarts and mode switches are instantaneous (~0 ms after first bake).
struct CachedGeometry {
  std::vector<float> models;
  std::vector<float> grid80;
  std::vector<float> grid40;
  bool has80 = false;
  bool has40 = false;
};

static bool getCachedGeometry(const std::string& geoPath, int mode, const std::vector<float>*& outModels,
                              const std::vector<float>*& outGrid) {
  static std::mutex sMtx;
  static std::map<std::string, CachedGeometry> sCache;
  std::lock_guard<std::mutex> lock(sMtx);
  auto& g = sCache[geoPath];
  if (g.models.empty() || (mode == 0 && !g.has80) || (mode != 0 && !g.has40)) {
    std::vector<float> tri, models;
    std::vector<int32_t> off;
    if (!dex_io::loadFmbGeometryBin(geoPath, tri, off, models)) return false;
    if (g.models.empty()) g.models = std::move(models);
    if (mode == 0 && !g.has80) {
      g.grid80.assign(size_t(80) * 80 * 80, 0.0f);
      void* ptrs[4] = {tri.data(), off.data(), g.models.data(), g.grid80.data()};
      dex_rand_build_grid(ptrs, 1, nullptr);
      g.has80 = true;
    }
    if (mode != 0 && !g.has40) {
      g.grid40.assign(size_t(40) * 40 * 40, 0.0f);
      void* ptrs[4] = {tri.data(), off.data(), g.models.data(), g.grid40.data()};
      dex_upright_build_grid(ptrs, 1, nullptr);
      g.has40 = true;
    }
  }
  outModels = &g.models;
  outGrid = (mode == 0) ? &g.grid80 : &g.grid40;
  return true;
}

inline float eluFn(float x) { return x > 0.0f ? x : std::expm1(x); }
inline float sigmoidFn(float x) { return 1.0f / (1.0f + std::exp(-x)); }

// Transpose row-major W(inDim, outDim) -> W_T(outDim, inDim) for contiguous SIMD dot products.
static void transposeBf16ToF32(const std::vector<uint16_t>& src, int inDim, int outDim, int keepOut,
                               std::vector<float>& dst) {
  dst.resize(size_t(keepOut) * size_t(inDim));
  for (int o = 0; o < keepOut; ++o) {
    float* row = dst.data() + size_t(o) * size_t(inDim);
    for (int k = 0; k < inDim; ++k) {
      row[k] = dex_io::bf16ToF32(src[size_t(k) * size_t(outDim) + size_t(o)]);
    }
  }
}

static void transposeF32(const std::vector<float>& src, int inDim, int outDim, int keepOut, std::vector<float>& dst) {
  dst.resize(size_t(keepOut) * size_t(inDim));
  for (int o = 0; o < keepOut; ++o) {
    float* row = dst.data() + size_t(o) * size_t(inDim);
    for (int k = 0; k < inDim; ++k) {
      row[k] = src[size_t(k) * size_t(outDim) + size_t(o)];
    }
  }
}

// Contiguous row-dot GEMV: y[o] = sum_k W_T[o, k] * x[k] + (b ? b[o] : 0)
static void gemvRowMajorT(const float* __restrict__ x, const float* __restrict__ wt, const float* __restrict__ b,
                          float* __restrict__ y, int inDim, int outDim, bool applyElu) {
  for (int o = 0; o < outDim; ++o) {
    const float* __restrict__ w = wt + size_t(o) * size_t(inDim);
    float acc0 = 0.0f, acc1 = 0.0f, acc2 = 0.0f, acc3 = 0.0f;
    int k = 0;
    for (; k + 3 < inDim; k += 4) {
      acc0 += w[k + 0] * x[k + 0];
      acc1 += w[k + 1] * x[k + 1];
      acc2 += w[k + 2] * x[k + 2];
      acc3 += w[k + 3] * x[k + 3];
    }
    float sum = (acc0 + acc1) + (acc2 + acc3);
    for (; k < inDim; ++k) sum += w[k] * x[k];
    if (b) sum += b[o];
    y[o] = applyElu ? eluFn(sum) : sum;
  }
}

struct DexCpuEval {
  int N = 1;
  int policyMode = 0;
  int steps = 0;

  int stateDim = 0, controlDim = 0, contactsDim = 0, impulsesDim = 0, paramsDim = 0;
  int rowsDim = 0, linksDim = 0, obsStride = 0, extraDim = 0, logsDim = 0, adrDim = 0;
  int prepScratchDim = 0, stepScratchDim = 0;

  std::vector<float> state, nextState, control, contacts, impulses, impulsesNext;
  std::vector<float> params, rows, links, prepScratch, stepScratch;
  std::vector<float> obs, reward, actions, extra, logs, adr;
  std::vector<uint8_t> done, timeout;
  const std::vector<float>* models = nullptr;
  const std::vector<float>* grid = nullptr;

  DexTaskArgs taskArgs{};
  DexPickState pick{};

  // Mode 0 LSTM actor (transposed FP32 weights + recurrent states)
  std::vector<float> rLstmWT;   // (4096, 1360)
  std::vector<float> rLstmB;    // (4096,) pre-summed b_ih + b_hh
  std::vector<float> rLnGain;   // (1024,)
  std::vector<float> rLnBias;   // (1024,)
  std::vector<float> rW0T, rB0; // (512, 1024), (512,)
  std::vector<float> rW1T, rB1; // (512, 512),  (512,)
  std::vector<float> rW2T, rB2; // (29, 512),   (29,)
  std::vector<float> rMean, rStd;
  std::vector<float> rLive;     // (N, 2*1024): [h(1024), c(1024)]
  std::vector<float> rZ, rGates, rEmb, rH0, rH1;

  // Mode 1 Upright MLP actor (transposed FP32 weights)
  std::vector<float> uWT[4], uB[4];
  std::vector<float> uMean, uStd;
  std::vector<float> uX, uH0, uH1, uH2;
};

static void fillSoaDefaults(int N, int dim, const float* def, std::vector<float>& dst) {
  for (int k = 0; k < dim; ++k) {
    float* row = dst.data() + size_t(k) * size_t(N);
    std::fill(row, row + N, def[k]);
  }
}

static void launchPrepare(DexCpuEval* ev) {
  if (ev->policyMode == 0) {
    dex_rand_tds_prepare_0(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                           ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_rand_tds_prepare_1(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                           ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_rand_tds_prepare_2(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                           ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_rand_tds_prepare_3(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                           ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_rand_tds_prepare_4(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                           ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_rand_tds_prepare_5(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                           ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
  } else {
    dex_up_tds_prepare_0(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                         ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_up_tds_prepare_1(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                         ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_up_tds_prepare_2(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                         ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_up_tds_prepare_3(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                         ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
    dex_up_tds_prepare_4(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->params.data(),
                         ev->rows.data(), ev->prepScratch.data(), 1, nullptr);
  }
}

static void launchStep(DexCpuEval* ev) {
  if (ev->policyMode == 0) {
    dex_rand_tds_step_0(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->rows.data(),
                        ev->impulses.data(), ev->params.data(), ev->nextState.data(), ev->impulsesNext.data(),
                        ev->stepScratch.data(), 1, nullptr);
    dex_rand_tds_step_1(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->rows.data(),
                        ev->impulses.data(), ev->params.data(), ev->nextState.data(), ev->impulsesNext.data(),
                        ev->stepScratch.data(), 1, nullptr);
    dex_rand_tds_step_2(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->rows.data(),
                        ev->impulses.data(), ev->params.data(), ev->nextState.data(), ev->impulsesNext.data(),
                        ev->stepScratch.data(), 1, nullptr);
  } else {
    dex_up_tds_step_0(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->rows.data(),
                      ev->impulses.data(), ev->params.data(), ev->nextState.data(), ev->impulsesNext.data(),
                      ev->stepScratch.data(), 1, nullptr);
    dex_up_tds_step_1(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->rows.data(),
                      ev->impulses.data(), ev->params.data(), ev->nextState.data(), ev->impulsesNext.data(),
                      ev->stepScratch.data(), 1, nullptr);
    dex_up_tds_step_2(ev->N, ev->N, ev->state.data(), ev->control.data(), ev->contacts.data(), ev->rows.data(),
                      ev->impulses.data(), ev->params.data(), ev->nextState.data(), ev->impulsesNext.data(),
                      ev->stepScratch.data(), 1, nullptr);
  }
}

static void launchLinks(DexCpuEval* ev) {
  if (ev->policyMode == 0) {
    dex_rand_tds_links_0(ev->N, ev->N, ev->state.data(), ev->links.data(), nullptr, 1, nullptr);
  } else {
    dex_up_tds_links_0(ev->N, ev->N, ev->state.data(), ev->links.data(), nullptr, 1, nullptr);
  }
}

static void runTask(DexCpuEval* ev, int op) {
  if (ev->policyMode == 0)
    dex_rand_task(op, &ev->taskArgs, nullptr);
  else
    dex_upright_task(op, &ev->taskArgs, nullptr);
}

static void applyPick(DexCpuEval* ev) {
  const int w = ev->pick.world;
  if (w < 0 || w >= ev->N) return;
  const int N = ev->N;
  const float px = ev->state[size_t(33) * N + w];
  const float py = ev->state[size_t(34) * N + w];
  const float pz = ev->state[size_t(35) * N + w];
  ev->pick.anchor[0] = px + ev->pick.ox;
  ev->pick.anchor[1] = py + ev->pick.oy;
  ev->pick.anchor[2] = pz;
  ev->pick.anchor[3] = 1.0f;

  const float avx = ev->state[size_t(65) * N + w];
  const float avy = ev->state[size_t(66) * N + w];
  const float avz = ev->state[size_t(67) * N + w];
  const float lvx = ev->state[size_t(68) * N + w];
  const float lvy = ev->state[size_t(69) * N + w];
  const float lvz = ev->state[size_t(70) * N + w];

  const float omega = 30.0f;
  const float kp = omega * omega;
  const float kd = 1.8f * omega;
  float ax = kp * (ev->pick.tx - px) - kd * lvx;
  float ay = kp * (ev->pick.ty - py) - kd * lvy;
  float az = kp * (ev->pick.tz - pz) - kd * lvz + 9.81f;
  const float an = std::sqrt(ax * ax + ay * ay + az * az);
  if (an > 180.0f) {
    const float sc = 180.0f / an;
    ax *= sc;
    ay *= sc;
    az *= sc;
  }
  const float dt = ev->pick.dt;
  auto clampv = [](float v) { return std::max(-3.0f, std::min(3.0f, v)); };
  ev->state[size_t(68) * N + w] = clampv(lvx + ax * dt);
  ev->state[size_t(69) * N + w] = clampv(lvy + ay * dt);
  ev->state[size_t(70) * N + w] = clampv(lvz + az * dt);
  ev->state[size_t(65) * N + w] = avx * 0.85f;
  ev->state[size_t(66) * N + w] = avy * 0.85f;
  ev->state[size_t(67) * N + w] = avz * 0.85f;
}

static void policyAct(DexCpuEval* ev) {
  if (ev->policyMode == 0) {
    for (int i = 0; i < ev->N; ++i) {
      const float* raw = ev->obs.data() + size_t(i) * size_t(ev->obsStride);
      float* z = ev->rZ.data();
      for (int k = 0; k < kRandOa; ++k) {
        const float v = (raw[k] - ev->rMean[k]) / (ev->rStd[k] + kNormEps);
        z[k] = std::max(-5.0f, std::min(5.0f, v));
      }
      for (int k = kRandOa; k < kRandOPa; ++k) z[k] = 0.0f;

      float* live = ev->rLive.data() + size_t(i) * size_t(2 * kRandH);
      const bool clear = (ev->done[size_t(i)] != 0);
      if (clear) std::memset(live, 0, size_t(2 * kRandH) * sizeof(float));
      std::memcpy(z + kRandOPa, live, size_t(kRandH) * sizeof(float));

      gemvRowMajorT(z, ev->rLstmWT.data(), ev->rLstmB.data(), ev->rGates.data(), kRandK, 4 * kRandH, false);

      float sumH = 0.0f, sumSq = 0.0f;
      const float* g = ev->rGates.data();
      for (int j = 0; j < kRandH; ++j) {
        const float gi = sigmoidFn(g[0 * kRandH + j]);
        const float gf = sigmoidFn(g[1 * kRandH + j]);
        const float gg = std::tanh(g[2 * kRandH + j]);
        const float go = sigmoidFn(g[3 * kRandH + j]);
        const float c = gf * live[kRandH + j] + gi * gg;
        const float h = go * std::tanh(c);
        live[j] = h;
        live[kRandH + j] = c;
        sumH += h;
        sumSq += h * h;
      }
      const float mean = sumH * (1.0f / float(kRandH));
      const float var = std::max(0.0f, sumSq * (1.0f / float(kRandH)) - mean * mean);
      const float inv = 1.0f / std::sqrt(var + 1.0e-5f);
      for (int j = 0; j < kRandH; ++j) {
        ev->rEmb[j] = ((live[j] - mean) * inv) * ev->rLnGain[j] + ev->rLnBias[j];
      }

      gemvRowMajorT(ev->rEmb.data(), ev->rW0T.data(), ev->rB0.data(), ev->rH0.data(), kRandH, 512, true);
      gemvRowMajorT(ev->rH0.data(), ev->rW1T.data(), ev->rB1.data(), ev->rH1.data(), 512, 512, true);
      float* act = ev->actions.data() + size_t(i) * 32u;
      gemvRowMajorT(ev->rH1.data(), ev->rW2T.data(), ev->rB2.data(), act, 512, kActDim, false);
      for (int j = kActDim; j < 32; ++j) act[j] = 0.0f;
    }
  } else {
    for (int i = 0; i < ev->N; ++i) {
      const float* raw = ev->obs.data() + size_t(i) * size_t(ev->obsStride);
      for (int k = 0; k < kUpOa; ++k) {
        ev->uX[k] = (raw[k] - ev->uMean[k]) / (ev->uStd[k] + kNormEps);
      }
      gemvRowMajorT(ev->uX.data(), ev->uWT[0].data(), ev->uB[0].data(), ev->uH0.data(), kUpOa, 512, true);
      gemvRowMajorT(ev->uH0.data(), ev->uWT[1].data(), ev->uB[1].data(), ev->uH1.data(), 512, 256, true);
      gemvRowMajorT(ev->uH1.data(), ev->uWT[2].data(), ev->uB[2].data(), ev->uH2.data(), 256, 128, true);
      float* act = ev->actions.data() + size_t(i) * 32u;
      gemvRowMajorT(ev->uH2.data(), ev->uWT[3].data(), ev->uB[3].data(), act, 128, kActDim, false);
      for (int j = kActDim; j < 32; ++j) act[j] = 0.0f;
    }
  }
}

static void runSubstep(DexCpuEval* ev) {
  runTask(ev, 2);
  launchPrepare(ev);
  launchStep(ev);
  if (ev->policyMode == 0) {
    for (int k = 0; k < 3; ++k) {
      std::memcpy(ev->impulses.data(), ev->impulsesNext.data(), ev->impulses.size() * sizeof(float));
      launchStep(ev);
    }
    runTask(ev, 8);
  }
  runTask(ev, 6);
  launchLinks(ev);
  if (ev->policyMode == 0) {
    runTask(ev, 10);
    launchLinks(ev);
    runTask(ev, 10);
    runTask(ev, 12);
    launchLinks(ev);
    runTask(ev, 11);
    launchLinks(ev);
    runTask(ev, 9);
  }
}

static void runTick(DexCpuEval* ev) {
  applyPick(ev);
  policyAct(ev);
  runTask(ev, 1);
  for (int s = 0; s < 2; ++s) runSubstep(ev);
  runTask(ev, 3);
  launchLinks(ev);
  runTask(ev, 4);
}

}  // namespace

extern "C" {

int dex_eval_num_robot_links(void) { return kDexNumRobotLinks; }

const char* dex_eval_robot_link_name(int index) {
  if (index < 0 || index >= kDexNumRobotLinks) return "";
  return kDexRobotLinkNames[index];
}

void* dex_eval_create(int /*device*/, int num_envs, int policy_mode, unsigned int seed, float jitter_mm, int /*bf16*/,
                      const char* data_dir, const char* ckpt_path) {
  namespace fs = std::filesystem;
  const int mode = (policy_mode == 1) ? 1 : 0;
  const int N = std::max(1, num_envs);
  const unsigned int useSeed = seed ? seed : (mode == 0 ? 583726u : 5417u);
  const std::string dir = (data_dir && data_dir[0]) ? std::string(data_dir) : std::string();

  std::string ckpt;
  if (ckpt_path && ckpt_path[0]) {
    ckpt = ckpt_path;
  } else if (!dir.empty()) {
    const std::string compact = dir + (mode == 0 ? "/dex_rand_policy.npz" : "/dex_upright_policy.npz");
    const std::string legacy =
        dir + (mode == 0 ? "/runs/peg-dat/adapt-guard/C/last.npz" : "/runs/full_peg/rank0/policy_010000.npz");
    std::error_code ec;
    ckpt = fs::is_regular_file(compact, ec) ? compact : legacy;
  }

  dex_io::NpzArchive archive;
  if (ckpt.empty() || !archive.load(ckpt)) {
    std::fprintf(stderr, "dex_cpu: failed to load policy %s\n", ckpt.c_str());
    return nullptr;
  }

  const std::string geoPath = dir.empty() ? "fmb_geometry.bin" : (dir + "/fmb_geometry.bin");
  const std::vector<float>* cachedModels = nullptr;
  const std::vector<float>* cachedGrid = nullptr;
  if (!getCachedGeometry(geoPath, mode, cachedModels, cachedGrid)) {
    std::fprintf(stderr, "dex_cpu: failed to load geometry %s\n", geoPath.c_str());
    return nullptr;
  }

  auto* ev = new DexCpuEval();
  ev->N = N;
  ev->policyMode = mode;
  ev->models = cachedModels;
  ev->grid = cachedGrid;

  float adr0 = 50.0f, adr1 = 0.0f, armPace = kDexRandArmPace;
  if (mode == 0) {
    dex_io::DexRandPolicyData pol;
    if (!pol.load(archive)) {
      std::fprintf(stderr, "dex_cpu: invalid Mode 0 policy archive %s\n", ckpt.c_str());
      delete ev;
      return nullptr;
    }
    adr0 = pol.adr0;
    adr1 = pol.adr1;
    armPace = pol.armPace;
    ev->rMean = std::move(pol.mean);
    ev->rStd = std::move(pol.stdv);
    transposeBf16ToF32(pol.lstmW, kRandK, 4 * kRandH, 4 * kRandH, ev->rLstmWT);
    ev->rLstmB.resize(4 * kRandH);
    for (int t = 0; t < 4 * kRandH; ++t) ev->rLstmB[t] = pol.lstmB[t] + pol.lstmB[4 * kRandH + t];
    ev->rLnGain.assign(pol.lstmB.data() + 8 * kRandH, pol.lstmB.data() + 9 * kRandH);
    ev->rLnBias.assign(pol.lstmB.data() + 9 * kRandH, pol.lstmB.data() + 10 * kRandH);
    transposeBf16ToF32(pol.w0, kRandH, 512, 512, ev->rW0T);
    ev->rB0 = std::move(pol.b0);
    transposeBf16ToF32(pol.w1, 512, 512, 512, ev->rW1T);
    ev->rB1 = std::move(pol.b1);
    transposeBf16ToF32(pol.w2, 512, 64, kActDim, ev->rW2T);
    ev->rB2.assign(pol.b2.data(), pol.b2.data() + kActDim);
    ev->rLive.assign(size_t(N) * size_t(2 * kRandH), 0.0f);
    ev->rZ.resize(kRandK, 0.0f);
    ev->rGates.resize(4 * kRandH, 0.0f);
    ev->rEmb.resize(kRandH, 0.0f);
    ev->rH0.resize(512, 0.0f);
    ev->rH1.resize(512, 0.0f);

    ev->stateDim = kDexRandStateDim;
    ev->controlDim = kDexRandControlDim;
    ev->contactsDim = kDexRandContactsDim;
    ev->impulsesDim = kDexRandImpulsesDim;
    ev->paramsDim = kDexRandParamsDim;
    ev->rowsDim = kDexRandRowsDim;
    ev->linksDim = kDexRandLinksDim;
    ev->obsStride = kDexRandObsStride;
    ev->extraDim = kDexRandExtraDim;
    ev->logsDim = kDexRandLogsDim;
    ev->adrDim = kDexRandAdrDim;
    ev->prepScratchDim = kDexRandPrepScratch;
    ev->stepScratchDim = kDexRandStepScratch;
  } else {
    dex_io::DexUprightPolicyData pol;
    if (!pol.load(archive)) {
      std::fprintf(stderr, "dex_cpu: invalid Mode 1 policy archive %s\n", ckpt.c_str());
      delete ev;
      return nullptr;
    }
    ev->uMean = std::move(pol.mean);
    ev->uStd = std::move(pol.stdv);
    static const int kIn[4] = {168, 512, 256, 128};
    static const int kOut[4] = {512, 256, 128, 64};
    static const int kKeep[4] = {512, 256, 128, kActDim};
    for (int l = 0; l < 4; ++l) {
      transposeF32(pol.w[l], kIn[l], kOut[l], kKeep[l], ev->uWT[l]);
      ev->uB[l].assign(pol.b[l].data(), pol.b[l].data() + kKeep[l]);
    }
    ev->uX.resize(kUpOa, 0.0f);
    ev->uH0.resize(512, 0.0f);
    ev->uH1.resize(256, 0.0f);
    ev->uH2.resize(128, 0.0f);

    ev->stateDim = kDexUpStateDim;
    ev->controlDim = kDexUpControlDim;
    ev->contactsDim = kDexUpContactsDim;
    ev->impulsesDim = kDexUpImpulsesDim;
    ev->paramsDim = kDexUpParamsDim;
    ev->rowsDim = kDexUpRowsDim;
    ev->linksDim = kDexUpLinksDim;
    ev->obsStride = kDexUpObsStride;
    ev->extraDim = kDexUpExtraDim;
    ev->logsDim = kDexUpLogsDim;
    ev->adrDim = kDexUpAdrDim;
    ev->prepScratchDim = kDexUpPrepScratch;
    ev->stepScratchDim = kDexUpStepScratch;
  }

  const size_t n = size_t(N);
  ev->state.assign(n * ev->stateDim, 0.0f);
  ev->nextState.assign(n * ev->stateDim, 0.0f);
  ev->control.assign(n * ev->controlDim, 0.0f);
  ev->contacts.assign(n * ev->contactsDim, 0.0f);
  ev->impulses.assign(n * ev->impulsesDim, 0.0f);
  ev->impulsesNext.assign(n * ev->impulsesDim, 0.0f);
  ev->params.assign(n * ev->paramsDim, 0.0f);
  ev->rows.assign(n * ev->rowsDim, 0.0f);
  ev->links.assign(n * ev->linksDim, 0.0f);
  ev->prepScratch.assign(n * std::max(1, ev->prepScratchDim), 0.0f);
  ev->stepScratch.assign(n * std::max(1, ev->stepScratchDim), 0.0f);
  ev->obs.assign(n * ev->obsStride, 0.0f);
  ev->reward.assign(n, 0.0f);
  ev->done.assign(n, 0u);
  ev->timeout.assign(n, 0u);
  ev->actions.assign(n * 32u, 0.0f);
  ev->extra.assign(n * ev->extraDim, 0.0f);
  ev->logs.assign(n * ev->logsDim, 0.0f);
  ev->adr.assign(size_t(ev->adrDim), 0.0f);

  fillSoaDefaults(N, ev->stateDim, (mode == 0) ? kDexRandDefaultState : kDexUpDefaultState, ev->state);
  fillSoaDefaults(N, ev->controlDim, (mode == 0) ? kDexRandDefaultControl : kDexUpDefaultControl, ev->control);
  fillSoaDefaults(N, ev->paramsDim, (mode == 0) ? kDexRandDefaultParams : kDexUpDefaultParams, ev->params);

  if (mode == 0) {
    ev->adr[0] = adr0;
    ev->adr[1] = adr1;
    ev->adr[2] = 0.0f;  // advance = False in eval
    ev->adr[3] = 1.0f;  // gravity = 1.0
    ev->adr[4] = 1.0f;  // slow = 1.0
    ev->adr[5] = 0.0f;  // guidance = 0.0
    ev->adr[6] = armPace;
    ev->adr[7] = 0.0f;
  }

  ev->taskArgs.arrays[0] = ev->state.data();
  ev->taskArgs.arrays[1] = ev->control.data();
  ev->taskArgs.arrays[2] = ev->contacts.data();
  ev->taskArgs.arrays[3] = ev->impulses.data();
  ev->taskArgs.arrays[4] = ev->params.data();
  ev->taskArgs.arrays[5] = ev->links.data();
  ev->taskArgs.arrays[6] = ev->obs.data();
  ev->taskArgs.arrays[7] = ev->reward.data();
  ev->taskArgs.arrays[8] = ev->done.data();
  ev->taskArgs.arrays[9] = ev->timeout.data();
  ev->taskArgs.arrays[10] = ev->actions.data();
  ev->taskArgs.arrays[11] = ev->extra.data();
  ev->taskArgs.arrays[12] = ev->logs.data();
  ev->taskArgs.arrays[13] = ev->adr.data();
  ev->taskArgs.arrays[14] = const_cast<float*>(ev->models->data());
  ev->taskArgs.arrays[15] = const_cast<float*>(ev->grid->data());
  ev->taskArgs.arrays[16] = ev->nextState.data();
  ev->taskArgs.arrays[17] = ev->impulsesNext.data();
  ev->taskArgs.N = N;
  ev->taskArgs.objects = 1;
  ev->taskArgs.seed = int(useSeed);
  ev->taskArgs.limit = (mode == 0) ? kDexRandLimit : kDexUpLimit;
  ev->taskArgs.jitter = (mode == 0) ? -1.0f : (std::max(0.0f, std::min(50.0f, jitter_mm)) / 1000.0f);
  ev->taskArgs.teacher = nullptr;
  ev->taskArgs.labels = nullptr;
  ev->taskArgs.textures = nullptr;

  runTask(ev, 0);
  launchLinks(ev);
  runTask(ev, 4);
  return ev;
}

int dex_eval_step(void* handle, int num_steps) {
  auto* ev = static_cast<DexCpuEval*>(handle);
  if (!ev || num_steps < 1) return 0;
  for (int s = 0; s < num_steps; ++s) {
    runTick(ev);
    ++ev->steps;
  }
  return 1;
}

int dex_eval_sync(void* handle) { return handle ? 1 : 0; }

int dex_eval_write_vbo(void*, int, const float*, const int*, int, int, uint64_t, uint64_t) { return 0; }

int dex_eval_read_transforms(void* handle, int render_n, const float* xy_offsets_2f, const int* part_link_idx,
                             int n_parts, float* out_pos3, float* out_orn4) {
  auto* ev = static_cast<DexCpuEval*>(handle);
  if (!ev || render_n < 1 || render_n > ev->N || !xy_offsets_2f || !part_link_idx || n_parts < 1 || !out_pos3 ||
      !out_orn4)
    return 0;
  const int N = ev->N;
  const float* links = ev->links.data();
  const float* extra = ev->extra.data();

  for (int w = 0; w < render_n; ++w) {
    const float ox = xy_offsets_2f[2 * w + 0];
    const float oy = xy_offsets_2f[2 * w + 1];

    for (int p = 0; p < n_parts; ++p) {
      const int l = part_link_idx[p];
      const size_t base = size_t(7 * l) * size_t(N) + size_t(w);
      const int slot = p * render_n + w;
      out_pos3[3 * slot + 0] = links[base + size_t(0) * N] + ox;
      out_pos3[3 * slot + 1] = links[base + size_t(1) * N] + oy;
      out_pos3[3 * slot + 2] = links[base + size_t(2) * N];
      out_orn4[4 * slot + 0] = links[base + size_t(3) * N];
      out_orn4[4 * slot + 1] = links[base + size_t(4) * N];
      out_orn4[4 * slot + 2] = links[base + size_t(5) * N];
      out_orn4[4 * slot + 3] = links[base + size_t(6) * N];
    }

    // Peg93 (link 52)
    {
      const size_t base = size_t(7 * 52) * size_t(N) + size_t(w);
      const int slot = n_parts * render_n + w;
      out_pos3[3 * slot + 0] = links[base + size_t(0) * N] + ox;
      out_pos3[3 * slot + 1] = links[base + size_t(1) * N] + oy;
      out_pos3[3 * slot + 2] = links[base + size_t(2) * N];
      out_orn4[4 * slot + 0] = links[base + size_t(3) * N];
      out_orn4[4 * slot + 1] = links[base + size_t(4) * N];
      out_orn4[4 * slot + 2] = links[base + size_t(5) * N];
      out_orn4[4 * slot + 3] = links[base + size_t(6) * N];
    }

    // Board571
    {
      const int slot = (n_parts + 1) * render_n + w;
      out_pos3[3 * slot + 0] = extra[size_t(76) * N + w] + ox;
      out_pos3[3 * slot + 1] = extra[size_t(77) * N + w] + oy;
      out_pos3[3 * slot + 2] = extra[size_t(78) * N + w];
      out_orn4[4 * slot + 0] = 0.0f;
      out_orn4[4 * slot + 1] = 0.0f;
      out_orn4[4 * slot + 2] = 1.0f;
      out_orn4[4 * slot + 3] = 0.0f;
    }

    // Worktop & riser
    const float tz = extra[size_t(2) * N + w];
    const float cx = extra[size_t(3) * N + w];
    const float cy = extra[size_t(4) * N + w];
    const float cyaw = extra[size_t(5) * N + w];
    const float syaw = extra[size_t(6) * N + w];
    const float halfYaw = 0.5f * std::atan2(syaw, cyaw);
    const float sz = std::sin(halfYaw), cz = std::cos(halfYaw);
    {
      const int slot = (n_parts + 2) * render_n + w;
      out_pos3[3 * slot + 0] = ox + cx;
      out_pos3[3 * slot + 1] = oy + cy;
      out_pos3[3 * slot + 2] = tz - 0.012f;
      out_orn4[4 * slot + 0] = 0.0f;
      out_orn4[4 * slot + 1] = 0.0f;
      out_orn4[4 * slot + 2] = sz;
      out_orn4[4 * slot + 3] = cz;
    }
    {
      const int slot = (n_parts + 3) * render_n + w;
      out_pos3[3 * slot + 0] = ox + cx;
      out_pos3[3 * slot + 1] = oy + cy;
      out_pos3[3 * slot + 2] = tz - 0.024f - 0.110f;
      out_orn4[4 * slot + 0] = 0.0f;
      out_orn4[4 * slot + 1] = 0.0f;
      out_orn4[4 * slot + 2] = sz;
      out_orn4[4 * slot + 3] = cz;
    }
  }
  return 1;
}

int dex_eval_read_pegs(void* handle, int render_n, const float* xy_offsets_2f, float* out_pos3) {
  auto* ev = static_cast<DexCpuEval*>(handle);
  if (!ev || render_n < 1 || render_n > ev->N || !xy_offsets_2f || !out_pos3) return 0;
  const int N = ev->N;
  const float* links = ev->links.data();
  for (int w = 0; w < render_n; ++w) {
    const size_t base = size_t(7 * 52) * size_t(N) + size_t(w);
    out_pos3[3 * w + 0] = links[base + size_t(0) * N] + xy_offsets_2f[2 * w + 0];
    out_pos3[3 * w + 1] = links[base + size_t(1) * N] + xy_offsets_2f[2 * w + 1];
    out_pos3[3 * w + 2] = links[base + size_t(2) * N];
  }
  return 1;
}

int dex_eval_set_pick(void* handle, int world_idx, const float* local_target_xyz, const float* grid_xy) {
  auto* ev = static_cast<DexCpuEval*>(handle);
  if (!ev || world_idx < 0 || world_idx >= ev->N || !local_target_xyz) return 0;
  ev->pick.world = world_idx;
  ev->pick.tx = local_target_xyz[0];
  ev->pick.ty = local_target_xyz[1];
  ev->pick.tz = local_target_xyz[2];
  ev->pick.ox = grid_xy ? grid_xy[0] : 0.0f;
  ev->pick.oy = grid_xy ? grid_xy[1] : 0.0f;
  ev->pick.dt = 1.0f / 60.0f;
  return 1;
}

int dex_eval_clear_pick(void* handle) {
  auto* ev = static_cast<DexCpuEval*>(handle);
  if (!ev) return 0;
  ev->pick.world = -1;
  ev->pick.anchor[3] = 0.0f;
  return 1;
}

int dex_eval_get_pick_anchor(void* handle, float* out_world_xyz) {
  auto* ev = static_cast<DexCpuEval*>(handle);
  if (!ev || !out_world_xyz || ev->pick.world < 0 || ev->pick.anchor[3] < 0.5f) return 0;
  out_world_xyz[0] = ev->pick.anchor[0];
  out_world_xyz[1] = ev->pick.anchor[1];
  out_world_xyz[2] = ev->pick.anchor[2];
  return 1;
}

int dex_eval_stats(void* handle, double* out8) {
  auto* ev = static_cast<DexCpuEval*>(handle);
  if (!ev || !out8) return 0;
  auto fracPos = [&](int row) -> double {
    if (row < 0 || row >= ev->logsDim) return 0.0;
    int cnt = 0;
    const float* r = ev->logs.data() + size_t(row) * size_t(ev->N);
    for (int i = 0; i < ev->N; ++i)
      if (r[i] > 0.0f) ++cnt;
    return double(cnt) / double(ev->N);
  };
  auto countPos = [&](int row) -> double {
    if (row < 0 || row >= ev->logsDim) return 0.0;
    int cnt = 0;
    const float* r = ev->logs.data() + size_t(row) * size_t(ev->N);
    for (int i = 0; i < ev->N; ++i)
      if (r[i] > 0.0f) ++cnt;
    return double(cnt);
  };
  out8[0] = fracPos(5);
  out8[1] = fracPos(6);
  out8[2] = fracPos(7);
  out8[3] = countPos(9);
  if (ev->policyMode == 0) {
    out8[4] = fracPos(17);
    out8[5] = fracPos(18);
    out8[6] = 0.0;
  } else {
    out8[4] = fracPos(14);
    out8[5] = fracPos(16);
    out8[6] = fracPos(19);
  }
  out8[7] = double(ev->steps);
  return 1;
}

void dex_eval_destroy(void* handle) { delete static_cast<DexCpuEval*>(handle); }

}  // extern "C"

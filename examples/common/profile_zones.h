// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

/*
Collects the B4_PROFILE zones both pipelines are already instrumented with.

Bullet3's B4_PROFILE(name) calls b4_EnterProfileZone/b4_LeaveProfileZone, which
dispatch through hooks the application installs with
b4_SetCustomEnterProfileZoneFunc / b4_SetCustomLeaveProfileZoneFunc (the built-in
implementations do nothing). So no changes to the pipelines are needed: install
a collector here and every zone in Metamorphysics *and* b4_OpenCL reports into
it, under the same names.

GPU work is asynchronous, so a CPU-side timer around a kernel launch would
measure the launch, not the kernel. The collector therefore takes a "drain"
callback - cudaStreamSynchronize for CUDA, clFinish for OpenCL - and calls it on
entering and leaving every zone, so the elapsed time of a zone is the time its
GPU work and completion waits took. That serialises the pipeline, so a profiled run is
slower than an unprofiled one; time the steps with profiling off and use the
profile only for the breakdown.

Instead of a drain, the collector can take GPU markers (GpuMarkers): every zone
boundary then marks the GPU timeline - a CUDA event on the stream the work goes
to, which becomes an event node of a CUDA graph being captured - and a zone's
time is the GPU time between its two marks, read once the GPU is past them.
Nothing waits, so the pipeline runs as it does unprofiled, captured steps
included.
*/
#ifndef B4_CUDA_EXAMPLE_PROFILE_ZONES_H
#define B4_CUDA_EXAMPLE_PROFILE_ZONES_H

#include <cmath>
#include <cstdio>
#include <cstring>

#include <algorithm>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "bullet4/common/logging.h"

namespace b4_cuda_example
{
typedef void (*DrainFunc)();
typedef int (*DeviceFunc)();  //	the calling thread's current device index

///	GPU timing: marks on the GPU timeline at the zone boundaries, instead of draining it there.
struct GpuMarkers
{
	///	A mark at the end of the work issued so far on the calling thread's stream; null if it failed.
	void* (*mark)();
	///	The GPU time from start to end: 1 when known, 0 while the GPU is not past both yet (wait: wait for it),
	///	-1 if it cannot be known.
	int (*elapsed)(void* start, void* end, double* seconds, bool wait);
	void (*release)(void* mark);
	///	The calling thread's stream is being captured (into a graph not launched yet: its marks are not
	///	recorded yet either).
	bool (*capturing)();
};

///	One zone in the call hierarchy: the same name under different parents is a different node.
struct ZoneNode
{
	std::string name;
	int parent = -1;
	std::vector<int> children;
	double inclusiveSeconds = 0.0;
	double selfSeconds = 0.0;
	long long calls = 0;
};

///	The zone hierarchy of one thread of execution: the thread that started profiling, or the worker threads that
///	drive one GPU (a scene split across GPUs steps one thread per GPU). Nodes[0] is a nameless root.
struct ZoneTree
{
	std::string label;
	int device = -1;
	std::mutex mutex;  //	several threads can drive one device
	std::vector<ZoneNode> nodes;
	ZoneTree() { nodes.resize(1); }
};

struct ZoneStats
{
	double inclusiveSeconds = 0.0;  //	including nested zones
	double selfSeconds = 0.0;       //	excluding nested zones
	long long calls = 0;
	bool hasChildren = false;
};

///	Installs itself as Bullet3's profile-zone handler for its lifetime.
class ProfileCollector
{
public:
	static ProfileCollector& get()
	{
		static ProfileCollector s_instance;
		return s_instance;
	}

	///	drain: called around every zone to finish the GPU work (null: host time only). device: reports the
	///	calling thread's current device, to tell the zones of the threads that drive different GPUs apart.
	///	markers: time the zones on the GPU instead (no drain then).
	void install(DrainFunc drain, DeviceFunc device = 0, const GpuMarkers* markers = 0)
	{
		clearAll();  //	(with the markers of the zones it drops)
		m_drain = markers ? 0 : drain;
		m_device = device;
		m_markers = markers;
		m_mainThread = std::this_thread::get_id();
		b4_SetCustomEnterProfileZoneFunc(&ProfileCollector::onEnter);
		b4_SetCustomLeaveProfileZoneFunc(&ProfileCollector::onLeave);
		m_installed = true;
	}

	void uninstall()
	{
		if (!m_installed)
			return;
		b4_SetCustomEnterProfileZoneFunc(nullptr);
		b4_SetCustomLeaveProfileZoneFunc(nullptr);
		m_installed = false;
	}

	bool installed() const { return m_installed; }
	///	The zones are timed on the GPU (install's markers).
	bool gpuTimed() const { return m_markers != 0; }

	///	The collected zones, for callers that want to format the numbers
	///	themselves rather than use dump(). With GPU timing, call flush() first.
	const std::map<std::string, ZoneStats>& zones() const { return m_zones; }

	///	With GPU timing: waits for the GPU to pass the zones' marks, and adds up their times.
	void flush()
	{
		for (const std::shared_ptr<Pending>& pending : pendingQueues())
			resolve(*pending, true);
	}

	///	A zone around the application's own code, timed and drained like
	///	Bullet's. name must outlive the collector (the zone table keys on it).
	void enterZone(const char* name)
	{
		if (m_installed)
			enter(name);
	}
	void leaveZone()
	{
		if (m_installed)
			leave();
	}

	void reset() { clearAll(); }

	///	The scene size of one simulation step of `world` (any pointer that identifies it), recorded by
	///	the stepping code while the collector is installed; dump() prints the averages. A manifold is a
	///	body pair's contact (up to 4 points); `rows` are the solver's contact constraint rows, which
	///	`rowRule` describes (e.g. "1 normal per point, 2 friction + 1 twist per manifold"). Pass -1
	///	for what is unknown. Several worlds (a scene split across GPUs) add up.
	void countStep(const void* world, long long bodies, long long joints, long long manifolds, long long points = -1,
				   long long rows = -1, const char* rowRule = "")
	{
		if (!m_installed)
			return;
		std::lock_guard<std::mutex> lock(m_sceneMutex);  //	the worlds of a split scene step on their own threads
		SceneCounts& s = m_scene[world];
		if (!s.steps)
			s.first = m_serial;
		s.last = m_serial++;
		s.steps++;
		s.values[0] += bodies;
		s.values[1] += joints;
		if (manifolds >= 0) s.values[2] += manifolds, s.known[2]++;
		if (points >= 0) s.values[3] += points, s.known[3]++;
		if (rows >= 0) s.values[4] += rows, s.known[4]++;
		if (rowRule && *rowRule) s.rowRule = rowRule;
	}

	///	@param label       printed as the table heading
	///	@param numSteps    used to report per-step cost
	///	@param wallSeconds total measured wall time, for the percentage column
	///	@param tables      also print the two flat, additive tables (--profile-tables) before the hierarchy
	void dump(const char* label, int numSteps, double wallSeconds, const char* unit = "step",
			  bool hierarchy = true, bool tables = false)
	{
        flush();
        std::printf("\n--- %s: profile over %d %ss (%.3f s wall) ---\n", label, numSteps, unit, wallSeconds);
        printScene(numSteps, unit);
#ifdef B4_CPU
        std::printf("CPU backend: every kernel runs as it is launched, so a zone's time is its kernels' own.\n");
#else
        if (m_drain)
            std::printf("Synchronized wall timings include CPU work and GPU waits.\n");
#endif
        if (m_markers)
            std::printf("GPU timings: a zone is the GPU time between its marks on the stream (CUDA events, nodes of\n"
                        "the captured step), idle gaps included; host-only zones show the GPU waiting for the host.\n");
		if (tables)
			printTables(numSteps, wallSeconds, unit);
		if (hierarchy)
			printHierarchy(numSteps, wallSeconds, unit);
	}

private:
	void printTables(int numSteps, double wallSeconds, const char* unit) const
	{
        const double scale = 1000.0 / std::max(1, numSteps);
        double accounted = 0.0;
        for (const auto& row : m_zones) accounted += row.second.selfSeconds;
        const double total = wallSeconds > 0.0 ? wallSeconds : accounted;
        auto printRow = [&](const std::string& name, double seconds) {
            std::printf("%-62s %11.3f %8.1f%%\n", name.c_str(), seconds * scale,
                        total > 0.0 ? 100.0 * seconds / total : 0.0);
        };
        const std::string timeColumn = std::string("ms/") + unit;
        auto header = [&]() {
            std::printf("%-62s %11s %9s\n", "stage", timeColumn.c_str(), "% of time");
            std::printf("%-62s %11s %9s\n", "--------------------------------------------------------------",
                        "-----------", "---------");
        };
        std::printf("\nEnd-to-end time: these rows add up to TOTAL.\n");
        header();
        std::vector<std::pair<std::string, ZoneStats>> roots(m_roots.begin(), m_roots.end());
        std::sort(roots.begin(), roots.end(), [](const std::pair<std::string, ZoneStats>& a, const std::pair<std::string, ZoneStats>& b) {
            return a.second.inclusiveSeconds > b.second.inclusiveSeconds;
        });
        for (const auto& row : roots) printRow(row.first, row.second.inclusiveSeconds);
        if (wallSeconds > 0.0) printRow("Uninstrumented", wallSeconds - accounted);
        printRow("TOTAL", total);

        std::printf("\nInside the profiled stages: an alternative, finer breakdown.\n");
        std::printf("Each interval appears once below; these rows add up to PROFILED TIME.\n");
        header();
        std::vector<std::pair<std::string, ZoneStats>> rows(m_zones.begin(), m_zones.end());
        std::sort(rows.begin(), rows.end(), [](const std::pair<std::string, ZoneStats>& a, const std::pair<std::string, ZoneStats>& b) {
            return a.second.selfSeconds > b.second.selfSeconds;
        });
        double small = 0.0;
        int omitted = 0;
        for (const auto& row : rows)
        {
            if (row.second.selfSeconds / std::max(1, numSteps) < 1e-6)
            {
                small += row.second.selfSeconds;
                ++omitted;
                continue;
            }
            const std::string name = row.second.hasChildren ? "Other work in " + row.first : row.first;
            printRow(name, row.second.selfSeconds);
        }
        if (omitted) printRow("Small zones (" + std::to_string(omitted) + ")", small);
        printRow("PROFILED TIME", accounted);
	}

	struct Frame
	{
		const char* name;
		std::chrono::steady_clock::time_point start;
		double childSeconds;
		bool hasChildren;
		ZoneTree* tree;
		int node;
		void* mark;  //	(GPU timing)
	};

	///	With GPU timing, the zones a thread left whose GPU time is not known yet, in the order they ended.
	struct Interval
	{
		ZoneTree* tree;
		int node;
		const char* name;
		const char* parentName;  //	(null for a root zone)
		bool main;
		void* start;
		void* end;
	};
	struct Pending
	{
		std::mutex mutex;
		std::deque<Interval> intervals;
	};

	///	A thread's open zones. Zones nest within a thread; threads are independent.
	struct ThreadStack
	{
		std::vector<Frame> frames;
		unsigned generation = 0;
		bool main = false;
		std::shared_ptr<Pending> pending;
	};

	static ThreadStack& threadStack()
	{
		static thread_local ThreadStack stack;
		return stack;
	}

	static void onEnter(const char* name) { get().enter(name); }
	static void onLeave() { get().leave(); }
	static void onEnterNoop(const char*) {}
	static void onLeaveNoop() {}

	void clearAll()
	{
		//	(the GPU may still be on its way to their marks)
		for (const std::shared_ptr<Pending>& pending : pendingQueues())
			discard(*pending);
		std::lock_guard<std::mutex> lock(m_treesMutex);
		m_zones.clear();
		m_roots.clear();
		m_scene.clear();
		m_serial = 0;
		m_mainTree.reset(new ZoneTree);
		m_mainTree->label = "main thread";
		m_deviceTrees.clear();
		++m_generation;  //	threads drop the zones they had open
	}

	///	The tree a new root zone of this thread belongs to.
	ZoneTree* treeFor(bool main)
	{
		if (main)
			return m_mainTree.get();
		const int device = m_device ? m_device() : -1;
		std::lock_guard<std::mutex> lock(m_treesMutex);
		std::unique_ptr<ZoneTree>& tree = m_deviceTrees[device];
		if (!tree)
		{
			tree.reset(new ZoneTree);
			tree->device = device;
			tree->label = device >= 0 ? "GPU " + std::to_string(device) : "worker thread";
		}
		return tree.get();
	}

	void enter(const char* name)
	{
		if (m_drain)
			m_drain();
		ThreadStack& ts = threadStack();
		if (ts.generation != m_generation)
		{
			ts.frames.clear();
			ts.generation = m_generation;
		}
		if (m_markers && !ts.pending)
		{
			ts.pending = std::make_shared<Pending>();
			std::lock_guard<std::mutex> lock(m_treesMutex);
			m_pending.push_back(ts.pending);
		}
		Frame f;
		f.name = name;
		f.childSeconds = 0.0;
		f.hasChildren = false;
		int parent = 0;
		if (ts.frames.empty())
		{
			ts.main = std::this_thread::get_id() == m_mainThread;
			f.tree = treeFor(ts.main);
		}
		else
		{
			f.tree = ts.frames.back().tree;
			parent = ts.frames.back().node;
		}
		{
			std::lock_guard<std::mutex> lock(f.tree->mutex);
			std::vector<ZoneNode>& nodes = f.tree->nodes;
			int found = -1;
			for (int child : nodes[parent].children)
				if (nodes[child].name == name)
				{
					found = child;
					break;
				}
			if (found < 0)
			{
				found = (int)nodes.size();
				nodes.emplace_back();
				nodes[found].name = name;
				nodes[found].parent = parent;
				nodes[parent].children.push_back(found);
			}
			f.node = found;
		}
		f.mark = m_markers ? m_markers->mark() : 0;
		f.start = std::chrono::steady_clock::now();
		ts.frames.push_back(f);
	}

	void leave()
	{
		ThreadStack& ts = threadStack();
		if (ts.generation != m_generation || ts.frames.empty())
			return;
		if (m_drain)
			m_drain();

		const Frame f = ts.frames.back();
		ts.frames.pop_back();
		if (m_markers)
		{
			leaveMarked(ts, f);
			return;
		}

		const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - f.start).count();
		const double self = elapsed - f.childSeconds;

		{
			std::lock_guard<std::mutex> lock(f.tree->mutex);
			ZoneNode& n = f.tree->nodes[f.node];
			n.inclusiveSeconds += elapsed;
			n.selfSeconds += self;
			n.calls++;
		}

		if (!ts.frames.empty())
		{
			ts.frames.back().childSeconds += elapsed;
			ts.frames.back().hasChildren = true;
		}

		//	The flat tables describe the thread that started profiling, which is the one whose wall time
		//	they are compared with.
		if (!ts.main)
			return;
		ZoneStats& z = m_zones[f.name];
		z.inclusiveSeconds += elapsed;
		z.selfSeconds += self;
		z.calls++;
		z.hasChildren = z.hasChildren || f.hasChildren;
		if (ts.frames.empty())
		{
			auto& root = m_roots[f.name];
			root.inclusiveSeconds += elapsed;
			++root.calls;
		}
	}

	///	leave() with GPU timing: counts the call now, and queues the zone for its time.
	void leaveMarked(ThreadStack& ts, const Frame& f)
	{
		Interval interval;
		interval.tree = f.tree;
		interval.node = f.node;
		interval.name = f.name;
		interval.parentName = ts.frames.empty() ? 0 : ts.frames.back().name;
		interval.main = ts.main;
		interval.start = f.mark;
		interval.end = m_markers->mark();
		{
			std::lock_guard<std::mutex> lock(f.tree->mutex);
			f.tree->nodes[f.node].calls++;
		}
		if (!ts.frames.empty())
			ts.frames.back().hasChildren = true;
		if (ts.main)
		{
			std::lock_guard<std::mutex> lock(m_zonesMutex);
			ZoneStats& z = m_zones[f.name];
			z.calls++;
			z.hasChildren = z.hasChildren || f.hasChildren;
			if (ts.frames.empty())
				++m_roots[f.name].calls;
		}
		{
			std::lock_guard<std::mutex> lock(ts.pending->mutex);
			ts.pending->intervals.push_back(interval);
		}
		//	Takes the times the GPU has got to so far, once the thread is out of its zones (and so out of any
		//	captured step, whose marks the GPU has not even been given before the step is launched).
		if (ts.frames.empty() && !m_markers->capturing())
			resolve(*ts.pending, false);
	}

	///	Adds up the times of the queue's zones that the GPU is past (wait: of all of them).
	void resolve(Pending& pending, bool wait)
	{
		std::lock_guard<std::mutex> lock(pending.mutex);
		while (!pending.intervals.empty())
		{
			const Interval& interval = pending.intervals.front();
			double seconds = 0.0;
			const int known = m_markers->elapsed(interval.start, interval.end, &seconds, wait);
			if (!known)
				break;  //	(nor is the GPU past the later ones)
			if (known > 0)
				addTime(interval, seconds);
			m_markers->release(interval.start);
			m_markers->release(interval.end);
			pending.intervals.pop_front();
		}
	}

	///	Waits for the GPU to pass the queue's marks, which it can then reuse, and drops them.
	void discard(Pending& pending)
	{
		std::lock_guard<std::mutex> lock(pending.mutex);
		for (const Interval& interval : pending.intervals)
		{
			double seconds;
			m_markers->elapsed(interval.start, interval.end, &seconds, true);
			m_markers->release(interval.start);
			m_markers->release(interval.end);
		}
		pending.intervals.clear();
	}

	///	A zone's GPU time: its own, and no longer its parent's own time.
	void addTime(const Interval& interval, double seconds)
	{
		{
			std::lock_guard<std::mutex> lock(interval.tree->mutex);
			std::vector<ZoneNode>& nodes = interval.tree->nodes;
			ZoneNode& n = nodes[interval.node];
			n.inclusiveSeconds += seconds;
			n.selfSeconds += seconds;
			if (n.parent > 0)
				nodes[n.parent].selfSeconds -= seconds;
		}
		if (!interval.main)
			return;
		std::lock_guard<std::mutex> lock(m_zonesMutex);
		ZoneStats& z = m_zones[interval.name];
		z.inclusiveSeconds += seconds;
		z.selfSeconds += seconds;
		if (interval.parentName)
			m_zones[interval.parentName].selfSeconds -= seconds;
		else
			m_roots[interval.name].inclusiveSeconds += seconds;
	}

	std::vector<std::shared_ptr<Pending>> pendingQueues()
	{
		std::lock_guard<std::mutex> lock(m_treesMutex);
		return m_pending;
	}

	///	One tree of everything: "All" is the slowest GPU's total (the GPUs run in parallel, so the step takes as
	///	long as the longest of them; with no GPU threads it is the wall time), then the main thread and each GPU
	///	as its children, each with its own total and the zones it ran nested beneath it. Rows give inclusive and
	///	self time and calls per `unit`; they end in the call count, not a percentage: only the flat tables
	///	(printTables) are additive.
	void printHierarchy(int numSteps, double wallSeconds, const char* unit) const
	{
		std::vector<const ZoneTree*> trees;
		if (m_mainTree && m_mainTree->nodes.size() > 1) trees.push_back(m_mainTree.get());
		for (const auto& entry : m_deviceTrees)
			if (entry.second->nodes.size() > 1) trees.push_back(entry.second.get());
		if (trees.empty())
			return;
		const double scale = 1000.0 / std::max(1, numSteps);
		const double perUnit = 1.0 / std::max(1, numSteps);
#ifdef B4_CPU
		std::printf("\nZone hierarchy: All is the total; each thread that stepped a world lists its own total and the zones it ran.\n");
#else
		std::printf("\nZone hierarchy: All is the slowest GPU's total; each GPU, and the main thread, lists its own total and "
					"the zones it ran.\n");
#endif
		if (trees.size() > 1)
			std::printf("The GPUs run in parallel, so the rows below All can add up to more than All.\n");
		std::printf("%-62s %11s %11s %9s\n", (std::string("zone (ms/") + unit + ")").c_str(), "inclusive", "self", "calls");
		std::printf("%-62s %11s %11s %9s\n", "--------------------------------------------------------------",
					"-----------", "-----------", "---------");
		double slowestGpu = 0.0, allBusy = 0.0;
		for (const ZoneTree* tree : trees)
		{
			double busy = 0.0;
			for (int child : tree->nodes[0].children) busy += tree->nodes[child].inclusiveSeconds;
			allBusy += busy;
			if (tree != m_mainTree.get())
				slowestGpu = std::max(slowestGpu, busy);
		}
		const double all = slowestGpu > 0.0 ? slowestGpu : (wallSeconds > 0.0 ? wallSeconds : allBusy);
		std::printf("%-62s %11.3f %11s %9s\n", "All", all * scale, "", "");
		for (const ZoneTree* tree : trees)
		{
			const std::vector<ZoneNode>& nodes = tree->nodes;
			double busy = 0.0;
			for (int child : nodes[0].children) busy += nodes[child].inclusiveSeconds;
			std::printf("%-62s %11.3f %11s %9s\n", ("  " + tree->label).c_str(), busy * scale, "", "");
			printNodes(nodes, 0, 2, scale, perUnit, unit);
		}
	}

	static void printNodes(const std::vector<ZoneNode>& nodes, int node, int depth, double scale, double perUnit,
						   const char* unit)
	{
		std::vector<int> children = nodes[node].children;
		std::sort(children.begin(), children.end(),
				  [&](int a, int b) { return nodes[a].inclusiveSeconds > nodes[b].inclusiveSeconds; });
		for (int child : children)
		{
			const ZoneNode& n = nodes[child];
			if (n.inclusiveSeconds * scale < 1e-3)
				continue;  //	under a microsecond per unit
			std::string name = std::string(2 * depth, ' ') + n.name;
			std::printf("%-62s %11.3f %11.3f %9.2f\n", name.c_str(), n.inclusiveSeconds * scale, n.selfSeconds * scale,
						n.calls * perUnit);
			printNodes(nodes, child, depth + 1, scale, perUnit, unit);
		}
	}

	struct SceneCounts
	{
		long long steps = 0, first = 0, last = 0;
		double values[5] = {};  //	bodies, joints, manifolds, points, rows (summed over steps)
		long long known[5] = {};  //	steps that reported manifolds, points, rows
		std::string rowRule;
	};

	///	Several worlds whose steps interleave are one scene (a split across GPUs): their sizes add up.
	///	Worlds stepped one after another (separate scenes in one run) are averaged by step count.
	void printScene(int numSteps, const char* unit) const
	{
		long long steps = 0;
		bool together = false;
		for (const auto& a : m_scene)
			for (const auto& b : m_scene)
				if (a.first < b.first && b.second.first <= a.second.last)
					together = true;
		double avg[5] = {}, total[5] = {};
		bool have[5] = {true, true, false, false, false};
		std::string rule;
		for (const auto& entry : m_scene)
		{
			const SceneCounts& s = entry.second;
			steps += s.steps;
			for (int k = 0; k < 5; ++k)
			{
				if (k >= 2 && !s.known[k]) continue;
				have[k] = true;
				//	(the contacts may be counted in some of the steps only)
				const double sum = k >= 2 ? s.values[k] * s.steps / s.known[k] : s.values[k];
				total[k] += sum;
				avg[k] += together ? sum / s.steps : sum;
			}
			if (!s.rowRule.empty()) rule = s.rowRule;
		}
		if (!steps)
			return;
		if (!together)
			for (double& v : avg) v /= steps;
		//	Whole numbers, with a decimal for the small averages that would otherwise round to 0 or 1.
		auto number = [](double v) {
			char text[32];
			std::snprintf(text, sizeof(text), v < 100.0 && v != std::floor(v) ? "%.1f" : "%.0f", v);
			return std::string(text);
		};
		std::printf("Scene, averaged over the profiled simulation steps: %s bodies, %s joints", number(avg[0]).c_str(),
					number(avg[1]).c_str());
		if (have[2]) std::printf(", %s contact manifolds", number(avg[2]).c_str());
		if (have[3]) std::printf(", %s contact points", number(avg[3]).c_str());
		if (have[4]) std::printf(", %s contact constraint rows%s%s%s", number(avg[4]).c_str(), rule.empty() ? "" : " (",
								 rule.c_str(), rule.empty() ? "" : ")");
		std::printf(" per step");
		if (m_scene.size() > 1)
			std::printf(" (%d worlds %s)", (int)m_scene.size(), together ? "together" : "one after another");
		const double stepsPerUnit = double(steps) / (together ? m_scene.size() : 1) / std::max(1, numSteps);
		if (std::strcmp(unit, "step") != 0 || std::abs(stepsPerUnit - 1.0) > 0.05)
		{
			std::printf("; %.2f simulation steps per %s", stepsPerUnit, unit);
			if (have[2]) std::printf(", %s contact manifolds", number(total[2] / std::max(1, numSteps)).c_str());
			if (have[3]) std::printf(", %s contact points", number(total[3] / std::max(1, numSteps)).c_str());
			std::printf(" per %s", unit);
		}
		std::printf("\n");
	}

	DrainFunc m_drain = 0;
	DeviceFunc m_device = 0;
	const GpuMarkers* m_markers = 0;
	std::vector<std::shared_ptr<Pending>> m_pending;  //	every thread's (GPU timing)
	std::mutex m_zonesMutex;  //	m_zones and m_roots, as GPU times come in
	bool m_installed = false;
	std::thread::id m_mainThread;
	unsigned m_generation = 1;
	mutable std::mutex m_treesMutex, m_sceneMutex;
	std::unique_ptr<ZoneTree> m_mainTree;
	std::map<int, std::unique_ptr<ZoneTree>> m_deviceTrees;
	std::map<std::string, ZoneStats> m_zones, m_roots;
	std::map<const void*, SceneCounts> m_scene;
	long long m_serial = 0;  //	numbers every counted step, to tell interleaved worlds from successive ones
};

}  // namespace b4_cuda_example

#endif  //B4_CUDA_EXAMPLE_PROFILE_ZONES_H

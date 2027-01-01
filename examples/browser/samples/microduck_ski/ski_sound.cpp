// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "ski_sound.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#ifdef near
#undef near
#endif
#ifdef far
#undef far
#endif
#elif defined(__APPLE__)
#include <AudioToolbox/AudioToolbox.h>
#elif defined(__linux__)
#include <dlfcn.h>
#endif

namespace b4
{
namespace ski
{
namespace
{
constexpr int kRate = 32000;
constexpr double kPi = 3.14159265358979323846;
constexpr double kSlowBpm = 112.0;
constexpr double kFastBpm = 172.0;
constexpr double kLongestWhistle = 0.56;
constexpr double kLongestTuba = 0.28;
constexpr double kLongestSlide = 0.80;

enum Kind : uint8_t
{
	kMarimba = 0,
	kWhistle,
	kPluck,
	kTuba,
	kSlide,
	kKick,
	kClap,
	kBells,
	kTick,
	kHey,
	kClick,
	kLock,
};

constexpr int kNoteSlide = -1;
constexpr int kNoteHey = -2;

struct TuneNote
{
	int at;
	int dur;
	int note;  // MIDI note, or kNoteSlide / kNoteHey
};

// 16 bars of 4 beats (exact match to metamorphysics.ai/js/music.js).
const std::vector<std::vector<TuneNote>>& tuneBars()
{
	static const std::vector<std::vector<TuneNote>> kBars = {
		{{0, 2, 76}, {3, 1, 79}, {4, 2, 76}, {7, 1, 72}, {8, 2, 74}, {10, 2, 76}, {12, 3, 67}},
		{{0, 2, 77}, {3, 1, 81}, {4, 2, 77}, {7, 1, 74}, {8, 2, 76}, {10, 2, 74}, {12, 3, 72}},
		{{0, 1, 72}, {2, 1, 72}, {4, 1, 76}, {6, 2, 81}, {9, 1, 79}, {10, 2, 76}, {13, 1, 74}, {14, 2, 72}},
		{{0, 3, 74}, {4, 1, 67}, {6, 1, 69}, {7, 1, 71}, {8, 7, kNoteSlide}},
		{{0, 2, 76}, {3, 1, 79}, {4, 2, 76}, {7, 1, 72}, {8, 2, 74}, {10, 2, 76}, {12, 3, 79}},
		{{0, 2, 81}, {3, 1, 84}, {4, 2, 81}, {7, 1, 77}, {8, 2, 79}, {10, 2, 77}, {12, 3, 74}},
		{{0, 1, 76}, {2, 1, 79}, {3, 1, 76}, {5, 1, 72}, {6, 2, 74}, {9, 1, 77}, {10, 2, 74}, {13, 1, 71}, {14, 2, 74}},
		{{0, 4, 72}, {6, 1, 67}, {7, 1, 67}, {8, 2, 72}, {12, 2, kNoteHey}},
		{{0, 3, 81}, {4, 3, 84}, {8, 1, 83}, {9, 1, 81}, {10, 2, 76}, {14, 1, 76}, {15, 1, 79}},
		{{0, 3, 77}, {4, 3, 81}, {8, 1, 79}, {9, 1, 77}, {10, 2, 72}, {14, 1, 72}, {15, 1, 74}},
		{{0, 3, 76}, {4, 3, 79}, {8, 1, 77}, {9, 1, 76}, {10, 2, 72}, {13, 1, 69}, {14, 2, 72}},
		{{0, 2, 74}, {3, 1, 76}, {4, 2, 74}, {7, 1, 71}, {8, 7, kNoteSlide}},
		{{0, 3, 81}, {4, 3, 84}, {8, 1, 86}, {9, 1, 84}, {10, 2, 81}, {14, 1, 81}, {15, 1, 83}},
		{{0, 3, 84}, {4, 3, 81}, {8, 1, 79}, {9, 1, 77}, {10, 2, 81}, {14, 1, 77}, {15, 1, 76}},
		{{0, 1, 74}, {1, 1, 76}, {2, 2, 77}, {4, 1, 76}, {5, 1, 77}, {6, 2, 79}, {8, 1, 77}, {9, 1, 79}, {10, 2, 81}, {12, 4, 83}},
		{{0, 2, 84}, {4, 2, 79}, {8, 2, 72}, {12, 2, kNoteHey}},
	};
	return kBars;
}

struct Chord
{
	int root;
	int notes[3];
};

constexpr Chord kChords[16] = {
	{60, {0, 4, 7}}, {65, {0, 4, 7}}, {57, {0, 3, 7}}, {67, {0, 4, 10}},
	{60, {0, 4, 7}}, {65, {0, 4, 7}}, {67, {0, 4, 10}}, {60, {0, 4, 7}},
	{57, {0, 3, 7}}, {65, {0, 4, 7}}, {60, {0, 4, 7}}, {67, {0, 4, 10}},
	{57, {0, 3, 7}}, {65, {0, 4, 7}}, {67, {0, 4, 10}}, {60, {0, 4, 7}},
};

constexpr int kBass[7][2] = {{0, 0}, {3, 0}, {6, 7}, {8, 0}, {10, 12}, {11, 7}, {14, 7}};

struct Band
{
	int64_t seed = 7;
	std::map<uint32_t, std::vector<float>> kept;

	double nextRand()
	{
		seed = (seed * 48271) % 2147483647;
		return double(seed) / 1073741823.5 - 1.0;
	}

	static double decay(double t, double length, double s)
	{
		return std::exp(-t / s) * std::min(1.0, t / 0.003) * std::min(1.0, std::max(0.0, length - t) / 0.004);
	}

	struct Partial
	{
		double k, a, q;
	};

	static double evalTone(double f, const Partial* ps, int np, double s, double t)
	{
		double y = 0.0;
		for (int i = 0; i < np; ++i)
		{
			if (f * ps[i].k < 0.45 * kRate)
				y += ps[i].a * std::sin(2.0 * kPi * f * ps[i].k * t) * std::exp(-t * ps[i].q / s);
		}
		return y;
	}

	struct BandNoise
	{
		Band* owner = nullptr;
		double a = 0, b = 0, c = 0, e = 0;
		double kl = 0, kh = 0;
		BandNoise(Band* o, double low, double high) : owner(o)
		{
			kl = 1.0 - std::exp(-2.0 * kPi * low / kRate);
			kh = 1.0 - std::exp(-2.0 * kPi * std::min(high, 0.45 * kRate) / kRate);
		}
		double sample()
		{
			const double x = owner->nextRand();
			a += kh * (x - a);
			b += kl * (a - b);
			const double y = a - b;
			c += kh * (y - c);
			e += kl * (c - e);
			return 1.6 * (c - e);
		}
	};

	static double wood(double t)
	{
		return 0.7 * std::sin(2.0 * kPi * 2350.0 * t) * std::exp(-t / 0.004) +
			   0.6 * std::sin(2.0 * kPi * 1180.0 * t) * std::exp(-t / 0.007) +
			   0.5 * std::sin(2.0 * kPi * 420.0 * t) * std::exp(-t / 0.010);
	}

	std::vector<float> synth(Kind kind, double f)
	{
		auto makeBuf = [](double seconds, auto&& fn) {
			const int n = std::max(1, int(std::floor(kRate * seconds)));
			std::vector<float> out(static_cast<size_t>(n));
			for (int i = 0; i < n; ++i) out[size_t(i)] = float(fn(double(i) / kRate, double(i) / double(n)));
			return out;
		};
		switch (kind)
		{
			case kMarimba:
			{
				static constexpr Partial ps[] = {{1.0, 1.0, 1.0}, {4.0, 0.30, 4.0}, {9.2, 0.10, 12.0}};
				return makeBuf(0.45, [&](double t, double) { return evalTone(f, ps, 3, 0.16, t) * decay(t, 0.45, 0.6); });
			}
			case kWhistle:
			{
				const double len = 0.9 * kLongestWhistle + 0.05;
				return makeBuf(len, [&](double t, double) {
					const double p = 2.0 * kPi * f * t + 0.2 * std::sin(2.0 * kPi * 5.5 * t) * std::min(1.0, t / 0.15);
					return (std::sin(p) + 0.12 * std::sin(2.0 * p)) * std::min(1.0, t / 0.02) * std::min(1.0, (len - t) / 0.04);
				});
			}
			case kPluck:
			{
				static constexpr Partial ps[] = {{1.0, 1.0, 1.0}, {2.0, 0.5, 1.6}, {3.0, 0.33, 2.2}, {4.0, 0.2, 3.0}, {5.0, 0.12, 4.0}};
				return makeBuf(0.22, [&](double t, double) { return evalTone(f, ps, 5, 0.07, t) * decay(t, 0.22, 0.3); });
			}
			case kTuba:
			{
				static constexpr Partial ps[] = {{1.0, 1.0, 1.0}, {2.0, 0.55, 1.5}, {3.0, 0.30, 2.0}, {4.0, 0.12, 3.0}};
				const double len = 0.8 * kLongestTuba + 0.06;
				return makeBuf(len, [&](double t, double) { return evalTone(f, ps, 4, 0.35, t) * decay(t, len, 0.5); });
			}
			case kSlide:
			{
				double p = 0.0;
				return makeBuf(kLongestSlide, [&](double t, double u) {
					const double semi = (u < 0.18) ? (5.0 * std::sin(kPi * 0.5 * u / 0.18))
												   : (5.0 - 24.0 * std::pow((u - 0.18) / 0.82, 1.3));
					const double g = 3.0 * f * std::pow(2.0, semi / 12.0);
					p += 2.0 * kPi * g * (1.0 + 0.012 * std::sin(2.0 * kPi * 7.0 * t)) / kRate;
					return (std::sin(p) + 0.25 * std::sin(2.0 * p) + 0.12 * std::sin(3.0 * p)) *
						   std::min(1.0, u / 0.04) * std::min(1.0, (1.0 - u) / 0.15);
				});
			}
			case kKick:
				return makeBuf(0.16, [](double t, double) {
					return std::sin(2.0 * kPi * (48.0 * t + 5.2 * (1.0 - std::exp(-t / 0.028)))) * decay(t, 0.16, 0.06);
				});
			case kClap:
			{
				BandNoise nz(this, 900.0, 6000.0);
				return makeBuf(0.14, [&](double t, double) {
					return nz.sample() * (std::exp(-t / 0.035) + 0.6 * std::exp(-std::fabs(t - 0.012) / 0.003)) *
						   std::min(1.0, (0.14 - t) / 0.01);
				});
			}
			case kBells:
			{
				BandNoise nz(this, 6000.0, 14000.0);
				return makeBuf(0.10, [&](double t, double) {
					const double s = (std::sin(2.0 * kPi * 5230.0 * t) + std::sin(2.0 * kPi * 6470.0 * t) +
									  std::sin(2.0 * kPi * 7810.0 * t)) / 6.0;
					return (0.5 * nz.sample() + s) * decay(t, 0.10, 0.035);
				});
			}
			case kTick:
			{
				static constexpr Partial ps[] = {{1.0, 1.0, 1.0}, {2.7, 0.5, 2.0}};
				return makeBuf(0.05, [](double t, double) { return evalTone(1900.0, ps, 2, 0.012, t); });
			}
			case kHey:
			{
				static constexpr Partial ps[] = {{1.0, 1.0, 1.0}, {2.0, 0.6, 1.0}, {3.0, 0.4, 1.5}, {4.0, 0.2, 2.0}};
				static constexpr double mults[4] = {2.0, 2.52, 3.0, 4.0};
				return makeBuf(0.22, [&](double t, double) {
					double sum = 0.0;
					for (double m : mults) sum += evalTone(m * f, ps, 4, 0.12, t);
					return (sum / 3.0) * decay(t, 0.22, 0.2);
				});
			}
			case kClick:
			{
				BandNoise nz(this, 2500.0, 12000.0);
				return makeBuf(0.045, [&](double t, double) {
					return 0.55 * (wood(t) + 0.6 * nz.sample() * std::exp(-t / 0.0012)) * std::min(1.0, (0.045 - t) / 0.005);
				});
			}
			case kLock:
			{
				BandNoise nz(this, 2500.0, 12000.0);
				return makeBuf(0.10, [&](double t, double) {
					double v = 0.8 * (0.7 * wood(t) + 0.4 * nz.sample() * std::exp(-t / 0.0012));
					if (t >= 0.030)
						v += 1.0 * (0.7 * wood(t - 0.030) + 0.4 * nz.sample() * std::exp(-(t - 0.030) / 0.0012));
					return 0.55 * v * std::min(1.0, (0.10 - t) / 0.01);
				});
			}
		}
		return {};
	}

	const std::vector<float>& get(Kind kind, int midi)
	{
		const uint32_t key = (uint32_t(kind) << 16) | uint32_t(midi & 0xFFFF);
		auto it = kept.find(key);
		if (it != kept.end()) return it->second;
		const double freq = 440.0 * std::pow(2.0, double(midi - 69) / 12.0);
		return kept.emplace(key, synth(kind, freq)).first->second;
	}

	void warmUp()
	{
		const auto& bars = tuneBars();
		for (int up : {0, 2})
		{
			for (const auto& bar : bars)
			{
				for (const auto& n : bar)
				{
					if (n.note == kNoteSlide) get(kSlide, 60 + up);
					else if (n.note == kNoteHey) get(kHey, 60 + up);
					else
					{
						get(kMarimba, n.note + up);
						get(kWhistle, n.note + up);
						get(kMarimba, n.note + up + 12);
					}
				}
			}
			for (const auto& ch : kChords)
			{
				for (int k : ch.notes)
				{
					get(kPluck, ch.root + k + up);
					get(kPluck, ch.root + 12 + k + up);
					get(kPluck, ch.root + 24 + k + up);
				}
				for (const auto& b : kBass) get(kTuba, ch.root - 24 + (b[1] % 12) + up);
			}
		}
		for (Kind k : {kBells, kKick, kClap, kTick, kClick, kLock}) get(k, 0);
	}
};

struct Voice
{
	const std::vector<float>* buf = nullptr;
	int64_t startSample = 0;
	double pos = 0.0;
	double rate = 1.0;
	float gainL = 0.f;
	float gainR = 0.f;
	int64_t stopSamples = 0;   // 0 = play full buffer
	int64_t fadeStart = 0;     // relative to startSample
	bool toOut = false;        // true = bypass tune gain & snow lowpass (UI clicks)
};

// Simple stereo 2nd-order lowpass biquad (RBJ cookbook, Q = 0.3) matching Web Audio BiquadFilterNode.
struct Lowpass2
{
	double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
	double x1[2] = {}, x2[2] = {}, y1[2] = {}, y2[2] = {};

	void setCutoff(double freqHz)
	{
		const double f = std::clamp(freqHz, 80.0, 0.45 * kRate);
		const double w0 = 2.0 * kPi * f / kRate;
		const double cw = std::cos(w0);
		const double sw = std::sin(w0);
		const double alpha = sw / (2.0 * 0.3);
		const double invA0 = 1.0 / (1.0 + alpha);
		b0 = ((1.0 - cw) * 0.5) * invA0;
		b1 = (1.0 - cw) * invA0;
		b2 = b0;
		a1 = (-2.0 * cw) * invA0;
		a2 = (1.0 - alpha) * invA0;
	}

	inline float process(int ch, float in)
	{
		const double x0 = double(in);
		const double y0 = b0 * x0 + b1 * x1[ch] + b2 * x2[ch] - a1 * y1[ch] - a2 * y2[ch];
		x2[ch] = x1[ch];
		x1[ch] = x0;
		y2[ch] = y1[ch];
		y1[ch] = y0;
		return float(y0);
	}
};

// Lightweight stereo feed-forward dynamics compressor matching Web Audio DynamicsCompressorNode (-10 dB, 6:1).
struct Compressor
{
	double env = 0.0;
	const double thresh = std::pow(10.0, -10.0 / 20.0);  // ~0.3162
	const double att = 1.0 - std::exp(-1.0 / (0.003 * kRate));
	const double rel = 1.0 - std::exp(-1.0 / (0.120 * kRate));

	inline void process(float& l, float& r)
	{
		const double peak = std::max(std::fabs(double(l)), std::fabs(double(r)));
		env += (peak > env ? att : rel) * (peak - env);
		if (env > thresh)
		{
			const double over = env / thresh;
			const double gain = std::pow(over, (1.0 / 6.0) - 1.0);
			l = float(l * gain);
			r = float(r * gain);
		}
	}
};

// Core mixer + sequencer shared across all OS audio backends.
struct Engine
{
	Band band;
	std::vector<Voice> voices;
	Lowpass2 snowFilter;
	Compressor comp;

	std::mutex mu;
	double hillProgress = 0.0;
	bool down = false;
	double left = 99.0;
	bool over = false;
	bool play = false;
	std::atomic<bool> on{true};
	std::vector<int> pendingClicks;  // 0=click, 1=lock, 2=done

	int64_t sampleTime = 0;
	int64_t nextBeatSample = 0;
	uint32_t beat = 0;
	double tuneGain = 0.0;
	double snowCutoff = 14400.0;

	Engine()
	{
		band.warmUp();
		snowFilter.setCutoff(14400.0);
		voices.reserve(128);
	}

	void addVoice(Kind kind, int midi, int64_t startSample, float loud, float pan, bool toOut, double longSec = 0.0,
				  double rate = 1.0)
	{
		const auto& buf = band.get(kind, midi);
		if (buf.empty()) return;
		Voice v;
		v.buf = &buf;
		v.startSample = startSample;
		v.pos = 0.0;
		v.rate = std::max(0.1, rate);
		const float p = std::clamp(pan, -1.0f, 1.0f);
		// Equal-power stereo pan matching Web Audio StereoPannerNode
		const float ang = (p + 1.0f) * float(kPi * 0.25);
		v.gainL = loud * std::cos(ang);
		v.gainR = loud * std::sin(ang);
		v.toOut = toOut;
		if (longSec > 0.0)
		{
			v.stopSamples = int64_t(std::llround((longSec + 0.02) * kRate));
			v.fadeStart = std::max<int64_t>(0, int64_t(std::llround((longSec - 0.03) * kRate)));
		}
		voices.push_back(v);
	}

	int64_t scheduleBeat(int64_t at0, double farNow, bool downNow, double leftNow, bool overNow)
	{
		const double beatSec = 60.0 / (kSlowBpm + (kFastBpm - kSlowBpm) * farNow);
		const double six = beatSec * 0.25;
		const int bar = int((beat >> 2) & 15u);
		const int b = int(beat & 3u);
		const int up = (farNow > 0.75) ? 2 : 0;
		++beat;

		const int64_t beatSamples = std::max<int64_t>(1, int64_t(std::llround(beatSec * kRate)));
		if (overNow) return beatSamples;

		auto playNote = [&](Kind kind, int at, int midi, int dur, float loud, float pan = 0.f) {
			const double s = double(dur) * six;
			const double longSec = (kind == kWhistle) ? (0.9 * s + 0.05) : (kind == kTuba ? (0.8 * s + 0.06) : 0.0);
			const double offsetSec = double(at - 4 * b) * six + ((at & 1) ? 0.14 * six : 0.0);
			const int64_t when = std::max(sampleTime, at0 + int64_t(std::llround(offsetSec * kRate)));
			const double rate = (kind == kSlide && s > 1e-4) ? (kLongestSlide / s) : 1.0;
			addVoice(kind, midi, when, loud, pan, false, longSec, rate);
		};
		auto here = [&](int at) { return at >= 4 * b && at < 4 * b + 4; };

		const Chord& ch = kChords[bar];
		if (!downNow)
		{
			for (const TuneNote& n : tuneBars()[size_t(bar)])
			{
				if (!here(n.at)) continue;
				if (n.note == kNoteSlide)
				{
					playNote(kSlide, n.at, 60 + up, n.dur, 0.20f);
					continue;
				}
				if (n.note == kNoteHey)
				{
					playNote(kHey, n.at, 60 + up, n.dur, 0.16f);
					continue;
				}
				playNote(kMarimba, n.at, n.note + up, n.dur, 0.34f, -0.15f);
				if (farNow > 0.12) playNote(kWhistle, n.at, n.note + up, n.dur, float(0.05 + 0.07 * farNow), 0.15f);
				if (farNow > 0.55) playNote(kMarimba, n.at, n.note + up + 12, n.dur, 0.10f, 0.35f);
			}
			for (int at : {2, 6, 10, 14})
			{
				if (!here(at)) continue;
				for (int k : ch.notes) playNote(kPluck, at, ch.root + k + up, 2, 0.10f, 0.30f);
			}
			if (farNow > 0.35)
			{
				for (int at = 4 * b; at < 4 * b + 4; ++at)
				{
					const int deg = ch.notes[(at * 2 + bar) % 3] + ((at % 4 == 3) ? 12 : 0);
					playNote(kPluck, at, ch.root + 12 + deg + up, 1, float(0.045 + 0.04 * farNow), -0.40f);
				}
			}
		}
		for (const auto& bs : kBass)
		{
			if (here(bs[0])) playNote(kTuba, bs[0], ch.root - 24 + (bs[1] % 12) + up, 2, 0.30f);
		}
		if (!downNow)
		{
			for (int at : {4 * b, 4 * b + 2})
				playNote(kBells, at, 0, 1, (at % 4 == 0) ? 0.10f : 0.06f, 0.20f);
			if (farNow > 0.05 && (b % 2 == 0)) playNote(kKick, 4 * b, 0, 1, 0.45f);
			if (farNow > 0.18 && (b % 2 == 1)) playNote(kClap, 4 * b, 0, 1, 0.20f);
			if (farNow > 0.60)
			{
				playNote(kKick, 4 * b, 0, 1, 0.25f);
				playNote(kBells, 4 * b + 1, 0, 1, 0.05f);
				playNote(kBells, 4 * b + 3, 0, 1, 0.05f);
			}
		}
		if (leftNow < 6.0)
		{
			const int step = (leftNow > 3.0) ? 2 : 1;
			for (int at = 4 * b; at < 4 * b + 4; at += step) playNote(kTick, at, 0, 1, 0.30f);
		}
		return beatSamples;
	}

	void render(int16_t* stereoOut, int frames)
	{
		double farNow = 0.0, leftNow = 99.0;
		bool downNow = false, overNow = false, playNow = false;
		std::vector<int> clicks;
		{
			std::lock_guard<std::mutex> lk(mu);
			farNow = hillProgress;
			downNow = down;
			leftNow = left;
			overNow = over;
			playNow = play;
			clicks.swap(pendingClicks);
		}
		const bool enabled = on.load();
		if (enabled)
		{
			for (int c : clicks)
			{
				if (c == 2)
				{
					static constexpr int fanfare[4] = {72, 76, 79, 84};
					for (int k = 0; k < 4; ++k)
						addVoice(kMarimba, fanfare[k], sampleTime + int64_t(std::llround(0.07 * k * kRate)), 0.40f, 0.f, true);
				}
				else
				{
					addVoice(c == 1 ? kLock : kClick, 0, sampleTime, 1.0f, 0.f, true);
				}
			}
		}

		if (nextBeatSample < sampleTime - kRate / 2) nextBeatSample = sampleTime + kRate / 20;
		const int64_t horizon = sampleTime + frames + kRate / 6;
		while (nextBeatSample < horizon) nextBeatSample += scheduleBeat(nextBeatSample, farNow, downNow, leftNow, overNow);

		const double targetTuneGain = (playNow && enabled) ? 0.62 : 0.0;
		const double targetCutoff = downNow ? 420.0 : 14400.0;
		const double gainAlpha = 1.0 - std::exp(-1.0 / (0.08 * kRate));
		const double cutAlpha = 1.0 - std::exp(-double(frames) / (0.05 * kRate));
		snowCutoff += cutAlpha * (targetCutoff - snowCutoff);
		snowFilter.setCutoff(snowCutoff);

		std::vector<float> tuneL(size_t(frames), 0.f), tuneR(size_t(frames), 0.f);
		std::vector<float> sfxL(size_t(frames), 0.f), sfxR(size_t(frames), 0.f);

		const int64_t blockEnd = sampleTime + frames;
		size_t writeIdx = 0;
		for (size_t vi = 0; vi < voices.size(); ++vi)
		{
			Voice& v = voices[vi];
			if (v.startSample >= blockEnd)
			{
				voices[writeIdx++] = v;
				continue;
			}
			const auto& buf = *v.buf;
			const int bufLen = int(buf.size());
			const int startOff = int(std::max<int64_t>(0, v.startSample - sampleTime));
			bool alive = true;
			for (int i = startOff; i < frames; ++i)
			{
				const int64_t age = (sampleTime + i) - v.startSample;
				if (v.stopSamples > 0 && age >= v.stopSamples)
				{
					alive = false;
					break;
				}
				const int p0 = int(v.pos);
				if (p0 >= bufLen)
				{
					alive = false;
					break;
				}
				float s = buf[size_t(p0)];
				if (v.rate != 1.0 && p0 + 1 < bufLen)
				{
					const float frac = float(v.pos - double(p0));
					s += (buf[size_t(p0 + 1)] - s) * frac;
				}
				v.pos += v.rate;

				float env = 1.0f;
				if (v.stopSamples > 0 && age >= v.fadeStart)
				{
					const double fadeLen = std::max(1.0, double(v.stopSamples - v.fadeStart) - 0.02 * kRate);
					env = float(std::clamp(1.0 - double(age - v.fadeStart) / fadeLen, 0.0, 1.0));
				}
				const float sl = s * v.gainL * env;
				const float sr = s * v.gainR * env;
				if (v.toOut)
				{
					sfxL[size_t(i)] += sl;
					sfxR[size_t(i)] += sr;
				}
				else
				{
					tuneL[size_t(i)] += sl;
					tuneR[size_t(i)] += sr;
				}
			}
			if (alive && int(v.pos) < bufLen) voices[writeIdx++] = v;
		}
		voices.resize(writeIdx);

		for (int i = 0; i < frames; ++i)
		{
			tuneGain += gainAlpha * (targetTuneGain - tuneGain);
			float tl = snowFilter.process(0, tuneL[size_t(i)] * float(tuneGain));
			float tr = snowFilter.process(1, tuneR[size_t(i)] * float(tuneGain));
			comp.process(tl, tr);
			const float outL = std::tanh((tl + sfxL[size_t(i)]) * 0.8f);
			const float outR = std::tanh((tr + sfxR[size_t(i)]) * 0.8f);
			stereoOut[i * 2 + 0] = int16_t(std::clamp(int(std::lrintf(outL * 32767.f)), -32768, 32767));
			stereoOut[i * 2 + 1] = int16_t(std::clamp(int(std::lrintf(outR * 32767.f)), -32768, 32767));
		}
		sampleTime += frames;
	}
};

#if defined(__linux__)
// Runtime dlopen wrapper for PulseAudio/PipeWire (libpulse-simple) with ALSA fallback.
struct LinuxAudio
{
	struct pa_sample_spec
	{
		int format;
		uint32_t rate;
		uint8_t channels;
	};
	struct pa_buffer_attr
	{
		uint32_t maxlength;
		uint32_t tlength;
		uint32_t prebuf;
		uint32_t minreq;
		uint32_t fragsize;
	};
	void* paLib = nullptr;
	void* pa = nullptr;
	int (*paWrite)(void*, const void*, size_t, int*) = nullptr;
	void (*paFree)(void*) = nullptr;

	void* alsaLib = nullptr;
	void* pcm = nullptr;
	long (*alsaWrite)(void*, const void*, unsigned long) = nullptr;
	int (*alsaRecover)(void*, int, int) = nullptr;
	int (*alsaClose)(void*) = nullptr;

	bool open()
	{
		// 1. Try PulseAudio / PipeWire (pa_simple)
		paLib = dlopen("libpulse-simple.so.0", RTLD_LAZY);
		if (paLib)
		{
			using PaNewFn = void* (*)(const char*, const char*, int, const char*, const char*, const pa_sample_spec*,
									  const void*, const pa_buffer_attr*, int*);
			auto paNew = reinterpret_cast<PaNewFn>(dlsym(paLib, "pa_simple_new"));
			paWrite = reinterpret_cast<int (*)(void*, const void*, size_t, int*)>(dlsym(paLib, "pa_simple_write"));
			paFree = reinterpret_cast<void (*)(void*)>(dlsym(paLib, "pa_simple_free"));
			if (paNew && paWrite && paFree)
			{
				pa_sample_spec ss{3 /* PA_SAMPLE_S16LE */, uint32_t(kRate), 2};
				pa_buffer_attr ba{uint32_t(-1), uint32_t(kRate * 4 / 15), uint32_t(-1), uint32_t(-1), uint32_t(-1)};
				int err = 0;
				pa = paNew(nullptr, "Bullet 4 Microduck Ski", 1 /* PA_STREAM_PLAYBACK */, nullptr, "Whoops, Snow!",
						   &ss, nullptr, &ba, &err);
				if (pa) return true;
			}
			dlclose(paLib);
			paLib = nullptr;
		}
		// 2. Fallback to ALSA (libasound)
		alsaLib = dlopen("libasound.so.2", RTLD_LAZY);
		if (alsaLib)
		{
			auto pcmOpen = reinterpret_cast<int (*)(void**, const char*, int, int)>(dlsym(alsaLib, "snd_pcm_open"));
			auto pcmSet = reinterpret_cast<int (*)(void*, int, int, unsigned int, unsigned int, int, unsigned int)>(
				dlsym(alsaLib, "snd_pcm_set_params"));
			alsaWrite = reinterpret_cast<long (*)(void*, const void*, unsigned long)>(dlsym(alsaLib, "snd_pcm_writei"));
			alsaRecover = reinterpret_cast<int (*)(void*, int, int)>(dlsym(alsaLib, "snd_pcm_recover"));
			alsaClose = reinterpret_cast<int (*)(void*)>(dlsym(alsaLib, "snd_pcm_close"));
			if (pcmOpen && pcmSet && alsaWrite && alsaRecover && alsaClose)
			{
				// SND_PCM_STREAM_PLAYBACK=0, SND_PCM_FORMAT_S16_LE=2, SND_PCM_ACCESS_RW_INTERLEAVED=3
				if (pcmOpen(&pcm, "default", 0, 0) == 0 &&
					pcmSet(pcm, 2, 3, 2, uint32_t(kRate), 1, 60000) == 0)
					return true;
				if (pcm)
				{
					alsaClose(pcm);
					pcm = nullptr;
				}
			}
			dlclose(alsaLib);
			alsaLib = nullptr;
		}
		return false;
	}

	bool write(const int16_t* samples, int frames)
	{
		if (pa)
		{
			int err = 0;
			return paWrite(pa, samples, size_t(frames) * 2 * sizeof(int16_t), &err) >= 0;
		}
		if (pcm)
		{
			long r = alsaWrite(pcm, samples, static_cast<unsigned long>(frames));
			if (r < 0) r = alsaRecover(pcm, int(r), 1);
			return r >= 0;
		}
		return false;
	}

	void close()
	{
		if (pa && paFree) paFree(pa);
		pa = nullptr;
		if (paLib) dlclose(paLib);
		paLib = nullptr;
		if (pcm && alsaClose) alsaClose(pcm);
		pcm = nullptr;
		if (alsaLib) dlclose(alsaLib);
		alsaLib = nullptr;
	}
};
#endif

}  // namespace

struct Sound::Impl
{
	static constexpr int kChunkFrames = 512;
	Engine engine;
	std::atomic<bool> stop{false};

#if defined(_WIN32)
	std::thread thread;
	void start()
	{
		thread = std::thread([this]() {
			WAVEFORMATEX wf{};
			wf.wFormatTag = WAVE_FORMAT_PCM;
			wf.nChannels = 2;
			wf.nSamplesPerSec = kRate;
			wf.wBitsPerSample = 16;
			wf.nBlockAlign = 4;
			wf.nAvgBytesPerSec = kRate * 4;
			HWAVEOUT hwo = nullptr;
			if (waveOutOpen(&hwo, WAVE_MAPPER, &wf, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR) return;
			static constexpr int kBufs = 3;
			std::vector<int16_t> pcm[kBufs];
			WAVEHDR hdr[kBufs]{};
			for (int i = 0; i < kBufs; ++i)
			{
				pcm[i].resize(size_t(kChunkFrames) * 2, 0);
				hdr[i].lpData = reinterpret_cast<LPSTR>(pcm[i].data());
				hdr[i].dwBufferLength = DWORD(pcm[i].size() * sizeof(int16_t));
				waveOutPrepareHeader(hwo, &hdr[i], sizeof(WAVEHDR));
				engine.render(pcm[i].data(), kChunkFrames);
				waveOutWrite(hwo, &hdr[i], sizeof(WAVEHDR));
			}
			while (!stop.load())
			{
				bool any = false;
				for (int i = 0; i < kBufs; ++i)
				{
					if (hdr[i].dwFlags & WHDR_DONE)
					{
						engine.render(pcm[i].data(), kChunkFrames);
						waveOutWrite(hwo, &hdr[i], sizeof(WAVEHDR));
						any = true;
					}
				}
				if (!any) Sleep(5);
			}
			waveOutReset(hwo);
			for (int i = 0; i < kBufs; ++i) waveOutUnprepareHeader(hwo, &hdr[i], sizeof(WAVEHDR));
			waveOutClose(hwo);
		});
	}
	void shutdown()
	{
		stop.store(true);
		if (thread.joinable()) thread.join();
	}
#elif defined(__APPLE__)
	AudioQueueRef queue = nullptr;
	AudioQueueBufferRef bufs[3] = {};
	static void aqCallback(void* ud, AudioQueueRef q, AudioQueueBufferRef buf)
	{
		auto* self = static_cast<Impl*>(ud);
		if (self->stop.load()) return;
		self->engine.render(reinterpret_cast<int16_t*>(buf->mAudioData), kChunkFrames);
		buf->mAudioDataByteSize = kChunkFrames * 2 * sizeof(int16_t);
		AudioQueueEnqueueBuffer(q, buf, 0, nullptr);
	}
	void start()
	{
		AudioStreamBasicDescription fmt{};
		fmt.mSampleRate = kRate;
		fmt.mFormatID = kAudioFormatLinearPCM;
		fmt.mFormatFlags = kLinearPCMFormatFlagIsSignedInteger | kLinearPCMFormatFlagIsPacked;
		fmt.mBitsPerChannel = 16;
		fmt.mChannelsPerFrame = 2;
		fmt.mBytesPerFrame = 4;
		fmt.mFramesPerPacket = 1;
		fmt.mBytesPerPacket = 4;
		if (AudioQueueNewOutput(&fmt, aqCallback, this, nullptr, nullptr, 0, &queue) != noErr || !queue)
		{
			queue = nullptr;
			return;
		}
		for (int i = 0; i < 3; ++i)
		{
			if (AudioQueueAllocateBuffer(queue, kChunkFrames * 4, &bufs[i]) == noErr && bufs[i])
				aqCallback(this, queue, bufs[i]);
		}
		AudioQueueStart(queue, nullptr);
	}
	void shutdown()
	{
		stop.store(true);
		if (queue)
		{
			AudioQueueStop(queue, true);
			AudioQueueDispose(queue, true);
			queue = nullptr;
		}
	}
#elif defined(__linux__)
	std::thread thread;
	void start()
	{
		thread = std::thread([this]() {
			LinuxAudio audio;
			if (!audio.open()) return;
			std::vector<int16_t> pcm(size_t(kChunkFrames) * 2, 0);
			while (!stop.load())
			{
				engine.render(pcm.data(), kChunkFrames);
				if (!audio.write(pcm.data(), kChunkFrames)) break;
			}
			audio.close();
		});
	}
	void shutdown()
	{
		stop.store(true);
		if (thread.joinable()) thread.join();
	}
#else
	void start() {}
	void shutdown() {}
#endif
};

Sound::Sound(bool enableOutput) : m_impl(std::make_unique<Impl>())
{
	if (enableOutput) m_impl->start();
}

Sound::~Sound()
{
	if (m_impl) m_impl->shutdown();
}

bool Sound::on() const { return m_impl && m_impl->engine.on.load(); }

void Sound::setOn(bool enabled)
{
	if (m_impl) m_impl->engine.on.store(enabled);
}

void Sound::tell(double hillProgress, bool down, double left, bool over, bool play)
{
	if (!m_impl) return;
	std::lock_guard<std::mutex> lk(m_impl->engine.mu);
	m_impl->engine.hillProgress = std::clamp(hillProgress, 0.0, 1.0);
	m_impl->engine.down = down;
	m_impl->engine.left = left;
	m_impl->engine.over = over;
	m_impl->engine.play = play;
}

void Sound::click(const char* what)
{
	if (!m_impl || !what) return;
	int code = 0;
	if (std::strcmp(what, "done") == 0) code = 2;
	else if (std::strcmp(what, "lock") == 0) code = 1;
	std::lock_guard<std::mutex> lk(m_impl->engine.mu);
	m_impl->engine.pendingClicks.push_back(code);
}

}  // namespace ski
}  // namespace b4

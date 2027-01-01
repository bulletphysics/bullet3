// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// "Whoops, Snow!" procedural soundtrack and UI click synth for Microduck downhill ski.
// Faithful C++ port of metamorphysics.ai/js/music.js with zero external audio dependencies
// (PulseAudio/PipeWire or ALSA via dlopen on Linux, AudioQueue on macOS, waveOut on Windows).
#pragma once

#include <memory>

namespace b4
{
namespace ski
{
class Sound
{
public:
	explicit Sound(bool enableOutput);
	~Sound();

	Sound(const Sound&) = delete;
	Sound& operator=(const Sound&) = delete;

	bool on() const;
	void setOn(bool enabled);

	// Called every frame while Microduck downhill ski is active:
	//   hillProgress: fraction down the hill [0, 1] (scales tempo 112 -> 172 BPM, layers instruments, key-shifts > 0.75)
	//   down: true while the duck lies in the snow (muffles the soundtrack through a 420 Hz lowpass)
	//   left: seconds remaining on the clock (adds countdown ticks below 6 s)
	//   over: true once the run has ended
	//   play: true when the tune should be audible (subject to on())
	void tell(double hillProgress, bool down, double left, bool over, bool play);

	// UI sound effects: "click" (spinner letter), "lock" (letter chosen), "done" (initials/finish fanfare).
	void click(const char* what);

private:
	struct Impl;
	std::unique_ptr<Impl> m_impl;
};

}  // namespace ski
}  // namespace b4

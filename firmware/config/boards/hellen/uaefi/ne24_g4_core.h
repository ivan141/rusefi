/*
 * ne24_g4_core.h
 *
 * Phase sync for the Toyota "24 + 4" distributor (AE86 4A-GE EU and similar):
 *   Ne: 24 teeth per distributor turn, one falling edge per 30 deg crank
 *   G:   4 teeth per distributor turn, one pulse per 180 deg crank (shared G-)
 *
 * Toyota rule: "the first Ne pulse after a G pulse is 10 deg BTDC".
 * rusEFI counts Ne teeth 0..23. This class decides when a G pulse may move that
 * counter, so that the Ne tooth right before G has number 5 modulo 6 and the first
 * Ne tooth after G has number 0 modulo 6.
 *
 * Pure decision logic, no rusEFI dependencies. The simulator in sim/ compiles this very
 * file as C#, so keep it to the common subset: no pointers, arrays, templates or macros.
 */
#pragma once

struct Ne24G4Sync {
	static constexpr int TEETH_PER_G = 6;
	static constexpr int TEETH_PER_CYCLE = 24;
	// Number (modulo 6) of the Ne tooth right before G
	static constexpr int TOOTH_BEFORE_G = 5;
	// Accepted G position after the last Ne tooth. Measured: 10.0 to 10.6 deg
	static constexpr float WINDOW_FROM = 4.0f;
	static constexpr float WINDOW_TO = 20.0f;
	// Return value: do nothing with this G pulse
	static constexpr int IGNORE_G = -1;

	// Bit n is set when there was a G pulse n teeth before the most recent one
	uint32_t history = 0;
	bool haveLast = false;
	int lastCount = 0;

	// Last G pulse that agreed with the phase in use
	bool haveGood = false;
	int goodCount = 0;
	uint32_t goodUs = 0;
	// Time between the last two good, consecutive G pulses. 0: not known
	uint32_t goodIntervalUs = 0;

	void reset() {
		history = 0;
		haveLast = false;
		haveGood = false;
		goodIntervalUs = 0;
	}

	/**
	 * Call on every G pulse while the Ne wheel is synchronized.
	 * @param count rusEFI tooth counter (synchronization counter), not negative
	 * @param nowUs time of this G pulse, may wrap
	 * @param degAfterTooth crank degrees since the last Ne tooth, 0 to 30
	 * @param phaseKnown true when the phase was already set
	 * @return IGNORE_G, or the number of teeth (0..23) to add to the counter
	 */
	int onG(int count, uint32_t nowUs, float degAfterTooth, bool phaseKnown) {
		// Keep this check strict, also for a G that is right on time: without it a false G
		// just across a tooth edge can move the phase (found with the simulator)
		if (degAfterTooth < WINDOW_FROM || degAfterTooth > WINDOW_TO) {
			return IGNORE_G;
		}

		int delta = count - lastCount;
		if (haveLast && delta == 0) {
			// second pulse within the same tooth
			return IGNORE_G;
		}
		if (!haveLast || delta < 0 || delta > 31) {
			history = 0;
		} else {
			history = history << delta;
		}
		// Was there also a G exactly 6 teeth ago? (bit 6)
		bool regular = (history & 64) != 0;
		history = history | 1;
		haveLast = true;
		lastCount = count;

		if (!phaseKnown) {
			haveGood = false;
		}

		// Teeth to add so that this tooth becomes number 5 modulo 6: -2..3
		int steps = TOOTH_BEFORE_G - count % TEETH_PER_G;
		if (steps > 3) {
			steps -= TEETH_PER_G;
		}

		int sinceGood = count - goodCount;

		if (!phaseKnown) {
			// Starting: two G pulses with exactly 6 Ne teeth between them, so that
			// a single noise pulse from the starter cannot set the phase
			if (!regular) {
				return IGNORE_G;
			}
		} else if (steps != 0) {
			// Counter and G disagree: a lost or extra Ne tooth, or a false G pulse.
			// One tooth off while the time between G pulses is normal: the Ne tooth
			// count is wrong, correct at once
			bool lostOrExtraTooth = haveGood && (steps == 1 || steps == -1)
				&& isRegularInterval(nowUs - goodUs, goodIntervalUs);
			// Otherwise only when the new position repeats and the old one is gone
			bool moved = regular && (!haveGood || sinceGood > TEETH_PER_G);
			if (!lostOrExtraTooth && !moved) {
				return IGNORE_G;
			}
		}

		int add = steps < 0 ? steps + TEETH_PER_CYCLE : steps;
		bool consecutive = haveGood && sinceGood >= TEETH_PER_G - 1 && sinceGood <= TEETH_PER_G + 1;
		goodIntervalUs = consecutive ? nowUs - goodUs : 0;
		goodUs = nowUs;
		goodCount = count + add;
		lastCount = goodCount;
		haveGood = true;
		return add;
	}

	// One or two (when one G was skipped) G intervals since the last good G. The margin is
	// 1/16 interval = 11 deg: one Ne tooth is 30 deg, so a false G does not fit
	static bool isRegularInterval(uint32_t elapsed, uint32_t interval) {
		uint32_t margin = interval / 16;
		return interval != 0
			&& ((elapsed > interval - margin && elapsed < interval + margin)
				|| (elapsed > 2 * interval - margin && elapsed < 2 * interval + margin));
	}
};

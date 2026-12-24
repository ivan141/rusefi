/*
 * ne24_g4_board.cpp
 *
 * Couples Ne24G4Sync to rusEFI through the board overrides
 * (firmware/hw_layer/board_overrides.h, rusEFI master of 2026-12-24).
 *
 * Use: call setupNe24G4Overrides() at the end of setup_custom_board_overrides() in the
 * uaEFI board_configuration.cpp, and add this file to the board sources.
 *
 * TunerStudio: trigger 12crank/24cam on Ne, cam input on G1, trigger angle offset +10,
 * Single Coil, Simultaneous injection, faster engine spin-up on.
 */
#include "pch.h"
#include "board_overrides.h"
#include "ne24_g4_core.h"

// The bootloader shares the board sources but has no trigger code
#ifndef EFI_BOOTLOADER

// Shown as "INVALID" in TunerStudio, so the config override below selects it
static constexpr vvt_mode_e NE24_G4_MODE = VVT_CUSTOM_25;

static Ne24G4Sync ne24g4;
static efitick_t ne24g4SyncTime = 0;

static bool ne24g4IsSpecialVvtDecoder(vvt_mode_e mode) {
	// No tooth pattern in G: every G pulse goes to ne24g4AdjustPhase()
	return mode == NE24_G4_MODE;
}

static trigger_type_e ne24g4GetTriggerType(vvt_mode_e) {
	// Same placeholder shape that rusEFI uses for its other modes without a pattern
	return trigger_type_e::TT_HALF_MOON;
}

static angle_t ne24g4AdjustPhase(TriggerCentral* tc, vvt_mode_e mode) {
	if (mode != NE24_G4_MODE) {
		return 0;
	}

	auto& crank = tc->triggerState;

	// The Ne wheel lost sync since the previous G: the tooth counter restarted
	if (crank.mostRecentSyncTime != ne24g4SyncTime) {
		ne24g4SyncTime = crank.mostRecentSyncTime;
		ne24g4.reset();
	}

	// Ne teeth are at multiples of 30 degrees from the sync point
	float degAfterTooth = fmodf(crank.vvtCurrentPosition + tdcPosition(), 30.0f);
	if (degAfterTooth < 0) {
		degAfterTooth += 30.0f;
	}

	int count = crank.getSynchronizationCounter();
	uint32_t nowUs = static_cast<uint32_t>(NT2US(getTimeNowNt()));

	int add = ne24g4.onG(count, nowUs, degAfterTooth, crank.hasSynchronizedPhase());
	if (add == Ne24G4Sync::IGNORE_G) {
		return 0;
	}

	// The divider must be 24: rusEFI moves 720 / divider degrees per step
	constexpr int divider = Ne24G4Sync::TEETH_PER_CYCLE;
	return tc->syncEnginePhaseAndReport(divider, (count + add) % divider);
}

static std::optional<setup_custom_board_overrides_type> previousConfigOverrides;

static void ne24g4ConfigOverrides() {
	call_board_override(previousConfigOverrides);
	// Only when the matching Ne trigger is selected, other setups stay untouched
	if (engineConfiguration->trigger.type == trigger_type_e::TT_12_TOOTH_CRANK) {
		engineConfiguration->vvtMode[0] = NE24_G4_MODE;
		// No spark or fuel before G has set the phase, also with a single coil
		engineConfiguration->isPhaseSyncRequiredForIgnition = true;
	}
}

void setupNe24G4Overrides() {
	custom_board_isSpecialVvtDecoder = ne24g4IsSpecialVvtDecoder;
	custom_board_getCustomVvtTriggerType = ne24g4GetTriggerType;
	custom_board_adjustCustomVvt = ne24g4AdjustPhase;

	previousConfigOverrides = custom_board_ConfigOverrides;
	custom_board_ConfigOverrides = ne24g4ConfigOverrides;
}

#endif // EFI_BOOTLOADER

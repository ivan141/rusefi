/*
 * test_ne24_g4.cpp
 *
 * rusEFI unit tests for the Ne 24 + G 4 distributor (ne24_g4_board.cpp).
 * Style follows unit_tests/tests/trigger/test_toyota_3_tooth_cam.cpp.
 */
#include "pch.h"
#include "board_overrides.h"
// the unit tests do not build the uaEFI board sources
#include "../../../firmware/config/boards/hellen/uaefi/ne24_g4_board.cpp"

namespace {

// One Ne tooth takes 10 ms at 500 rpm: rise on the falling Ne zero crossing
constexpr float NE_LOW_MS = 5;
constexpr float NE_HIGH_MS = 5;
// G comes 10.3 deg after the tooth
constexpr float G_MS = 3.433f;

class Ne24G4 : public ::testing::Test {
protected:
	void SetUp() override {
		setupNe24G4Overrides();
	}

	void TearDown() override {
		// do not leak the overrides into other tests
		custom_board_isSpecialVvtDecoder.reset();
		custom_board_getCustomVvtTriggerType.reset();
		custom_board_adjustCustomVvt.reset();
		custom_board_ConfigOverrides.reset();
	}

	static void configure(EngineTestHelper& eth) {
		engineConfiguration->isFasterEngineSpinUpEnabled = true;
		engineConfiguration->vvtMode[0] = VVT_CUSTOM_25;
		engineConfiguration->isPhaseSyncRequiredForIgnition = true;
		eth.setTriggerType(trigger_type_e::TT_12_TOOTH_CRANK);
	}

	// Fires physical tooth number m_tooth, then G when it belongs after this tooth
	void tooth(EngineTestHelper& eth, bool dropNe = false, bool falseG = false) {
		if (dropNe) {
			eth.moveTimeForwardUs(static_cast<int>(MS2US(NE_LOW_MS - m_usedMs + NE_HIGH_MS)));
		} else {
			eth.fireFall(NE_LOW_MS - m_usedMs);
			eth.fireRise(NE_HIGH_MS);
		}
		m_usedMs = 0;
		bool realG = m_tooth % 6 == 5;
		if (realG || falseG) {
			eth.moveTimeForwardUs(static_cast<int>(MS2US(G_MS)));
			hwHandleVvtCamSignal(true, getTimeNowNt(), 0);
			// the next Ne edge comes this much sooner after G
			m_usedMs = G_MS;
		}
		m_tooth++;
	}

	// The four G teeth are alike, so the phase repeats every 6 Ne teeth
	int phaseError() const {
		int count = getTriggerCentral()->triggerState.getSynchronizationCounter();
		return (((count - (m_tooth - 1)) % 6) + 6) % 6;
	}

	void restart() {
		m_tooth = 0;
		m_usedMs = 0;
	}

	int m_tooth = 0;
	float m_usedMs = 0;
};

} // namespace

TEST_F(Ne24G4, SyncsOnSecondG) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configure(eth);

	int gSeen = 0;
	while (!getTriggerCentral()->triggerState.hasSynchronizedPhase() && m_tooth < 48) {
		tooth(eth);
		gSeen += m_tooth % 6 == 0;
	}

	EXPECT_TRUE(getTriggerCentral()->triggerState.hasSynchronizedPhase());
	EXPECT_GE(gSeen, 2);
	EXPECT_EQ(0, phaseError());
}

TEST_F(Ne24G4, StaysInPhase) {
	EngineTestHelper eth(engine_type_e::TEST_ENGINE);
	configure(eth);

	for (int i = 0; i < 48; i++) {
		tooth(eth);
	}
	int resyncs = getTriggerCentral()->triggerState.phaseResyncCounter;
	for (int i = 0; i < 240; i++) {
		tooth(eth);
		ASSERT_EQ(0, phaseError()) << "tooth " << m_tooth;
	}
	EXPECT_EQ(resyncs, getTriggerCentral()->triggerState.phaseResyncCounter);
}

TEST_F(Ne24G4, LostToothIsCorrectedByNextG) {
	for (int lost = 0; lost < 6; lost++) {
		restart();
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		configure(eth);
		for (int i = 0; i < 72 + lost; i++) {
			tooth(eth);
		}
		tooth(eth, /*dropNe*/ true);
		for (int i = 0; i < 6; i++) {
			tooth(eth);
		}
		EXPECT_EQ(0, phaseError()) << "lost tooth " << lost;
	}
}

TEST_F(Ne24G4, FalseGDoesNotMovePhase) {
	for (int at = 0; at < 5; at++) {
		restart();
		EngineTestHelper eth(engine_type_e::TEST_ENGINE);
		configure(eth);
		for (int i = 0; i < 72 + at; i++) {
			tooth(eth);
		}
		tooth(eth, false, /*falseG*/ true);
		for (int i = 0; i < 24; i++) {
			ASSERT_EQ(0, phaseError()) << "false G after tooth " << at;
			tooth(eth);
		}
	}
}

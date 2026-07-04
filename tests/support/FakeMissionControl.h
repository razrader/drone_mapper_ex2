#pragma once

#include <drone_mapper/IMissionControl.h>

namespace drone_mapper::test_support {

// Trivial scripted IMissionControl double for SimulationRun component tests:
// returns a fixed MissionRunResult without actually stepping any drone, so
// SimulationRun's own scoring/result-assembly logic can be tested in
// isolation from MissionControl's loop behavior (covered separately by
// MissionControlTest.cpp).
class FakeMissionControl final : public IMissionControl {
public:
    explicit FakeMissionControl(types::MissionRunResult result);

    [[nodiscard]] types::MissionRunResult runMission() override;

private:
    types::MissionRunResult result_;
};

} // namespace drone_mapper::test_support

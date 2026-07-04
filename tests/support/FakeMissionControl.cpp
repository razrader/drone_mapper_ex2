#include <tests/support/FakeMissionControl.h>

#include <utility>

namespace drone_mapper::test_support {

FakeMissionControl::FakeMissionControl(types::MissionRunResult result) : result_(std::move(result)) {}

types::MissionRunResult FakeMissionControl::runMission() {
    return result_;
}

} // namespace drone_mapper::test_support

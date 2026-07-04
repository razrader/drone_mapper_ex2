#pragma once

#include <drone_mapper/IDroneControl.h>

#include <cstddef>
#include <vector>

namespace drone_mapper::test_support {

// Scripted IDroneControl double for MissionControl component tests: replays
// a fixed sequence of DroneStepResult on each step() call, holding on the
// last entry if step() is called more times than scripted (so a test that
// under-counts max_steps fails loudly via callCount() rather than reading
// out of bounds).
class FakeDroneControl final : public IDroneControl {
public:
    explicit FakeDroneControl(std::vector<types::DroneStepResult> scripted_results);

    [[nodiscard]] types::DroneStepResult step() override;
    [[nodiscard]] types::DroneState state() const override;

    [[nodiscard]] std::size_t callCount() const;

private:
    std::vector<types::DroneStepResult> scripted_results_;
    std::size_t call_count_ = 0;
};

} // namespace drone_mapper::test_support

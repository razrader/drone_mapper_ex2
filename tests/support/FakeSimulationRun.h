#pragma once

#include <drone_mapper/ISimulationRun.h>
#include <drone_mapper/ISimulationRunFactory.h>

#include <optional>
#include <string>
#include <vector>

namespace drone_mapper::test_support {

// Trivial ISimulationRun returning a pre-baked SimulationResult.
class FakeSimulationRun final : public ISimulationRun {
public:
    explicit FakeSimulationRun(types::SimulationResult result);

    [[nodiscard]] types::SimulationResult run() override;

private:
    types::SimulationResult result_;
};

// Scripted ISimulationRunFactory double for SimulationManager component
// tests: consumes one ScriptedOutcome per create() call, in order, either
// returning a FakeSimulationRun wrapping the scripted result or throwing
// (to exercise SimulationManager's per-scenario error-continuation path).
// Every create() call's arguments are recorded so tests can assert the
// composition's cartesian-product expansion happened as expected.
class FakeSimulationRunFactory final : public ISimulationRunFactory {
public:
    struct ScriptedOutcome {
        std::optional<types::SimulationResult> result{}; // nullopt => throw
        std::string throw_message{"scripted failure"};
    };

    struct CreateCall {
        types::SimulationConfigData simulation;
        types::MissionConfigData mission;
        types::DroneConfigData drone;
        types::LidarConfigData lidar;
        std::filesystem::path output_path;
    };

    explicit FakeSimulationRunFactory(std::vector<ScriptedOutcome> outcomes);

    [[nodiscard]] std::unique_ptr<ISimulationRun>
    create(const types::SimulationConfigData& simulation,
           const types::MissionConfigData& mission,
           const types::DroneConfigData& drone,
           const types::LidarConfigData& lidar,
           const std::filesystem::path& output_path) override;

    [[nodiscard]] const std::vector<CreateCall>& calls() const;

private:
    std::vector<ScriptedOutcome> outcomes_;
    std::vector<CreateCall> calls_;
    std::size_t index_ = 0;
};

} // namespace drone_mapper::test_support

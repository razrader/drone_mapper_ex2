#include <tests/support/FakeSimulationRun.h>

#include <stdexcept>
#include <utility>

namespace drone_mapper::test_support {

FakeSimulationRun::FakeSimulationRun(types::SimulationResult result) : result_(std::move(result)) {}

types::SimulationResult FakeSimulationRun::run() {
    return result_;
}

FakeSimulationRunFactory::FakeSimulationRunFactory(std::vector<ScriptedOutcome> outcomes)
    : outcomes_(std::move(outcomes)) {
    if (outcomes_.empty()) {
        throw std::invalid_argument("FakeSimulationRunFactory requires at least one scripted outcome.");
    }
}

std::unique_ptr<ISimulationRun>
FakeSimulationRunFactory::create(const types::SimulationConfigData& simulation,
                                 const types::MissionConfigData& mission,
                                 const types::DroneConfigData& drone,
                                 const types::LidarConfigData& lidar,
                                 const std::filesystem::path& output_path) {
    calls_.push_back(CreateCall{simulation, mission, drone, lidar, output_path});

    if (index_ >= outcomes_.size()) {
        throw std::out_of_range("FakeSimulationRunFactory: more create() calls than scripted outcomes.");
    }
    const auto& outcome = outcomes_[index_++];

    if (!outcome.result.has_value()) {
        throw std::runtime_error(outcome.throw_message);
    }
    return std::make_unique<FakeSimulationRun>(*outcome.result);
}

const std::vector<FakeSimulationRunFactory::CreateCall>& FakeSimulationRunFactory::calls() const {
    return calls_;
}

} // namespace drone_mapper::test_support

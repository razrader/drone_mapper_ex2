#include <tests/support/FakeDroneControl.h>

#include <stdexcept>

namespace drone_mapper::test_support {

FakeDroneControl::FakeDroneControl(std::vector<types::DroneStepResult> scripted_results)
    : scripted_results_(std::move(scripted_results)) {
    if (scripted_results_.empty()) {
        throw std::invalid_argument("FakeDroneControl requires at least one scripted result.");
    }
}

types::DroneStepResult FakeDroneControl::step() {
    const auto index = call_count_ < scripted_results_.size() ? call_count_ : scripted_results_.size() - 1;
    ++call_count_;
    return scripted_results_[index];
}

types::DroneState FakeDroneControl::state() const {
    return types::DroneState{};
}

std::size_t FakeDroneControl::callCount() const {
    return call_count_;
}

} // namespace drone_mapper::test_support

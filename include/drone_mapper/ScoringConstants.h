#pragma once

namespace drone_mapper {

// Score bounds and the error sentinel, as fixed by the assignment spec's own
// score_report format (score_range: min 0, max 100; error_score: -1) -
// shared so every place that reports or computes a score agrees on the same
// literals instead of repeating them.
constexpr double kMinScore = 0.0;
constexpr double kMaxScore = 100.0;
// Per-run mission_score sentinel (types::SimulationResult, a double field).
constexpr double kErrorScore = -1.0;
// Report-level error_score sentinel (types::SimulationManagerReport::error_score,
// an int field - same value, different frozen field type).
constexpr int kErrorScoreInt = -1;

} // namespace drone_mapper

#include <drone_mapper/io/YamlReportWriter.h>
#include <drone_mapper/ScoringConstants.h>

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <fstream>
#include <stdexcept>

namespace drone_mapper::io {

// Extracts the numeric value from an mp-units quantity.
static double val(auto q) { return q.numerical_value_in(q.unit); }

// Converts ResolutionRequestStatus enum to its YAML string representation.
static std::string resolutionStatusToString(types::ResolutionRequestStatus s) {
    switch (s) {
        case types::ResolutionRequestStatus::Accepted: return "Accepted";
        case types::ResolutionRequestStatus::Ignored: return "Ignored";
        case types::ResolutionRequestStatus::IgnoredTooSmall: return "IgnoredTooSmall";
    }
    return "Unknown";
}

// Converts MissionRunStatus enum to its YAML string representation.
static std::string missionStatusToString(types::MissionRunStatus s) {
    switch (s) {
        case types::MissionRunStatus::Completed: return "Completed";
        case types::MissionRunStatus::MaxSteps: return "MaxSteps";
        case types::MissionRunStatus::Error: return "Error";
    }
    return "Unknown";
}

// Emits the summary section: total/scored/error counts and score statistics.
// Error runs (score < 0) are excluded from average/min/max.
static void emitSummary(YAML::Emitter& out, const types::SimulationManagerReport& report) {
    std::vector<double> scores;
    int error_count = 0;
    for (const auto& run : report.runs) {
        if (run.mission_score < kMinScore) {
            ++error_count;
        } else {
            scores.push_back(run.mission_score);
        }
    }

    out << YAML::Key << "summary" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "total_runs" << YAML::Value << static_cast<int>(report.runs.size());
    out << YAML::Key << "scored_runs" << YAML::Value << static_cast<int>(scores.size());
    out << YAML::Key << "error_runs" << YAML::Value << error_count;

    if (!scores.empty()) {
        double sum = 0;
        for (double s : scores) { sum += s; }
        out << YAML::Key << "average_score" << YAML::Value << (sum / static_cast<double>(scores.size()));
        out << YAML::Key << "min_score" << YAML::Value << *std::min_element(scores.begin(), scores.end());
        out << YAML::Key << "max_score" << YAML::Value << *std::max_element(scores.begin(), scores.end());
    } else {
        out << YAML::Key << "average_score" << YAML::Value << kMinScore;
        out << YAML::Key << "min_score" << YAML::Value << kMinScore;
        out << YAML::Key << "max_score" << YAML::Value << kMinScore;
    }

    out << YAML::EndMap;
}

// Emits a single simulation run result.
static void emitRun(YAML::Emitter& out, const types::SimulationResult& run) {
    out << YAML::BeginMap;

    // Simulation config fields.
    out << YAML::Key << "map_filename" << YAML::Value << run.simulation_config.map_filename.string();
    out << YAML::Key << "map_resolution_cm" << YAML::Value << val(run.simulation_config.map_resolution);
    out << YAML::Key << "initial_drone_position" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "x_cm" << YAML::Value << val(run.simulation_config.initial_drone_position.x);
    out << YAML::Key << "y_cm" << YAML::Value << val(run.simulation_config.initial_drone_position.y);
    out << YAML::Key << "height_cm" << YAML::Value << val(run.simulation_config.initial_drone_position.z);
    out << YAML::EndMap;
    out << YAML::Key << "initial_angle_deg" << YAML::Value << val(run.simulation_config.initial_angle);

    // Mission config fields.
    out << YAML::Key << "max_steps" << YAML::Value << run.mission_config.max_steps;
    out << YAML::Key << "gps_resolution_cm" << YAML::Value << val(run.mission_config.gps_resolution);
    out << YAML::Key << "output_mapping_resolution_factor" << YAML::Value
        << run.mission_config.output_mapping_resolution_factor;
    out << YAML::Key << "resolution_request_status" << YAML::Value
        << resolutionStatusToString(run.resolution_request_status);

    // Output map metadata and score.
    out << YAML::Key << "output_map_file" << YAML::Value << run.output_map_file.string();
    out << YAML::Key << "output_map_resolution_cm" << YAML::Value << val(run.output_map_config.resolution);

    out << YAML::Key << "score" << YAML::Value << run.mission_score;

    // Emit per-mission results (status, steps, errors).
    out << YAML::Key << "mission_results" << YAML::Value << YAML::BeginSeq;
    for (const auto& mr : run.mission_results) {
        out << YAML::BeginMap;
        out << YAML::Key << "status" << YAML::Value << missionStatusToString(mr.status);
        out << YAML::Key << "steps" << YAML::Value << mr.steps;
        if (!mr.errors.empty()) {
            out << YAML::Key << "errors" << YAML::Value << YAML::BeginSeq;
            for (const auto& err : mr.errors) {
                out << YAML::BeginMap;
                out << YAML::Key << "code" << YAML::Value << err.code;
                out << YAML::Key << "message" << YAML::Value << err.message;
                out << YAML::EndMap;
            }
            out << YAML::EndSeq;
        }
        out << YAML::EndMap;
    }
    out << YAML::EndSeq;

    out << YAML::EndMap;
}

// Writes the full simulation report as YAML.
void YamlReportWriter::write(const types::SimulationManagerReport& report,
                             const std::filesystem::path& output_file) {
    YAML::Emitter out;
    out << YAML::BeginMap;

    out << YAML::Key << "report" << YAML::Value << YAML::BeginMap;

    out << YAML::Key << "generated_at_utc" << YAML::Value << report.generated_at_utc;
    out << YAML::Key << "metric" << YAML::Value << report.metric;
    out << YAML::Key << "score_range" << YAML::Value << YAML::Flow << YAML::BeginSeq;
    out << std::get<0>(report.score_range) << std::get<1>(report.score_range);
    out << YAML::EndSeq;
    out << YAML::Key << "error_score" << YAML::Value << report.error_score;

    emitSummary(out, report);

    out << YAML::Key << "results" << YAML::Value << YAML::BeginSeq;
    for (const auto& run : report.runs) {
        emitRun(out, run);
    }
    out << YAML::EndSeq;

    out << YAML::EndMap; // report
    out << YAML::EndMap; // root

    std::ofstream file(output_file);
    if (!file) {
        throw std::runtime_error("Cannot open output file: " + output_file.string());
    }
    file << out.c_str() << "\n";
}

} // namespace drone_mapper::io

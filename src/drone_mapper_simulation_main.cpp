#include <drone_mapper/SimulationManager.h>
#include <drone_mapper/SimulationRunFactoryImpl.h>
#include <drone_mapper/io/YamlParser.h>
#include <drone_mapper/io/YamlReportWriter.h>

#include <filesystem>
#include <iostream>
#include <memory>

int main(int argc, char** argv) {
    const std::filesystem::path composition_file =
        (argc >= 2) ? std::filesystem::path{argv[1]} : std::filesystem::path{"simulation.yaml"};
    const std::filesystem::path output_path =
        (argc >= 3) ? std::filesystem::path{argv[2]} : std::filesystem::current_path();

    auto run_factory = std::make_unique<drone_mapper::SimulationRunFactoryImpl>();
    drone_mapper::SimulationManager simulation{std::move(run_factory)};

    drone_mapper::types::SimulationCompositionData composition;
    try {
        composition = drone_mapper::io::YamlParser::loadComposition(composition_file);
    } catch (const std::exception& e) {
        std::cerr << "Failed to load composition file '" << composition_file.string()
                   << "': " << e.what() << "\n";
        return 1;
    } catch (...) {
        std::cerr << "Failed to load composition file '" << composition_file.string()
                   << "': unknown error\n";
        return 1;
    }

    const auto report = simulation.run(composition, output_path);

    const auto report_file = output_path / "simulation_output.yaml";
    drone_mapper::io::YamlReportWriter::write(report, report_file);

    std::cout << "Assignment 2 simulator ran "
              << report.runs.size()
              << " run(s).\n"
              << "Report written to: " << report_file.string() << "\n";
    return 0;
}

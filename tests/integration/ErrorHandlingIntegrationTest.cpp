#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>
#include <sys/wait.h>

// Spec (Assignment 2, "Error Handling"): "You should follow the same
// instructions for error handling as in exercise 1 ... the program should
// exit gracefully upon invalid config / input files" and, per the
// Exercise 2 Review Guideline's b04/b06 categories, a bad or missing input
// file must never crash the process - it should be logged and the affected
// scenario(s) scored -1 while the rest of the run continues.
//
// This test drives the real `drone_mapper_simulation` binary (not the
// in-process object graph, since the bug being guarded against lives in
// main()'s eager composition load, before SimulationManager is ever
// constructed) against a composition whose top-level file is valid but
// whose nested drone_configs entry does not exist on disk.

namespace drone_mapper {
namespace {

std::filesystem::path simulationBinaryPath() {
    char exe_path[4096];
    const ssize_t len = readlink("/proc/self/exe", exe_path, sizeof(exe_path) - 1);
    if (len <= 0) {
        ADD_FAILURE() << "could not resolve /proc/self/exe";
        return {};
    }
    exe_path[len] = '\0';
    return std::filesystem::path(exe_path).parent_path() / "drone_mapper_simulation";
}

TEST(Integration, MissingNestedConfigFileDoesNotCrashTheProcess) {
    const auto binary = simulationBinaryPath();
    ASSERT_TRUE(std::filesystem::exists(binary)) << "expected sibling binary at " << binary;

    const auto work_dir = std::filesystem::temp_directory_path() / "drone_mapper_error_handling_it";
    std::filesystem::remove_all(work_dir);
    std::filesystem::create_directories(work_dir);
    const auto out_dir = work_dir / "out";
    std::filesystem::create_directories(out_dir);

    // A minimal, otherwise-valid composition whose sole drone_configs entry
    // points at a file that is never created.
    const auto composition_file = work_dir / "composition.yaml";
    {
        std::ofstream f(composition_file);
        f << "simulation_compositions:\n"
             "  simulations: []\n"
             "  drone_configs:\n"
             "    - \"missing_drone.yaml\"\n"
             "  lidar_configs: []\n";
    }

    const std::string command = binary.string() + " " + composition_file.string() + " " + out_dir.string() +
                               " > " + (work_dir / "stdout.log").string() + " 2>" +
                               (work_dir / "stderr.log").string();
    const int status = std::system(command.c_str());

    ASSERT_NE(status, -1) << "std::system failed to spawn the child process";
    // std::system() runs the command via `sh -c`; when the child dies from an
    // uncaught signal (e.g. SIGABRT from an unhandled C++ exception), sh
    // itself exits normally with code 128+signal rather than being reported
    // as signaled, so both forms of failure must be checked here.
    const bool crashed_via_signal = WIFSIGNALED(status);
    const bool crashed_via_shell_exit_code = WIFEXITED(status) && WEXITSTATUS(status) >= 128;
    EXPECT_FALSE(crashed_via_signal || crashed_via_shell_exit_code)
        << "drone_mapper_simulation crashed (raw wait status " << status
        << ") on a missing nested config file instead of exiting gracefully - "
           "see stderr.log at " << (work_dir / "stderr.log").string();
}

} // namespace
} // namespace drone_mapper

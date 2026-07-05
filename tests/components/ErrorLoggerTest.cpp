#include <drone_mapper/ErrorLogger.h>

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

// Component test for ErrorLogger. It has no dedicated test file of its own
// despite being the single place every error *code* in the codebase
// ultimately gets written to disk (see SimulationManager's design note) -
// this covers its own contract in isolation: the open-failure error path,
// the append-not-truncate behavior across both repeated log() calls and
// repeated ErrorLogger instances on the same file, and the exact on-disk
// "[code] message" format callers/graders would grep for.

namespace drone_mapper {
namespace {

std::filesystem::path freshLogPath(const std::string& test_name) {
    const auto dir = std::filesystem::temp_directory_path() / "drone_mapper_error_logger_test";
    std::filesystem::create_directories(dir);
    const auto path = dir / (test_name + ".log");
    std::filesystem::remove(path);
    return path;
}

std::string readFile(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::ostringstream contents;
    contents << file.rdbuf();
    return contents.str();
}

TEST(ErrorLogger, ThrowsWhenTheLogFileCannotBeOpened) {
    // A path under a directory that doesn't exist can never be opened for
    // append - this is the constructor's one documented error path.
    const auto bad_path = std::filesystem::temp_directory_path() / "drone_mapper_error_logger_test" /
                         "no_such_directory" / "errors.log";
    EXPECT_THROW({ ErrorLogger logger(bad_path); }, std::runtime_error);
}

TEST(ErrorLogger, LogWritesTheCodeAndMessageOnOneLine) {
    const auto path = freshLogPath("code_and_message");
    ErrorLogger logger(path);

    logger.log("DRONE_HITS_OBSTACLE", "collided with occupied voxel");

    const auto contents = readFile(path);
    EXPECT_NE(contents.find("[DRONE_HITS_OBSTACLE] collided with occupied voxel"), std::string::npos)
        << "actual contents: " << contents;
}

TEST(ErrorLogger, LogPrefixesEachLineWithAnIso8601UtcTimestamp) {
    const auto path = freshLogPath("timestamp_format");
    ErrorLogger logger(path);

    logger.log("SOME_CODE", "some message");

    const auto contents = readFile(path);
    const std::regex expected(R"(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}Z \[SOME_CODE\] some message)");
    EXPECT_TRUE(std::regex_search(contents, expected)) << "actual contents: " << contents;
}

TEST(ErrorLogger, RepeatedLogCallsAppendRatherThanOverwrite) {
    const auto path = freshLogPath("repeated_calls_append");
    ErrorLogger logger(path);

    logger.log("FIRST", "first message");
    logger.log("SECOND", "second message");

    const auto contents = readFile(path);
    EXPECT_NE(contents.find("[FIRST] first message"), std::string::npos);
    EXPECT_NE(contents.find("[SECOND] second message"), std::string::npos);
}

// The constructor opens in std::ios::app mode - a *second* ErrorLogger
// instance on the same path (e.g. a second SimulationManager::run() call
// against the same output directory) must keep appending, never truncate
// what a previous instance already wrote.
TEST(ErrorLogger, ANewInstanceOnTheSamePathAppendsRatherThanTruncates) {
    const auto path = freshLogPath("new_instance_appends");
    {
        ErrorLogger first(path);
        first.log("FROM_FIRST_INSTANCE", "message one");
    }
    {
        ErrorLogger second(path);
        second.log("FROM_SECOND_INSTANCE", "message two");
    }

    const auto contents = readFile(path);
    EXPECT_NE(contents.find("[FROM_FIRST_INSTANCE] message one"), std::string::npos)
        << "a fresh ErrorLogger instance must not truncate a pre-existing log file";
    EXPECT_NE(contents.find("[FROM_SECOND_INSTANCE] message two"), std::string::npos);
}

} // namespace
} // namespace drone_mapper

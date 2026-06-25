#pragma once

#include <filesystem>
#include <fstream>
#include <string>

namespace drone_mapper {

// Writes timestamped error lines to a log file, flushing after each entry.
class ErrorLogger {
public:
    // Opens log_file in append mode; throws if the file cannot be opened.
    explicit ErrorLogger(const std::filesystem::path& log_file);

    // Appends one "[code] message" line with a UTC timestamp and flushes.
    void log(const std::string& code, const std::string& message);

private:
    std::ofstream file_;
};

} // namespace drone_mapper

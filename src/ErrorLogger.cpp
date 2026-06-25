#include <drone_mapper/ErrorLogger.h>

#include <chrono>
#include <iomanip>
#include <stdexcept>

namespace drone_mapper {

// Skeleton — opens the log file for appending.
ErrorLogger::ErrorLogger(const std::filesystem::path& log_file)
    : file_(log_file, std::ios::app) {
    if (!file_) {
        throw std::runtime_error("Cannot open error log file: " + log_file.string());
    }
}

// ============================================================
// Implemented code
// ============================================================

// Writes a timestamped error line and flushes immediately.
void ErrorLogger::log(const std::string& code, const std::string& message) {
    const auto now = std::chrono::system_clock::now();
    const auto time_t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    gmtime_r(&time_t, &tm);

    // Format: "2026-06-25T14:30:00Z [CODE] message\n" — flush ensures durability.
    file_ << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ")
          << " [" << code << "] " << message << "\n"
          << std::flush;
}

} // namespace drone_mapper

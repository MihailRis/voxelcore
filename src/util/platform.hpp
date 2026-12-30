#pragma once

#include <string>
#include <string_view>
#include <vector>
#include <memory>
#include <filesystem>

#include "interfaces/SystemProcess.hpp"

namespace platform {
    void configure_encoding();
    /// @brief Get Environment locale in ISO format ll_CC
    std::string detect_locale();
    /// @brief Open folder using system file manager asynchronously
    /// @param folder target folder
    void open_folder(const std::filesystem::path& folder);
    /// @brief Makes the current thread sleep for the specified amount of milliseconds.
    void sleep(size_t millis);
    /// @brief Get current process id 
    int get_process_id();
    /// @brief Get current process running executable path  
    std::filesystem::path get_executable_path();
    /// @brief Get resources folder of the macOS application bundle
    /// @return empty path if the engine is not running from a bundle
    std::filesystem::path get_bundle_resources_path();
    /// @brief Get folder for user files of the macOS application bundle
    /// @return empty path on other platforms
    std::filesystem::path get_app_data_path();
    /// @brief Run a separate engine instance with specified arguments
    std::unique_ptr<SystemProcess> new_engine_instance(
        const std::vector<std::string>& args,
        std::filesystem::path outputFile,
        bool subProcess
    );
    /// @brief Check that url is an absolute http:// or https:// link
    bool is_web_url(std::string_view url);
    /// @brief Open http(s) URL in web browser, other urls are rejected
    bool open_url(const std::string& url);
    /// @brief Check if stdin has input
    bool stdin_has_data();
}

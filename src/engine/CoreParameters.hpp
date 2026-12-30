#pragma once

#include <string>
#include <filesystem>
#include <unordered_map>

struct CoreParameters {
    bool headless = false;
    bool testMode = false;
    bool stdinCommands = false;
    /// @brief Resources folder. Default one is used if empty
    std::filesystem::path resFolder;
    /// @brief User files folder. Default one is used if empty
    std::filesystem::path userFolder;
    std::filesystem::path scriptFile;
    std::filesystem::path projectFolder;
    std::filesystem::path logFile;
    std::string debugServerString;
    int tps = 20;
    int subProcessDepth = 0;
    std::unordered_map<std::string, std::string> projectArgs;

    /// @brief Set default resources and user files folders if not specified
    void setupDefaultFolders();
};

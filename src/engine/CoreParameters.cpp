#include "CoreParameters.hpp"

#include "util/platform.hpp"

namespace fs = std::filesystem;

static inline const fs::path RES_FOLDER = "res";

static bool is_res_folder(const fs::path& folder) {
    // an empty folder may be left after a failed start in a wrong directory
    return fs::is_directory(folder) && !fs::is_empty(folder);
}

void CoreParameters::setupDefaultFolders() {
    fs::path defaultRes = RES_FOLDER;
    fs::path defaultUser = ".";

    if (auto bundleRes = platform::get_bundle_resources_path();
        !bundleRes.empty()) {
        // The bundle must not be modified, so user files are stored separately
        defaultRes = bundleRes / RES_FOLDER;
        defaultUser = platform::get_app_data_path();
        if (userFolder.empty()) {
            fs::create_directories(defaultUser);
        }
    } else if (resFolder.empty() && !is_res_folder(RES_FOLDER)) {
        // Working directory is not the engine folder if the executable is
        // started from a file manager
        auto engineFolder = platform::get_executable_path().parent_path();
        if (is_res_folder(engineFolder / RES_FOLDER)) {
            defaultRes = engineFolder / RES_FOLDER;
            defaultUser = engineFolder;
        }
    }
    if (resFolder.empty()) {
        resFolder = defaultRes;
    }
    if (userFolder.empty()) {
        userFolder = defaultUser;
    }
}

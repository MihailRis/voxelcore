#include <filesystem>
#include <string>

#ifndef _WIN32
#include <unistd.h>
#endif

#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <mach-o/dyld.h> 
#include <pwd.h>
#include <cstdlib>
#endif

namespace platform::internal {
    std::filesystem::path get_executable_path() {
#ifdef __APPLE__
        char buffer[1024];
        uint32_t size = sizeof(buffer);
        if (_NSGetExecutablePath(buffer, &size) == 0) {
            return std::filesystem::canonical(std::filesystem::path(buffer));
        } else {
            return std::filesystem::path();
        }
#endif
        return std::filesystem::path();
    }

#ifdef __APPLE__
    std::filesystem::path get_home_path() {
        if (const char* home = std::getenv("HOME"); home && *home) {
            return home;
        }
        if (const passwd* user = getpwuid(getuid())) {
            return user->pw_dir;
        }
        return std::filesystem::path();
    }

    static std::string to_string(CFTypeRef value) {
        char buffer[64];
        if (value == nullptr ||
            !CFStringGetCString(
                static_cast<CFStringRef>(value),
                buffer,
                sizeof(buffer),
                kCFStringEncodingUTF8
            )) {
            return "";
        }
        return buffer;
    }

    std::string get_preferred_locale() {
        std::string result;
        CFArrayRef languages = CFLocaleCopyPreferredLanguages();
        if (languages == nullptr) {
            return result;
        }
        if (CFArrayGetCount(languages) > 0) {
            CFLocaleRef locale = CFLocaleCreate(
                nullptr,
                static_cast<CFStringRef>(CFArrayGetValueAtIndex(languages, 0))
            );
            auto language =
                to_string(CFLocaleGetValue(locale, kCFLocaleLanguageCode));
            auto country =
                to_string(CFLocaleGetValue(locale, kCFLocaleCountryCode));
            // engine locales use two-letter language codes only
            if (language.length() == 2) {
                result = country.empty() ? language : language + "_" + country;
            }
            CFRelease(locale);
        }
        CFRelease(languages);
        return result;
    }
#endif
}

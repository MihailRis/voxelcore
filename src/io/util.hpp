#pragma once

#include <string>
#include <string_view>
#include <stdexcept>

namespace io {
    inline bool is_valid_name(std::string_view name) {
        constexpr size_t MAX_NAME_LENGTH = 128;
        if (name.empty() || name.length() > MAX_NAME_LENGTH) {
            return false;
        }
        if (name.front() == '.' || name.front() == '-') {
            return false;
        }
        for (unsigned char c : name) {
            bool allowed = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                           (c >= '0' && c <= '9') || c == '_' || c == '-' ||
                           c == '.' || c == ' ' || c >= 0x80;
            if (!allowed) {
                return false;
            }
        }
        return true;
    }

    inline bool is_single_component(std::string_view name) {
        return !name.empty() && name != "." && name != ".." &&
               name.find_first_of(std::string_view("/\\:\0", 4)) ==
                   std::string_view::npos;
    }
}

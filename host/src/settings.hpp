// Setup values that are saved between runs in a small YAML file.
#pragma once

#include <string>

namespace fb {

struct Settings {
    float floorLineFrac = 0.f;  // see FilterConfig. 0 means not set.
};

// A missing or broken file gives the defaults.
Settings loadSettings(const std::string& path);
bool saveSettings(const std::string& path, const Settings& settings);

}  // namespace fb

#include "settings.hpp"

#include <opencv2/core.hpp>

#include <filesystem>

namespace fb {

Settings loadSettings(const std::string& path) {
    Settings s;
    if (!std::filesystem::exists(path)) return s;
    try {
        const cv::FileStorage file(path, cv::FileStorage::READ);
        const cv::FileNode node = file["floor_line"];
        if (node.isReal() || node.isInt()) {
            const float v = static_cast<float>(node);
            if (v >= 0.f && v < 1.f) s.floorLineFrac = v;
        }
    } catch (const cv::Exception&) {
        // Broken file: keep the defaults.
    }
    return s;
}

bool saveSettings(const std::string& path, const Settings& settings) {
    try {
        const std::filesystem::path dir = std::filesystem::path(path).parent_path();
        if (!dir.empty()) std::filesystem::create_directories(dir);
        cv::FileStorage file(path, cv::FileStorage::WRITE);
        if (!file.isOpened()) return false;
        file << "floor_line" << settings.floorLineFrac;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

}  // namespace fb

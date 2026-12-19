#include "detect/detector.hpp"

#include "detect/dnn_detector.hpp"
#ifdef FASTBREAK_HAVE_ORT
#include "detect/ort_detector.hpp"
#endif

#include <iostream>

namespace fb {

std::unique_ptr<Detector> makeDetector(const std::string& backend, const std::string& modelPath) {
    if (backend == "dnn") {
        auto det = std::make_unique<DnnDetector>();
        if (!det->load(modelPath)) return nullptr;
        return det;
    }
#ifdef FASTBREAK_HAVE_ORT
    if (backend == "ort") {
        auto det = std::make_unique<OrtDetector>();
        if (!det->load(modelPath)) return nullptr;
        return det;
    }
#endif
    std::cerr << "Unknown or unavailable detector backend: " << backend << "\n";
    return nullptr;
}

}  // namespace fb

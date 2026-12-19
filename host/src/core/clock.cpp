#include "core/types.hpp"

#include <chrono>

namespace fb {

TimeUs nowUs() {
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

}  // namespace fb

// Run the app without the hardware. In one terminal:
//   ./build/sim_pico
// and in another:
//   ./build/fastbreak --source data/game1.mp4 --port /tmp/fastbreak_pico
// Prints what the mount would do. Ctrl-C to quit.
#include "sim_pico.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

int main(int argc, char** argv) {
    const char* port = argc > 1 ? argv[1] : "/tmp/fastbreak_pico";
    SimPico pico(port);
    std::printf("Pretend Pico on %s\n", port);

    const auto start = std::chrono::steady_clock::now();
    auto next = start;
    std::string lastState = pico.state();
    float lastDeg = 0.f;
    for (int i = 0;; ++i) {
        using namespace std::chrono;
        pico.step(static_cast<uint32_t>(
            duration_cast<milliseconds>(steady_clock::now() - start).count()));
        const bool moved = i % 100 == 0 && std::fabs(pico.goalDeg() - lastDeg) >= 1.f;
        if (pico.state() != lastState || moved) {
            lastState = pico.state();
            lastDeg = pico.goalDeg();
            std::printf("%7.1f s  %-9s %+6.1f deg\n",
                        duration<double>(steady_clock::now() - start).count(),
                        lastState.c_str(), lastDeg);
            std::fflush(stdout);
        }
        next += milliseconds(SimPico::kStepMs);
        std::this_thread::sleep_until(next);
    }
}

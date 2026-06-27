#pragma once

#include <chrono>

namespace registration_lab {

class Timer {
public:
    Timer() : start_(std::chrono::steady_clock::now()) {}

    double elapsedMs() const {
        const auto now = std::chrono::steady_clock::now();
        return std::chrono::duration<double, std::milli>(now - start_).count();
    }

private:
    std::chrono::steady_clock::time_point start_;
};

}  // namespace registration_lab


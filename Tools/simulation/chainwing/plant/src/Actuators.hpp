#pragma once

#include "Aero.hpp"
#include "NominalPlantData.hpp"
#include <algorithm>

namespace xin0 {

struct Actuators {
    static constexpr int QueueSize = 6; // Five delayed 3 ms servo samples plus the current sample.
    Eigen::Matrix<double, 16, QueueSize> queue;
    Input limited, applied;
    int cursor{};

    void initialize(const Input &initial)
    {
        cursor = 0;
        limited = applied = initial;
        queue.colwise() = initial;
    }

    void step(const Input &requested)
    {
        constexpr double dt = .003;
        for (int ch = 0; ch < 16; ++ch) {
            const bool motor = std::find(frozen::Motor.begin(), frozen::Motor.end(), ch + 1) != frozen::Motor.end();
            if (motor) {
                applied[ch] = limited[ch] = std::clamp(requested[ch], 0., 1.);
                continue;
            }
            const double target = std::clamp(requested[ch], -20., 20.);
            const double step = dt * frozen::Rates[ch];
            limited[ch] += std::clamp(target - limited[ch], -step, step);
            queue(ch, cursor) = limited[ch];
            const int index = (cursor + QueueSize - frozen::DelayTicks[ch]) % QueueSize;
            applied[ch] = queue(ch, index);
        }
        cursor = (cursor + 1) % QueueSize;
    }
};

} // namespace xin0

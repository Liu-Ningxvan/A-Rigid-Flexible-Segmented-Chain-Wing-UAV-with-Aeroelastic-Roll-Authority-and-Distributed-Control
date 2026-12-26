// [Chainwing Xin2] 核心控制律｜串联参考量、飞行逻辑和保护状态，计算各板的控制输出。
#include "rsls_core.hpp"

namespace rsls {

Real trimActuator(unsigned port) noexcept
{
    if (port >= profiles::ActuatorCount) { return 0; }
    return Real(profiles::RearWing.trim[port]);
}

Real trimPitch() noexcept
{
    return profiles::RearWing.pitchTrim;
}

Real localFeedback(unsigned b, unsigned i, const Vec<3> &gyro, const Vec<3> &desired) noexcept
{
    if (b >= profiles::BoardCount || i >= profiles::ActuatorCount) { return 0; }
    const unsigned wire = profiles::WireToMeasurement[b];
    Real value = 0;
    for (unsigned j = 0; j < 3; ++j) {
        Real error = gyro[j];
        for (unsigned k = 0; k < 3; ++k) {
            const unsigned entry = 9*wire + 3*k + j;
            error -= profiles::RearWing.trimOffset[entry] * desired[k];
        }
        const unsigned gain = 15*i + 3*wire + j;
        value -= profiles::RearWing.fastGain[gain] * error;
    }
    return value * profiles::RearWing.actuatorScale[i];
}

} // namespace rsls

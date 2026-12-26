// [Chainwing Xin2] 主机测试｜检查两种架构的模式编号、默认选择、时序和控制计算。
#include "FlightLogic.hpp"
#include "SimSlowSlot.hpp"
#include "rsls_core.hpp"
#include "can/FullSpanCan.hpp"

#include <climits>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

namespace fp = rsls::profiles;
using fp::Architecture;
using namespace rsls;

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); std::abort(); } } while (false)

static_assert(int(Architecture::Central) == 1 && int(Architecture::Distributed) == 2);
static_assert(fp::DefaultArchitecture == Architecture::Distributed);
static_assert(fp::selectArchitecture(0).mode == Architecture::Distributed);
static_assert(fp::selectArchitecture(0).fallback);
static_assert(fp::slowUs(Architecture::Central) == 15000);
static_assert(fp::slowUs(Architecture::Distributed) == 6000);

int main()
{
    FlightTuning cfg{};
    CHECK(cfg.mode == Architecture::Distributed);
    CHECK(!fp::RearWing.valid(static_cast<Architecture>(0)));
    CHECK(!fp::RearWing.valid(static_cast<Architecture>(255)));
    for (int raw : {INT_MIN, -9999, -255, -1, 0, 3, 255, 256, 257, 258, INT_MAX}) {
        const auto choice = fp::selectArchitecture(raw);
        CHECK(choice.fallback && choice.mode == Architecture::Distributed);
        CHECK(fp::slowUs(choice.mode) == 6000u && fp::ratio(choice.mode) == 2u);
    }

    CHECK(effectiveThrottle(NAN, .2f) == 0.f && effectiveThrottle(.8f, NAN) == 0.f);
    CHECK(effectiveThrottle(1.f, .2f) == .2f && effectiveThrottle(.5f, .2f) == .1f);
    CHECK(effectiveThrottle(-1.f, 1.f) == 0.f && effectiveThrottle(2.f, 2.f) == 1.f);
    CHECK(trimActuator(fp::ActuatorCount) == 0.f);
    CHECK(localFeedback(fp::BoardCount, 0, {}, {}) == 0.f);
    CHECK(localFeedback(0, UINT_MAX, {}, {}) == 0.f);
    auto malformed = fp::RearWing;
    malformed.distributedTaps = fp::DistributedTaps + 1;
    CHECK(!malformed.valid(Architecture::Distributed) && malformed.valid(Architecture::Central));
    malformed.stateTaps = fp::CentralTaps + 1;
    CHECK(!malformed.valid(Architecture::Central));

    SimSlowSlot slots{};
    unsigned phase{};
    CHECK(!slots.accept(1, phase, 0));
    CHECK(!slots.accept(1, phase, 3));
    can::span::SlotClock clock{};
    clock.align(30000, fp::BoardCount, 15000);
    CHECK(!clock.locked());
    unsigned slot = 100;
    for (int raw : {2, 1, 2, 1, 2}) {
        const auto choice = fp::selectArchitecture(raw);
        cfg.mode = choice.mode;
        CHECK(!choice.fallback && int(cfg.mode) == raw && fp::RearWing.valid(cfg.mode));
        const unsigned ratio = raw == 1 ? 5u : 2u;
        CHECK(fp::ratio(cfg.mode) == ratio && fp::slowUs(cfg.mode) == 3000u * ratio);
        CHECK(fp::slowStep(cfg.mode) == (raw == 1 ? .015f : .006f));
        CHECK(slots.accept(slot++, phase, ratio) && phase == 0);
        clock.align(30000, 1, fp::slowUs(cfg.mode));
        CHECK(clock.locked() && clock.phase(raw == 1 ? 36000 : 33000) == 0);
    }

    NewSls sls{};
    sls.reset();
    xin1::Input input{};
    xin1::Result out{};
    Array<float, 7> local{};
    AirData air{};
    OuterPI pi{};
    fp::NewObservation prev{};
    CHECK(!sls.update(input, true, air, cfg, pi, out));
    CHECK(!sls.updateDistributed(input, true, air, 5, 0, prev, 0, pi, out, local));
    CHECK(!sls.updateDistributed(input, false, air, UINT_MAX, 0, prev, 0, pi, out, local));
    prev[3] = NAN;
    CHECK(!sls.updateDistributed(input, true, air, 0, 0, prev, 31, pi, out, local));
    prev[3] = 0.f;
    CHECK(sls.updateDistributed(input, true, air, 0, 1, prev, 0, pi, out, local));
    sls.reset();
    cfg.mode = Architecture::Central;
    air.qScale = 0.f;
    CHECK(!sls.update(input, true, air, cfg, pi, out));
    air.qScale = 1.f;
    input.desiredRatesFrd[2] = NAN;
    CHECK(!sls.update(input, true, air, cfg, pi, out));
    input.desiredRatesFrd[2] = 0.;
    CHECK(sls.update(input, true, air, cfg, pi, out));
    std::puts("MODE 0 absent, invalid inputs fall back to MODE 2, MODE 1/2 clocks and bounds OK");
}

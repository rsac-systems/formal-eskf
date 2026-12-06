// SPDX-License-Identifier: BSD-3-Clause
#include <cstdint>
#include "../../../../integrations/px4/module/DeploymentProfile.hpp"
extern void __ESBMC_assert(bool, char const *);
extern unsigned nondet_unsigned();
extern std::uint64_t nondet_time();
extern bool nondet_bool();

namespace
{
// uORB update is an external copy contract. Arbitrary tokens stand for complete
// payloads; decoding those payloads is checked separately against actual wire types.
struct Sample
{
    std::uint64_t identity{};
};

struct Subscription
{
    unsigned generation{}, next_generation{}, calls{};
    bool updated{};
    Sample next;

    unsigned get_last_generation() const { return generation; }

    bool update(Sample * output)
    {
        __ESBMC_assert(calls++ == 0, "Each subscription is polled once per input capture");
        if (updated)
        {
            *output = next;
            generation = next_generation;
        }
        return updated;
    }
};

struct FormalEskf
{
    struct InputUpdates
    {
        Sample sample{};
        bool imu{}, gps{}, magnetic{}, barometer{}, land{}, vehicle{};
    };

    Subscription m_imu_sub, m_gps_sub, m_mag_sub, m_baro_sub, m_land_sub, m_vehicle_status_sub;
    Sample m_gps, m_mag, m_baro, m_land, m_vehicle_status;
    std::uint64_t m_generation_loss{};
    InputUpdates read_inputs();
};

#include "px4_receipt.inc"

void initialize(Subscription & sub)
{
    sub.generation = nondet_unsigned();
    sub.next_generation = nondet_unsigned();
    sub.updated = nondet_bool();
    sub.next.identity = nondet_time();
    sub.calls = 0;
}

unsigned lost(Subscription const & sub) { return sub.updated ? unsigned(sub.next_generation - sub.generation - 1) : 0; }
} // namespace

extern "C" void verify_module_receipt()
{
    FormalEskf module;
    initialize(module.m_imu_sub);
    initialize(module.m_gps_sub);
    initialize(module.m_mag_sub);
    initialize(module.m_baro_sub);
    initialize(module.m_land_sub);
    initialize(module.m_vehicle_status_sub);
    module.m_gps.identity = nondet_time();
    module.m_mag.identity = nondet_time();
    module.m_baro.identity = nondet_time();
    module.m_land.identity = nondet_time();
    module.m_vehicle_status.identity = nondet_time();
    module.m_generation_loss = nondet_time();
    auto const before = module;
    auto const updates = module.read_inputs();
    __ESBMC_assert(updates.imu == before.m_imu_sub.updated && updates.gps == before.m_gps_sub.updated &&
                       updates.magnetic == before.m_mag_sub.updated && updates.land == before.m_land_sub.updated &&
                       updates.vehicle == before.m_vehicle_status_sub.updated &&
                       updates.barometer == (ESKF_CFG_BAROMETER && before.m_baro_sub.updated),
                   "Input flags report exactly the subscriptions updated by this capture");
    __ESBMC_assert(module.m_imu_sub.calls == 1 && module.m_gps_sub.calls == 1 && module.m_mag_sub.calls == 1 &&
                       module.m_land_sub.calls == 1 && module.m_vehicle_status_sub.calls == 1 &&
                       module.m_baro_sub.calls == unsigned(ESKF_CFG_BAROMETER),
                   "Every enabled subscription is polled exactly once");
    __ESBMC_assert(
        updates.sample.identity == (updates.imu ? before.m_imu_sub.next.identity : 0) &&
            module.m_gps.identity == (updates.gps ? before.m_gps_sub.next.identity : before.m_gps.identity) &&
            module.m_mag.identity == (updates.magnetic ? before.m_mag_sub.next.identity : before.m_mag.identity) &&
            module.m_baro.identity == (updates.barometer ? before.m_baro_sub.next.identity : before.m_baro.identity) &&
            module.m_land.identity == (updates.land ? before.m_land_sub.next.identity : before.m_land.identity) &&
            module.m_vehicle_status.identity ==
                (updates.vehicle ? before.m_vehicle_status_sub.next.identity : before.m_vehicle_status.identity),
        "Each new payload reaches its own destination; misses preserve retained inputs and do not invent an IMU");
    auto const expected = before.m_generation_loss + std::uint64_t(lost(before.m_imu_sub)) + lost(before.m_gps_sub) +
                          lost(before.m_mag_sub) + (ESKF_CFG_BAROMETER ? lost(before.m_baro_sub) : 0);
    __ESBMC_assert(module.m_generation_loss == expected,
                   "Generation loss uses unsigned source deltas only for successful enabled sensor updates");
}

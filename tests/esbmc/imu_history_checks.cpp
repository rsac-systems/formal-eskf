// SPDX-License-Identifier: BSD-3-Clause

#include <cstdio>
#include <cstdlib>
#include <limits>

template <typename T> void __ESBMC_init_object(T *);

#if defined(IMU_SEED_CHECK)
#include "../../formal/cpp/esbmc/imu_seed.cpp"
#elif defined(IMU_STORAGE_CHECK)
#include "../../formal/cpp/esbmc/imu_storage.cpp"
#elif defined(IMU_PUSH_CHECK)
#include "../../formal/cpp/esbmc/imu_push.cpp"
#elif defined(IMU_CONFIGURATION_CHECK)
#include "../../formal/cpp/esbmc/imu_configuration.cpp"
#elif defined(IMU_BORROWED_CHECK)
#include "../../formal/cpp/esbmc/imu_borrowed.cpp"
#elif defined(IMU_RESET_CHECK)
#include "../../formal/cpp/esbmc/imu_reset.cpp"
#elif defined(IMU_LIFECYCLE_CHECK)
#include "../../formal/cpp/esbmc/imu_lifecycle.cpp"
#else
#error "Select an IMU history proof witness"
#endif

namespace
{
unsigned char indices[3];
unsigned next_index;
unsigned cases;
} // namespace

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible IMU history witness"); }

float nondet_float() { std::abort(); }

unsigned char nondet_index() { return indices[next_index++ % 3]; }

namespace imu_proof
{
unsigned char nondet_index() { return ::nondet_index(); }
} // namespace imu_proof

// A deterministic witness for a havoc boundary. Symbolic proofs retain the
// unrestricted intrinsic; these executions exercise only this concrete outcome.
template <typename T> void __ESBMC_init_object(T * value)
{
    value->m_previous = {};
    value->m_configuration = {};
    value->m_timing = {};
    value->m_fusion_time_us = 0;
    value->m_fault = T::Fault::none;
    value->m_samples.m_length = value->m_samples.m_count = 0;
    value->m_samples.m_oldest = value->m_samples.m_write = 0;
    for (auto & record : value->m_samples.m_samples)
    {
        record = {};
    }
}

using History = imu_proof::Imu;
using Sample = imu_proof::Input;
using IntervalRecord = imu_proof::Interval;
using Number = imu_proof::Scalar;

Sample sample(std::uint64_t time, unsigned salt)
{
    Sample result;
    result.time_us = time;
    result.angular_period_us = 4000;
    result.acceleration_period_us = 4100;
    result.accelerometer_clipping = salt % 8;
    result.gyroscope_clipping = 0;
    result.accelerometer_clipping_available = salt % 2 != 0;
    result.source = {salt + 1, salt + 2, static_cast<std::uint8_t>(salt + 3), static_cast<std::uint8_t>(salt + 4)};
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        result.delta_angle_b(axis) = Number(salt + axis + 1);
        result.delta_velocity_b(axis) = -Number(salt + axis + 2);
    }
    return result;
}

void history(History & result, unsigned length, unsigned count, unsigned oldest)
{
    indices[0] = static_cast<unsigned char>(length);
    indices[1] = static_cast<unsigned char>(count);
    indices[2] = static_cast<unsigned char>(oldest);
    next_index = 0;
    result.m_timing = formal_eskf::px4::profile::history::timing;
    result.m_configuration = {0, 11, 12, 13, length};
    result.m_previous = sample(100000, 7);
    result.m_fusion_time_us = 90000;
    auto & ring = result.m_samples;
    ring.m_length = length;
    ring.m_count = count;
    ring.m_oldest = oldest;
    ring.m_write = length == 0 ? 0 : (oldest + count) % length;
    for (std::size_t slot = 0; slot < 64; ++slot)
    {
        auto & record = ring.m_samples[slot];
        record.time_us = 70000 + slot;
        record.start_time_us = 60000 + slot;
        record.arrival_time_us = 80000 + slot;
        record.hold_period_us = static_cast<std::uint32_t>(slot + 1);
        record.sample = sample(record.time_us, static_cast<unsigned>(slot));
        record.held_rate.specific_force_b = record.sample.delta_angle_b;
        record.held_rate.angular_rate_b = record.sample.delta_velocity_b;
        record.sample.delta_angle_b(0) = -Number{0};
        record.sample.delta_velocity_b(2) = std::numeric_limits<Number>::quiet_NaN();
        record.held_rate.angular_rate_b(1) = std::numeric_limits<Number>::infinity();
    }
}

int main()
{
#if defined(IMU_SEED_CHECK)
    verify_imu_initialization();
    for (unsigned length : {0U, 2U, 64U})
    {
        for (bool admitted : {false, true})
        {
            for (bool seeded : {false, true})
            {
                for (bool faulted : {false, true})
                {
                    History owner;
                    history(owner, length, length, 0);
                    owner.m_previous.time_us = seeded ? 100000 : 0;
                    owner.m_fault = faulted ? History::Fault::history_loss : History::Fault::none;
                    check_imu_seed(owner, sample(104000, 3), 107000, admitted);
                    ++cases;
                }
            }
        }
    }
#elif defined(IMU_STORAGE_CHECK)
    for (unsigned count : {0U, 1U, 32U, 64U})
    {
        unsigned const oldest = (FORMAL_ESKF_PROOF_WRITE + 64 - count % 64) % 64;
        History owner;
        history(owner, 64, count, oldest);
        IntervalRecord inserted = owner.m_samples.m_samples[15];
        inserted.arrival_time_us = 189321;
        inserted.sample.accelerometer_clipping_available = true;
        check_imu_storage(owner.m_samples, inserted);
        ++cases;
    }
#elif defined(IMU_PUSH_CHECK)
    for (bool admitted : {false, true})
    {
        for (bool seeded : {false, true})
        {
            for (bool faulted : {false, true})
            {
                for (std::uint64_t time :
                     {99999U, 100000U, 103799U, 103800U, 104000U, 104200U, 104201U, 150000U, 150001U})
                {
                    for (unsigned count : {0U, 63U, 64U})
                    {
                        History owner;
                        history(owner, 64, count, 17);
                        owner.m_previous.time_us = seeded ? 100000 : 0;
                        owner.m_fault = faulted ? History::Fault::history_loss : History::Fault::none;
                        auto input = sample(time, 9); // Different source must remain admissible here.
                        auto rates = owner.m_samples.m_samples[3].held_rate;
#if FORMAL_ESKF_PROOF_FRAME
                        check_imu_push_frame(owner, input, time + 321, admitted, rates);
#else
                        check_imu_push_contract(owner, input, time + 321, admitted, rates);
#endif
                        ++cases;
                    }
                }
            }
        }
    }
#elif defined(IMU_CONFIGURATION_CHECK)
    for (bool seeded : {false, true})
    {
        for (bool faulted : {false, true})
        {
            for (int delay : {-1, 160, 200, 300})
            {
                History owner;
                history(owner, 64, 32, 11);
                owner.m_previous.time_us = seeded ? 100000 : 0;
                owner.m_fault = faulted ? History::Fault::history_loss : History::Fault::none;
                formal_eskf::runtime::TimingParameters parameters{4000, delay, 0, 0, 0};
#if FORMAL_ESKF_PROOF_FRAME
                check_imu_configuration_frame(owner, parameters);
#else
                check_imu_configuration_contract(owner, parameters);
#endif
                ++cases;
            }
        }
    }
#elif defined(IMU_BORROWED_CHECK)
    for (bool admitted : {false, true})
    {
        for (bool seeded : {false, true})
        {
            History owner;
            history(owner, 64, 64, 1);
            owner.m_previous.time_us = seeded ? 100000 : 0;
            owner.m_samples.m_samples[FORMAL_ESKF_PROOF_SLOT].sample.time_us = owner.m_previous.time_us;
            check_imu_borrowed_input(owner, 110000, admitted);
            ++cases;
        }
    }
#elif defined(IMU_RESET_CHECK)
    for (unsigned length : {0U, 2U, 64U})
    {
        History owner;
        history(owner, length, length, 0);
        // Reset remains legal after a changed allocation, before clearing indices.
        owner.m_samples.m_count = 90;
        owner.m_samples.m_oldest = 99;
        owner.m_samples.m_write = 87;
        check_imu_storage_reset(owner);
        check_imu_storage_reset_owner_frame(owner);
        cases += 2;
    }
#elif defined(IMU_LIFECYCLE_CHECK)
    for (unsigned length : {0U, 2U, 64U})
    {
        for (bool faulted : {false, true})
        {
            for (std::uint64_t time : {89999U, 90000U, 94000U, 94001U})
            {
                History owner;
                history(owner, length, length, 0);
                owner.m_samples.m_samples[0].time_us = 94000;
                owner.m_samples.m_samples[0].start_time_us = 90000;
                owner.m_fault = faulted ? History::Fault::history_loss : History::Fault::none;
                check_imu_completion(owner, time);
                next_index = 0;
                check_imu_reset(owner);
                cases += 2;
            }
        }
    }
#endif
    std::printf("IMU history native cases: %u\n", cases);
}

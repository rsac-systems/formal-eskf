// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/configuration_storage.cpp"
#include <cstdio>
#include <cstdlib>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible storage witness"); }

float nondet_float() { std::abort(); }

namespace storage = configuration_storage_proof;

void fill(storage::Interval & interval, unsigned slot)
{
    interval.time_us = 101 + slot;
    interval.start_time_us = 103 + slot;
    interval.arrival_time_us = 107 + slot;
    interval.hold_period_us = 109 + slot;
    auto & sample = interval.sample;
    sample.time_us = 113 + slot;
    sample.angular_period_us = 127 + slot;
    sample.acceleration_period_us = 131 + slot;
    sample.accelerometer_clipping = 3;
    sample.gyroscope_clipping = 5;
    sample.accelerometer_clipping_available = false;
    sample.source = {137 + slot, 139 + slot, 7, 11};
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.delta_angle_b(axis) = 149. + slot + axis;
        sample.delta_velocity_b(axis) = 151. + slot + axis;
        interval.held_rate.specific_force_b(axis) = 157. + slot + axis;
        interval.held_rate.angular_rate_b(axis) = 163. + slot + axis;
    }
    sample.delta_angle_b(0) = std::numeric_limits<double>::quiet_NaN();
    sample.delta_velocity_b(1) = -0.;
}

void fill(storage::Output::Sample & sample, unsigned slot)
{
    sample.time_us = 167 + slot;
    sample.start_time_us = 173 + slot;
    sample.angular_period_us = 179 + slot;
    startup_proof::Math::sqrt.first = 1.;
    startup_proof::Math::sqrt.calls = 0;
    __ESBMC_assert(storage::Output::quaternion_type::from_coefficients(.5, .5, .5, .5, 1e-6, sample.q_nb) ==
                       formal_eskf::Status::success,
                   "History fixture quaternion is constructible");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        sample.v_n(axis) = 181. + slot + axis;
        sample.p_n(axis) = 191. + slot + axis;
    }
    sample.v_n(0) = std::numeric_limits<double>::quiet_NaN();
    sample.p_n(1) = -0.;
}

template <typename Ring> void reset_cases()
{
    for (std::size_t length :
         {std::size_t{0}, std::size_t{1}, std::size_t{64}, std::numeric_limits<std::size_t>::max()})
    {
        Ring ring(0);
        ring.m_length = length;
        ring.m_count = 7;
        ring.m_oldest = 11;
        ring.m_write = 13;
        for (unsigned slot = 0; slot < session_proof::Layout::imu_capacity; ++slot)
        {
            fill(ring.m_samples[slot], slot);
        }

        storage::check_reset(ring);
        storage::check_reset(ring);
    }
}

int main()
{
    reset_cases<storage::ImuRing>();
    reset_cases<storage::OutputRing>();
    std::puts("Session typed history reset controls: pass");
}

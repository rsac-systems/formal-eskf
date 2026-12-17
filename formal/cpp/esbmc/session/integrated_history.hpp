// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "../imu_accumulation.hpp"
#define private public
#include <formal_eskf/runtime/history/accumulated_imu_history.hpp>
#include <formal_eskf/runtime/session/output_predictor.hpp>
#undef private

namespace integrated_proof
{
using namespace accumulation_proof;
using History = AccumulatedImuHistory<Linalg, capacity, capacity>;
using Predictor = OutputPredictor<Linalg, capacity, true>;
using Ring = RingBuffer<Group, capacity>;
using Sample = Predictor::Sample;
using Snapshots = RingBuffer<Sample, capacity>;
using Fault = History::Fault;
static_assert(capacity == 32 && sizeof(Scalar) == 8);

struct Cursors
{
    std::uint8_t length, count, oldest;
};

template <typename T> void populate(T & ring, Cursors cursors)
{
    __ESBMC_assume(cursors.length >= 2 && cursors.length <= capacity && cursors.count <= cursors.length &&
                   cursors.oldest < cursors.length);
    ring.m_length = cursors.length;
    ring.m_count = cursors.count;
    ring.m_oldest = cursors.oldest;
    unsigned const sum = cursors.oldest + cursors.count;
    ring.m_write = sum < cursors.length ? sum : sum - cursors.length;
}

bool same_interval(Interval const & a, Interval const & b)
{
    return a.time_us == b.time_us && a.start_time_us == b.start_time_us && a.arrival_time_us == b.arrival_time_us &&
           a.hold_period_us == b.hold_period_us && same_input(a.sample, b.sample) &&
           same_vector(a.held_rate.angular_rate_b, b.held_rate.angular_rate_b) &&
           same_vector(a.held_rate.specific_force_b, b.held_rate.specific_force_b);
}

bool same_sample(Sample const & a, Sample const & b)
{
    return a.time_us == b.time_us && a.start_time_us == b.start_time_us && a.angular_period_us == b.angular_period_us &&
           same_vector(a.q_nb.coefficients(), b.q_nb.coefficients()) && same_vector(a.p_n, b.p_n) &&
           same_vector(a.v_n, b.v_n);
}
} // namespace integrated_proof

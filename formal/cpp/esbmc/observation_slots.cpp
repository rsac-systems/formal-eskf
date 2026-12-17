// SPDX-License-Identifier: BSD-3-Clause
#include "contracts.hpp"
#include <formal_eskf/runtime/history/imu_input.hpp>
#include <array>
#include <limits>
#if FORMAL_ESKF_PROOF_SLOT_PROJECTION
// push indexes storage exactly once. Name the accessed element and
// one arbitrary distinct element. All other cells remain present.
// The index and its bounds remain those of the full production array.
// A second access is outside this abstraction and must fail the proof.
namespace std
{
template <typename T, size_t Size> struct ObservedSlots
{
    static_assert(Size > 2);
    T destination, untouched;
    T other[Size - 2];
    inline static size_t index, calls;
#ifdef FORMAL_ESKF_TEST_NATIVE
    void fill(T const & value)
    {
        destination = untouched = value;
        for (auto & cell : other)
            cell = value;
    }
#endif

    T & operator[](size_t i)
    {
        __ESBMC_assert(i < Size && calls == 0, "A push accesses one in-bounds physical slot");
        ++calls;
        index = i;
        return destination;
    }
};
} // namespace std

#define array ObservedSlots
#define private public
#include <formal_eskf/runtime/history/ring_buffer.hpp>
#undef array
#else
#define private public
#endif
#include <formal_eskf/runtime/history/observation_history.hpp>
#undef private

namespace slots
{
using History = formal_eskf::runtime::ObservationHistory<contract_proof::Linalg, 16, 64, 128, 128>;
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
using Record = History::GnssObservation;
constexpr unsigned capacity = 16;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
using Record = History::MagneticObservation;
constexpr unsigned capacity = 64;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 2
using Record = History::BarometerObservation;
constexpr unsigned capacity = 128;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 3
using Record = History::ContextRecord;
constexpr unsigned capacity = 128;
#else
#error "Invalid observation ring"
#endif
using Ring = formal_eskf::runtime::RingBuffer<Record, capacity>;

// Preserve signed zero and NaN classification. Padding and NaN payloads are outside the relation.
template <typename T> unsigned bits(T a, T b)
{
    using Word = std::conditional_t<sizeof(T) == 8, std::uint64_t, std::uint32_t>;
    return static_cast<unsigned>(__builtin_bit_cast(Word, a) == __builtin_bit_cast(Word, b)) |
           (static_cast<unsigned>(std::isnan(a)) & static_cast<unsigned>(std::isnan(b)));
}

unsigned equal(Record const & a, Record const & b)
{
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 3
    return (a.time_us == b.time_us) & (a.land_time_us == b.land_time_us) & (a.vehicle_time_us == b.vehicle_time_us) &
           (a.land_known == b.land_known) & (a.landed == b.landed) & (a.at_rest == b.at_rest) &
           (a.in_ground_effect == b.in_ground_effect) & (a.vehicle_known == b.vehicle_known) & (a.armed == b.armed) &
           (a.fixed_wing == b.fixed_wing);
#else
    auto const & x = a.sample;
    auto const & y = b.sample;
    unsigned ok = (a.time_us == b.time_us) & (a.arrival_time_us == b.arrival_time_us) &
                  (a.half_period_us == b.half_period_us) & (a.residual_delay_us == b.residual_delay_us) &
                  (a.generation == b.generation) & (x.stamp.time_us == y.stamp.time_us) &
                  (x.stamp.source.device_id == y.stamp.source.device_id) &
                  (x.stamp.source.logical_stream_id == y.stamp.source.logical_stream_id) &
                  (x.stamp.source.calibration_count == y.stamp.source.calibration_count);
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
    for (unsigned i = 0; i < 3; ++i)
    {
        ok &= bits(x.velocity_n(i), y.velocity_n(i));
    }
    return ok & bits(x.latitude_deg, y.latitude_deg) & bits(x.longitude_deg, y.longitude_deg) &
           bits(x.altitude_msl_m, y.altitude_msl_m) & bits(x.altitude_ellipsoid_m, y.altitude_ellipsoid_m) &
           bits(x.horizontal_accuracy_m, y.horizontal_accuracy_m) & bits(x.vertical_accuracy_m, y.vertical_accuracy_m) &
           bits(x.speed_accuracy_m_s, y.speed_accuracy_m_s) & bits(x.hdop, y.hdop) & bits(x.vdop, y.vdop) &
           (x.fix_type == y.fix_type) & (x.satellites == y.satellites) & (x.velocity_valid == y.velocity_valid) &
           (x.spoofed == y.spoofed);
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
    for (unsigned i = 0; i < 3; ++i)
    {
        ok &= bits(x.field_b(i), y.field_b(i));
    }
    return ok;
#else
    return ok & bits(x.altitude_m, y.altitude_m);
#endif
#endif
}

#if FORMAL_ESKF_PROOF_SLOT_PROJECTION
void check_push(Ring & ring, Record const & input)
{
    // The four private observation queues always use their full configured length.
    auto const oldest = ring.m_oldest;
    auto const count = ring.m_count;
    __ESBMC_assume(oldest < capacity && count <= capacity);
    auto const write = (oldest + count) % capacity;
    __ESBMC_assume(ring.m_write == write && ring.m_length == capacity);
    using Slots = decltype(ring.m_samples);
    Slots::calls = 0;
    auto const previous = ring.m_samples.untouched;
    auto const saved = input;

    ring.push(input);

    __ESBMC_assert(ring.m_length == capacity && ring.m_write == (write + 1) % capacity &&
                       ring.m_oldest == (oldest + (count == capacity)) % capacity &&
                       ring.m_count == (count == capacity ? capacity : count + 1),
                   "Advance the oldest record only on overwrite and wrap at capacity");
    __ESBMC_assert(equal(input, saved), "Preserve the supplied record");
    __ESBMC_assert(Slots::calls == 1 && Slots::index == write, "Write at the admitted physical cursor");
    __ESBMC_assert(equal(ring.m_samples.destination, saved) & equal(ring.m_samples.untouched, previous),
                   "Copy the complete record into exactly the next physical slot");
}
#endif
} // namespace slots

#if FORMAL_ESKF_PROOF_SLOT_PROJECTION
void verify_observation_push(slots::Ring ring, slots::Record input) { slots::check_push(ring, input); }

#else
void verify_observation_alias(slots::Ring ring, unsigned watched, unsigned index)
{
    __ESBMC_assume(watched < slots::capacity && index < slots::capacity);
    __ESBMC_assert((&ring.m_samples[watched] == &ring.m_samples[index]) == (index == watched),
                   "Physical array references alias exactly for equal indices");
}

void verify_observation_reset(slots::Ring ring)
{
    __ESBMC_assume(ring.m_length == slots::capacity);
    ring.reset();
    __ESBMC_assert(ring.m_count == 0 && ring.m_write == 0 && ring.m_oldest == 0 && ring.m_length == slots::capacity,
                   "Restart at slot zero without changing capacity");
    for (unsigned i = 0; i < slots::capacity; ++i)
    {
        __ESBMC_assert(slots::equal(ring.m_samples[i], slots::Record{}), "Clear active and inactive records");
    }
}

#endif

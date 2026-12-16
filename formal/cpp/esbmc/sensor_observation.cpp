// SPDX-License-Identifier: BSD-3-Clause
#include "contracts.hpp"
#include <formal_eskf/runtime/history/imu_input.hpp>
#include <array>
#include <limits>
#define private public
#include <formal_eskf/runtime/history/observation_history.hpp>
#undef private

namespace sensor_proof
{
using namespace contract_proof;
using History = formal_eskf::runtime::ObservationHistory<Linalg, 16, 64, 128, 128>;
using Source = History::Source;
using Timeline = History::Timeline;
using Decision = History::Admission;
using Limits = History::Limits;

#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
using Sample = History::GnssSample;
using Record = History::GnssObservation;
constexpr unsigned capacity = 16;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
using Sample = History::MagneticSample;
using Record = History::MagneticObservation;
constexpr unsigned capacity = 64;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 2
using Sample = History::BarometerSample;
using Record = History::BarometerObservation;
constexpr unsigned capacity = 128;
#else
#error "Unknown observation source"
#endif

using Ring = formal_eskf::runtime::RingBuffer<Record, capacity>;

struct Handoff
{
    Ring const * destination;
    unsigned resets, pushes;
    Record record;
};

Handoff handoff;

bool equal(Source a, Source b)
{
    return a.device_id == b.device_id && a.logical_stream_id == b.logical_stream_id &&
           a.calibration_count == b.calibration_count;
}

bool equal(Timeline const & a, Timeline const & b)
{
    return equal(a.source, b.source) && a.sample_time_us == b.sample_time_us &&
           a.arrival_time_us == b.arrival_time_us && a.admitted_time_us == b.admitted_time_us &&
           a.selection_time_us == b.selection_time_us && a.generation == b.generation;
}

bool equal(double a, double b)
{
    return (a == b && (a != 0 || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

bool equal(Sample const & a, Sample const & b)
{
    if (a.stamp.time_us != b.stamp.time_us || !equal(a.stamp.source, b.stamp.source))
    {
        return false;
    }
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
    return equal(a.latitude_deg, b.latitude_deg) && equal(a.longitude_deg, b.longitude_deg) &&
           equal(a.altitude_msl_m, b.altitude_msl_m) && equal(a.altitude_ellipsoid_m, b.altitude_ellipsoid_m) &&
           same_vector(a.velocity_n, b.velocity_n) && same(a.horizontal_accuracy_m, b.horizontal_accuracy_m) &&
           same(a.vertical_accuracy_m, b.vertical_accuracy_m) && same(a.speed_accuracy_m_s, b.speed_accuracy_m_s) &&
           same(a.hdop, b.hdop) && same(a.vdop, b.vdop) && a.fix_type == b.fix_type && a.satellites == b.satellites &&
           a.velocity_valid == b.velocity_valid && a.spoofed == b.spoofed;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
    return same_vector(a.field_b, b.field_b);
#else
    return equal(a.altitude_m, b.altitude_m);
#endif
}

// Compare logical streams by stream ID. Only two physical sources use
// device IDs. Calibration changes separate successive generations in both.
bool changed(Source old, Source next)
{
    return old.logical_stream_id != next.logical_stream_id || old.calibration_count != next.calibration_count ||
           (!old.logical_stream_id && old.device_id != next.device_id);
}

struct Expected
{
    Timeline timeline;
    std::uint64_t effective;
    bool replaced;
};

Decision decide(Expected & e, History::SourceStamp stamp, std::uint64_t now, std::uint64_t seed, std::uint64_t latest,
                std::uint32_t max_age, Limits limits, std::uint32_t half, bool valid)
{
    if (!seed)
    {
        return Decision::not_ready;
    }
    auto & t = e.timeline;
    auto const raw = stamp.time_us;
    if (!raw || raw > now || latest > now || t.arrival_time_us > now)
    {
        return Decision::invalid_time;
    }
    t.arrival_time_us = now;
    if (raw <= t.sample_time_us)
    {
        return Decision::out_of_order;
    }
    e.replaced = changed(t.source, stamp.source);
    t.generation += e.replaced;
    t.source = stamp.source;
    t.sample_time_us = raw;
    if (!t.source.logical_stream_id && !t.source.device_id)
    {
        return Decision::invalid_source;
    }
    if (!valid)
    {
        return Decision::invalid_measurement;
    }
    if (now - raw >= limits.arrival_age_us)
    {
        return Decision::stale;
    }
    if (now - latest >= max_age)
    {
        return Decision::imu_stale;
    }
    if (raw <= half || raw - half <= limits.delay_us)
    {
        return Decision::offset_underflow;
    }
    e.effective = raw - half - limits.delay_us;
    if (e.effective <= seed)
    {
        return Decision::before_seed;
    }
    auto const last = t.admitted_time_us;
    if (last && (e.effective <= last || e.effective - last < limits.spacing_us))
    {
        return Decision::too_fast;
    }
    t.admitted_time_us = e.effective;
    return Decision::queued;
}
} // namespace sensor_proof

// The boundary is the typed handoff to the ring. No slot or payload is
// read back here. Only the post-reset count is needed by the caller.
namespace formal_eskf::runtime
{
using namespace sensor_proof;

template <> void RingBuffer<Record, capacity>::reset()
{
    // Native fixtures construct empty rings before starting observation.
    if (handoff.destination)
    {
        __ESBMC_assert(this == handoff.destination && !handoff.pushes, "Retire the old source before any new write");
        ++handoff.resets;
    }
    m_count = 0;
}

template <> void RingBuffer<Record, capacity>::push(Record const & value)
{
    __ESBMC_assert(this == handoff.destination, "Write only the selected observation queue");
    ++handoff.pushes;
    handoff.record = value;
}
} // namespace formal_eskf::runtime

using namespace sensor_proof;

void check_observation(History & owner, Sample input, std::uint64_t now, Status conversion)
{
    auto const seed = owner.m_seed_time_us;
    auto const latest = owner.m_latest_time_us;
    auto const receipt = owner.m_barometer_push_time_us;
    auto const & t = owner.m_timing;
    auto const & c = owner.m_configuration;
    auto const g = owner.m_gnss_time;
    auto const m = owner.m_magnetic_time;
    auto const b = owner.m_barometer_time;
    auto const s = input;
    auto const mean = owner.m_average_period_us;
    constexpr auto maximum = std::numeric_limits<std::uint32_t>::max();
    __ESBMC_assume(mean >= 1 && mean <= maximum);
    auto const half = static_cast<std::uint32_t>(mean) / 2U;
    __ESBMC_assert(owner.half_period_us() == half && half <= maximum / 2U, "Use the represented mean half period");
    __ESBMC_assert(History::valid_seed_source(input.stamp, seed) ==
                       (s.stamp.time_us <= seed && (!s.stamp.source.device_id || s.stamp.time_us > 0)),
                   "Physical seed sources require a nonzero watermark no later than the seed");
    __ESBMC_assert(input.stamp.source.matches(g.source) == !changed(g.source, s.stamp.source),
                   "Stream identity and calibration select the generation");
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
    auto & ring = owner.m_gnss;
    auto & selected = owner.m_gnss_time;
    Limits limits{c.gnss_delay_us, t.imu.gnss_arrival_age_us, t.gnss_spacing_us};
    bool const valid = true;
    (void)conversion;
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
    auto & ring = owner.m_magnetic;
    auto & selected = owner.m_magnetic_time;
    Limits limits{c.magnetic_delay_us, t.imu.magnetic_arrival_age_us, t.magnetic_spacing_us};
    bool const valid = !s.stamp.source.logical_stream_id;
    (void)conversion;
#else
    auto & ring = owner.m_barometer;
    auto & selected = owner.m_barometer_time;
    Limits limits{c.barometer_delay_us, t.imu.barometer_arrival_age_us, t.barometer_spacing_us};
    bool const valid =
        !s.stamp.source.logical_stream_id && conversion == Status::success && std::isfinite(s.altitude_m);
#endif
    auto const before = selected;
    auto const count = ring.entries();
    __ESBMC_assume(ring.get_length() == capacity && count <= capacity);
    Expected e{before, 0, false};
    auto const decision = decide(e, s.stamp, now, seed, latest, t.imu.maximum_age_us, limits, half, valid);
    handoff = {&ring, 0, 0, {}};
#if FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0
    auto const result = owner.push_gnss(input, now);
#elif FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1
    auto const result = owner.push_magnetic(input, now);
#else
    auto const result = owner.push_barometer(input, now, conversion);
#endif
    bool const queued = decision == Decision::queued;
    __ESBMC_assert(result.decision == decision && result.source_changed == e.replaced && equal(selected, e.timeline),
                   "Clock and source admission preserves independent raw and admitted watermarks");
    __ESBMC_assert(before.generation > before.sample_time_us || selected.generation <= selected.sample_time_us,
                   "Monotone raw time bounds the generation from a valid seed");
    __ESBMC_assert(handoff.resets == unsigned(e.replaced) && result.source_discarded == (e.replaced ? count : 0) &&
                       result.overwritten == (queued && !e.replaced && count == capacity) &&
                       handoff.pushes == unsigned(queued),
                   "A replacement retires old records even on rejection and only admitted inputs write");
    if (queued)
    {
        auto const & r = handoff.record;
        __ESBMC_assert(r.time_us == e.effective && r.arrival_time_us == now && r.residual_delay_us == limits.delay_us &&
                           r.half_period_us == half && r.generation == e.timeline.generation && equal(r.sample, s),
                       "Queue the full typed sample with original time and distinct receipt and fusion epochs");
    }
    auto const next_receipt =
        FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 2 ? (queued ? latest : (e.replaced ? 0 : receipt)) : receipt;
    __ESBMC_assert(owner.m_barometer_push_time_us == next_receipt,
                   "Only queued barometer samples record the IMU epoch");
    __ESBMC_assert(equal(input, s) && owner.m_seed_time_us == seed && owner.m_latest_time_us == latest &&
                       owner.m_average_period_us == mean &&
                       (FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 0 || equal(owner.m_gnss_time, g)) &&
                       (FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 1 || equal(owner.m_magnetic_time, m)) &&
                       (FORMAL_ESKF_PROOF_OBSERVATION_SOURCE == 2 || equal(owner.m_barometer_time, b)),
                   "Preserve the sample, IMU clocks and unrelated timelines");
    handoff.destination = nullptr;
}
#ifndef FORMAL_ESKF_TEST_NATIVE
void verify_sensor_observation(History owner, Sample input, std::uint64_t now, Status conversion)
{
    check_observation(owner, input, now, conversion);
}

int main() { return 0; }
#endif

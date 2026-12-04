// SPDX-License-Identifier: BSD-3-Clause

#define private public
#include <formal_eskf/linalg/matrix.hpp>
#undef private
#include "support.hpp"

#ifndef FORMAL_ESKF_PROOF_OLDEST
#define FORMAL_ESKF_PROOF_OLDEST 0
#endif

// Execute the real caller, history view and ring accessors. Only the terminal
// prediction body is cut: the claim ends at its entry, not at its return.
namespace imu_handoff_proof
{
using namespace session_proof;
using History = Session::imu_history_type;
using Interval = History::interval_type;
static_assert(FORMAL_ESKF_PROOF_OLDEST < Layout::imu_capacity);
static_assert(Layout::barometer_aiding && Layout::gravity_aiding && Layout::magnetic_model && !Layout::ground_effect &&
              ESKF_ZUPT == 1 && profile::input_period_us == 4000);

enum IntegerField : std::size_t
{
    interval_time,
    interval_start,
    interval_hold,
    input_time,
    angular_period,
    acceleration_period,
    accelerometer_clipping,
    gyroscope_clipping,
    accelerometer_id,
    gyroscope_id,
    accelerometer_calibration,
    gyroscope_calibration,
    arrival_time,
    integer_fields
};

enum VectorOffset : std::size_t
{
    angle = 0,
    velocity = 3,
    force = 6,
    rate = 9,
    coefficients = 12
};

// Scalar snapshots avoid nested aggregate assignments in the oracle.
std::size_t old_length, old_count, old_oldest, old_write;
formal_eskf::runtime::TimingConfiguration old_configuration;
formal_eskf::runtime::ImuTiming old_timing;
Input old_previous;
// Full physical storage is observed through flat homogeneous arrays. No copied
// interval is selected through a symbolic aggregate address in the oracle.
std::uint64_t old_integers[Layout::imu_capacity][integer_fields];
bool old_clipping_available[Layout::imu_capacity];
Scalar old_values[Layout::imu_capacity][coefficients];
History::Fault old_history_fault;
std::uint64_t old_fusion, old_time, old_covariance_time, old_completed, old_errors, old_faults;
Session::Phase old_phase;
Operation old_failure_operation;
Status old_failure_status;
bool old_fault;
Session * owner;
Interval const * expected;
unsigned prediction_calls;

// All reads are bounded and pure. Eager predicates avoid symbolic path merges
// in the oracle while retaining the existing signed-zero/NaN frame relation.
bool same_sample(Input const & a, Input const & b)
{
    bool equal =
        (a.time_us == b.time_us) & (a.angular_period_us == b.angular_period_us) &
        (a.acceleration_period_us == b.acceleration_period_us) &
        (a.accelerometer_clipping == b.accelerometer_clipping) & (a.gyroscope_clipping == b.gyroscope_clipping) &
        (a.accelerometer_clipping_available == b.accelerometer_clipping_available) &
        (a.source.accelerometer_id == b.source.accelerometer_id) & (a.source.gyroscope_id == b.source.gyroscope_id) &
        (a.source.accelerometer_calibration == b.source.accelerometer_calibration) &
        (a.source.gyroscope_calibration == b.source.gyroscope_calibration);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        equal &= imu_proof::same(a.delta_angle_b(axis), b.delta_angle_b(axis));
        equal &= imu_proof::same(a.delta_velocity_b(axis), b.delta_velocity_b(axis));
    }
    return equal;
}

void capture_storage()
{
    auto const & ring = owner->m_imu_history.m_samples;
    for (std::size_t slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        auto const & interval = ring.m_samples[slot];
        auto const & sample = interval.sample;
        old_integers[slot][interval_time] = interval.time_us;
        old_integers[slot][interval_start] = interval.start_time_us;
        old_integers[slot][interval_hold] = interval.hold_period_us;
        old_integers[slot][arrival_time] = interval.arrival_time_us;
        old_integers[slot][input_time] = sample.time_us;
        old_integers[slot][angular_period] = sample.angular_period_us;
        old_integers[slot][acceleration_period] = sample.acceleration_period_us;
        old_integers[slot][accelerometer_clipping] = sample.accelerometer_clipping;
        old_integers[slot][gyroscope_clipping] = sample.gyroscope_clipping;
        old_integers[slot][accelerometer_id] = sample.source.accelerometer_id;
        old_integers[slot][gyroscope_id] = sample.source.gyroscope_id;
        old_integers[slot][accelerometer_calibration] = sample.source.accelerometer_calibration;
        old_integers[slot][gyroscope_calibration] = sample.source.gyroscope_calibration;
        old_clipping_available[slot] = sample.accelerometer_clipping_available;
        old_values[slot][angle + 0] = sample.delta_angle_b.m_storage.values.head;
        old_values[slot][angle + 1] = sample.delta_angle_b.m_storage.values.tail.head;
        old_values[slot][angle + 2] = sample.delta_angle_b.m_storage.values.tail.tail.head;
        old_values[slot][velocity + 0] = sample.delta_velocity_b.m_storage.values.head;
        old_values[slot][velocity + 1] = sample.delta_velocity_b.m_storage.values.tail.head;
        old_values[slot][velocity + 2] = sample.delta_velocity_b.m_storage.values.tail.tail.head;
        old_values[slot][force + 0] = interval.held_rate.specific_force_b.m_storage.values.head;
        old_values[slot][force + 1] = interval.held_rate.specific_force_b.m_storage.values.tail.head;
        old_values[slot][force + 2] = interval.held_rate.specific_force_b.m_storage.values.tail.tail.head;
        old_values[slot][rate + 0] = interval.held_rate.angular_rate_b.m_storage.values.head;
        old_values[slot][rate + 1] = interval.held_rate.angular_rate_b.m_storage.values.tail.head;
        old_values[slot][rate + 2] = interval.held_rate.angular_rate_b.m_storage.values.tail.tail.head;
    }
}

void check_storage()
{
    auto const & ring = owner->m_imu_history.m_samples;
    bool preserved = true;
    for (std::size_t slot = 0; slot < Layout::imu_capacity; ++slot)
    {
        auto const & interval = ring.m_samples[slot];
        auto const & sample = interval.sample;
        bool equal = (interval.time_us == old_integers[slot][interval_time]) &
                     (interval.start_time_us == old_integers[slot][interval_start]) &
                     (interval.hold_period_us == old_integers[slot][interval_hold]) &
                     (interval.arrival_time_us == old_integers[slot][arrival_time]) &
                     (sample.time_us == old_integers[slot][input_time]) &
                     (sample.angular_period_us == old_integers[slot][angular_period]) &
                     (sample.acceleration_period_us == old_integers[slot][acceleration_period]) &
                     (sample.accelerometer_clipping == old_integers[slot][accelerometer_clipping]) &
                     (sample.gyroscope_clipping == old_integers[slot][gyroscope_clipping]) &
                     (sample.source.accelerometer_id == old_integers[slot][accelerometer_id]) &
                     (sample.source.gyroscope_id == old_integers[slot][gyroscope_id]) &
                     (sample.source.accelerometer_calibration == old_integers[slot][accelerometer_calibration]) &
                     (sample.source.gyroscope_calibration == old_integers[slot][gyroscope_calibration]) &
                     (sample.accelerometer_clipping_available == old_clipping_available[slot]);
        equal &= imu_proof::same(sample.delta_angle_b.m_storage.values.head, old_values[slot][angle + 0]);
        equal &= imu_proof::same(sample.delta_angle_b.m_storage.values.tail.head, old_values[slot][angle + 1]);
        equal &= imu_proof::same(sample.delta_angle_b.m_storage.values.tail.tail.head, old_values[slot][angle + 2]);
        equal &= imu_proof::same(sample.delta_velocity_b.m_storage.values.head, old_values[slot][velocity + 0]);
        equal &= imu_proof::same(sample.delta_velocity_b.m_storage.values.tail.head, old_values[slot][velocity + 1]);
        equal &=
            imu_proof::same(sample.delta_velocity_b.m_storage.values.tail.tail.head, old_values[slot][velocity + 2]);
        equal &=
            imu_proof::same(interval.held_rate.specific_force_b.m_storage.values.head, old_values[slot][force + 0]);
        equal &= imu_proof::same(interval.held_rate.specific_force_b.m_storage.values.tail.head,
                                 old_values[slot][force + 1]);
        equal &= imu_proof::same(interval.held_rate.specific_force_b.m_storage.values.tail.tail.head,
                                 old_values[slot][force + 2]);
        equal &= imu_proof::same(interval.held_rate.angular_rate_b.m_storage.values.head, old_values[slot][rate + 0]);
        equal &=
            imu_proof::same(interval.held_rate.angular_rate_b.m_storage.values.tail.head, old_values[slot][rate + 1]);
        equal &= imu_proof::same(interval.held_rate.angular_rate_b.m_storage.values.tail.tail.head,
                                 old_values[slot][rate + 2]);
        preserved &= equal;
    }
    __ESBMC_assert(preserved, "IMU handoff preserves every physical interval including inactive slots");
}

void check_history()
{
    auto const & history = owner->m_imu_history;
    auto const & ring = history.m_samples;
    __ESBMC_assert(ring.m_length == old_length && ring.m_count == old_count && ring.m_oldest == old_oldest &&
                       ring.m_write == old_write && history.m_fault == old_history_fault &&
                       history.m_fusion_time_us == old_fusion &&
                       imu_proof::same_configuration(history.m_configuration, old_configuration) &&
                       imu_proof::same_timing(history.m_timing, old_timing) &&
                       same_sample(history.m_previous, old_previous),
                   "IMU handoff preserves complete history metadata and retained input");
    check_storage();
    __ESBMC_assert(owner->m_time_us == old_time && owner->m_covariance_time_us == old_covariance_time &&
                       owner->m_completed_fusion_us == old_completed && owner->m_phase == old_phase,
                   "IMU handoff does not advance epochs or phase before prediction");
}

void check_fault()
{
    bool const invalid_phase = !old_fault && old_phase != Session::Phase::idle;
    __ESBMC_assert(owner->m_operation == Operation::fusion_sequence && owner->m_fault == (old_fault || invalid_phase) &&
                       owner->m_statistics.errors == old_errors + invalid_phase &&
                       owner->m_fault_count == old_faults + invalid_phase &&
                       owner->m_failure_operation ==
                           (invalid_phase ? Operation::fusion_sequence : old_failure_operation) &&
                       owner->m_failure_status == (invalid_phase ? Status::out_of_range : old_failure_status),
                   "IMU handoff retains first fault and latches a refused phase exactly once");
}
} // namespace imu_handoff_proof

namespace formal_eskf::runtime
{
template <> void imu_handoff_proof::Session::predict_and_fuse(imu_handoff_proof::Interval const & interval)
{
    using namespace imu_handoff_proof;
    __ESBMC_assert(this == owner && expected != nullptr && &interval == expected && prediction_calls++ == 0,
                   "IMU handoff forwards the exact oldest eligible stored interval once");
    check_fault();
    check_history();
    // No assertion about the session after this terminal call is supported by
    // this stub. Numerical/phase effects belong to session-prediction.
}
} // namespace formal_eskf::runtime

namespace imu_handoff_proof
{
void check(Session & session)
{
    auto const & history = session.m_imu_history;
    auto const & ring = history.m_samples;
    owner = &session;
    old_length = ring.m_length;
    old_count = ring.m_count;
    old_oldest = ring.m_oldest;
    old_write = ring.m_write;
    old_configuration = history.m_configuration;
    old_timing = history.m_timing;
    old_previous = history.m_previous;
    capture_storage();
    old_history_fault = history.m_fault;
    old_fusion = history.m_fusion_time_us;
    old_time = session.m_time_us;
    old_covariance_time = session.m_covariance_time_us;
    old_completed = session.m_completed_fusion_us;
    old_errors = session.m_statistics.errors;
    old_faults = session.m_fault_count;
    old_phase = session.m_phase;
    old_failure_operation = session.m_failure_operation;
    old_failure_status = session.m_failure_status;
    old_fault = session.m_fault;

    bool const eligible = !old_fault && old_phase == Session::Phase::idle && history.m_fault == History::Fault::none &&
                          ring.m_length != 0 && ring.m_count == ring.m_length &&
                          ring.m_samples[ring.m_oldest].time_us > history.m_fusion_time_us;
    expected = eligible ? &ring.m_samples[ring.m_oldest] : nullptr;
    prediction_calls = 0;

    session.begin_fusion();
    __ESBMC_assert(prediction_calls == unsigned(eligible),
                   "IMU handoff predicts exactly when caller and actual history permit it");
    if (!eligible)
    {
        check_fault();
        check_history();
    }
}
} // namespace imu_handoff_proof

void verify_session_imu_handoff(session_proof::Session session, unsigned char length, unsigned char count)
{
    // The union of all 64 oldest-slot partitions covers every valid metadata
    // tuple. Actual capacity and all timestamp/IEEE payload domains are retained.
    constexpr std::size_t oldest = FORMAL_ESKF_PROOF_OLDEST;
    __ESBMC_assume(length <= session_proof::Layout::imu_capacity && count <= length &&
                   (length == 0 ? oldest == 0 : oldest < length));
    auto & ring = session.m_imu_history.m_samples;
    ring.m_length = length;
    ring.m_count = count;
    ring.m_oldest = oldest;
    auto const sum = oldest + count;
    ring.m_write = sum < length ? sum : sum - length;
    imu_handoff_proof::check(session);
}

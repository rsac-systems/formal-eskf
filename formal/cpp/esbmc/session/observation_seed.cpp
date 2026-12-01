// SPDX-License-Identifier: BSD-3-Clause

#include "context_seed_storage.hpp"

using namespace session_proof;
using namespace context_seed_storage;

namespace
{
bool same_identity(Observations::Source const & a, Observations::Source const & b)
{
    return a.device_id == b.device_id && a.calibration_count == b.calibration_count &&
           a.logical_stream_id == b.logical_stream_id;
}

bool same_source_stamp(Observations::SourceStamp const & a, Observations::SourceStamp const & b)
{
    return a.time_us == b.time_us && same_identity(a.source, b.source);
}

void check_timeline(Observations::Timeline const & after, Observations::Timeline const & before,
                    Observations::SourceStamp const & input, bool accepted)
{
    __ESBMC_assert(
        (accepted ? same_identity(after.source, input.source) : same_identity(after.source, before.source)) &&
            after.sample_time_us == (accepted ? input.time_us : before.sample_time_us) &&
            after.arrival_time_us == (accepted ? 0 : before.arrival_time_us) &&
            after.admitted_time_us == (accepted ? 0 : before.admitted_time_us) &&
            after.selection_time_us == (accepted ? 0 : before.selection_time_us) &&
            after.generation == (accepted ? 0 : before.generation),
        "Observation seed publishes the declared source watermark and clears every unsupplied clock/generation");
}
} // namespace

void check_session_observation_seed(Observations & owner, Observations::Seed initial)
{
    __ESBMC_assume(owner.m_context.m_length == Layout::context_capacity && owner.m_context.m_count == 0 &&
                   owner.m_context.m_oldest == 0 && owner.m_context.m_write == 0);
    auto const before_gnss = owner.m_gnss_time;
    auto const before_magnetic = owner.m_magnetic_time;
    auto const before_barometer = owner.m_barometer_time;
    auto const seed_time = owner.m_seed_time_us;
    auto const latest_time = owner.m_latest_time_us;
    auto const fusion_time = owner.m_fusion_time_us;
    auto const advanced = owner.m_advanced_at_us;
    auto const barometer_push = owner.m_barometer_push_time_us;
    auto const average = owner.m_average_period_us;
    auto const old_record = owner.m_context.m_samples[0];
    auto const supplied = initial;
    auto const epoch = initial.context.time_us;
    bool const sources = initial.gnss.time_us <= epoch && initial.magnetic.time_us <= epoch &&
                         initial.barometer.time_us <= epoch &&
                         (initial.gnss.source.device_id == 0 || initial.gnss.time_us != 0) &&
                         (initial.magnetic.source.device_id == 0 || initial.magnetic.time_us != 0) &&
                         (initial.barometer.source.device_id == 0 || initial.barometer.time_us != 0);
    bool const accepted = owner.m_configured && seed_time == 0 && epoch != 0 && sources;
    expected_ring = &owner.m_context;
    pushes = 0;
    expected_record = {};
    expected_record.time_us = epoch;
    if (initial.context.land.time_us > 0 && initial.context.land.time_us <= epoch)
    {
        expected_record.land_time_us = initial.context.land.time_us;
        expected_record.land_known = initial.context.land.known;
        expected_record.landed = initial.context.land.landed;
        expected_record.at_rest = initial.context.land.at_rest;
        expected_record.in_ground_effect = initial.context.land.in_ground_effect;
    }
    if (initial.context.vehicle.time_us > 0 && initial.context.vehicle.time_us <= epoch)
    {
        expected_record.vehicle_time_us = initial.context.vehicle.time_us;
        expected_record.vehicle_known = initial.context.vehicle.known;
        expected_record.armed = initial.context.vehicle.armed;
        expected_record.fixed_wing = initial.context.vehicle.fixed_wing;
    }

    bool const result = owner.seed(initial);
    __ESBMC_assert(
        result == accepted && pushes == static_cast<unsigned>(accepted) &&
            owner.m_seed_time_us == (accepted ? epoch : seed_time) &&
            owner.m_latest_time_us == (accepted ? epoch : latest_time) &&
            owner.m_fusion_time_us == (accepted ? epoch : fusion_time),
        "Observation seed accepts only a configured unseeded owner and admissible common-epoch source stamps");
    if (accepted)
    {
        __ESBMC_assert(same_record(owner.m_context.m_samples[0], expected_record),
                       "Observation seed retains the complete stored context");
    }
    else
    {
        __ESBMC_assert(same_record(owner.m_context.m_samples[0], old_record),
                       "Rejected observation seed retains the old context storage");
    }
    check_timeline(owner.m_gnss_time, before_gnss, initial.gnss, accepted);
    check_timeline(owner.m_magnetic_time, before_magnetic, initial.magnetic, accepted);
    check_timeline(owner.m_barometer_time, before_barometer, initial.barometer, accepted);
    __ESBMC_assert(owner.m_advanced_at_us == advanced && owner.m_barometer_push_time_us == barometer_push &&
                       same(owner.m_average_period_us, average),
                   "Seeding does not invent fusion completion, sensor receipt or a new period estimate");
    __ESBMC_assert(same_context(initial.context, supplied.context) && same_source_stamp(initial.gnss, supplied.gnss) &&
                       same_source_stamp(initial.magnetic, supplied.magnetic) &&
                       same_source_stamp(initial.barometer, supplied.barometer),
                   "Observation seed retains every field of the supplied context and source stamps");
}

void verify_session_observation_seed(Observations owner, Observations::Seed initial)
{
    check_session_observation_seed(owner, initial);
}

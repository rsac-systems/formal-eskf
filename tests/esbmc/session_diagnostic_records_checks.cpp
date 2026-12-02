// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/diagnostic_records.cpp"
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible session reporting witness"); }

float nondet_float() { std::abort(); }

namespace
{
void seed(session_proof::Session & owner)
{
    using namespace reporting_proof;

    owner.m_time_us = 71;
    owner.m_session_id = 73;
    owner.m_frame_epoch = 79;
    owner.m_evaluation_order = 83;
    owner.m_delayed_imu_arrival_us = 89;
    owner.m_gravity_source = {17, 19, 2, 3};
    owner.m_gravity_clipping_available = true;
    owner.m_gnss.input = {43, 47, 53, 59, {}, 61};
    owner.m_gnss.input.sample.stamp = {41, {5, 7, 11}};
    owner.m_barometer.time_us = 23;
    owner.m_barometer.arrival_time_us = 29;
    owner.m_barometer.generation = 31;
    owner.m_barometer.sample.stamp = {37, {13, 17, 19}};
    for (unsigned i = 0; i < 6; ++i)
    {
        auto & d = owner.m_reports[i];
        d.epoch = {101 + i, 103 + i, 107 + i, 109 + i, 113 + i, 127 + i,
                   131 + i, 137 + i, 139 + i, 149 + i, 151 + i, static_cast<std::uint8_t>(i + 1)};
        d.counts = {157 + i, 163 + i, 167 + i, 173 + i, 179 + i, 181 + i, 191 + i};
        d.reset = {d.epoch, Status::out_of_range, true, true};
        d.outcome = Outcome::corrected;
        d.status = Status::non_finite_input;
        d.transaction_status = Status::domain_error;
        d.gate_valid = d.innovation_limited = true;
        d.dimension = 3;
        d.last_correction_us = 193 + i;
        d.last_reset_us = 197 + i;
        d.innovation = {-0., 199. + i, std::numeric_limits<double>::quiet_NaN()};
        d.variance = {211., 223., 227.};
        d.test_ratio = {229., 233., 239.};
        d.fusion_innovation = {241., 251., 257.};
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        auto & a = owner.m_admissions[i];
        a.input = {263 + i, {269 + i, static_cast<std::uint8_t>(i + 1), static_cast<std::uint8_t>(11 + i)}};
        a.result = {Admission::too_fast, true, 277 + i, true};
        a.arrival_time_us = 281 + i;
        a.attempts = 283 + i;
        a.accepted = 293 + i;
        a.rejected = 307 + i;
        a.selected = 311 + i;
        a.superseded = 313 + i;
        a.expired = 317 + i;
        a.source_discarded = 331 + i;
        a.overflow = 337 + i;
    }
    owner.m_gnss_quality_epoch = owner.m_reports[0].epoch;
    owner.m_magnetic_quality_epoch = owner.m_reports[5].epoch;
    owner.m_gnss_quality_evaluated = owner.m_magnetic_quality_evaluated = true;
    owner.m_gnss_selection = Session::QualitySelection::evaluated;
    owner.m_diagnostic_gnss_quality = {formal_eskf::runtime::GnssQualityDecision::accepted,
                                       Status::domain_error,
                                       {true, true, true, true, true, true, true, true, true, true},
                                       true,
                                       true,
                                       true,
                                       -0.,
                                       3.,
                                       5.,
                                       7.,
                                       11,
                                       13};
    owner.m_diagnostic_magnetic_quality = {Status::domain_error,           true, true, true, true, true,
                                           {true, true, true, true, true}, -0.,  17.,  19.,  23.};
    owner.m_statistics = {2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41};
    for (unsigned i = 0; i < 3; ++i)
    {
        owner.m_innovations.velocity[i] = {true, true, true, 43 + i, -0., 47. + i};
        owner.m_innovations.magnetic[i] = {true, true, true, 53 + i, 59. + i, 61. + i};
        if (i < 2)
        {
            owner.m_innovations.position[i] = {true, true, true, 67 + i, 71. + i, 73. + i};
            owner.m_innovations.height[i] = {79 + i, 83. + i, 89. + i, true, true, true, true};
        }
    }
    owner.m_innovations.clear_height = true;
}
} // namespace

int main()
{
    using namespace reporting_proof;
    Session baseline{session_proof::profile::session_parameters<Session>()};
    seed(baseline);
    for (bool wrap : {false, true})
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
        seed(owner);
        if (wrap)
            owner.m_evaluation_order = std::numeric_limits<std::uint64_t>::max();
        epoch(owner, baseline.m_gnss.input);
        epoch(owner, baseline.m_magnetic.input);
        epoch(owner, baseline.m_barometer);
        session_proof::Input input{};
        input.time_us = 1001;
        input.source = {101, 103, 5, 7};
        gravity(owner, input, 10000, wrap);
        auto const pending = owner.m_innovations;
        auto const first = owner.take_innovations();
        consume(owner);
        check_events(first, pending);
        check_events(owner.m_innovations, Session::Innovations{});
        for (unsigned source = 0; source < 3; ++source)
        {
            for (auto decision : {Selection::not_ready, Selection::repeated, Selection::empty, Selection::selected})
            {
                seed(owner);
                selection(owner, source, {decision, wrap ? std::numeric_limits<std::size_t>::max() : 17});
            }
            for (auto decision :
                 {Admission::queued, Admission::not_ready, Admission::invalid_time, Admission::out_of_order,
                  Admission::invalid_source, Admission::stale, Admission::imu_stale, Admission::offset_underflow,
                  Admission::before_seed, Admission::too_fast, Admission::invalid_measurement})
            {
                for (bool changed : {false, true})
                {
                    seed(owner);
                    admission(owner, source, {401, {409, 7, 19}}, 421,
                              {decision, changed, wrap ? std::numeric_limits<std::size_t>::max() : 19, wrap});
                }
            }
        }
    }
    for (unsigned choices = 0; choices < 512; ++choices)
    {
        Session owner{session_proof::profile::session_parameters<Session>()};
        seed(owner);
        owner.m_failure_status = Status::non_finite_result;
        Session::height_type::Result result{};
        result.status = (choices & 1) ? Status::domain_error : Status::success;
        for (unsigned source = 0; source < 2; ++source)
        {
            auto & e = result.evidence[source];
            unsigned bits = choices >> (1 + 3 * source);
            e.evaluated = bits & 1;
            e.reset_attempted = bits & 2;
            e.reset_status = (bits & 4) ? Status::success : Status::out_of_range;
            e.limited = true;
            e.fusion_innovation = source ? -0. : 13.;
            e.fusion.status = Status::domain_error;
            e.fusion.diagnostics_valid = choices & 128;
            e.fusion.decision = static_cast<formal_eskf::runtime::FusionDecision>(choices % 3);
            e.fusion.innovation(0) = source ? 17. : 19.;
            e.fusion.innovation_variance(0) = 23.;
            e.fusion.test_ratio(0) = 29.;
        }
        for (unsigned group = 0; group < 6; ++group)
        {
            seed(owner);
            height(owner, result, choices & 256, group);
        }
    }
    for (bool reset : {false, true})
    {
        auto event = baseline.m_innovations.position[0];
        innovation(event, 601, -0., std::numeric_limits<double>::quiet_NaN(), reset);
    }
}

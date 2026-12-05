// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/heading_admission.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible heading-admission witness"); }

float nondet_float() { std::abort(); }

enum class Change
{
    magnetic_north,
    saved_reference,
    different_reference,
    different_generation,
    different_device,
    future_reset
};

int main()
{
    using namespace heading_admission_proof;
    using Source = Session::magnetic_model_type::HeadingSource;
    std::uint64_t const times[]{0, 1, 79, 80, 81, 99, 100, 101, UINT64_MAX};
    double const variances[]{-0., 0.25, 0.5, 0.5000000000000001, INFINITY, NAN};
    unsigned cases = 0;
    for (unsigned flags = 0; flags < 256; ++flags)
    {
        auto initialize = [flags](Session & session)
        {
            session.m_time_us = 100;
            session.m_covariance_time_us = 99;
            session.m_settings.magnetic.maximum_heading_age_us = 20;
            session.m_settings.magnetic.maximum_heading_variance = 0.5;
            session.m_magnetic.lifecycle.m_state.active = (flags & 1) != 0;
            session.m_heading_aligned = (flags & 2) != 0;
            session.m_magnetic.observation.field.accepted = (flags & 4) != 0;
            session.m_magnetic.horizontal_aiding = (flags & 8) != 0;
            session.m_magnetic.heading.m_state.consistent = (flags & 16) != 0;
            session.m_external_heading = (flags & 32) != 0;
            session.m_continuity.m_state.heading = (flags & 64) != 0;
            session.m_tilt_alignment.m_aligned = (flags & 128) != 0;
            session.m_magnetic_model.m_heading_source = Source::geographic;
            session.m_heading_reference_id = session.m_magnetic_model.m_reference_id = 1;
            session.m_observations.m_magnetic_time.generation = session.m_magnetic.generation = 7;
            session.m_observations.m_magnetic_time.source.device_id = session.m_magnetic.source.device_id = 9;
            session.m_magnetic.lifecycle.m_state.last_reset_time_us = 1;
            session.m_covariance(0, 14) = NAN;
            session.m_covariance(14, 0) = -0.;
        };
        Session session({});
        initialize(session);

        for (auto time : times)
        {
            session.m_magnetic.lifecycle.m_state.last_fuse_time_us = time;
            for (auto variance : variances)
            {
                check_session_heading_admission(session, Vector::from_row_major({0., 0., variance}));
                ++cases;
            }
        }

        for (auto change : {Change::magnetic_north, Change::saved_reference, Change::different_reference,
                            Change::different_generation, Change::different_device, Change::future_reset})
        {
            Session candidate({});
            initialize(candidate);
            candidate.m_magnetic.lifecycle.m_state.last_fuse_time_us = 99;
            switch (change)
            {
            case Change::magnetic_north:
                candidate.m_magnetic_model.m_heading_source = Source::magnetic_north;
                break;
            case Change::saved_reference:
                candidate.m_magnetic_model.m_heading_source = Source::saved;
                break;
            case Change::different_reference:
                ++candidate.m_heading_reference_id;
                break;
            case Change::different_generation:
                ++candidate.m_magnetic.generation;
                break;
            case Change::different_device:
                ++candidate.m_magnetic.source.device_id;
                break;
            case Change::future_reset:
                candidate.m_magnetic.lifecycle.m_state.last_reset_time_us = 101;
                break;
            }
            check_session_heading_admission(candidate, Vector::from_row_major({0., 0., 0.25}));
            ++cases;
        }
    }
    std::printf("Heading-admission witnesses: %u\n", cases);
}

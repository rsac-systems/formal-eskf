// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/magnetic_selection.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic selection witness"); }

float nondet_float() { std::abort(); }

int main()
{
    using namespace magnetic_selection_proof;
    unsigned count = 0;
    for (unsigned bits = 0; bits < 1024; ++bits)
    {
        Session seed{session_proof::profile::session_parameters<Session>()};
        seed.m_time_us = 100;
        seed.m_covariance_time_us = 99;
        seed.m_completed_fusion_us = 98;
        seed.m_magnetic.sample_time_us = 89;
        seed.m_magnetic.source = {7, 8, 9};
        seed.m_magnetic.generation = 12;
        seed.m_magnetic.context.land = {41, bool(bits & 1), bool(bits & 2), bool(bits & 4), false};
        seed.m_magnetic.context.vehicle = {42, bool(bits & 8), bool(bits & 16), false};
        seed.m_gnss.lifecycle.m_state.horizontal_position.active = bits & 32;
        seed.m_gnss.lifecycle.m_state.velocity.active = bits & 64;
        seed.m_output.m_current.time_us = bits & 128 ? 100 : 0;
        seed.m_observations.m_magnetic_time.source.device_id = bits & 256 ? 7 : 0;
        seed.m_observations.m_magnetic_time.generation = bits & 512 ? 12 : 13;
        check_conditions(seed);
    }
    for (bool begin : {false, true})
    {
        for (unsigned bits = 0; bits < 64; ++bits)
        {
            for (auto time : {0U, 89U, 90U, 91U, 100U, 101U})
            {
                for (double field : {0., -0., 20., double(NAN), double(INFINITY), 1e-200, 1e200})
                {
                    Session owner{session_proof::profile::session_parameters<Session>()};
                    owner.m_time_us = 100;
                    owner.m_covariance_time_us = 99;
                    owner.m_completed_fusion_us = 98;
                    owner.m_tilt_alignment.m_aligned = bits & 1;
                    owner.m_external_heading = bits & 2;
                    owner.m_heading_aligned = !(bits & 2);
                    owner.m_magnetic.sample_time_us = 89;
                    owner.m_magnetic.generation = 12;
                    owner.m_magnetic.source = {7, 8, 9};
                    owner.m_magnetic.input.time_us = time;
                    owner.m_magnetic.input.sample.stamp = {300,
                                                           {bits & 4 ? 0U : 7U, std::uint8_t(bits & 8 ? 10 : 8), 0}};
                    owner.m_magnetic.input.arrival_time_us = 400;
                    owner.m_magnetic.input.generation = bits & 16 ? 13 : 12;
                    owner.m_magnetic.input.sample.field_b = Vector::from_row_major({field, -0., 0.});
                    owner.m_magnetic.context.land.known = true;
                    owner.m_magnetic.context.land.landed = true;
                    owner.m_settings.magnetic.timing.maximum_interval_us = 10;
                    owner.m_output.m_current.time_us = 100;
                    owner.m_observations.m_magnetic_time.source.device_id = 7;
                    owner.m_observations.m_magnetic_time.generation = bits & 32 ? 13 : 12;
                    owner.m_model_request = {true, 21., 22., 23., 24.};
                    owner.m_phase = Session::Phase::idle;
                    owner.m_magnetic.lifecycle.m_state = {true,
                                                          Lifecycle::Action::fuse,
                                                          true,
                                                          Lifecycle::StopReason::none,
                                                          Lifecycle::RecoveryReason::fusion_timeout,
                                                          20,
                                                          30,
                                                          40,
                                                          50};
                    owner.m_magnetic.lifecycle.m_source = {17, 18, 19};
                    owner.m_magnetic.lifecycle.m_parameters = {21, 22, 23};
                    owner.m_magnetic.lifecycle.m_update_time_us = 90;
                    owner.m_magnetic.lifecycle.m_sample_time_us = 80;
                    owner.m_magnetic.lifecycle.m_sample_count = 4;
                    owner.m_magnetic.lifecycle.m_reset_on_timeout = true;
                    owner.m_magnetic.lifecycle.m_reset_sample_qualified = true;
                    owner.m_magnetic.lifecycle.m_heading_reset_required = true;
                    owner.m_magnetic.filter.m_field_b = Vector::from_row_major({NAN, -0., 45.});
                    owner.m_magnetic.filter.m_initialized = true;
                    owner.m_magnetic.heading.m_acceleration = Vector::from_row_major({NAN, -0., 44.});
                    owner.m_magnetic.heading.m_state = {32., 33., 34., true, true, false};
                    owner.m_magnetic.heading.m_heading_seed_pending = true;
                    owner.m_magnetic.corrections = 80;
                    owner.m_magnetic.horizontal_aiding = true;
                    owner.m_state.p_n(0) = -0.;
                    owner.m_state.v_n(1) = NAN;
                    owner.m_covariance(14, 0) = -0.;
                    owner.m_covariance(0, 14) = NAN;
                    for (unsigned axis = 0; axis < 3; ++axis)
                    {
                        owner.m_innovations.magnetic[axis] = {false, true, true, 60 + axis, double(70 + axis), NAN};
                    }
                    check(owner, begin);
                    ++count;
                }
            }
        }
    }
    std::printf("Magnetic selection native cases: %u plus 1024 condition combinations\n", count);
}

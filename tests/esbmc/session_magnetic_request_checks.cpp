// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/magnetic_request.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible magnetic request witness"); }

float nondet_float() { std::abort(); }

unsigned response_cases()
{
    using namespace magnetic_request_proof;
    unsigned cases = 0;
    for (bool initial : {false, true})
    {
        for (bool usable : {false, true})
        {
            for (bool requested : {false, true})
            {
                for (bool present : {false, true})
                {
                    for (bool fault : {false, true})
                    {
                        for (auto status : {Status::success, Status::domain_error, Status::out_of_range})
                        {
                            Session owner{session_proof::profile::session_parameters<Session>()};
                            owner.m_time_us = 100;
                            owner.m_covariance_time_us = 99;
                            owner.m_completed_fusion_us = 98;
                            owner.m_origin.time_us = 87;
                            owner.m_mag_model_origin_time = 86;
                            owner.m_magnetic_model.m_reference_id = initial ? 0 : 5;
                            owner.m_magnetic_model.m_observation(0) = -0.;
                            owner.m_pending_magnetic.usable = usable;
                            owner.m_pending_magnetic.field_b = Session::vector3_type::from_row_major({21., 22., 23.});
                            owner.m_pending_position_valid = fault;
                            owner.m_pending_origin_updated = usable;
                            owner.m_model_request = {requested, 25., -180., 26., 179.};
                            owner.m_fault = fault;
                            owner.m_fault_count = UINT64_MAX;
                            owner.m_statistics.errors = UINT64_MAX;
                            owner.m_statistics.mag_model_unavailable = UINT64_MAX;
                            owner.m_failure_status = Status::ill_conditioned;
                            owner.m_failure_operation = Operation::bias_reset;
                            owner.m_operation = Operation::magnetic;
                            owner.m_covariance(0, 14) = NAN;
                            owner.m_covariance(14, 0) = -0.;
                            Response results;
                            results.initialization = status;
                            results.update = {status, true, true};
                            results.rotation = Session::vector3_type::from_row_major({31., 32., 33.});
                            results.candidate.m_lookup_count = 51;
                            results.candidate.m_last_lookup_time = 93;
                            results.candidate.m_reference_id = 15;
                            results.candidate.m_settings.geographic_heading = true;
                            results.candidate.m_declination = -0.;
                            results.candidate.m_observation(1) = NAN;
                            std::optional<Model::sample_type> model;
                            if (present)
                            {
                                model = Model::sample_type{0.1, 0.2, 47.};
                            }
                            check_response(owner, model, results);
                            ++cases;
                        }
                    }
                }
            }
        }
    }
    return cases;
}

int main()
{
    using namespace magnetic_request_proof;
    unsigned cases = 0;
    for (bool attached : {false, true})
    {
        for (bool domain : {false, true})
        {
            for (bool within_frame : {false, true})
            {
                for (bool position : {false, true})
                {
                    for (bool origin : {false, true})
                    {
                        for (bool initial : {false, true})
                        {
                            for (std::uint64_t time : {0U, 100U, 110U, 111U})
                            {
                                for (bool fault : {false, true})
                                {
                                    for (auto status : {Status::success, Status::domain_error})
                                    {
                                        Session owner{session_proof::profile::session_parameters<Session>()};
                                        owner.m_navigation_frame.m_working.m_initialized = attached;
                                        owner.m_navigation_frame.m_reference.m_initialized = attached;
                                        owner.m_time_us = time;
                                        owner.m_covariance_time_us = 123;
                                        owner.m_completed_fusion_us = 99;
                                        owner.m_origin.time_us = origin ? 201 : 199;
                                        owner.m_mag_model_origin_time = 200;
                                        owner.m_origin.projection.m_latitude = 0.3;
                                        owner.m_origin.projection.m_longitude = 0.5;
                                        owner.m_magnetic_model.m_reference_id = initial ? 0 : 7;
                                        owner.m_magnetic_model.m_last_lookup_time = 100;
                                        owner.m_magnetic_model.m_lookup_interval_us = 10;
                                        owner.m_magnetic_model.m_lookup_count = 41;
                                        owner.m_gnss.input.sample.latitude_deg = 25;
                                        owner.m_gnss.input.sample.longitude_deg = time % 2 == 0 ? 180 : -180;
                                        owner.m_model_request = {true, -0., 31., 32., 33.};
                                        owner.m_phase = Phase::fusion_completion;
                                        owner.m_pending_position_valid = !position;
                                        owner.m_pending_origin_updated = !origin;
                                        owner.m_fault = fault;
                                        owner.m_fault_count = UINT64_MAX;
                                        owner.m_statistics.errors = UINT64_MAX;
                                        owner.m_failure_status = Status::ill_conditioned;
                                        owner.m_failure_operation = Operation::bias_reset;
                                        owner.m_operation = Operation::magnetic;
                                        owner.m_state.p_n(0) = -0.;
                                        owner.m_state.v_n(1) = NAN;
                                        owner.m_covariance(0, 14) = NAN;
                                        owner.m_covariance(14, 0) = -0.;
                                        Results results{};
                                        results.admission.within_domain = domain;
                                        results.admission.within_frame = within_frame;
                                        results.position_valid = position;
                                        results.geographic = {26., fault ? 179. : 180., 200.};
                                        results.status = status;
                                        check(owner, results);
                                        ++cases;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    std::printf("Magnetic request native cases: %u; response cases: %u\n", cases, response_cases());
}

// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/gnss_quality.cpp"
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

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible GNSS monitor witness"); }

float nondet_float() { std::abort(); }

enum class SampleCase
{
    normal,
    repeated,
    zero_epoch,
    future,
    stale_reference,
    missing_fix,
    poor_accuracy,
    spoofed,
    nonfinite_accuracy,
    negative_accuracy,
    nonfinite_velocity,
    excessive_velocity,
    nonfinite_delta,
};

Sample sample_for(SampleCase scenario)
{
    Sample sample;
    sample.time_us = 2000000;
    sample.position_reference_time_us = 1000000;
    sample.fix_type = 3;
    sample.satellites = 10;
    sample.pdop = 1;
    sample.horizontal_accuracy = Scalar{0.5};
    sample.vertical_accuracy = Scalar{0.7};
    sample.speed_accuracy = Scalar{0.1};
    sample.velocity_n = Vector3::from_row_major({Scalar{0.2}, Scalar{-0.1}, Scalar{0.05}});
    sample.position_delta_n = Vector3::from_row_major({Scalar{0.1}, Scalar{-0.2}, Scalar{0.3}});

    switch (scenario)
    {
    case SampleCase::normal:
        break;
    case SampleCase::repeated:
        sample.time_us = 1000000;
        break;
    case SampleCase::zero_epoch:
        sample.time_us = 0;
        break;
    case SampleCase::future:
        sample.time_us = 3000000;
        break;
    case SampleCase::stale_reference:
        sample.position_reference_time_us = 999999;
        break;
    case SampleCase::missing_fix:
        sample.fix_type = 2;
        break;
    case SampleCase::poor_accuracy:
        sample.horizontal_accuracy = 10;
        break;
    case SampleCase::spoofed:
        sample.spoofed = true;
        break;
    case SampleCase::nonfinite_accuracy:
        sample.pdop = NAN;
        break;
    case SampleCase::negative_accuracy:
        sample.speed_accuracy = -1;
        break;
    case SampleCase::nonfinite_velocity:
        sample.velocity_n(1) = INFINITY;
        break;
    case SampleCase::excessive_velocity:
        sample.velocity_n(2) = 101;
        break;
    case SampleCase::nonfinite_delta:
        sample.position_delta_n(0) = NAN;
        break;
    }
    return sample;
}

Monitor monitor_for(bool qualified, bool position)
{
    Monitor monitor;
    monitor.m_sample_time_us = 1000000;
    monitor.m_update_time_us = 1000001;
    monitor.m_last_fail_us = 100;
    monitor.m_last_pass_us = 999999;
    monitor.m_previous_position_valid = position;
    monitor.m_qualified = qualified;
    monitor.m_position_rate = Vector3::from_row_major({Scalar{0.4}, Scalar{-0.5}, Scalar{0.6}});
    monitor.m_velocity = Vector3::from_row_major({Scalar{-0.7}, Scalar{0.8}, Scalar{-0.9}});
    monitor.m_failures = {.horizontal_drift = true, .vertical_speed = true};
    return monitor;
}

int main()
{
    unsigned cases = 0;
    Scalar const values[]{Scalar{0},
                          -Scalar{0},
                          Scalar{-1},
                          Scalar{0.25},
                          std::numeric_limits<Scalar>::denorm_min(),
                          std::numeric_limits<Scalar>::max(),
                          Scalar{INFINITY},
                          Scalar{-INFINITY},
                          Scalar{NAN}};
    for (bool qualified : {false, true})
    {
        for (bool position : {false, true})
        {
            auto const monitor = monitor_for(qualified, position);
            verify_gnss_initialization(monitor);
            for (auto decision : {Decision::waiting, Decision::rejected})
            {
                for (std::uint64_t now : {1000001ULL, 1000100ULL, 1000101ULL, 10000100ULL, 10000101ULL})
                {
                    Result result;
                    result.decision = decision;
                    result.vertical_speed = -Scalar{0};
                    verify_gnss_health(monitor, now, Parameters{}, result);
                    ++cases;
                }
            }

            for (Motion motion : {Motion{}, Motion{false, true}, Motion{true, false}, Motion{true, true}})
            {
                for (auto scenario :
                     {SampleCase::normal, SampleCase::repeated, SampleCase::zero_epoch, SampleCase::future,
                      SampleCase::stale_reference, SampleCase::missing_fix, SampleCase::poor_accuracy,
                      SampleCase::spoofed, SampleCase::nonfinite_accuracy, SampleCase::negative_accuracy,
                      SampleCase::nonfinite_velocity, SampleCase::excessive_velocity, SampleCase::nonfinite_delta})
                {
                    auto const sample = sample_for(scenario);
                    Parameters parameters;
                    verify_gnss_validation(monitor, parameters, sample, motion, parameters.enabled_checks,
                                           monitor.m_failures);
                    parameters.maximum_horizontal_accuracy = NAN;
                    verify_gnss_validation(monitor, parameters, sample, motion, {}, monitor.m_failures);

#if FORMAL_ESKF_PROOF_GNSS_BOUNDARY == 2
                    for (auto status : {Status::success, Status::non_finite_result})
                    {
                        Result supplied;
                        supplied.horizontal_speed = NAN;
                        supplied.failures.vertical_speed = true;
                        for (bool invalid_parameters : {false, true})
                        {
                            verify_gnss_transition(monitor, sample, invalid_parameters ? parameters : Parameters{},
                                                   motion, 2000000, status, supplied, monitor.m_velocity,
                                                   monitor.m_position_rate);
                            ++cases;
                        }
                    }
#endif
                    ++cases;
                }

#if FORMAL_ESKF_PROOF_GNSS_BOUNDARY == 1
                auto const sample = sample_for(SampleCase::normal);
                for (auto first : values)
                {
                    for (auto second : values)
                    {
                        Result result;
                        result.failures.satellites = true;
                        result.horizontal_drift = NAN;
                        result.vertical_speed = -Scalar{0};
                        verify_gnss_motion_frame(monitor, sample, Parameters{}, motion, result, first, second);
                        verify_gnss_motion(monitor, sample, Parameters{}, motion, result, first, second);
                        ++cases;
                    }
                }
#endif
            }
        }
    }

#if FORMAL_ESKF_PROOF_GNSS_BOUNDARY == 0
    for (auto first : values)
    {
        for (auto second : values)
        {
            for (auto root : values)
            {
                verify_gnss_norm(Vector2::from_row_major({first, second}), root);
                ++cases;
            }
        }
    }
#else
    (void)values;
#endif
    std::printf("GNSS quality producer witnesses: %u\n", cases);
}

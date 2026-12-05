// SPDX-License-Identifier: BSD-3-Clause

// Semantic mutation controls for the production prediction path. These fixed
// witnesses test the proof oracle; they do not replace its symbolic profiles.
#if FORMAL_ESKF_PROOF_WITNESS_FRAME
#include "../../formal/cpp/esbmc/output/prediction_frame.cpp"
#else
#include "../../formal/cpp/esbmc/output/prediction.cpp"
#endif

namespace imu_proof
{
unsigned index_calls;

unsigned char nondet_index() { return index_calls++ == 0 ? 8 : 0; }
} // namespace imu_proof

void verify_output_prediction_witness()
{
    using namespace output_proof;
    Output object{profile::output_parameters};
    object.m_current.time_us = 100000;
    object.m_fusion_time_us = 100000;
    object.m_gyro_bias(0) = Scalar{0.125};
    object.m_angular_rate_correction(0) = Scalar{0.25};

    output_proof::Interval interval;
    interval.start_time_us = 100000;
    interval.time_us = interval.sample.time_us = 106000;
    interval.sample.angular_period_us = interval.sample.acceleration_period_us = 4000;
    interval.hold_period_us = 2000;
    interval.arrival_time_us = 106100;
    interval.held_rate.angular_rate_b(0) = Scalar{1};
    formal_eskf::ImuSample<Backend> rates;
    rates.angular_rate_b(0) = Scalar{1};
    Sample held, real;
    held.p_n(0) = Scalar{2};
    real.p_n(0) = Scalar{3};
    imu_proof::index_calls = 0;

#if FORMAL_ESKF_PROOF_WITNESS_FRAME
    check_output_prediction_frame(object, interval, held, real, rates, true, true);
#else
    Vector sum, rate;
    sum(0) = Scalar{1.25};
    rate(0) = Scalar{1.125};
    check_output_prediction(object, interval, held, real, rates, true, !FORMAL_ESKF_PROOF_WITNESS_FAILURE, sum, rate);
#endif
}

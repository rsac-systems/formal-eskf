// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "geographic_frame.hpp"
#include "frame_relation.hpp"
#include "observation_frame.hpp"

namespace gnss_observation_proof
{
using namespace session_proof;
using Observation = Session::GnssVelocityObservation;
using Frame = formal_eskf::geodesy::NedTransform<Backend>;
using Model = formal_eskf::runtime::FrameObservation<Backend, 3>;
using Vector = Session::vector3_type;

struct Results
{
    Frame frame;
    Vector offset;
    Vector rotated_offset;
    Model model;
    double variance;
    Status frame_status, model_status;
};

Session const * caller;
Session::imu_type const * input;
Results const * supplied;
Vector expected_velocity;
unsigned frames, offsets, products, models, squares;

double noise_floor(Session const & owner)
{
    double const accuracy = owner.m_gnss.input.sample.speed_accuracy_m_s;
    double const minimum = owner.m_settings.gnss.minimum_velocity_noise_m_s;
    return accuracy < minimum ? minimum : accuracy;
}

Vector measured_velocity(Session const & owner, Results const & results)
{
    Vector expected;
    for (unsigned row = 0; row < 3; ++row)
    {
#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
        double const offset = results.rotated_offset(row);
#else
        double offset = 0.;
        for (unsigned column = 0; column < 3; ++column)
        {
            offset += results.frame.rotation(row, column) * results.offset(column);
        }
#endif
        expected(row) = owner.m_gnss.input.sample.velocity_n(row) - offset;
    }
    return expected;
}
} // namespace gnss_observation_proof

#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
namespace formal_eskf::linalg
{
template <>
template <>
gnss_observation_proof::Vector Matrix<session_proof::Backend, 3, 3>::operator*
    <1>(gnss_observation_proof::Vector const & right) const
{
    using namespace gnss_observation_proof;
    __ESBMC_assert(products++ == 0 && frames == 1 && offsets == 1 && models == 0 &&
                       frame_relation::same_matrix(*this, supplied->frame.rotation) &&
                       frame_relation::same_matrix(right, supplied->offset),
                   "GNSS observation rotates the complete body offset with the prepared observation frame");
    return supplied->rotated_offset;
}
} // namespace formal_eskf::linalg
#endif

namespace formal_eskf::runtime
{
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
template <> double session_proof::Session::square(double value)
{
    using namespace gnss_observation_proof;
    __ESBMC_assert(squares++ == 0 && frames == 1 && offsets == 1 && models == 1 &&
                       frame_relation::same(value, noise_floor(*caller)),
                   "GNSS observation squares the ordered receiver noise floor after model construction");
    // An arbitrary scalar is a conservative result for the separately checked
    // square producer. This caller must assemble every coefficient correctly
    // without assuming finite or nonnegative producer output.
    return supplied->variance;
}
#endif

template <> Status session_proof::Session::gnss_frame(geodesy::NedTransform<backend_type> & frame) const
{
    using namespace gnss_observation_proof;
    __ESBMC_assert(this == caller && frames++ == 0 && offsets == 0 && models == 0,
                   "GNSS observation prepares its frame before offset or model construction");
    frame = supplied->frame;
    return supplied->frame_status;
}

template <>
session_proof::Session::vector3_type session_proof::Session::gnss_velocity_offset(imu_type const & imu) const
{
    using namespace gnss_observation_proof;
    __ESBMC_assert(this == caller && &imu == input && frames == 1 && offsets++ == 0 && models == 0,
                   "GNSS observation forwards the original IMU to the receiver offset producer");
    return supplied->offset;
}

template <>
Status velocity_observation<session_proof::Backend, 3>(gnss_observation_proof::Vector const & velocity,
                                                       gnss_observation_proof::Vector const & measurement,
                                                       session_proof::Session::matrix3_type const & projection,
                                                       gnss_observation_proof::Model & output)
{
    using namespace gnss_observation_proof;
    __ESBMC_assert(models++ == 0 && frames == 1 && offsets == 1 && &velocity == &caller->m_state.v_n &&
                       frame_relation::same_matrix(measurement, expected_velocity) &&
                       frame_relation::same_matrix(projection, supplied->frame.rotation),
                   "GNSS observation subtracts the rotated receiver offset in the declared measurement axes");
    // The caller publishes the child's result and status; failure may leave
    // arbitrary scratch in the local model, never in the estimator state.
    output = supplied->model;
    return supplied->model_status;
}
} // namespace formal_eskf::runtime

namespace gnss_observation_proof
{
void check(Session const & owner, Session::imu_type const & imu, Results const & results)
{
    caller = &owner;
    input = &imu;
    supplied = &results;
    frames = offsets = products = models = squares = 0;
    expected_velocity = measured_velocity(owner, results);
    auto const state = owner.m_state;
    auto const covariance = owner.m_covariance;
    auto const sample = owner.m_gnss.input;
    auto const prior_imu = imu;
    auto const fault = owner.m_fault;
    auto const time = owner.m_time_us;
    bool const prepared = results.frame_status == Status::success;
    auto const observation = owner.gnss_velocity_observation(imu);
#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
    __ESBMC_assert(products == unsigned(prepared),
                   "GNSS observation rotates the offset exactly once after a valid frame");
#endif
    __ESBMC_assert(frames == 1 && offsets == unsigned(prepared) && models == unsigned(prepared) &&
                       observation.status == (prepared ? results.model_status : results.frame_status) &&
                       frame_relation::same_matrix(observation.frame.rotation, results.frame.rotation) &&
                       frame_relation::same_matrix(observation.frame.translation, results.frame.translation),
                   "GNSS observation stops at failed frame preparation and retains the actual producer status");
    Observation defaults;
    unsigned model_equal;
    if (prepared)
    {
        model_equal = frame_relation::same_matrix(observation.model.H, results.model.H) &
                      frame_relation::same_matrix(observation.model.innovation, results.model.innovation) &
                      frame_relation::same_matrix(observation.velocity_n, expected_velocity);
    }
    else
    {
        model_equal = frame_relation::same_matrix(observation.model.H, defaults.model.H) &
                      frame_relation::same_matrix(observation.model.innovation, defaults.model.innovation) &
                      frame_relation::same_matrix(observation.velocity_n, defaults.velocity_n);
    }
    __ESBMC_assert(model_equal,
                   "GNSS observation retains complete prepared model data even when its construction reports failure");

    // Ordered max semantics are retained for all IEEE inputs. Zero times a
    // nonfinite variance is not assumed to remain zero off the diagonal.
    double const accuracy = sample.sample.speed_accuracy_m_s;
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
    double const variance = results.variance;
    __ESBMC_assert(squares == unsigned(prepared),
                   "GNSS observation calls its square producer only after a valid frame");
#else
    double const noise = noise_floor(owner);
    double const variance = noise * noise;
#endif
    for (unsigned row = 0; row < 3; ++row)
    {
        double const expected = row == 2 ? owner.m_settings.gnss.vertical_variance_multiplier * variance : variance;
        __ESBMC_assert(frame_relation::same(observation.variances(row), prepared ? expected : defaults.variances(row)),
                       "GNSS observation squares the configured noise floor and scales only vertical variance");
        for (unsigned column = 0; column < 3; ++column)
        {
            double const cell = row == 2 && column == 2 ? expected : double(row == column) * variance;
            __ESBMC_assert(frame_relation::same(observation.covariance(row, column),
                                                prepared ? cell : defaults.covariance(row, column)),
                           "GNSS observation fills every covariance coefficient with the actual IEEE scaling");
        }
    }
    auto const & conditions = observation.conditions;
    __ESBMC_assert(
        conditions.bad_vertical_acceleration == (prepared ? owner.m_vertical_health.state().bad_vertical_acceleration
                                                          : defaults.conditions.bad_vertical_acceleration) &&
            frame_relation::same(conditions.speed_accuracy, prepared ? accuracy : defaults.conditions.speed_accuracy) &&
            frame_relation::same(conditions.maximum_speed_accuracy,
                                 prepared ? owner.m_gnss.quality_parameters.maximum_speed_accuracy
                                          : defaults.conditions.maximum_speed_accuracy),
        "GNSS observation forwards vertical acceleration health and receiver accuracy limits");
    __ESBMC_assert(frame_relation::same_state(owner.m_state, state) &&
                       frame_relation::same_matrix(owner.m_covariance, covariance) &&
                       observation_configuration_proof::same_gnss(owner.m_gnss.input, sample) &&
                       startup_proof::same_imu(imu, prior_imu) && owner.m_fault == fault && owner.m_time_us == time,
                   "GNSS observation preparation preserves numerical state and borrowed selected inputs");
}
} // namespace gnss_observation_proof

#if !FORMAL_ESKF_PROOF_SQUARE_CONTRACT
void verify_session_square(double value)
{
    double const result = session_proof::Session::square(value);
    __ESBMC_assert(frame_relation::same(result, value * value),
                   "Session square preserves the binary64 multiplication result for every IEEE input");
}
#endif

#if !FORMAL_ESKF_PROOF_OFFSET_CONTRACT
void check_session_rotated_offset(session_proof::Session::matrix3_type const & rotation,
                                  gnss_observation_proof::Vector const & offset, unsigned row)
{
    __ESBMC_assume(row < 3);
    auto const before_rotation = rotation;
    auto const before_offset = offset;
    auto const result = rotation * offset;
    double expected = 0.;
    for (unsigned column = 0; column < 3; ++column)
    {
        expected += before_rotation(row, column) * before_offset(column);
    }
    __ESBMC_assert(frame_relation::same(result(row), expected),
                   "Session offset product preserves the ordered binary64 dot product for every row");
    __ESBMC_assert(frame_relation::same_matrix(rotation, before_rotation) &&
                       frame_relation::same_matrix(offset, before_offset),
                   "Session offset product preserves both complete inputs");
}
#if defined(FORMAL_ESKF_PROOF_OFFSET_ROW)
void verify_session_rotated_offset(session_proof::Session::matrix3_type rotation, gnss_observation_proof::Vector offset)
{
    static_assert(FORMAL_ESKF_PROOF_OFFSET_ROW >= 0 && FORMAL_ESKF_PROOF_OFFSET_ROW < 3);
    check_session_rotated_offset(rotation, offset, FORMAL_ESKF_PROOF_OFFSET_ROW);
}
#endif
#endif

void verify_session_gnss_observation(session_proof::Session owner, session_proof::Session::imu_type imu,
                                     gnss_observation_proof::Results results)
{
    gnss_observation_proof::check(owner, imu, results);
}

// SPDX-License-Identifier: BSD-3-Clause

#include <formal_eskf/eskf/eskf.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string_view>
#include <type_traits>

#include "test_backend.hpp"
#include "test_cases.hpp"
#include "test_support.hpp"

namespace
{

using formal_eskf::Status;
using formal_eskf::configuration::Ahrs;
using formal_eskf::configuration::Ins;
using formal_eskf::test::Context;

// Body rotations in X, Y, Z order. Evaluate Rx(a) Ry(b) Rz(c) directly
// from elapsed time, without integrating the reference or using ESKF math.
std::array<double, 9> orientation(double a, double b, double c)
{
    double const sa = std::sin(a), ca = std::cos(a);
    double const sb = std::sin(b), cb = std::cos(b);
    double const sc = std::sin(c), cc = std::cos(c);
    return {cb * cc,
            -cb * sc,
            sb,
            ca * sc + sa * sb * cc,
            ca * cc - sa * sb * sc,
            -sa * cb,
            sa * sc - ca * sb * cc,
            sa * cc + ca * sb * sc,
            ca * cb};
}

template <typename Backend, typename Configuration> struct Trial
{
    using Scalar = typename Backend::value_type;
    using Types = formal_eskf::EskfTypes<Backend, Configuration>;
    using Vector = formal_eskf::linalg::Vector<Backend, 3U>;
    using Matrix = formal_eskf::linalg::Matrix<Backend, 3U, 3U>;
    using Covariance = typename Types::error_covariance_type;

    static constexpr Scalar dt = static_cast<Scalar>(0.02);
    static constexpr Scalar rate = static_cast<Scalar>(0.2);
    static constexpr Scalar minimum_norm = static_cast<Scalar>(1e-6);

    typename Types::nominal_state_type state{};
    typename Types::parameter_type parameters{};
    Covariance P = Covariance::identity() * static_cast<Scalar>(0.2);
    Matrix const noise = Matrix::identity() * static_cast<Scalar>(0.02);
    Vector const gravity = Vector::from_row_major({0, 0, 10});
    Vector const north = Vector::from_row_major({1, 0, 0});

    Trial()
    {
        parameters.dt_min = dt;
        parameters.dt_max = dt;
        parameters.minimum_quaternion_norm = minimum_norm;
        parameters.quaternion_squared_norm_tolerance = Scalar{32} * std::numeric_limits<Scalar>::epsilon();
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            parameters.process_noise.angular_rate_variance(axis) = static_cast<Scalar>(1e-4);
        }

        if constexpr (std::is_same_v<Configuration, Ins>)
        {
            parameters.gravity_n = gravity;
            // Known zero biases isolate the attitude dynamics.
            for (std::size_t axis = 9; axis < Types::error_state_dimension; ++axis)
            {
                P(axis, axis) = Scalar{0};
            }
        }
    }

    Status compass(Vector const & field)
    {
        return formal_eskf::correct_magnetometer(state, P, field, north, noise, minimum_norm, state, P);
    }

    void check_pose(Context & test, std::string_view profile, std::array<double, 9> const & expected) const
    {
        auto const norm2 = formal_eskf::linalg::squared_norm(state.q_nb.coefficients());
        test.expect(std::abs(norm2 - Scalar{1}) <= parameters.quaternion_squared_norm_tolerance, profile,
                    "quaternion remains within the next prediction's norm tolerance");
        auto const rotation = formal_eskf::so3::to_rotation_matrix(state.q_nb);
        for (std::size_t i = 0; i < expected.size(); ++i)
        {
            test.expect(std::abs(rotation(i / 3, i % 3) - expected[i]) < 0.01, profile,
                        "each rotation coefficient follows the analytic reference");
        }
        test.expect(formal_eskf::linalg::all_finite(P) && formal_eskf::linalg::is_symmetric(P, Scalar{0}), profile,
                    "posterior covariance is finite and symmetric");
        if constexpr (std::is_same_v<Configuration, Ins>)
        {
            test.expect(formal_eskf::linalg::max_abs(state.p_n) < 0.02 &&
                            formal_eskf::linalg::max_abs(state.v_n) < 0.02,
                        profile, "pure rotation leaves position and velocity at rest");
        }
    }
};

template <typename Backend, typename Configuration> void body_motion(Context & test, std::string_view profile)
{
    Trial<Backend, Configuration> trial;
    using Vector = typename Trial<Backend, Configuration>::Vector;
    using Scalar = typename Backend::value_type;
    formal_eskf::ImuSample<Backend> imu;
    imu.specific_force_b = -trial.gravity;
    std::array<double, 3> angles{};

    for (std::size_t leg = 0; leg < 6; ++leg)
    {
        auto const axis = leg < 3 ? leg : 5 - leg;
        imu.angular_rate_b = {};
        imu.angular_rate_b(axis) = leg < 3 ? trial.rate : -trial.rate;
        for (unsigned step = 1; step <= 50; ++step)
        {
            // The discrete prediction holds the starting force. Corrections
            // observe the ending orientation, including the reversal ticks.
            test.expect(formal_eskf::predict(trial.state, trial.P, imu, trial.dt, trial.parameters, trial.state,
                                             trial.P) == Status::success,
                        profile, "body rate prediction");
            angles[axis] = 0.2 * (leg < 3 ? step : 50 - step) / 50.0;
            auto const reference = orientation(angles[0], angles[1], angles[2]);
            trial.check_pose(test, profile, reference);

            Vector field;
            for (std::size_t i = 0; i < 3; ++i)
            {
                imu.specific_force_b(i) = static_cast<Scalar>(-10.0 * reference[6 + i]);
                field(i) = static_cast<Scalar>(reference[i]);
            }
            test.expect(formal_eskf::correct_accelerometer(trial.state, trial.P, imu.specific_force_b, trial.gravity,
                                                           trial.noise, trial.minimum_norm, trial.state,
                                                           trial.P) == Status::success,
                        profile, "gravity correction at the end of the interval");
            test.expect(trial.compass(field) == Status::success, profile, "compass correction in the tilted body");
            trial.check_pose(test, profile, reference);
        }
    }
}

template <typename Backend, typename Configuration> void compass_outage(Context & test, std::string_view profile)
{
    Trial<Backend, Configuration> trial;
    using Scalar = typename Backend::value_type;
    formal_eskf::ImuSample<Backend> imu;
    imu.specific_force_b = -trial.gravity;
    for (unsigned step = 1; step <= 100; ++step)
    {
        // Stationary truth. A spurious yaw rate persists only during the outage.
        imu.angular_rate_b(2) = step <= 50 ? trial.rate : Scalar{0};
        test.expect(formal_eskf::predict(trial.state, trial.P, imu, trial.dt, trial.parameters, trial.state, trial.P) ==
                        Status::success,
                    profile, "stationary prediction");
        test.expect(formal_eskf::correct_accelerometer(trial.state, trial.P, imu.specific_force_b, trial.gravity,
                                                       trial.noise, trial.minimum_norm, trial.state,
                                                       trial.P) == Status::success,
                    profile, "gravity remains available during compass loss");
        if (step <= 50)
        {
            trial.check_pose(test, profile, orientation(0, 0, 0.2 * step / 50.0));
            continue;
        }

        auto const prior = trial.state;
        if (step == 51)
        {
            auto const P = trial.P;
            auto invalid = trial.north;
            invalid(0) = std::numeric_limits<Scalar>::quiet_NaN();
            test.expect(trial.compass(invalid) == Status::non_finite_input &&
                            formal_eskf::linalg::max_abs(trial.P - P) == Scalar{0} &&
                            formal_eskf::linalg::max_abs(trial.state.q_nb.coefficients() - prior.q_nb.coefficients()) ==
                                Scalar{0},
                        profile, "a corrupt first observation preserves attitude and covariance for retry");
            if constexpr (std::is_same_v<Configuration, Ins>)
            {
                test.expect(formal_eskf::linalg::max_abs(trial.state.p_n - prior.p_n) == Scalar{0} &&
                                formal_eskf::linalg::max_abs(trial.state.v_n - prior.v_n) == Scalar{0} &&
                                formal_eskf::linalg::max_abs(trial.state.b_a - prior.b_a) == Scalar{0} &&
                                formal_eskf::linalg::max_abs(trial.state.b_g - prior.b_g) == Scalar{0},
                            profile, "rejected compass update leaves translation and both biases unchanged");
            }
        }

        test.expect(trial.compass(trial.north) == Status::success, profile, "healthy compass reacquires heading");
        if (step == 51)
        {
            test.expect(std::abs(trial.state.q_nb.q3()) < std::abs(prior.q_nb.q3()), profile,
                        "first healthy correction reduces the accumulated heading error");
        }
    }
    trial.check_pose(test, profile, orientation(0, 0, 0));
}

} // namespace

int main(int argc, char ** argv)
{
    formal_eskf::test::configure_backend_test();
    using Float = formal_eskf::test::Backend<float>;
    using Double = formal_eskf::test::Backend<double>;
    formal_eskf::test::Case const cases[] = {
        {"TC-SW-CORE-body-motion", "AHRS.binary32", body_motion<Float, Ahrs>},
        {"TC-SW-CORE-body-motion", "AHRS.binary64", body_motion<Double, Ahrs>},
        {"TC-SW-CORE-body-motion", "INS.binary32", body_motion<Float, Ins>},
        {"TC-SW-CORE-body-motion", "INS.binary64", body_motion<Double, Ins>},
        {"TC-SW-CORE-compass-outage", "AHRS.binary32", compass_outage<Float, Ahrs>},
        {"TC-SW-CORE-compass-outage", "AHRS.binary64", compass_outage<Double, Ahrs>},
        {"TC-SW-CORE-compass-outage", "INS.binary32", compass_outage<Float, Ins>},
        {"TC-SW-CORE-compass-outage", "INS.binary64", compass_outage<Double, Ins>},
    };
    return formal_eskf::test::run_cases(cases, argc, argv);
}

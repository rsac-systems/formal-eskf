// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "../session/support.hpp"
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/estimator_status.h>
#include <uORB/topics/estimator_status_flags.h>
#include <uORB/topics/estimator_sensor_bias.h>

extern double nondet_double();
extern float nondet_float();
extern bool nondet_bool();
extern std::uint64_t nondet_time();

namespace caller_publication
{
// Publication may evaluate more norms than startup. Keep its scalar producer
// unconstrained rather than borrowing startup's two-call witness budget.
struct Math : formal_eskf::scalar::StandardMath<double>
{
    static double sqrt(double) { return nondet_double(); }
};

struct Backend
    : formal_eskf::verification::FixedArrayLinalg<double, formal_eskf::verification::NoNormObserver<double>, Math>
{
    template <typename Scalar> using rebind = Backend;
};

using Api = formal_eskf::runtime::InsSession<Backend, session_proof::Layout>;
using Vector = Api::vector3_type;
using Body = Api::BodyOutput;
using Validity = Api::OutputValidity;
using Variance = Api::NavigationVariance;
using Resets = Api::ResetReport;
using Source = Api::height_type::Source;
using Decision = formal_eskf::runtime::FusionDecision;

struct Session
{
    Body body{};
    Validity validity{};
    Variance variance{};
    Resets report{};
    Api::state_type nominal{};

    struct Diagonal
    {
        double values[15]{};

        double operator()(unsigned row, unsigned column) const
        {
            __ESBMC_assert(row == column && row < 15, "Publication consumes only reviewed covariance diagonals");
            return values[row];
        }
    } diagonal;

    struct Output
    {
        Api::output_predictor_type::Sample sample{};
        Api::output_predictor_type::TrackingError error{};

        auto const & current() const { return sample; }

        auto const & tracking_error() const { return error; }
    } output;

    struct Origin
    {
        struct Projection
        {
            double latitude{}, longitude{};

            double latitude_deg() const { return latitude; }

            double longitude_deg() const { return longitude; }
        } projection;

        std::uint64_t time_us{};
        double altitude_msl_m{};
    } origin;

    struct Frame
    {
        bool ready{};

        bool initialized() const { return ready; }
    } frame;

    struct Alignment
    {
        bool ready{};

        bool aligned() const { return ready; }
    } tilt;

    struct Activity
    {
        bool active{};
    } gravity_value, ground;

    struct History
    {
        formal_eskf::runtime::ImuSource value{};

        auto const & source() const { return value; }
    } history;

    struct Gnss
    {
        struct Lifecycle
        {
            struct State
            {
                Activity horizontal_position{}, velocity{};
            } value;

            auto const & state() const { return value; }
        } lifecycle;

        formal_eskf::runtime::GnssQualityResult<double> quality_result{};
        bool position_rejected{}, velocity_rejected{};
        double position_test_ratio{};
        Vector velocity_test_ratios{};
    } gnss;

    struct Magnetic
    {
        struct Lifecycle
        {
            struct State
            {
                bool active{};
                std::uint64_t last_reset_time_us{};
            } value;

            auto const & state() const { return value; }
        } lifecycle;

        struct Heading
        {
            struct State
            {
                bool consistent{};
            } value;

            auto const & state() const { return value; }
        } heading;

        struct Observation
        {
            struct Field
            {
                bool diagnostics_valid{};

                struct Failures
                {
                    bool strength{}, inclination{};
                } failures;
            } field;

            struct Fusion
            {
                Decision decision{};
            } fusion;
        } observation;

        struct Provenance
        {
            std::uint32_t device_id{};
        } source;

        std::uint64_t sample_time_us{};
    } magnetic;

    struct Height
    {
        struct Record
        {
            std::uint32_t device_id{};
            bool fault{}, fusion_reset{};

            struct Fusion
            {
                Decision decision{};
            } fusion;
        } barometer, gnss;

        Source selected{};

        Source reference() const { return selected; }

        Record const & session(Source source) const
        {
            __ESBMC_assert(source == Source::barometer || source == Source::gnss,
                           "Height publication uses a real source");
            return source == Source::barometer ? barometer : gnss;
        }
    } height;

    struct Health
    {
        struct State
        {
            bool bad_vertical_acceleration{}, bad_clipping{};
        } value;

        auto const & state() const { return value; }
    } health;

    Api::observation_history_type::Context context{};

    struct Learning
    {
        bool accelerometer_enabled{}, gyroscope_enabled{};
    } learning;

    struct Stability
    {
        bool stable{};
    } accelerometer, gyroscope;

    struct Estimator
    {
        Vector gravity_n{};
    } estimator;

    bool initialized_value{}, heading_value{}, preparation_ok{};
    unsigned preparations{};
    std::uint64_t delayed_time{};

    bool initialized() const { return initialized_value; }

    bool heading_aligned() const { return heading_value; }

    auto const & tilt_alignment() const { return tilt; }

    auto const & gravity() const { return gravity_value; }

    auto const & ground_effect() const { return ground; }

    auto const & imu_history() const { return history; }

    auto const & gnss_state() const { return gnss; }

    auto const & magnetic_state() const { return magnetic; }

    auto const & height_aiding() const { return height; }

    auto const & vertical_health() const { return health; }

    auto const & imu_context() const { return context; }

    auto const & bias_learning_parameters() const { return learning; }

    auto const & accelerometer_stability() const { return accelerometer; }

    auto const & gyroscope_stability() const { return gyroscope; }

    auto const & estimator_parameters() const { return estimator; }

    auto const & state() const { return nominal; }

    auto const & covariance() const { return diagonal; }

    auto const & resets() const { return report; }

    auto const & navigation_frame() const { return frame; }

    auto const & navigation_origin() const { return origin; }

    auto const & output_predictor() const { return output; }

    auto const & capabilities(std::uint64_t) const { return validity.capabilities; }

    auto const & output_validity(std::uint64_t) const { return validity; }

    auto const & navigation_variances() const { return variance; }

    Vector navigation_variance(unsigned index) const
    {
        __ESBMC_assert(index == 0, "Estimator summary requests position variance");
        return variance.position;
    }

    std::uint64_t fusion_time_us() const { return delayed_time; }

    bool prepare_output(Body & result)
    {
        ++preparations;
        result = body; // A failing preparation may have written a candidate.
        return preparation_ok;
    }
};

template <typename Message> struct Publication
{
    Message message{};
    bool delivered{};
    unsigned calls{};

    bool publish(Message const & value)
    {
        message = value;
        ++calls;
        return delivered;
    }
};
} // namespace caller_publication

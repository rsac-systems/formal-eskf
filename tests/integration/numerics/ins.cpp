// SPDX-License-Identifier: BSD-3-Clause

#include <cfenv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <source_location>
#include <xmmintrin.h>

#include <formal_eskf/geodesy/ecef.hpp>
#include <formal_eskf/linalg/backend/px4_matrix.hpp>
#include <formal_eskf/runtime/session/ins_session.hpp>
#include "DeploymentProfile.hpp"

namespace
{
namespace eskf = formal_eskf;
namespace profile = eskf::px4::profile;
namespace geo = eskf::geodesy;
using Backend = eskf::linalg::Px4MatrixBackend<double>;
using Session = eskf::runtime::InsSession<Backend, profile::InsLayout>;
using Ins = eskf::configuration::Ins;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Covariance = eskf::linalg::Matrix<Backend, 15, 15>;
using Quaternion = eskf::so3::UnitQuaternion<Backend>;

static_assert(ESKF_CODEGEN && ESKF_MAG_TILT && ESKF_ZUPT && !ESKF_QUAT_APPROX && !ESKF_RESET_APPROX);
static_assert(!Session::accumulated_imu && profile::input_period_us == 4000);
static_assert(profile::minimum_quaternion_norm == 1e-6 && profile::quaternion_squared_norm_tolerance == 1e-10);
constexpr double dt = profile::imu::nominal_interval_s;

void require(bool condition, std::source_location location = std::source_location::current())
{
    if (!condition)
    {
        std::fprintf(stderr, "Unexpected numerical probe result at %s:%u\n", location.file_name(), location.line());
        std::exit(EXIT_FAILURE);
    }
}

// Hexadecimal transport preserves every binary64 coefficient.
template <typename Value> void emit(char const * name, Value const & value)
{
    std::printf("%s", name);
    for (std::size_t i = 0; i < Value::row_count; ++i)
    {
        for (std::size_t j = 0; j < Value::column_count; ++j)
        {
            std::printf(" %a", value(i, j));
        }
    }
    std::puts("");
}

void singular_control(Ins::Parameters<Backend> parameters)
{
    parameters.process_noise = {};
    Covariance P;
    P(0, 0) = 1;
    P(0, 3) = 3;
    P(3, 0) = 3;
    P(3, 3) = 9;

    Covariance result;
    require(eskf::succeeded(eskf::predict_covariance(Ins::NominalState<Backend>{}, P, {}, dt, parameters, result)));
    emit("singular", result);
}

void record_transition(Ins::NominalState<Backend> const & state, eskf::ImuSample<Backend> const & imu)
{
    // Reconstruct the operators at the exact prior, independently check the
    // public prediction against their dense product and the pinned kernel.
    auto const R = eskf::so3::to_rotation_matrix(state.q_nb);
    Matrix attitude;
    require(eskf::succeeded(eskf::detail::attitude_error_transition(imu.angular_rate_b - state.b_g, dt,
                                                                    profile::minimum_quaternion_norm, attitude)));
    auto F = Covariance::identity();
    auto const interval = Matrix::identity() * dt;
    F.set_block<0, 3>(interval);
    F.set_block<3, 6>(-R * eskf::so3::hat<Backend>(imu.specific_force_b - state.b_a) * dt);
    F.set_block<3, 9>(-R * dt);
    F.set_block<6, 6>(attitude);
    F.set_block<6, 12>(-interval);

    emit("R", R);
    emit("F", F);
}

void record_pivots(Matrix const & S)
{
    using Factor = eskf::linalg::Cholesky<Backend>;
    using Access = eskf::linalg::detail::MatrixAccess;
    Matrix L;
    require(eskf::succeeded(Factor::factorize<3>(Access::storage(S), Access::storage(L))));

    Vector pivots;
    for (std::size_t i = 0; i < 3; ++i)
    {
        double residual = S(i, i);
        for (std::size_t j = 0; j < i; ++j)
        {
            residual = Factor::subtract_product(residual, L(i, j), L(i, j));
        }
        require(Backend::scalar_math_type::sqrt(residual) == L(i, i));
        pivots(i) = residual;
    }
    emit("L", L);
    emit("pivots", pivots);
}

void velocity_update(Ins::NominalState<Backend> & state, Covariance & P, Matrix const & V)
{
    constexpr auto model = eskf::detail::CorrectionModel::velocity;
    constexpr double minimum = profile::minimum_quaternion_norm;
    auto const z = Vector::from_row_major({0.025, -0.01, 0.02});
    auto const r = z - state.v_n;
    auto const H = eskf::velocity_jacobian<Backend>();
    eskf::linalg::Matrix<Backend, 15, 3> PHt, K;
    Matrix S;
    Covariance posterior;
    eskf::linalg::Vector<Backend, 15> dx;
    require(eskf::succeeded(eskf::correction_covariances<Backend, 15, 3, model>(P, r, H, V, minimum, PHt, S)));
    require(eskf::succeeded(eskf::detail::compute_correction_gain<Backend, 15, 3, model>(P, r, H, V, minimum, K)));
    require(eskf::succeeded(eskf::detail::apply_correction_gain<Backend, 15, 3, model>(P, r, H, V, K, dx, posterior)));

    Ins::ErrorState<Backend> error;
    eskf::detail::unpack_correction(dx, error);
    Matrix G;
    Covariance reset;
    require(eskf::succeeded(eskf::so3::right_jacobian(error.delta_theta_b, G)));
    require(eskf::succeeded(eskf::reset_covariance(error, posterior, reset)));

    // The public transaction drives the next prior. Replayed intermediates
    // are admissible only when they reproduce its complete covariance.
    require(eskf::succeeded(eskf::correct_velocity(state, P, z, V, minimum, state, P)));
    for (std::size_t i = 0; i < 15; ++i)
    {
        for (std::size_t j = 0; j < 15; ++j)
        {
            require(P(i, j) == reset(i, j));
        }
    }

    record_pivots(S);
    emit("PHt", PHt);
    emit("S", S);
    emit("K", K);
    emit("joseph", posterior);
    emit("G", G);
    emit("reset", P);
    emit("corrected", state.q_nb.coefficients());
}

void navigation()
{
    auto const parameters = profile::session_parameters<Session>().estimator;
    singular_control(parameters);

    Ins::NominalState<Backend> state;
    auto P = Covariance::identity() * 0.25;
    auto const V = Matrix::from_row_major({0.25, 0.03125, 0., 0.03125, 0.25, -0.03125, 0., -0.03125, 0.25});
    eskf::linalg::Matrix<Backend, 12, 12> noise;
    require(eskf::succeeded(eskf::discretize_process_noise(parameters.process_noise, dt, noise)));
    emit("noise", noise);
    emit("V", V);
    emit("initial", P);

    eskf::ImuSample<Backend> imu;
    imu.specific_force_b = Vector::from_row_major({0.01, -0.02, -9.81});
    imu.angular_rate_b = Vector::from_row_major({0.15, 0.02, 0.4});
    for (int k = 1; k <= 250; ++k)
    {
        record_transition(state, imu);
        require(eskf::succeeded(eskf::predict(state, P, imu, dt, parameters, state, P)));
        emit("prediction", P);
        emit("predicted", state.q_nb.coefficients());
        if (k % 10 == 0)
        {
            velocity_update(state, P, V);
        }
    }
}

void normalize(Quaternion::vector4_type const & input)
{
    Quaternion q;
    require(eskf::succeeded(Quaternion::from_coefficients(input, profile::minimum_quaternion_norm, q)));
    emit("input", input);
    emit("normalized", q.coefficients());
    std::printf("norm %a %a %a\n", eskf::linalg::squared_norm(input), eskf::linalg::norm(input),
                eskf::linalg::squared_norm(q.coefficients()));
}

void rotation(Vector const & v)
{
    Quaternion q;
    Vector recovered;
    Matrix J;
    require(eskf::succeeded(eskf::so3::exp(v, profile::minimum_quaternion_norm, q)));
    require(eskf::succeeded(eskf::so3::log(q, recovered)));
    require(eskf::succeeded(eskf::so3::right_jacobian(v, J)));

    emit("rotation", v);
    emit("exp", q.coefficients());
    emit("log", recovered);
    emit("jacobian", J);
    normalize(q.coefficients() * 3.25);
}

constexpr double tiny = std::numeric_limits<double>::denorm_min();
constexpr double normal = std::numeric_limits<double>::min();

void attitude()
{
    constexpr double pi = std::numbers::pi;
    for (double x : {0., tiny, normal, 1e-200, 1e-150, 0x1p-27, 0x1p-26, 0x1p-25, 0.0625, 1., pi, 2 * pi})
    {
        for (double v : {std::nextafter(x, -INFINITY), x, std::nextafter(x, INFINITY)})
        {
            rotation(Vector::from_row_major({v, 0., 0.}));
            rotation(Vector::from_row_major({0., -v, 0.}));
            rotation(Vector::from_row_major({v / 3, -2 * v / 3, 2 * v / 3}));
        }
    }

    for (int i = -512; i <= 512; ++i)
    {
        double const v = i * pi / 512;
        rotation(Vector::from_row_major({v / 3, -v / 3, 2 * v / 3}));
    }

    for (double v : {1e-6, 1., 1e30, 1e150, 0x1p+510})
    {
        normalize(Quaternion::vector4_type::from_row_major({v, tiny, -1e-190, 0.}));
        normalize(Quaternion::vector4_type::from_row_major({-v, 0.75 * v, v / 3, -v / 5}));
    }
}

void inverse(Vector const & ecef)
{
    geo::GeodeticPosition out{1., 2., 3.};
    auto const status = geo::ecef_to_geodetic(ecef, out);
    if (!eskf::succeeded(status))
    {
        require(status == eskf::Status::out_of_range && out.latitude_deg == 1. && out.longitude_deg == 2. &&
                out.height_ellipsoid_m == 3.);
        std::puts("rejected");
        return;
    }
    std::printf("inverse %a %a %a\n", out.latitude_deg, out.longitude_deg, out.height_ellipsoid_m);
}

void geography()
{
    namespace gd = geo::detail;
    constexpr auto pi = std::numbers::pi;
    std::printf("constants %a %a %a %a %a %a %a %a\n", gd::semi_major_axis_m, gd::flattening, gd::eccentricity_squared,
                1. - gd::eccentricity_squared, gd::semi_minor_axis_m, pi, pi / 180., 180. / pi);

    std::size_t count{};
    require(std::scanf("%zu", &count) == 1);
    for (std::size_t i = 0; i < count; ++i)
    {
        double degrees{};
        require(std::scanf("%la", &degrees) == 1);
        auto const t = gd::sin_cos_degrees<Backend::scalar_math_type>(degrees);
        std::printf("angular %a %a\n", t.sine, t.cosine);
    }

    // Read the commanded grid so the oracle knows every expected input.
    double lat{}, lon{}, h{};
    while (std::scanf("%la %la %la", &lat, &lon, &h) == 3)
    {
        Vector ecef;
        require(eskf::succeeded(geo::geodetic_to_ecef(geo::GeodeticPosition{lat, lon, h}, ecef)));
        emit("ecef", ecef);
        inverse(ecef);
    }
    require(std::feof(stdin));

    for (double x : {0., -0., tiny, normal, 1e-200, 1e-165, 1e-160, 1e-150, 1e-30, 1e-10})
    {
        for (double z : {6356752., -6356752.})
        {
            auto const ecef = Vector::from_row_major({x, -2 * x, z});
            emit("polar", ecef);
            inverse(ecef);
        }
    }
}
} // namespace

int main()
{
    require(std::fegetround() == FE_TONEAREST && (_mm_getcsr() & ((1U << 15U) | (1U << 6U))) == 0);
    navigation();
    attitude();
    geography();
}

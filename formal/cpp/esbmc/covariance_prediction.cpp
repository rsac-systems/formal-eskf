/*
 * formal-eskf is freely redistributable under the BSD 3-Clause License.
 * See the file "LICENSE" for information on usage and redistribution of this
 * file.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "covariance_oracle.hpp"
#if FORMAL_ESKF_PROOF_SESSION
#include "initialization/support.hpp"
#endif

#include <type_traits>

#include <formal_eskf/eskf/covariance_prediction.hpp>

#ifndef FORMAL_ESKF_PROOF_INS
#define FORMAL_ESKF_PROOF_INS 0
#endif
#ifndef FORMAL_ESKF_PROOF_PCOV_CONTRACT
#define FORMAL_ESKF_PROOF_PCOV_CONTRACT 0
#endif

namespace pcov_proof
{
using namespace contract_proof;
using namespace covariance_oracle;
#if FORMAL_ESKF_PROOF_SESSION
using Linalg = startup_proof::Backend;
static_assert(FORMAL_ESKF_PROOF_BINARY64 && FORMAL_ESKF_PROOF_INS && ESKF_CODEGEN == 1);
#else
using contract_proof::Linalg;
#endif
using Quaternion = formal_eskf::so3::UnitQuaternion<Linalg>;
using Vector3 = formal_eskf::linalg::Vector<Linalg, 3>;
using Math = typename Linalg::scalar_math_type;
static_assert(FORMAL_ESKF_PROOF_INS == 0 || FORMAL_ESKF_PROOF_INS == 1);
static_assert(FORMAL_ESKF_PROOF_ALIAS == 0 || FORMAL_ESKF_PROOF_ALIAS == 1);
using Configuration =
    std::conditional_t<FORMAL_ESKF_PROOF_INS, formal_eskf::configuration::Ins, formal_eskf::configuration::Ahrs>;
using State = Configuration::NominalState<Linalg>;
using Parameters = Configuration::Parameters<Linalg>;
using Noise = Configuration::ProcessNoise<Linalg>;
using Imu = formal_eskf::ImuSample<Linalg>;
constexpr std::size_t size = FORMAL_ESKF_PROOF_INS ? 15U : 3U;
constexpr std::size_t noise_size = FORMAL_ESKF_PROOF_INS ? 12U : 3U;
using Matrix = formal_eskf::linalg::Matrix<Linalg, size, size>;
using Matrix3 = formal_eskf::linalg::Matrix<Linalg, 3U, 3U>;
using NoiseMatrix = formal_eskf::linalg::Matrix<Linalg, noise_size, noise_size>;

bool same_noise(Noise const & a, Noise const & b)
{
    bool equal = same_vector(a.angular_rate_variance, b.angular_rate_variance);
#if FORMAL_ESKF_PROOF_INS
    equal = same_vector(a.specific_force_variance, b.specific_force_variance) &&
            same_vector(a.accelerometer_bias_random_walk_variance_density,
                        b.accelerometer_bias_random_walk_variance_density) &&
            same_vector(a.gyroscope_bias_random_walk_variance_density, b.gyroscope_bias_random_walk_variance_density) &&
            equal;
#endif
    return equal;
}

bool same_state(State const & a, State const & b)
{
    bool equal = same_vector(a.q_nb.coefficients(), b.q_nb.coefficients());
#if FORMAL_ESKF_PROOF_INS
    equal = same_vector(a.p_n, b.p_n) && same_vector(a.v_n, b.v_n) && same_vector(a.b_a, b.b_a) &&
            same_vector(a.b_g, b.b_g) && equal;
#endif
    return equal;
}

bool same_parameters(Parameters const & a, Parameters const & b)
{
    bool equal = same_noise(a.process_noise, b.process_noise) && same(a.dt_min, b.dt_min) && same(a.dt_max, b.dt_max) &&
                 same(a.minimum_quaternion_norm, b.minimum_quaternion_norm) &&
                 same(a.quaternion_squared_norm_tolerance, b.quaternion_squared_norm_tolerance);
#if FORMAL_ESKF_PROOF_INS
    equal = same_vector(a.gravity_n, b.gravity_n) && equal;
#endif
    return equal;
}

Status parameter_status(Scalar dt, Parameters const & p)
{
    if (!std::isfinite(dt) || !std::isfinite(p.dt_min) || !std::isfinite(p.dt_max) ||
        !std::isfinite(p.minimum_quaternion_norm))
    {
        return Status::non_finite_input;
    }

    if (p.dt_min <= Scalar{0} || p.dt_max < p.dt_min || p.minimum_quaternion_norm <= Scalar{0} ||
        p.minimum_quaternion_norm > Scalar{1})
    {
        return Status::domain_error;
    }

    return dt < p.dt_min || dt > p.dt_max ? Status::out_of_range : Status::success;
}

// Pure summaries require the matching selected-type transition, process-noise,
// quaternion and matrix producers. Legacy OpaqueMath results alone do not
// establish the session instantiation selected above.
// Every return/status is arbitrary; no finite/PSD/success premise is assumed.
// Check arguments AT the call boundary, before control-flow joins duplicate
// floating-point expressions. This is not an assumption or a mocked success.
struct Results
{
    bool covariance_finite;
    Status quaternion_status, noise_status, transition_status, finish_status;
    NoiseMatrix noise;
    Matrix3 transition, rotation, force_product, rotated_noise, force_scaled, bias_scaled;
    Matrix propagated, finished;
#if FORMAL_ESKF_PROOF_INS && !ESKF_CODEGEN
    Matrix3 noise_added[4];
#endif
};

struct Calls
{
    inline static Results const * result = nullptr;
    inline static State const * state = nullptr;
    inline static Parameters const * parameters = nullptr;
    inline static Imu const * imu = nullptr;
    inline static Matrix const * covariance = nullptr;
    inline static Scalar dt{};
    inline static unsigned quaternion = 0U, finite = 0U, noise = 0U, transition = 0U, rotation = 0U, product = 0U,
                           sandwich = 0U, noise_sandwich = 0U, generated = 0U, finish = 0U, scale = 0U;
#if FORMAL_ESKF_PROOF_INS && !ESKF_CODEGEN
    inline static unsigned add = 0U;
#endif
};

void check_candidate(Matrix const & actual)
{
#if ESKF_CODEGEN && FORMAL_ESKF_PROOF_INS
    __ESBMC_assert(same_matrix(actual, Calls::result->propagated),
                   "E-PCOV generated: publish the returned kernel candidate without arithmetic changes");
#else
    Scalar candidate[size * size]{}, propagated[size * size]{};
    flatten(actual, candidate);
    flatten(Calls::result->propagated, propagated);
#if FORMAL_ESKF_PROOF_INS
    Scalar added[4][9]{};
    for (std::size_t block = 0U; block < 4U; ++block)
    {
        flatten(Calls::result->noise_added[block], added[block]);
    }
#else
    Scalar noise[noise_size * noise_size]{};
    flatten(Calls::result->noise, noise);
#endif
    bool valid = true;
    for (std::size_t row = 0U; row < size; ++row)
    {
        for (std::size_t column = 0U; column < size; ++column)
        {
            Scalar entry = propagated[row * size + column];
#if FORMAL_ESKF_PROOF_INS
            if (row >= 3U && row / 3U == column / 3U)
            {
                entry = added[row / 3U - 1U][(row % 3U) * 3U + column % 3U];
            }
#else
            entry += noise[row * size + column];
#endif
            valid = same(candidate[row * size + column], entry) && valid;
        }
    }

    __ESBMC_assert(valid, "E-PCOV: all noise blocks and every unaffected covariance entry reach finalization");
#endif
}

#if FORMAL_ESKF_PROOF_INS
void check_transition(Matrix const & actual)
{
    Scalar fx[225]{}, bias[9]{}, force[9]{}, transition[9]{};
    flatten(actual, fx);
    flatten(Calls::result->bias_scaled, bias);
    flatten(Calls::result->force_scaled, force);
    flatten(Calls::result->transition, transition);
    Scalar const dt = Calls::dt;
    bool valid = true;
    for (std::size_t row = 0U; row < 15U; ++row)
    {
        for (std::size_t column = 0U; column < 15U; ++column)
        {
            Scalar entry = row == column ? Scalar{1} : Scalar{0};
            if (row < 3U && column >= 3U && column < 6U)
            {
                entry = (row == column - 3U ? Scalar{1} : Scalar{0}) * dt;
            }
            else if (row >= 3U && row < 6U && column >= 6U && column < 9U)
            {
                entry = force[(row - 3U) * 3U + column - 6U];
            }
            else if (row >= 3U && row < 6U && column >= 9U && column < 12U)
            {
                entry = bias[(row - 3U) * 3U + column - 9U];
            }
            else if (row >= 6U && row < 9U && column >= 6U && column < 9U)
            {
                entry = transition[(row - 6U) * 3U + column - 6U];
            }
            else if (row >= 6U && row < 9U && column >= 12U)
            {
                entry = -((row - 6U == column - 12U ? Scalar{1} : Scalar{0}) * dt);
            }
            valid = same(fx[row * 15U + column], entry) && valid;
        }
    }

    __ESBMC_assert(valid, "E-PCOV: every F_x block, sign, dt evaluation order and untouched zero/identity");
}
#endif
} // namespace pcov_proof

#if FORMAL_ESKF_PROOF_PCOV_CONTRACT
namespace formal_eskf::verification
{
// The selected-type E-NOISE storage producer must close this postcondition.
template <>
template <>
inline void
FixedArrayLinalg<contract_proof::Scalar, NoNormObserver<contract_proof::Scalar>, pcov_proof::Math>::set_zero<12U, 12U>(
    storage_type<12U, 12U> & matrix)
{
    matrix = {};
}

} // namespace formal_eskf::verification

namespace formal_eskf::detail
{
template <>
inline Status validate_prediction_quaternion<pcov_proof::Linalg>(pcov_proof::Quaternion const & q,
                                                                 contract_proof::Scalar tolerance)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::quaternion++ == 0U, "E-PCOV contract: one prior quaternion check");
    __ESBMC_assert(same_vector(q.coefficients(), Calls::state->q_nb.coefficients()) &&
                       same(tolerance, Calls::parameters->quaternion_squared_norm_tolerance),
                   "E-PCOV: validate the old quaternion with the requested tolerance");

    return Calls::result->quaternion_status;
}

template <>
inline Status attitude_error_transition<pcov_proof::Linalg>(pcov_proof::Vector3 const & omega,
                                                            contract_proof::Scalar dt, contract_proof::Scalar minimum,
                                                            pcov_proof::Matrix3 & output)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::transition++ == 0U, "E-PCOV contract: one attitude transition");
    __ESBMC_assert(same(dt, Calls::dt) && same(minimum, Calls::parameters->minimum_quaternion_norm),
                   "E-PCOV: actual dt and minimum reach the attitude transition");

    for (std::size_t i = 0U; i < 3U; ++i)
    {
        Scalar expected = Calls::imu->angular_rate_b(i);
#if FORMAL_ESKF_PROOF_INS
        expected -= Calls::state->b_g(i);
#endif
        __ESBMC_assert(same(omega(i), expected), "E-PCOV: transition consumes the bias-corrected angular rate");
    }

    if (Calls::result->transition_status == Status::success)
    {
        output = Calls::result->transition;
    }
    return Calls::result->transition_status;
}
#if ESKF_CODEGEN && FORMAL_ESKF_PROOF_INS
// Paired with the actual publisher in covariance_generated.cpp. The status is
// deliberately unconstrained: caller flow must not assume finite output/success.
template <> inline Status publish_covariance(pcov_proof::Matrix const & candidate, pcov_proof::Matrix & output)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::finish++ == 0U, "E-PCOV generated: one covariance publisher");

    check_candidate(candidate);
    if (Calls::result->finish_status == Status::success)
    {
        output = candidate;
    }

    return Calls::result->finish_status;
}
#else
template <> inline Status finish_covariance(pcov_proof::Matrix & candidate, pcov_proof::Matrix & output)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::finish++ == 0U, "E-PCOV contract: one covariance finalizer");

    check_candidate(candidate);
    if (Calls::result->finish_status == Status::success)
    {
        candidate = Calls::result->finished;
        output = Calls::result->finished;
    }

    return Calls::result->finish_status;
}
#endif
} // namespace formal_eskf::detail

#if ESKF_CODEGEN && FORMAL_ESKF_PROOF_INS
namespace formal_eskf::detail::generated
{
// Unconstrained result; kernel frame/symmetry is checked separately on this
// exact backend. Exact algebra and numerical error evidence remain distinct.
template <>
inline pcov_proof::Matrix ins_covariance(pcov_proof::Matrix const & F, pcov_proof::Matrix const & P,
                                         pcov_proof::Matrix3 const & R, pcov_proof::NoiseMatrix const & Q_i)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::generated++ == 0U, "E-PCOV generated: one prediction kernel call");

    check_transition(F);
    __ESBMC_assert(same_matrix(P, *Calls::covariance), "E-PCOV generated: complete OLD covariance reaches kernel");
    __ESBMC_assert(same_matrix(R, Calls::result->rotation), "E-PCOV generated: OLD attitude rotation reaches kernel");
    __ESBMC_assert(same_matrix(Q_i, Calls::result->noise),
                   "E-PCOV generated: complete discretized noise reaches kernel");

    return Calls::result->propagated;
}
} // namespace formal_eskf::detail::generated
#endif

namespace formal_eskf
{
template <>
inline Status discretize_process_noise<pcov_proof::Linalg>(pcov_proof::Noise const & noise, contract_proof::Scalar dt,
                                                           pcov_proof::NoiseMatrix & output)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::noise++ == 0U, "E-PCOV contract: one process noise discretization");
    __ESBMC_assert(same_noise(noise, Calls::parameters->process_noise) && same(dt, Calls::dt),
                   "E-PCOV: every process noise group and actual dt reach discretization");

    if (Calls::result->noise_status == Status::success)
    {
        output = Calls::result->noise;
    }
    return Calls::result->noise_status;
}
} // namespace formal_eskf

namespace formal_eskf::so3
{
template <> inline pcov_proof::Matrix3 to_rotation_matrix(pcov_proof::Quaternion const & q)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::rotation++ == 0U, "E-PCOV contract: one old-state rotation");
    __ESBMC_assert(same_vector(q.coefficients(), Calls::state->q_nb.coefficients()),
                   "E-PCOV: navigation rotation uses the OLD nominal attitude");

    return Calls::result->rotation;
}
} // namespace formal_eskf::so3

namespace formal_eskf::linalg
{
#if FORMAL_ESKF_PROOF_INS && !ESKF_CODEGEN
// The selected-type F-LINALG 3x3 addition producer is a required dependency.
// Bind every operand here; arbitrary returned cells include overflow and NaNs.
template <>
inline pcov_proof::Matrix3 Matrix<pcov_proof::Linalg, 3U, 3U>::operator+(pcov_proof::Matrix3 const & right) const
{
    using namespace pcov_proof;
    unsigned const block = Calls::add++;
    __ESBMC_assert(block < 4U, "E-PCOV add: exactly four noise blocks");
    Scalar left_cells[9]{}, right_cells[9]{}, propagated[225]{}, noise[144]{}, rotated[9]{};
    flatten(*this, left_cells);
    flatten(right, right_cells);
    flatten(Calls::result->propagated, propagated);
    flatten(Calls::result->noise, noise);
    flatten(Calls::result->rotated_noise, rotated);
    for (std::size_t row = 0U; row < 3U; ++row)
    {
        for (std::size_t column = 0U; column < 3U; ++column)
        {
            std::size_t const offset = 3U * (block + 1U);
            Scalar const expected_noise =
                block == 0U ? rotated[row * 3U + column] : noise[(3U * block + row) * 12U + 3U * block + column];
            __ESBMC_assert(same(left_cells[row * 3U + column], propagated[(offset + row) * 15U + offset + column]) &&
                               same(right_cells[row * 3U + column], expected_noise),
                           "E-PCOV add: complete propagated and noise operands in block order");
        }
    }
    return Calls::result->noise_added[block];
}
#endif

template <> inline bool all_finite(pcov_proof::Matrix const & matrix)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::finite++ == 0U, "E-PCOV: one complete input covariance check");
    __ESBMC_assert(same_matrix(matrix, *Calls::covariance), "E-PCOV: check the complete OLD covariance");

    return Calls::result->covariance_finite;
}

template <>
template <>
inline pcov_proof::Matrix3 Matrix<pcov_proof::Linalg, 3U, 3U>::operator*
    <3U>([[maybe_unused]] pcov_proof::Matrix3 const & right) const
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::product++ == 0U, "E-PCOV contract: one force Jacobian product");

#if FORMAL_ESKF_PROOF_INS
    Scalar const x = Calls::imu->specific_force_b(0U) - Calls::state->b_a(0U);
    Scalar const y = Calls::imu->specific_force_b(1U) - Calls::state->b_a(1U);
    Scalar const z = Calls::imu->specific_force_b(2U) - Calls::state->b_a(2U);
    Scalar const hat[9] = {Scalar{0}, -z, y, z, Scalar{0}, -x, -y, x, Scalar{0}};
    Scalar r[9]{}, a[9]{}, b[9]{};
    flatten(Calls::result->rotation, r);
    flatten(*this, a);
    flatten(right, b);
    for (std::size_t i = 0U; i < 9U; ++i)
    {
        __ESBMC_assert(same(a[i], -r[i]) && same(b[i], hat[i]),
                       "E-PCOV: force product operands are negative OLD R and hat(a_m-b_a)");
    }
#endif
    return Calls::result->force_product;
}

#if FORMAL_ESKF_PROOF_INS
// Actual selected-type 3x3 scaling requires F-LINALG evidence. The two unconstrained
// returned blocks avoid duplicating raw IEEE multiplications in caller flow.
// The fixed identity/dt block retains the production backend operation.
template <>
inline pcov_proof::Matrix3 Matrix<pcov_proof::Linalg, 3U, 3U>::operator*(contract_proof::Scalar scalar) const
{
    using namespace pcov_proof;
    unsigned const call = Calls::scale++;
    __ESBMC_assert(call < 3U && same(scalar, Calls::dt),
                   "E-PCOV scale: exactly three ordered blocks use the original dt");
    Scalar actual[9]{}, expected[9]{};
    flatten(*this, actual);
    if (call == 0U)
    {
        for (std::size_t i = 0U; i < 9U; ++i)
        {
            __ESBMC_assert(same(actual[i], i / 3U == i % 3U ? Scalar{1} : Scalar{0}),
                           "E-PCOV scale: first block is the complete identity");
        }

        Matrix result;
        pcov_proof::Linalg::template scale<3U, 3U>(m_storage, scalar, result.m_storage);
        return result;
    }
    if (call == 1U)
    {
        flatten(Calls::result->force_product, expected);
        for (std::size_t i = 0U; i < 9U; ++i)
        {
            __ESBMC_assert(same(actual[i], expected[i]), "E-PCOV scale: second block is the complete force product");
        }

        return Calls::result->force_scaled;
    }
    flatten(Calls::result->rotation, expected);
    for (std::size_t i = 0U; i < 9U; ++i)
    {
        __ESBMC_assert(same(actual[i], -expected[i]),
                       "E-PCOV scale: third block is the complete negative OLD rotation");
    }

    return Calls::result->bias_scaled;
}
#endif

template <> inline pcov_proof::Matrix sandwich(pcov_proof::Matrix const & transform, pcov_proof::Matrix const & p)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::sandwich++ == 0U, "E-PCOV contract: one complete covariance sandwich");
    __ESBMC_assert(same_matrix(p, *Calls::covariance), "E-PCOV: propagate the complete OLD covariance");

#if FORMAL_ESKF_PROOF_INS
    check_transition(transform);
#else
    __ESBMC_assert(same_matrix(transform, Calls::result->transition),
                   "E-PCOV: AHRS propagates with the returned transition");
#endif
    return Calls::result->propagated;
}
#if FORMAL_ESKF_PROOF_INS
template <> inline pcov_proof::Matrix3 sandwich(pcov_proof::Matrix3 const & transform, pcov_proof::Matrix3 const & p)
{
    using namespace pcov_proof;
    __ESBMC_assert(Calls::noise_sandwich++ == 0U, "E-PCOV contract: one complete anisotropic noise sandwich");
    __ESBMC_assert(same_matrix(transform, Calls::result->rotation), "E-PCOV: rotate velocity noise with OLD R");

    Scalar actual[9]{}, noise[144]{};
    flatten(p, actual);
    flatten(Calls::result->noise, noise);
    for (std::size_t row = 0U; row < 3U; ++row)
    {
        for (std::size_t column = 0U; column < 3U; ++column)
        {
            __ESBMC_assert(same(actual[row * 3U + column], noise[row * 12U + column]),
                           "E-PCOV: rotate the entire body acceleration noise block without assuming isotropy");
        }
    }

    return Calls::result->rotated_noise;
}
#endif
} // namespace formal_eskf::linalg
#endif

using namespace pcov_proof;

void verify_predict_covariance(State state, Matrix covariance, Imu imu, Scalar dt, Parameters parameters, Matrix output,
                               Results results)
{
    constexpr bool configured = FORMAL_ESKF_PROOF_PCOV_CONTRACT && !FORMAL_ESKF_PROOF_CONSTRUCTOR_CONTRACT &&
                                !FORMAL_ESKF_PROOF_ACCESS_CONTRACT && !FORMAL_ESKF_PROOF_PRODUCT_ENTRY_CONTRACT &&
                                !FORMAL_ESKF_PROOF_DOT_CONTRACT;
    __ESBMC_assert(configured, "Runner error: E-PCOV requires only its explicit caller summaries");

    if constexpr (!configured)
    {
        return;
    }

    auto const state_before = state;
    auto const imu_before = imu;
    auto const parameters_before = parameters;
    auto const covariance_before = covariance;
    Calls::result = &results;
    Calls::state = &state_before;
    Calls::imu = &imu_before;
    Calls::parameters = &parameters_before;
    Calls::covariance = &covariance_before;
    Calls::dt = dt;
#if FORMAL_ESKF_PROOF_ALIAS
    auto & target = covariance;
    (void)output;
#else
    auto & target = output;
#endif
    auto const before = target;
#if FORMAL_ESKF_PROOF_INS
    auto const status = formal_eskf::predict_covariance(state, covariance, imu, dt, parameters, target);
#else
    auto const status = formal_eskf::predict_covariance(covariance, imu, dt, parameters, target);
#endif

    Status expected = parameter_status(dt, parameters_before);
    unsigned quaternion_calls = 0U, finite_calls = 0U, noise_calls = 0U, transition_calls = 0U, rotation_calls = 0U,
             product_calls = 0U, sandwich_calls = 0U, noise_sandwich_calls = 0U, generated_calls = 0U,
             finish_calls = 0U, scale_calls = 0U;
#if FORMAL_ESKF_PROOF_INS
    if (expected == Status::success)
    {
        quaternion_calls = 1U;
        expected = results.quaternion_status;
    }
#endif
    if (expected == Status::success)
    {
        finite_calls = 1U;
        bool finite = results.covariance_finite && finite_vector(imu_before.angular_rate_b);
#if FORMAL_ESKF_PROOF_INS
        finite = finite_vector(state_before.b_a) && finite_vector(state_before.b_g) &&
                 finite_vector(imu_before.specific_force_b) && finite;
#endif
        if (!finite)
        {
            expected = Status::non_finite_input;
        }
    }
#if FORMAL_ESKF_PROOF_INS
    if (expected == Status::success)
    {
        bool finite = true;
        for (std::size_t i = 0U; i < 3U; ++i)
        {
            finite = std::isfinite(imu_before.angular_rate_b(i) - state_before.b_g(i)) &&
                     std::isfinite(imu_before.specific_force_b(i) - state_before.b_a(i)) && finite;
        }
        if (!finite)
        {
            expected = Status::non_finite_result;
        }
    }
#endif
    if (expected == Status::success)
    {
        noise_calls = 1U;
        expected = results.noise_status;
    }

    if (expected == Status::success)
    {
        transition_calls = 1U;
        expected = results.transition_status;
    }
#if FORMAL_ESKF_PROOF_INS
    if (expected == Status::success)
    {
        rotation_calls = 1U;
        product_calls = 1U;
        scale_calls = 3U;
        // Independent full-entry oracle: finite dt makes the fixed identity,
        // zero and +/-dt blocks finite. All 27 remaining returned coefficients
        // are checked here without assuming finite producer results.
        bool finite = true;
        for (std::size_t row = 0U; row < 3U; ++row)
        {
            for (std::size_t column = 0U; column < 3U; ++column)
            {
                finite = std::isfinite(results.force_scaled(row, column)) &&
                         std::isfinite(results.bias_scaled(row, column)) &&
                         std::isfinite(results.transition(row, column)) && finite;
            }
        }

        if (!finite)
        {
            expected = Status::non_finite_result;
        }
    }
#endif
    if (expected == Status::success)
    {
#if ESKF_CODEGEN && FORMAL_ESKF_PROOF_INS
        generated_calls = 1U;
#else
        sandwich_calls = 1U;
        noise_sandwich_calls = FORMAL_ESKF_PROOF_INS ? 1U : 0U;
#endif
        finish_calls = 1U;
        expected = results.finish_status;
    }

    __ESBMC_assert(status == expected, "E-PCOV: ordered validation, overflow and callee-status propagation");
    __ESBMC_assert(Calls::quaternion == quaternion_calls && Calls::finite == finite_calls &&
                       Calls::noise == noise_calls && Calls::transition == transition_calls &&
                       Calls::rotation == rotation_calls && Calls::product == product_calls &&
                       Calls::sandwich == sandwich_calls && Calls::noise_sandwich == noise_sandwich_calls &&
                       Calls::generated == generated_calls && Calls::finish == finish_calls &&
                       Calls::scale == scale_calls,
                   "E-PCOV: no skipped, repeated or premature callee calls");
#if FORMAL_ESKF_PROOF_INS && !ESKF_CODEGEN
    __ESBMC_assert(Calls::add == 4U * sandwich_calls,
                   "E-PCOV add: no skipped, repeated or premature noise block additions");
#endif

    if (status == Status::success)
    {
#if ESKF_CODEGEN && FORMAL_ESKF_PROOF_INS
        __ESBMC_assert(same_matrix(target, results.propagated), "E-PCOV generated: publish every kernel coefficient");
#else
        __ESBMC_assert(same_matrix(target, results.finished), "E-PCOV: publish every finalized coefficient on success");
#endif
    }
    else
    {
        __ESBMC_assert(same_matrix(target, before), "E-PCOV: preserve every output coefficient on any failure");
    }
#if !FORMAL_ESKF_PROOF_ALIAS
    __ESBMC_assert(same_matrix(covariance, covariance_before), "E-PCOV: distinct input covariance is unchanged");
#endif
    __ESBMC_assert(pcov_proof::same_state(state, state_before) && same_parameters(parameters, parameters_before) &&
                       same_vector(imu.specific_force_b, imu_before.specific_force_b) &&
                       same_vector(imu.angular_rate_b, imu_before.angular_rate_b),
                   "E-PCOV: complete nominal state, parameters and IMU frame, including unused IEEE fields");
}

int main() { return 0; }

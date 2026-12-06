// SPDX-License-Identifier: BSD-3-Clause

#include "height_transaction_support.hpp"

#ifndef FORMAL_ESKF_PROOF_HEIGHT_SOURCE
#define FORMAL_ESKF_PROOF_HEIGHT_SOURCE 0
#endif

#ifndef FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
#define FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC 0
#endif

namespace height_process_proof
{
using namespace height_transaction_proof;
using HeightRow = formal_eskf::linalg::Matrix<Backend, 1, 15>;
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
static_assert(FORMAL_ESKF_PROOF_SESSION_SOLVE && FORMAL_ESKF_PROOF_BINARY64 && ESKF_CODEGEN);

struct Projection
{
    formal_eskf::geodesy::LocalNed<Backend> frame;
    formal_eskf::runtime::HeightDatum<Backend> datum;
    Scalar reference;
    HeightRow H, product;
    Scalar variance;
};
#endif
using Measurement = formal_eskf::runtime::NavigationFusionResult<Backend, 1U>;
constexpr Source source = static_cast<Source>(FORMAL_ESKF_PROOF_HEIGHT_SOURCE);
constexpr bool barometer = source == Source::barometer;
static_assert(FORMAL_ESKF_PROOF_HEIGHT_SOURCE == 0 || FORMAL_ESKF_PROOF_HEIGHT_SOURCE == 1);

// These fields are outside every summarized producer's write footprint.
void retain_constants(Manager & candidate, Manager const & original)
{
    candidate.m_parameters = original.m_parameters;
    candidate.m_precision = original.m_precision;
    candidate.m_origin_altitude = original.m_origin_altitude;
    candidate.m_started = original.m_started;
    candidate.m_tick = original.m_tick;
}

struct Management
{
    Manager manager{height_proof::parameters()};
    Result result;
};

struct Phase
{
    Manager manager{height_proof::parameters()};
    State state;
    Covariance covariance;
    Result result;
};

// Snapshot six scalar values without invoking the verifier's std::array copy
// constructor. Production permissions keep their actual type and full domain.
struct PermissionSnapshot
{
    bool ax{}, ay{}, az{}, gx{}, gy{}, gz{};
};

PermissionSnapshot snapshot(Permissions const & value)
{
    return {value.accelerometer[0], value.accelerometer[1], value.accelerometer[2],
            value.gyroscope[0],     value.gyroscope[1],     value.gyroscope[2]};
}

bool same_permissions(Permissions const & value, PermissionSnapshot const & saved)
{
    return value.accelerometer[0] == saved.ax && value.accelerometer[1] == saved.ay &&
           value.accelerometer[2] == saved.az && value.gyroscope[0] == saved.gx && value.gyroscope[1] == saved.gy &&
           value.gyroscope[2] == saved.gz;
}

struct Calls
{
    inline static Manager::Geometry const * geometry = nullptr;
    inline static Scalar height_variance{};
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
    inline static Projection const * projection = nullptr;
    inline static unsigned products{};
#endif
    inline static Management const * admitted = nullptr;
    inline static Management const * prepared = nullptr;
    inline static Phase const * reset = nullptr;
    inline static Phase const * recovered = nullptr;
    inline static Manager const * before_recovery = nullptr;
    inline static Result const * recovery_result = nullptr;
    inline static Manager const * initial = nullptr;
    inline static Manager const * ready = nullptr;
    inline static Result initial_result{}, ready_result{};
    inline static Sample sample{};
    inline static State const * prior = nullptr;
    inline static State const * fused = nullptr;
    inline static State const * limited = nullptr;
    inline static Covariance const * covariance = nullptr;
    inline static Covariance const * fused_covariance = nullptr;
    inline static Measurement measurement{};
    inline static Bias bias{};
    inline static PermissionSnapshot permissions{};
    inline static Acceleration acceleration{};
    inline static std::uint64_t now{};
    inline static Scalar variance{}, observation{}, observation_variance{}, reset_altitude{}, reset_variance{};
    inline static Status limit_status{}, prediction_status{}, observation_status{};
    inline static Scalar predicted_altitude{};
    inline static bool admit{}, prepare{}, velocity{}, ground{}, receipt_recent{};
    inline static unsigned admissions{}, preparations{}, predictions{}, observations{}, biases{}, resets{}, fusions{},
        limits{}, recoveries{};
};

Scalar height_coefficient(std::size_t column)
{
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
    return Calls::projection->H(0, column);
#else
    return column == 2 ? Scalar{1} : Scalar{0};
#endif
}
} // namespace height_process_proof

#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
namespace formal_eskf::linalg
{
template <>
template <>
height_process_proof::HeightRow Matrix<height_process_proof::Backend, 1, 15>::operator*
    <15>(height_process_proof::Covariance const & other) const
{
    using namespace height_process_proof;
    __ESBMC_assert(Calls::products++ == 0 && Calls::admit && Calls::predictions == 1 &&
                       Calls::prediction_status == Status::success && same_matrix(*this, Calls::projection->H) &&
                       same_matrix(other, *Calls::covariance),
                   "Height projection: first product uses the complete predicted H and original covariance");
    return Calls::projection->product;
}

template <>
template <>
Matrix<height_process_proof::Backend, 1, 1> Matrix<height_process_proof::Backend, 1, 15>::operator*
    <1>(Matrix<height_process_proof::Backend, 15, 1> const & other) const
{
    using namespace height_process_proof;
    __ESBMC_assert(Calls::products++ == 1 && same_matrix(*this, Calls::projection->product),
                   "Height projection: second product receives the first product unchanged");
    for (std::size_t row = 0; row < 15; ++row)
    {
        __ESBMC_assert(same(other(row, 0), Calls::projection->H(0, row)),
                       "Height projection: every transposed height Jacobian coefficient is forwarded");
    }
    Matrix<Backend, 1, 1> result;
    result(0, 0) = Calls::projection->variance;
    return result;
}
} // namespace formal_eskf::linalg
#endif

// Each summary is a separate producer boundary: admission/filter, bias equation,
// reset/recovery, numerical fusion and bias limiting. Arbitrary outputs retain
// failure paths. This file proves their actual process() caller, not the producer.
namespace formal_eskf::runtime
{
// The actual flat prediction and observation-preparation producers are checked
// separately. Keep their numeric outputs arbitrary here, including failures;
// only successful finiteness and the flat Down row are producer guarantees.
template <>
inline Status HeightAiding<height_process_proof::Backend>::height_prediction(state_type const & state,
                                                                             Geometry const * geometry,
                                                                             prediction_type & output) const
{
    using namespace height_process_proof;
    __ESBMC_assert(Calls::predictions++ == 0U && geometry == Calls::geometry,
                   "Height process: one height prediction uses the declared geometry after admission");
    check_state(state, *Calls::prior);
    check_manager(*this, Calls::admitted->manager);
    if (Calls::prediction_status == Status::success)
    {
        prediction_type candidate;
        candidate.altitude = Calls::predicted_altitude;
        for (std::size_t column = 0; column < 15; ++column)
        {
            candidate.H(0, column) = height_coefficient(column);
        }
        output = candidate;
    }
    return Calls::prediction_status;
}

template <>
inline Status prepare_height_observation<height_process_proof::Backend, height_process_proof::Scalar>(
    HeightPrediction<height_process_proof::Backend, height_process_proof::Scalar> const & prediction,
    height_process_proof::Scalar measured_altitude, height_process_proof::Scalar prior_offset,
    FrameObservation<height_process_proof::Backend, 1> & output, double allowance)
{
    using namespace height_process_proof;
    __ESBMC_assert(Calls::observations++ == 0U && same(prediction.altitude, Calls::predicted_altitude) &&
                       same(measured_altitude, Calls::sample.altitude) &&
                       same(prior_offset, Calls::ready->m_sessions[FORMAL_ESKF_PROOF_HEIGHT_SOURCE].bias.value) &&
                       (__builtin_bit_cast(std::uint64_t, allowance) ==
                            __builtin_bit_cast(std::uint64_t, Calls::ready->m_precision.position_m) ||
                        (std::isnan(allowance) && std::isnan(Calls::ready->m_precision.position_m))),
                   "Height process: observation preparation receives PRIOR bias and the declared height and allowance");
    for (std::size_t column = 0; column < 15; ++column)
    {
        __ESBMC_assert(same(prediction.H(0, column), height_coefficient(column)),
                       "Height process: preparation receives the complete predicted height Jacobian");
    }
    if (Calls::observation_status == Status::success)
    {
        FrameObservation<Backend, 1> candidate;
        candidate.innovation(0) = Calls::observation;
        candidate.H = prediction.H;
        output = candidate;
    }
    return Calls::observation_status;
}

template <>
inline bool HeightAiding<height_process_proof::Backend>::admit(Source selected, std::uint64_t now,
                                                               Sample const & sample, bool receipt_recent,
                                                               Result & result)
{
    using namespace height_process_proof;
    __ESBMC_assert(Calls::admissions++ == 0U && selected == source && now == Calls::now &&
                       same_sample(sample, Calls::sample) && receipt_recent == Calls::receipt_recent,
                   "Height process: source admission receives the original source, epoch and complete sample");

    check_manager(*this, *Calls::initial);
    check_result(result, Calls::initial_result);
    *this = Calls::admitted->manager;
    result = Calls::admitted->result;
    return Calls::admit;
}

template <>
inline bool HeightAiding<height_process_proof::Backend>::prepare_barometer(Sample const & sample, value_type altitude,
                                                                           Result & result)
{
    using namespace height_process_proof;
    __ESBMC_assert(barometer && Calls::admit && Calls::preparations++ == 0U && same_sample(sample, Calls::sample) &&
                       same(altitude, Calls::predicted_altitude),
                   "Height process: barometer warmup uses the original state altitude after admission");

    check_manager(*this, Calls::admitted->manager);
    auto expected_result = Calls::admitted->result;
    expected_result.status = Status::success;
    check_result(result, expected_result);
    *this = Calls::prepared->manager;
    result = Calls::prepared->result;
    return Calls::prepare;
}

template <>
inline void
HeightBias<height_process_proof::Scalar>::fuse(height_process_proof::Scalar measurement,
                                               height_process_proof::Scalar noise, height_process_proof::Scalar sensor,
                                               HeightBiasParameters<height_process_proof::Scalar> const & parameters)
{
    using namespace height_process_proof;
    auto expected_parameters = height_proof::parameters();
    auto supplied_parameters = expected_parameters;
    supplied_parameters.bias = parameters;
    __ESBMC_assert(same_parameters(supplied_parameters, expected_parameters),
                   "Height process: bias learning receives complete configured settings");

    auto const & ready = *Calls::ready;
    auto const & aid = ready.m_sessions[FORMAL_ESKF_PROOF_HEIGHT_SOURCE];
    __ESBMC_assert(Calls::biases++ == 0U && aid.active && ready.m_reference != source && same_bias(*this, aid.bias) &&
                       same(measurement, Calls::sample.altitude - Calls::predicted_altitude) &&
                       same(noise, Calls::variance + Calls::height_variance) && same(sensor, Calls::variance) &&
                       std::isfinite(sensor) && sensor > Scalar{0},
                   "Height process: only an active nonreference learns bias, with admitted positive sensor variance");

    Scalar const prior_interval = dt;
    *this = Calls::bias;
    dt = prior_interval;
}

template <>
inline void HeightAiding<height_process_proof::Backend>::reset_height(Source selected, std::uint64_t now,
                                                                      value_type altitude, value_type variance,
                                                                      state_type & state, covariance_type & P,
                                                                      Result & result, Geometry const * geometry)
{
    using namespace height_process_proof;
    __ESBMC_assert(geometry == Calls::geometry, "Height process: reset retains the declared geometry");

    check_state(state, *Calls::prior);
    check_matrix(P, *Calls::covariance);
    __ESBMC_assert(
        Calls::resets++ == 0U && selected == source && now == Calls::now && same(altitude, Calls::reset_altitude) &&
            same(variance, Calls::reset_variance),
        "Height process: startup/numerical reset uses the selected altitude and variance on the current candidate");

    check_manager(*this, *Calls::ready);
    check_result(result, Calls::ready_result);
    *this = Calls::reset->manager;
    state = Calls::reset->state;
    P = Calls::reset->covariance;
    result = Calls::reset->result;
}

template <>
inline void HeightAiding<height_process_proof::Backend>::recover(Source selected, std::uint64_t now,
                                                                 Sample const & sample, value_type variance,
                                                                 bool velocity, state_type & state, covariance_type & P,
                                                                 Result & result, Acceleration const & acceleration,
                                                                 Geometry const * geometry)
{
    using namespace height_process_proof;
    __ESBMC_assert(geometry == Calls::geometry, "Height process: recovery retains the declared geometry");

    auto const & expected = *Calls::before_recovery;
    __ESBMC_assert(Calls::recoveries++ == 0U && selected == source && now == Calls::now &&
                       same_sample(sample, Calls::sample) && same(variance, Calls::variance) &&
                       velocity == Calls::velocity && acceleration.bad == Calls::acceleration.bad &&
                       acceleration.times.update_time_us == Calls::acceleration.times.update_time_us &&
                       acceleration.times.last_good_time_us == Calls::acceleration.times.last_good_time_us,
                   "Height process: recovery follows successful fusion status and receives complete accounting/health");

    if (Calls::measurement.fusion.decision == FusionDecision::fused)
    {
        check_state(state, *Calls::limited);
    }
    else
    {
        check_state(state, *Calls::fused);
    }
    check_matrix(P, *Calls::fused_covariance);
    check_manager(*this, expected);
    check_result(result, *Calls::recovery_result);
    *this = Calls::recovered->manager;
    state = Calls::recovered->state;
    P = Calls::recovered->covariance;
    result = Calls::recovered->result;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::runtime
{
template <>
inline NavigationFusionResult<height_process_proof::Backend, 1U>
fuse_frame_height(height_process_proof::State const & state, height_process_proof::Covariance const & P,
                  FrameObservation<height_process_proof::Backend, 1> const & observation,
                  height_process_proof::Scalar variance, height_process_proof::Scalar minimum,
                  height_process_proof::Scalar gate, bool bad, height_process_proof::State & output,
                  height_process_proof::Covariance & covariance, configuration::Ins::BiasUpdate const & permissions,
                  height_process_proof::Scalar deadzone)
{
    using namespace height_process_proof;
    check_state(state, *Calls::prior);
    check_matrix(P, *Calls::covariance);
    __ESBMC_assert(
        Calls::fusions++ == 0U && &state == &output && &P == &covariance &&
            same(observation.innovation(0), Calls::observation) && same(variance, Calls::observation_variance) &&
            same(minimum, static_cast<Scalar>(px4::profile::minimum_quaternion_norm)) &&
            same(gate, static_cast<Scalar>(px4::profile::height::gate_sigma)) && bad == Calls::acceleration.bad &&
            same_permissions(permissions, Calls::permissions) &&
            same(deadzone, barometer && Calls::ground
                               ? static_cast<Scalar>(px4::profile::height::ground_effect_deadzone_m)
                               : Scalar{0}),
        "Height process: fusion freezes PRIOR bias, forwards complete permissions and limits deadzone to barometer");

    for (std::size_t column = 0; column < 15; ++column)
    {
        __ESBMC_assert(same(observation.H(0, column), height_coefficient(column)),
                       "Height process: observation forwards the complete predicted height Jacobian");
    }

    output = *Calls::fused;
    covariance = *Calls::fused_covariance;
    return Calls::measurement;
}

template <>
inline Status limit_bias(height_process_proof::State & state, BiasLimits<height_process_proof::Scalar> limits)
{
    using namespace height_process_proof;
    auto const expected = px4::profile::bias_limits<Scalar>();
    check_state(state, *Calls::fused);
    __ESBMC_assert(Calls::limits++ == 0U && same(limits.accelerometer, expected.accelerometer) &&
                       same(limits.gyroscope, expected.gyroscope),
                   "Height process: successful fusion invokes deployment bias limits before recording progress");

    state = *Calls::limited;
    return Calls::limit_status;
}
} // namespace formal_eskf::runtime

using namespace height_process_proof;

void verify_height_process(Manager owner, State state, Covariance P, Sample sample, std::uint64_t now, Result result,
                           Permissions permissions, Acceleration acceleration, bool velocity, bool ground,
                           Management admitted, Management prepared, Phase reset, Phase recovered,
                           Measurement measurement, State fused, Covariance fused_P, State limited, Status limit_status,
                           Bias bias, bool admit, bool prepare, bool receipt_recent, bool numerical_reset_required,
                           Status prediction_status, Scalar predicted_altitude, Status observation_status,
                           Scalar residual
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
                           ,
                           Projection projection
#endif
)
{
    height_proof::bind_parameters(owner);
    // The independently checked admission producer establishes this on true.
    __ESBMC_assume(!admit || (sample.time_us != 0U && sample.time_us <= now && altitude_valid(sample.altitude) &&
                              std::isfinite(sample.variance) && sample.variance > Scalar{0}));
    // Producer frame contracts retain these fields. Construct the summaries
    // with the original values rather than independent symbols constrained by
    // floating-point equality; all mutable producer outputs remain arbitrary.
    retain_constants(admitted.manager, owner);
    retain_constants(prepared.manager, owner);
    retain_constants(reset.manager, owner);
    retain_constants(recovered.manager, owner);
    __ESBMC_assume(history_domain(owner, now) && history_domain(admitted.manager, now) &&
                   history_domain(prepared.manager, now) && history_domain(reset.manager, now) &&
                   history_domain(recovered.manager, now) && bias_domain(bias));
    bool const control = control_domain(owner);
    __ESBMC_assume(!control || (control_domain(admitted.manager) && control_domain(prepared.manager) &&
                                control_domain(reset.manager) && control_domain(recovered.manager)));
    auto const before = owner;
    auto const prior_state = state;
    auto const prior_covariance = P;
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
    Manager::Geometry geometry{projection.frame, projection.datum, projection.reference};
    Calls::geometry = &geometry;
    Calls::projection = &projection;
    Calls::products = 0;
    Calls::height_variance = projection.variance;
#else
    Calls::geometry = nullptr;
    Calls::height_variance = P(2, 2);
#endif
    Calls::initial = &before;
    Calls::initial_result = result;
    Calls::admitted = &admitted;
    Calls::prepared = &prepared;
    Calls::reset = &reset;
    Calls::recovered = &recovered;
    Calls::sample = sample;
    Calls::prior = &prior_state;
    Calls::covariance = &prior_covariance;
    Calls::permissions = snapshot(permissions);
    Calls::acceleration = acceleration;
    Calls::now = now;
    Calls::velocity = velocity;
    Calls::ground = ground;
    Calls::receipt_recent = receipt_recent;
    Calls::admit = admit;
    Calls::prepare = prepare;
    Calls::measurement = measurement;
    Calls::fused = &fused;
    Calls::fused_covariance = &fused_P;
    Calls::limited = &limited;
    Calls::limit_status = limit_status;
    Calls::bias = bias;
    Calls::prediction_status = prediction_status;
    Calls::observation_status = observation_status;
    Calls::predicted_altitude = predicted_altitude;
    Calls::observation = residual;
    // Independently checked numerical preparation establishes these on success.
    __ESBMC_assume(prediction_status != Status::success || std::isfinite(predicted_altitude));
    __ESBMC_assume(observation_status != Status::success || std::isfinite(residual));
    Calls::admissions = Calls::preparations = Calls::predictions = Calls::observations = Calls::biases = Calls::resets =
        Calls::fusions = Calls::limits = Calls::recoveries = 0U;
    Manager expected = admitted.manager;
    Result expected_result = admitted.result;
    Scalar const altitude = predicted_altitude;
    bool const variance_finite = std::isfinite(Calls::height_variance);
    bool const observation_ok =
        prediction_status == Status::success && variance_finite && Calls::height_variance >= Scalar{0};
    if (admit)
    {
        expected_result.status = prediction_status != Status::success ? prediction_status
                                 : !variance_finite                   ? Status::non_finite_result
                                 : Calls::height_variance < Scalar{0} ? Status::domain_error
                                                                      : Status::success;
        if (!observation_ok)
        {
            auto & evidence = expected_result.evidence[FORMAL_ESKF_PROOF_HEIGHT_SOURCE];
            evidence.evaluated = true;
            evidence.fusion.status = expected_result.status;
        }
    }

    if (admit && observation_ok && barometer)
    {
        expected = prepared.manager;
        expected_result = prepared.result;
        if (!prepare && expected_result.status != Status::success)
        {
            auto & evidence = expected_result.evidence[FORMAL_ESKF_PROOF_HEIGHT_SOURCE];
            evidence.evaluated = true;
            evidence.fusion.status = expected_result.status;
        }
    }

    bool const ready = admit && observation_ok && (!barometer || prepare);
    auto const ready_owner = expected;
    Calls::ready = &ready_owner;
    Calls::ready_result = expected_result;
    auto & aid = expected.m_sessions[FORMAL_ESKF_PROOF_HEIGHT_SOURCE];
    bool const numerical_reset = ready && numerical_reset_required && (!barometer || receipt_recent);
    bool const start = ready && !numerical_reset && !aid.active && (!barometer || receipt_recent);
    bool const active = ready && !numerical_reset && aid.active;
    Calls::variance =
        !barometer && expected.m_sessions[0U].active && sample.variance > Scalar{100} ? Scalar{100} : sample.variance;
    Calls::observation_variance = Calls::variance + aid.bias.variance;
    Calls::reset_altitude =
        numerical_reset ? (barometer ? expected.m_barometer_lpf : sample.altitude) - aid.bias.value : sample.altitude;
    Calls::reset_variance = numerical_reset ? Calls::observation_variance : Calls::variance;
    Status const preparation_status = observation_status;
    bool const fuse = active && preparation_status == Status::success;
    bool const learn = fuse && expected.m_reference != source;
    bool const success = fuse && measurement.fusion.status == Status::success;
    bool const limit = success && measurement.fusion.decision == formal_eskf::runtime::FusionDecision::fused;
    bool const recover = success && (!limit || limit_status == Status::success);
    if (active)
    {
        expected_result.status = preparation_status;
        if (!fuse)
        {
            auto & evidence = expected_result.evidence[FORMAL_ESKF_PROOF_HEIGHT_SOURCE];
            evidence.evaluated = true;
            evidence.fusion.status = preparation_status;
        }
    }
    if (learn)
    {
        Scalar const prior_interval = aid.bias.dt;
        aid.bias = bias;
        aid.bias.dt = prior_interval;
    }

    if (numerical_reset)
    {
        expected = reset.manager;
        expected_result = reset.result;
        if (reset.result.status == Status::success)
        {
            aid.active = true;
            aid.stop_reason = Reason::none;
            if (expected.m_reference == Source::none)
            {
                expected.m_reference = source;
            }
        }
    }

    if (start)
    {
        if (!barometer)
        {
            expected = reset.manager;
            expected_result = reset.result;
            if (reset.result.status == Status::success)
            {
                aid.bias = Bias{height_proof::parameters().bias};
                expected.m_gnss_reference_initialized = true;
                expected.m_reference = source;
            }
        }
        else
        {
            expected_result.status = Status::success;
            aid.bias.value = expected.m_barometer_lpf - altitude;
        }

        if (barometer || reset.result.status == Status::success)
        {
            aid.active = true;
            aid.stop_reason = Reason::none;
            aid.progress_time = now;
        }
    }

    if (fuse)
    {
        aid.fusion_reset = false;
        aid.fusion = measurement.fusion;
        auto & evidence = expected_result.evidence[FORMAL_ESKF_PROOF_HEIGHT_SOURCE];
        evidence.evaluated = true;
        evidence.fusion = measurement.fusion;
        evidence.fusion_innovation = measurement.fusion_innovation(0);
        evidence.limited = measurement.innovation_limited;
        auto & diagnostic = expected_result.diagnostics[FORMAL_ESKF_PROOF_HEIGHT_SOURCE];
        diagnostic.time_us = sample.time_us;
        diagnostic.innovation = measurement.fusion.innovation(0);
        diagnostic.test_ratio = measurement.fusion.test_ratio(0);
        diagnostic.valid = measurement.fusion.diagnostics_valid;
        diagnostic.measurement = true;
        aid.fusion_innovation = measurement.fusion_innovation(0U);
        aid.innovation_limited = measurement.innovation_limited;
        expected_result.status = aid.fusion.status;
        if (limit)
        {
            expected_result.status = limit_status;
            if (limit_status == Status::success)
            {
                aid.fused_time = aid.progress_time = expected.m_last_height_progress = now;
                ++expected_result.fused;
            }
        }
        else if (success)
        {
            ++expected_result.rejected;
        }

        Calls::before_recovery = &expected;
        Calls::recovery_result = &expected_result;
    }

    owner.process(source, now, sample, velocity, state, P, result, permissions, acceleration, ground, Calls::geometry,
                  receipt_recent, numerical_reset_required);
#if FORMAL_ESKF_PROOF_HEIGHT_GEOGRAPHIC
    __ESBMC_assert(
        Calls::products == 2 * unsigned(admit && prediction_status == Status::success),
        "Height projection: both products occur exactly after successful prediction and before admission of variance");
#endif
    __ESBMC_assert(
        Calls::admissions == 1U && Calls::preparations == static_cast<unsigned>(admit && observation_ok && barometer) &&
            Calls::predictions == static_cast<unsigned>(admit) &&
            Calls::observations == static_cast<unsigned>(active) && Calls::biases == static_cast<unsigned>(learn) &&
            Calls::resets == static_cast<unsigned>(numerical_reset || (start && !barometer)) &&
            Calls::fusions == static_cast<unsigned>(fuse) && Calls::limits == static_cast<unsigned>(limit) &&
            Calls::recoveries == static_cast<unsigned>(recover),
        "Height process: exact startup, nonreference bias, fusion, limiting and recovery eligibility");

    if (recover)
    {
        check_manager(owner, recovered.manager);
        check_result(result, recovered.result);
        check_state(state, recovered.state);
        check_matrix(P, recovered.covariance);
    }
    else
    {
        check_manager(owner, expected);
        check_result(result, expected_result);
        if (numerical_reset || (start && !barometer))
        {
            check_state(state, reset.state);
            check_matrix(P, reset.covariance);
        }
        else if (fuse)
        {
            if (limit)
            {
                check_state(state, limited);
            }
            else
            {
                check_state(state, fused);
            }
            check_matrix(P, fused_P);
        }
        else
        {
            check_state(state, prior_state);
            check_matrix(P, prior_covariance);
        }
    }

    __ESBMC_assert(!control || control_domain(owner),
                   "Height process: control-domain induction through every source phase and failure");
    __ESBMC_assert(history_domain(owner, now) && same_owner_constants(owner, before),
                   "Height process: admitted producer domains preserve chronological and bias-ceiling induction");
    __ESBMC_assert(same_sample(sample, Calls::sample) && same_permissions(permissions, Calls::permissions),
                   "Height process: borrowed sample and bias permissions remain unchanged");
}

int main() { return 0; }

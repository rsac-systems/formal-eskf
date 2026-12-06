// SPDX-License-Identifier: BSD-3-Clause

#include <initializer_list>
#include "../height_transaction_support.hpp"

#ifndef FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE
#define FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE 0
#endif

namespace height_update_proof
{
using namespace height_transaction_proof;
using Receipt = formal_eskf::runtime::ObservationReceipt;
using Geometry = Manager::Geometry;
using Frame = formal_eskf::geodesy::LocalNed<Backend>;
using Datum = formal_eskf::runtime::HeightDatum<Backend>;

struct Effect
{
    Manager owner{{}};
    State state;
    Covariance covariance;
    Result result;
};

struct Replies
{
    Effect barometer, gnss, reset;
    Scalar variance, altitude;
    Status prediction;
};

Manager const * original;
State const * public_state;
Covariance const * public_covariance;
Manager before{{}};
State before_state;
Covariance before_covariance;
State expected_state;
Covariance expected_covariance;
Sample const * barometer;
Sample const * gnss;
Permissions const * permission;
Replies const * replies;
Geometry const * geometry;
Receipt receipt;
Acceleration health;
std::uint64_t now;
bool velocity, ground, numerical;
unsigned processes, barometer_processes, gnss_processes, resets, predictions;
Result last_result;
bool producer_history, producer_control, producer_constants, producer_bias_domain;

void unpublished()
{
    check_manager(*original, before);
    check_state(*public_state, before_state);
    check_matrix(*public_covariance, before_covariance);
}

void apply(Manager & owner, State & state, Covariance & P, Result & result, Effect const & effect)
{
    unpublished();
    __ESBMC_assert(&owner != original && &state != public_state && &P != public_covariance,
                   "Height update: producers may change only unpublished candidate objects");
    owner = effect.owner;
    state = effect.state;
    P = effect.covariance;
    result = effect.result;
    last_result = result;
    producer_history &= history_domain(effect.owner, now);
    producer_control &= control_domain(effect.owner);
    producer_constants &= same_owner_constants(effect.owner, before);
    expected_state = effect.state;
    expected_covariance = effect.covariance;
}
} // namespace height_update_proof

namespace formal_eskf::runtime
{
template <> void HeightBias<double>::predict(double interval, HeightBiasParameters<double> const & parameters)
{
    using namespace height_update_proof;
    auto expected = before.m_parameters;
    auto supplied = expected;
    supplied.bias = parameters;
    Scalar const expected_interval = before.m_tick == 0 ? Scalar{0} : Scalar(now - before.m_tick) * Scalar{1e-6};
    __ESBMC_assert(same_parameters(supplied, expected) && same(interval, expected_interval),
                   "Height update: bias prediction borrows original settings and exact elapsed filter time");
    variance = replies->variance;
    dt = interval;
    producer_bias_domain &= bias_domain(*this);
}

template <>
void HeightAiding<startup_proof::Backend>::process(Source source, std::uint64_t time, Sample const & sample,
                                                   bool velocity, state_type & state, covariance_type & P,
                                                   Result & result, configuration::Ins::BiasUpdate const & permissions,
                                                   Acceleration const & acceleration, bool ground,
                                                   Geometry const * geometry, bool recent, bool numerical)
{
    using namespace height_update_proof;
    bool const baro = source == Source::barometer;
    __ESBMC_assert((baro || source == Source::gnss) && processes++ < 2 && time == now &&
                       &sample == (baro ? barometer : gnss) && &permissions == permission &&
                       velocity == height_update_proof::velocity && ground == height_update_proof::ground &&
                       geometry == height_update_proof::geometry && acceleration.bad == health.bad &&
                       acceleration.times.update_time_us == health.times.update_time_us &&
                       acceleration.times.last_good_time_us == health.times.last_good_time_us,
                   "Height update: source processing receives the selected borrowed inputs and frozen context");
    bool const expected_recent = receipt.push_time_us != 0 && receipt.latest_time_us - receipt.push_time_us <
                                                                  before.m_parameters.barometer_timeout_us;
    __ESBMC_assert(recent == expected_recent &&
                       numerical == (height_update_proof::numerical && result.height_resets == 0),
                   "Height update: receipt age and reset permission use their separate clocks and prior result");
    if (baro)
    {
        __ESBMC_assert(barometer_processes++ == 0 && gnss_processes == 0,
                       "Height update: barometer processing precedes GNSS exactly once");
        apply(*this, state, P, result, replies->barometer);
    }
    else
    {
        __ESBMC_assert(gnss_processes++ == 0 && FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE == 0,
                       "Height update: only fusion authority can process a GNSS correction");
        apply(*this, state, P, result, replies->gnss);
    }
}

template <>
void HeightAiding<startup_proof::Backend>::reset_height(Source source, std::uint64_t time, double altitude,
                                                        double variance, state_type & state, covariance_type & P,
                                                        Result & result, Geometry const * geometry)
{
    using namespace height_update_proof;
    __ESBMC_assert(source == Source::gnss && time == now && resets++ == 0 && FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE == 1 &&
                       m_last_height_progress == 0 && same(altitude, gnss->altitude) &&
                       same(variance, gnss->variance) && geometry == height_update_proof::geometry,
                   "Height update: reference-only GNSS may establish absent height using the admitted sample");
    apply(*this, state, P, result, replies->reset);
}

template <>
Status HeightAiding<startup_proof::Backend>::height_prediction(state_type const & state, Geometry const * geometry,
                                                               prediction_type & prediction) const
{
    using namespace height_update_proof;
    unpublished();
    __ESBMC_assert(this != original && &state != public_state && predictions++ == 0 &&
                       FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE == 1 && m_last_height_progress != 0 &&
                       geometry == height_update_proof::geometry,
                   "Height update: reference creation preserves an established local height");
    prediction.altitude = replies->altitude;
    return replies->prediction;
}
} // namespace formal_eskf::runtime

void verify_session_height_update(height_update_proof::Manager owner, startup_proof::State state,
                                  startup_proof::Covariance P, std::uint64_t now, height_update_proof::Sample barometer,
                                  height_update_proof::Sample gnss, height_update_proof::Receipt receipt,
                                  height_update_proof::Permissions permission, height_update_proof::Acceleration health,
                                  bool velocity, bool ground, bool numerical, height_update_proof::Frame frame,
                                  height_update_proof::Datum datum, double reference, bool geographic,
                                  height_update_proof::Replies replies)
{
    using namespace height_update_proof;
    static_assert(FORMAL_ESKF_PROOF_SESSION_SOLVE && FORMAL_ESKF_PROOF_BINARY64 && ESKF_CODEGEN);
    static_assert(FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE < 3);
    before = owner;
    before_state = state;
    before_covariance = P;
    expected_state = state;
    expected_covariance = P;
    auto const old_barometer = barometer;
    auto const old_gnss = gnss;
    auto const old_permission = permission;
    auto const old_receipt = receipt;
    auto const old_health = health;
    original = &owner;
    public_state = &state;
    public_covariance = &P;
    height_update_proof::barometer = &barometer;
    height_update_proof::gnss = &gnss;
    height_update_proof::permission = &permission;
    height_update_proof::replies = &replies;
    height_update_proof::receipt = receipt;
    height_update_proof::health = health;
    height_update_proof::now = now;
    height_update_proof::velocity = velocity;
    height_update_proof::ground = ground;
    height_update_proof::numerical = numerical;
    Geometry view{frame, datum, reference};
    geometry = geographic ? &view : nullptr;
    processes = barometer_processes = gnss_processes = resets = predictions = 0;
    last_result = {};
    producer_history = producer_control = producer_constants = producer_bias_domain = true;
    bool const prior_history = history_domain(owner, now);
    bool const prior_control = control_domain(owner);
    auto configured = parameters();
    configured.zero_velocity_on_barometer_reset = owner.m_parameters.zero_velocity_on_barometer_reset;
    bool const fixed_settings = same_parameters(owner.m_parameters, configured);

    bool const time_ok = owner.m_started != 0 && now >= owner.m_started && now > owner.m_tick;
    bool const receipt_ok = receipt.latest_time_us >= now && receipt.push_time_us <= receipt.latest_time_us;
    bool const health_ok = health.times.update_time_us <= now &&
                           health.times.last_good_time_us <= health.times.update_time_us &&
                           (!health.bad || health.times.update_time_us != 0);
    bool const finite = std::isfinite(state.p_n(2)) && std::isfinite(P(2, 2));
    Status const prefix = !time_ok || !receipt_ok || !health_ok ? Status::out_of_range
                          : !finite                             ? Status::non_finite_input
                          : P(2, 2) < 0                         ? Status::domain_error
                                                                : Status::success;
    auto const actual =
        owner.update(now, barometer, gnss, receipt, velocity, state, P, permission, health, ground, geometry, numerical,
                     static_cast<Manager::GnssMode>(FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE));
    auto const generation = barometer.time_us == 0 ? before.m_sessions[0].generation : barometer.generation;
    bool const barometer_stage =
        prefix == Status::success && receipt.push_time_us != 0 && generation == receipt.generation;
    bool const gnss_stage = prefix == Status::success && FORMAL_ESKF_PROOF_HEIGHT_GNSS_MODE == 0 &&
                            (!barometer_stage || replies.barometer.result.status == Status::success);
    __ESBMC_assert(
        barometer_processes == unsigned(barometer_stage) && gnss_processes == unsigned(gnss_stage),
        "Height update: receipt generation and prior-stage success determine exactly the permitted source calls");
    if (prefix != Status::success)
    {
        __ESBMC_assert(actual.status == prefix && processes == 0 && resets == 0 && predictions == 0,
                       "Height update: ordered time, receipt, health and numerical admission precedes any producer");
    }
    if (actual.status != Status::success)
    {
        unpublished();
        Result expected;
        expected.status = actual.status;
        expected.evidence = last_result.evidence;
        check_result(actual, expected);
    }
    else
    {
        check_state(state, expected_state);
        check_matrix(P, expected_covariance);
        __ESBMC_assert(owner.m_tick == now && owner.m_sessions[0].bias.formal_eskf_proof_finite() &&
                           owner.m_sessions[1].bias.formal_eskf_proof_finite(),
                       "Height update: publication requires both finite biases and advances the filter epoch");
        // Conditional producer composition adds no successful-child assumption.
        // Actual admission/filter/reset/bias profiles supply these premises;
        // arbitrary summaries above still cover all partial-write behavior.
        __ESBMC_assert(!fixed_settings || !prior_history || !producer_history || !producer_constants ||
                           !producer_bias_domain || history_domain(owner, now),
                       "Height update: published history domain follows matching source and bias contracts");
        __ESBMC_assert(!fixed_settings || !prior_control || !producer_control || !producer_constants ||
                           control_domain(owner),
                       "Height update: published control domain follows matching source contracts");
        __ESBMC_assert(!producer_constants || (same_parameters(owner.m_parameters, before.m_parameters) &&
                                               same(owner.m_origin_altitude, before.m_origin_altitude) &&
                                               owner.m_started == before.m_started &&
                                               same_precision(owner.m_precision, before.m_precision)),
                       "Height update: source frames preserve configuration and origin while only tick advances");
    }
    __ESBMC_assert(same_sample(barometer, old_barometer) && same_sample(gnss, old_gnss) &&
                       bias_proof::same_permissions(permission, old_permission) &&
                       receipt.latest_time_us == old_receipt.latest_time_us &&
                       receipt.push_time_us == old_receipt.push_time_us &&
                       receipt.generation == old_receipt.generation && health.bad == old_health.bad &&
                       health.times.update_time_us == old_health.times.update_time_us &&
                       health.times.last_good_time_us == old_health.times.last_good_time_us,
                   "Height update: samples, receipt, health and all bias permissions remain unchanged");
}

int main() { return 0; }

// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_PREDICTION_ARRAY
#include "prediction_array.hpp"
#endif
#include "support.hpp"
#include "geographic_frame.hpp"

#ifndef FORMAL_ESKF_PROOF_PREDICTION_STOP
#define FORMAL_ESKF_PROOF_PREDICTION_STOP 0
#endif
#ifndef FORMAL_ESKF_PROOF_PREDICTION_ROW
#define FORMAL_ESKF_PROOF_PREDICTION_ROW 15
#endif

namespace prediction_protocol_proof
{
using session_proof::Backend;
using session_proof::Context;
using session_proof::Covariance;
using session_proof::Input;
using session_proof::Observations;
using session_proof::Operation;
using session_proof::Session;
using session_proof::State;
using session_proof::Status;
using Interval = Session::imu_history_type::interval_type;
using Imu = Session::imu_type;
using Vector = Session::vector3_type;
using Quaternion = Session::quaternion_type;
using Parameters = Session::types_type::parameter_type;
static_assert(session_proof::Layout::barometer_aiding && !session_proof::Layout::ground_effect,
              "Reviewed direct prediction feature profile");

} // namespace prediction_protocol_proof

#include "prediction_prelude.hpp"

namespace prediction_protocol_proof
{
// These are independently fallible producer boundaries, not numerical models.
enum class Stage : unsigned
{
    rates,
    context,
    hold,
    bias,
    prediction,
    begin_observations,
    selection,
    bias_permissions,
    rotation,
    heading,
    gnss,
    health,
    height,
    gravity,
    magnetic,
    count
};

using CovarianceRow = formal_eskf::verification::CovarianceRow<double>;
using CovarianceProjection = std::conditional_t<FORMAL_ESKF_PROOF_PREDICTION_ROW == 15,
                                                formal_eskf::verification::CovarianceRow<CovarianceRow>, CovarianceRow>;

using EstimateCovariance = std::conditional_t<FORMAL_ESKF_PROOF_PREDICTION_ROW == 15, Covariance, CovarianceRow>;

struct Estimate
{
    State state;
    EstimateCovariance covariance;
};

struct AidingResult
{
    Status status;
    Operation operation;
    Estimate estimate;
};

struct Results
{
    Imu rates;
    Context context;
    Vector acceleration;
    Status hold, bias, prediction, heading, health;
    bool begin_observations;
    Estimate hold_result, prediction_result;
    AidingResult selection, gnss, height, gravity;
    double average_interval;
    decltype(Session::m_bias_learning_result) bias_result;
    std::array<bool, 3> acceleration_permissions;
};

// A complete partition by the first fallible producer. Earlier producers are
// successful; later outcomes remain arbitrary and must not be consumed. The
// selected error retains its arbitrary non-success Status value.
enum class Stop : unsigned
{
    none,
    hold,
    bias,
    prediction,
    timing,
    selection,
    heading,
    gnss,
    health,
    height,
    gravity,
    count
};

bool select_stop(Results & results, Stop stop, bool has_hold, unsigned phase = 4)
{
    if (stop == Stop::hold && !has_hold)
    {
        return false;
    }
    auto earlier = [stop](Stop stage) { return stop == Stop::none || unsigned(stage) < unsigned(stop); };
    if ((phase == 1 || phase == 4) && has_hold && earlier(Stop::hold))
    {
        results.hold = Status::success;
    }
    if ((phase == 1 || phase == 4) && earlier(Stop::bias))
    {
        results.bias = Status::success;
    }
    if ((phase == 1 || phase == 4) && earlier(Stop::prediction))
    {
        results.prediction = Status::success;
    }
    if ((phase == 2 || phase == 4) && earlier(Stop::timing))
    {
        results.begin_observations = true;
    }
    if ((phase == 2 || phase == 4) && earlier(Stop::selection))
    {
        results.selection.status = Status::success;
    }
    if ((phase == 2 || phase == 4) && earlier(Stop::heading))
    {
        results.heading = Status::success;
    }
    if ((phase == 3 || phase == 4) && earlier(Stop::gnss))
    {
        results.gnss.status = Status::success;
    }
    if ((phase == 3 || phase == 4) && earlier(Stop::health))
    {
        results.health = Status::success;
    }
    if ((phase == 3 || phase == 4) && earlier(Stop::height))
    {
        results.height.status = Status::success;
    }
    if ((phase == 3 || phase == 4) && earlier(Stop::gravity))
    {
        results.gravity.status = Status::success;
    }
    switch (stop)
    {
    case Stop::none:
        return true;
    case Stop::hold:
        return !formal_eskf::succeeded(results.hold);
    case Stop::bias:
        return !formal_eskf::succeeded(results.bias);
    case Stop::prediction:
        return !formal_eskf::succeeded(results.prediction);
    case Stop::timing:
        results.begin_observations = false;
        return true;
    case Stop::selection:
        return !formal_eskf::succeeded(results.selection.status);
    case Stop::heading:
        return !formal_eskf::succeeded(results.heading);
    case Stop::gnss:
        return !formal_eskf::succeeded(results.gnss.status);
    case Stop::health:
        return !formal_eskf::succeeded(results.health);
    case Stop::height:
        return !formal_eskf::succeeded(results.height.status);
    case Stop::gravity:
        return !formal_eskf::succeeded(results.gravity.status);
    case Stop::count:
        break;
    }
    return false;
}

Session * owner;
Prelude * prelude;
Interval const * input;
Results const * supplied;
Stage expected[unsigned(Stage::count)];
unsigned expected_count, seen, prediction_calls;
Status expected_failure_status;
Operation expected_failure_operation, expected_operation;
bool expected_fault;

// Each row query observes the caller through a projection. The production
// caller never reads covariance entries; all numerical consumers are separately
// contracted producers with arbitrary status/estimate results. Unobserved rows
// cannot influence the checked control flow or selected-row property.

template <typename Matrix> auto & covariance_projection(Matrix & value)
{
    auto & cells = formal_eskf::linalg::detail::MatrixAccess::storage(value).values.rows;
    if constexpr (FORMAL_ESKF_PROOF_PREDICTION_ROW == 15)
    {
        return cells;
    }
    else
    {
        return cells[FORMAL_ESKF_PROOF_PREDICTION_ROW];
    }
}

template <typename Effect> auto & effect_covariance(Effect & effect)
{
    if constexpr (FORMAL_ESKF_PROOF_PREDICTION_ROW == 15)
    {
        return covariance_projection(effect.covariance);
    }
    else
    {
        return effect.covariance;
    }
}

struct Retained
{
    State state;
    CovarianceProjection covariance;
};

Retained * retained;
std::uint64_t old_time, old_covariance_time, old_completion;
bool held, changed, old_vertical_bad;

unsigned same_imu(Imu const & a, Imu const & b)
{
    return geographic_frame_proof::same_matrix(a.specific_force_b, b.specific_force_b) &
           geographic_frame_proof::same_matrix(a.angular_rate_b, b.angular_rate_b);
}

unsigned same_state(State const & a, State const & b)
{
    return geographic_frame_proof::same_matrix(a.q_nb.coefficients(), b.q_nb.coefficients()) &
           geographic_frame_proof::same_matrix(a.p_n, b.p_n) & geographic_frame_proof::same_matrix(a.v_n, b.v_n) &
           geographic_frame_proof::same_matrix(a.b_a, b.b_a) & geographic_frame_proof::same_matrix(a.b_g, b.b_g);
}

bool same_interval(Interval const & a, Interval const & b)
{
    return a.time_us == b.time_us && a.start_time_us == b.start_time_us &&
           session_proof::same_input(a.sample, b.sample) &&
           prediction_protocol_proof::same_imu(a.held_rate, b.held_rate) && a.hold_period_us == b.hold_period_us &&
           a.arrival_time_us == b.arrival_time_us;
}

void append(Stage stage) { expected[expected_count++] = stage; }

void visit(Stage stage)
{
    __ESBMC_assert(seen < expected_count && expected[seen++] == stage,
                   "Prediction follows the complete delayed-input and first-failure producer sequence");
    __ESBMC_assert(owner->m_completed_fusion_us == old_completion && owner->m_phase == Session::Phase::idle,
                   "Prediction never publishes completed fusion before feedback and acknowledgement");
}

unsigned same_covariance_cells(double a, double b) { return geographic_frame_proof::same(a, b); }

template <typename Cell>
unsigned same_covariance_cells(formal_eskf::verification::CovarianceRow<Cell> const & a,
                               formal_eskf::verification::CovarianceRow<Cell> const & b)
{
    return same_covariance_cells(a.c0, b.c0) & same_covariance_cells(a.c1, b.c1) & same_covariance_cells(a.c2, b.c2) &
           same_covariance_cells(a.c3, b.c3) & same_covariance_cells(a.c4, b.c4) & same_covariance_cells(a.c5, b.c5) &
           same_covariance_cells(a.c6, b.c6) & same_covariance_cells(a.c7, b.c7) & same_covariance_cells(a.c8, b.c8) &
           same_covariance_cells(a.c9, b.c9) & same_covariance_cells(a.c10, b.c10) &
           same_covariance_cells(a.c11, b.c11) & same_covariance_cells(a.c12, b.c12) &
           same_covariance_cells(a.c13, b.c13) & same_covariance_cells(a.c14, b.c14);
}

unsigned same_covariance_row(Covariance const & a, Covariance const & b, unsigned row)
{
    auto const & first = covariance_oracle::cells(a);
    auto const & second = covariance_oracle::cells(b);
    switch (row)
    {
    case 0:
        return same_covariance_cells(first.c0, second.c0);
    case 1:
        return same_covariance_cells(first.c1, second.c1);
    case 2:
        return same_covariance_cells(first.c2, second.c2);
    case 3:
        return same_covariance_cells(first.c3, second.c3);
    case 4:
        return same_covariance_cells(first.c4, second.c4);
    case 5:
        return same_covariance_cells(first.c5, second.c5);
    case 6:
        return same_covariance_cells(first.c6, second.c6);
    case 7:
        return same_covariance_cells(first.c7, second.c7);
    case 8:
        return same_covariance_cells(first.c8, second.c8);
    case 9:
        return same_covariance_cells(first.c9, second.c9);
    case 10:
        return same_covariance_cells(first.c10, second.c10);
    case 11:
        return same_covariance_cells(first.c11, second.c11);
    case 12:
        return same_covariance_cells(first.c12, second.c12);
    case 13:
        return same_covariance_cells(first.c13, second.c13);
    case 14:
        return same_covariance_cells(first.c14, second.c14);
    default:
        __ESBMC_assert(false, "Prediction covariance row partition is in bounds");
        return 0;
    }
}

unsigned same_covariance(Covariance const & a, Covariance const & b)
{
    // Passive complete-field observer: avoid repeating accessor/bounds queries
    // inside the oracle. Actual production accesses retain their checks.
    return same_covariance_cells(covariance_oracle::cells(a), covariance_oracle::cells(b));
}

template <typename Cell>
void preserve_cells(formal_eskf::verification::CovarianceRow<Cell> const & a,
                    formal_eskf::verification::CovarianceRow<Cell> const & b)
{
    __ESBMC_assert(same_covariance_cells(a.c0, b.c0) & same_covariance_cells(a.c1, b.c1) &
                       same_covariance_cells(a.c2, b.c2),
                   "Prediction retains each latest producer commit including partial aiding before failure");
    __ESBMC_assert(same_covariance_cells(a.c3, b.c3) & same_covariance_cells(a.c4, b.c4) &
                       same_covariance_cells(a.c5, b.c5),
                   "Prediction retains each latest producer commit including partial aiding before failure");
    __ESBMC_assert(same_covariance_cells(a.c6, b.c6) & same_covariance_cells(a.c7, b.c7) &
                       same_covariance_cells(a.c8, b.c8),
                   "Prediction retains each latest producer commit including partial aiding before failure");
    __ESBMC_assert(same_covariance_cells(a.c9, b.c9) & same_covariance_cells(a.c10, b.c10) &
                       same_covariance_cells(a.c11, b.c11),
                   "Prediction retains each latest producer commit including partial aiding before failure");
    __ESBMC_assert(same_covariance_cells(a.c12, b.c12) & same_covariance_cells(a.c13, b.c13) &
                       same_covariance_cells(a.c14, b.c14),
                   "Prediction retains each latest producer commit including partial aiding before failure");
}

template <typename Matrix> void preserve_matrix(Matrix const & a, Matrix const & b)
{
    __ESBMC_assert(geographic_frame_proof::same_matrix(a, b),
                   "Prediction retains each latest producer commit including partial aiding before failure");
}

void preserve_estimate()
{
    preserve_matrix(owner->m_state.q_nb.coefficients(), retained->state.q_nb.coefficients());
    preserve_matrix(owner->m_state.p_n, retained->state.p_n);
    preserve_matrix(owner->m_state.v_n, retained->state.v_n);
    preserve_matrix(owner->m_state.b_a, retained->state.b_a);
    preserve_matrix(owner->m_state.b_g, retained->state.b_g);
    preserve_cells(covariance_projection(owner->m_covariance), retained->covariance);
}

void apply(Estimate const & effect)
{
    owner->m_state = effect.state;
    covariance_projection(owner->m_covariance) = effect_covariance(effect);
    retained->state = effect.state;
    retained->covariance = effect_covariance(effect);
}

void main_epoch()
{
    __ESBMC_assert(owner->m_time_us == input->sample.time_us && owner->m_covariance_time_us == input->sample.time_us,
                   "Successful real prediction publishes matching state and covariance epochs before aiding");
    preserve_estimate();
}

void aiding(AidingResult const & result)
{
    // A child may commit estimate changes before a later failure, and may
    // change the active operation before it latches that failure.
    apply(result.estimate);
    owner->m_operation = result.operation;
    (void)owner->check(result.status);
}

bool failure(Status status)
{
    if (formal_eskf::succeeded(status))
    {
        return false;
    }
    expected_fault = true;
    expected_failure_status = status;
    expected_failure_operation = expected_operation;
    return true;
}

void plan(unsigned phase = 4)
{
    expected_count = seen = prediction_calls = 0;
    expected_fault = false;
    expected_operation = owner->m_operation;
    expected_failure_status = owner->m_failure_status;
    expected_failure_operation = owner->m_failure_operation;
    if (phase == 0 || phase == 4)
    {
        append(Stage::rates);
        append(Stage::context);
        if (phase == 0)
        {
            return;
        }
    }
    if (phase == 1 || phase == 4)
    {
        if (held)
        {
            expected_operation = Operation::prediction;
            append(Stage::hold);
            if (failure(supplied->hold))
            {
                return;
            }
        }
        expected_operation = Operation::bias_learning;
        append(Stage::bias);
        if (failure(supplied->bias))
        {
            return;
        }
        expected_operation = Operation::prediction;
        append(Stage::prediction);
        if (failure(supplied->prediction) || phase == 1)
        {
            return;
        }
    }
    if (phase == 2 || phase == 4)
    {
        expected_operation = Operation::observation_selection;
        append(Stage::begin_observations);
        if (!supplied->begin_observations)
        {
            (void)failure(Status::out_of_range);
            return;
        }
        append(Stage::selection);
        expected_operation = supplied->selection.operation;
        bool const failed = failure(supplied->selection.status);
        append(Stage::bias_permissions);
        expected_operation = Operation::magnetic;
        append(Stage::rotation);
        if (failed)
        {
            return;
        }
        append(Stage::heading);
        if (failure(supplied->heading) || phase == 2)
        {
            return;
        }
    }
    append(Stage::gnss);
    expected_operation = supplied->gnss.operation;
    bool const failed = failure(supplied->gnss.status);
    expected_operation = Operation::vertical_health;
    if (failed)
    {
        return;
    }
    append(Stage::health);
    if (failure(supplied->health))
    {
        return;
    }
    append(Stage::height);
    expected_operation = supplied->height.operation;
    if (failure(supplied->height.status))
    {
        return;
    }
    append(Stage::gravity);
    expected_operation = supplied->gravity.operation;
    if (failure(supplied->gravity.status))
    {
        return;
    }
    append(Stage::magnetic);
}

} // namespace prediction_protocol_proof

namespace formal_eskf::runtime
{
template <> prediction_protocol_proof::Imu session_proof::Input::mean_rates() const
{
    using namespace prediction_protocol_proof;
    visit(Stage::rates);
    __ESBMC_assert(this == &input->sample, "Prediction obtains mean rates from the exact selected delayed IMU");
    return supplied->rates;
}

template <>
prediction_protocol_proof::Context session_proof::Observations::prediction_context(interval_type const & interval,
                                                                                   std::uint64_t age) const
{
    using namespace prediction_protocol_proof;
    visit(Stage::context);
    __ESBMC_assert(this == &owner->m_observations && same_interval(interval, *input) &&
                       age == owner->m_settings.imu.rest_maximum_age_us,
                   "Prediction context receives the complete selected interval and rest-age setting");
    __ESBMC_assert(owner->m_delayed_imu_arrival_us == input->arrival_time_us &&
                       owner->m_zero_velocity_imu_valid ==
                           (!held && !changed && input->sample.accelerometer_clipping == 0 &&
                            input->sample.gyroscope_clipping == 0) &&
                       session_proof::same_source(owner->m_filtered_imu_source, input->sample.source),
                   "Delayed source, hold and clipping determine initialization-independent observation eligibility");
    prelude->check(*owner);
    if (!input->sample.accelerometer_clipping_available || held)
    {
        prelude->health = {};
    }
    if (held)
    {
        prelude->expect_sample_reset();
        prelude->average = owner->m_settings.imu.nominal_interval_s;
    }
    return supplied->context;
}

template <>
Status predict_imu<session_proof::Backend>(session_proof::State & state, session_proof::Covariance & covariance,
                                           prediction_protocol_proof::Imu const & imu, double dt,
                                           prediction_protocol_proof::Parameters const & parameters,
                                           std::uint8_t clipping, bool bad_vertical, double fault_variance)
{
    using namespace prediction_protocol_proof;
    auto const prediction_call = prediction_calls++;
    __ESBMC_assert(prediction_call < unsigned(held) + 1,
                   "Prediction invokes at most the optional hold and one real producer");
    bool const is_hold = held && prediction_call == 0;
    visit(is_hold ? Stage::hold : Stage::prediction);
    __ESBMC_assert(&state == &owner->m_state && &covariance == &owner->m_covariance &&
                       &parameters == &owner->m_parameters && owner->m_operation == Operation::prediction &&
                       session_proof::same(fault_variance, owner->m_settings.imu.faulty_specific_force_variance),
                   "Prediction forwards the actual in-place estimate, configured parameters and fault variance");
    preserve_estimate();
    __ESBMC_assert(prediction_protocol_proof::same_imu(imu, is_hold ? input->held_rate : supplied->rates) &&
                       session_proof::same(dt, is_hold ? double(input->hold_period_us) * double(1e-6)
                                                       : double(input->sample.angular_period_us) * double(1e-6)) &&
                       clipping == (is_hold ? 0 : input->sample.accelerometer_clipping) &&
                       bad_vertical ==
                           (!is_hold && !held && input->sample.accelerometer_clipping_available && old_vertical_bad),
                   "Hold and real prediction use distinct durations, rates, clipping and health evidence");
    if (is_hold)
    {
        prelude->check(*owner);
    }
    Status const result = is_hold ? supplied->hold : supplied->prediction;
    if (succeeded(result))
    {
        apply(is_hold ? supplied->hold_result : supplied->prediction_result);
    }
    return result;
}

template <> bool session_proof::Session::update_imu_bias(ImuInput const & sample, imu_type const & imu)
{
    using namespace prediction_protocol_proof;
    visit(Stage::bias);
    __ESBMC_assert(this == owner && session_proof::same_input(sample, input->sample) &&
                       prediction_protocol_proof::same_imu(imu, supplied->rates) &&
                       session_proof::same_context(m_imu_context, supplied->context) &&
                       m_operation == Operation::bias_learning,
                   "Bias policy receives the real selected input and delayed context after any hold commit");
    __ESBMC_assert(m_time_us == old_time && m_covariance_time_us == (held ? input->start_time_us + input->hold_period_us
                                                                          : old_covariance_time),
                   "A completed hold advances only covariance time before the real prediction");
    preserve_estimate();
    prelude->check(*this);
    m_average_imu_interval = supplied->average_interval;
    m_bias_learning_result = supplied->bias_result;
    m_bias_learning_result.status = supplied->bias;
    return check(supplied->bias);
}

template <> bool session_proof::Observations::begin_fusion(interval_type const & interval)
{
    using namespace prediction_protocol_proof;
    visit(Stage::begin_observations);
    __ESBMC_assert(this == &owner->m_observations && same_interval(interval, *input),
                   "Observation selection begins on the same complete delayed interval after real prediction");
    main_epoch();
    return supplied->begin_observations;
}

template <> void session_proof::Session::select_observations()
{
    using namespace prediction_protocol_proof;
    visit(Stage::selection);
    __ESBMC_assert(this == owner && m_operation == Operation::observation_selection,
                   "Aiding selection follows accepted observation timing on the active session");
    main_epoch();
    aiding(supplied->selection);
}

template <> void session_proof::Session::restrict_bias_learning()
{
    using namespace prediction_protocol_proof;
    visit(Stage::bias_permissions);
    __ESBMC_assert(this == owner, "Bias restrictions follow selection even when selection latched a fault");
    main_epoch();
    // The policy may restrict any body axis; its capability decision is a
    // separate producer. No state/P, clock or fault effect is allowed.
    m_bias_learning_result.bias_update.accelerometer = supplied->acceleration_permissions;
}

template <>
Status MagneticHeading<session_proof::Backend>::update_acceleration(vector_type const & acceleration, double dt)
{
    using namespace prediction_protocol_proof;
    visit(Stage::heading);
    __ESBMC_assert(this == &owner->m_magnetic.heading &&
                       geographic_frame_proof::same_matrix(acceleration, supplied->acceleration) &&
                       session_proof::same(dt, double(input->sample.acceleration_period_us) * double(1e-6)),
                   "Heading receives rotated specific force and the accelerometer integration duration");
    return supplied->heading;
}

template <> void session_proof::Session::fuse_gps(imu_type const & imu)
{
    using namespace prediction_protocol_proof;
    visit(Stage::gnss);
    __ESBMC_assert(this == owner && prediction_protocol_proof::same_imu(imu, supplied->rates),
                   "GNSS aiding receives the real delayed IMU rates");
    main_epoch();
    aiding(supplied->gnss);
}

template <> bool session_proof::Session::update_imu_health(ImuInput const & sample)
{
    using namespace prediction_protocol_proof;
    visit(Stage::health);
    __ESBMC_assert(this == owner && &sample == &input->sample && m_operation == Operation::vertical_health,
                   "Vertical health follows current GNSS and precedes current height aiding");
    main_epoch();
    return check(supplied->health);
}

template <> void session_proof::Session::fuse_height(ObservationReceipt const & receipt)
{
    using namespace prediction_protocol_proof;
    visit(Stage::height);
    auto const expected_receipt = m_observations.barometer_receipt();
    __ESBMC_assert(this == owner && receipt.latest_time_us == expected_receipt.latest_time_us &&
                       receipt.push_time_us == expected_receipt.push_time_us &&
                       receipt.generation == expected_receipt.generation,
                   "Height aiding uses the current receipt after vertical-health evaluation");
    main_epoch();
    aiding(supplied->height);
}

template <>
void session_proof::Session::fuse_gravity(ImuInput const & sample, imu_type const & imu, std::uint8_t clipping)
{
    using namespace prediction_protocol_proof;
    visit(Stage::gravity);
    __ESBMC_assert(this == owner && &sample == &input->sample &&
                       prediction_protocol_proof::same_imu(imu, supplied->rates) &&
                       clipping == input->sample.accelerometer_clipping,
                   "Gravity receives real delayed input after navigation and height aiding");
    main_epoch();
    aiding(supplied->gravity);
}

template <> void session_proof::Session::begin_magnetic()
{
    using namespace prediction_protocol_proof;
    visit(Stage::magnetic);
    __ESBMC_assert(this == owner && !m_fault,
                   "Magnetic preparation is reached only after every preceding stage succeeds");
    main_epoch();
    // This is the terminal producer: the claim ends at entry, before magnetic
    // request preparation changes phase, pending state or provider requests.
}
} // namespace formal_eskf::runtime

namespace formal_eskf::so3
{
template <>
prediction_protocol_proof::Vector
rotate<session_proof::Backend>(UnitQuaternion<session_proof::Backend> const & quaternion,
                               prediction_protocol_proof::Vector const & vector)
{
    using namespace prediction_protocol_proof;
    visit(Stage::rotation);
    auto const expected_force = supplied->rates.specific_force_b - owner->m_state.b_a;
    __ESBMC_assert(&quaternion == &owner->m_state.q_nb && geographic_frame_proof::same_matrix(vector, expected_force),
                   "Heading rotation uses the latest selected estimate and bias-corrected delayed specific force");
    return supplied->acceleration;
}
} // namespace formal_eskf::so3

namespace prediction_protocol_proof
{
void check_prediction(Session & session, Interval const & interval, Results const & results)
{
    __ESBMC_assume(!session.m_fault && session.m_phase == Session::Phase::idle);
    __ESBMC_assume(session.m_time_us == session.m_covariance_time_us);
    owner = &session;
    input = &interval;
    supplied = &results;
    held = interval.hold_period_us != 0;
    changed = !session.m_filtered_imu_source.matches(interval.sample.source);
    old_time = session.m_time_us;
    old_covariance_time = session.m_covariance_time_us;
    old_completion = session.m_completed_fusion_us;
    old_vertical_bad = session.m_vertical_health.state().bad_vertical_acceleration;
    auto const before = interval;
    auto const gaps = session.m_statistics.gaps;
    auto const predictions = session.m_statistics.predictions;
    auto const attempts = session.m_prediction_attempts;
    auto const errors = session.m_statistics.errors;
    auto const faults = session.m_fault_count;
    auto const stability_hold = session.m_bias_stability_hold;
    Prelude expected_prelude(session);
    prelude = &expected_prelude;
    prelude->expect_source_change(changed, held);
    Retained prior{session.m_state, covariance_projection(session.m_covariance)};
    retained = &prior;
    plan();

#if defined(FORMAL_ESKF_TEST_PREDICTION_PHASES)
    Session::ProofPredictionValues values{};
    if (session.proof_prediction_0(interval, values) && session.proof_prediction_1(interval, values) &&
        session.proof_prediction_2(interval, values))
    {
        (void)session.proof_prediction_3(interval, values);
    }
#else
    session.predict_and_fuse(interval);
#endif

    bool const hold_ok = !held || formal_eskf::succeeded(results.hold);
    bool const bias_ok = hold_ok && formal_eskf::succeeded(results.bias);
    bool const predicted = bias_ok && formal_eskf::succeeded(results.prediction);
    __ESBMC_assert(seen == expected_count && same_interval(interval, before),
                   "Prediction executes every required stage once and preserves its complete input interval");
    __ESBMC_assert(session.m_statistics.gaps == gaps + held &&
                       session.m_statistics.predictions == predictions + predicted &&
                       session.m_prediction_attempts == attempts + unsigned(held) + unsigned(bias_ok),
                   "Prediction counters distinguish a hold, real attempt and completed real prediction");
    __ESBMC_assert(session.m_time_us == (predicted ? interval.sample.time_us : old_time) &&
                       session.m_covariance_time_us == (predicted ? interval.sample.time_us
                                                        : held && hold_ok
                                                            ? interval.start_time_us + interval.hold_period_us
                                                            : old_covariance_time) &&
                       session.m_completed_fusion_us == old_completion &&
                       session.m_bias_stability_hold == (stability_hold || held),
                   "Prediction retains partial hold progress without prematurely publishing fusion completion");
    __ESBMC_assert(
        session.m_fault == expected_fault && session.m_statistics.errors == errors + expected_fault &&
            session.m_fault_count == faults + expected_fault && session.m_failure_status == expected_failure_status &&
            session.m_failure_operation == expected_failure_operation && session.m_operation == expected_operation,
        "Prediction preserves the first failure identity, counts it once and retains metadata on success");
    preserve_estimate();
}

#if defined(FORMAL_ESKF_PROOF_PREDICTION_PHASE) || defined(FORMAL_ESKF_TEST_PREDICTION_PHASES)

void check_phase(Session & session, Interval const & interval, Results const & results, unsigned phase)
{
    __ESBMC_assume(!session.m_fault && session.m_phase == Session::Phase::idle);
    __ESBMC_assume(session.m_time_us == session.m_covariance_time_us);
    __ESBMC_assume(phase < 4);
    if (phase > 1)
    {
        __ESBMC_assume(session.m_time_us == interval.sample.time_us);
    }
    if (phase == 1)
    {
        __ESBMC_assume(session_proof::same_context(session.m_imu_context, results.context));
    }
    owner = &session;
    input = &interval;
    supplied = &results;
    held = interval.hold_period_us != 0;
    changed = !session.m_filtered_imu_source.matches(interval.sample.source);
    old_time = session.m_time_us;
    old_covariance_time = session.m_covariance_time_us;
    old_completion = session.m_completed_fusion_us;
    old_vertical_bad = session.m_vertical_health.state().bad_vertical_acceleration;
    auto const before = interval;
    auto const gaps = session.m_statistics.gaps;
    auto const predictions = session.m_statistics.predictions;
    auto const attempts = session.m_prediction_attempts;
    auto const errors = session.m_statistics.errors;
    auto const faults = session.m_fault_count;
    auto const stability_hold = session.m_bias_stability_hold;
    Prelude expected_prelude(session);
    prelude = &expected_prelude;
    if (phase == 0)
    {
        prelude->expect_source_change(changed, held);
    }
    if (phase == 1)
    {
        if (!interval.sample.accelerometer_clipping_available || held)
        {
            prelude->health = {};
        }
        if (held)
        {
            prelude->expect_sample_reset();
            prelude->average = session.m_settings.imu.nominal_interval_s;
        }
    }
    Retained prior{session.m_state, covariance_projection(session.m_covariance)};
    retained = &prior;
    plan(phase);
    Session::ProofPredictionValues values{interval, results.rates, interval.sample, held, false, changed};
    bool continued = false;
    switch (phase)
    {
    case 0:
        continued = session.proof_prediction_0(interval, values);
        __ESBMC_assert(same_interval(values.observation_interval, interval) &&
                           prediction_protocol_proof::same_imu(values.imu, results.rates) && values.held == held &&
                           !values.mixed && values.changed == changed &&
                           session_proof::same_context(session.m_imu_context, results.context),
                       "Prediction prelude establishes all next-phase input and context bindings");
        break;
    case 1:
        continued = session.proof_prediction_1(interval, values);
        if (continued)
        {
            __ESBMC_assert(session_proof::same_input(values.protection_sample, interval.sample),
                           "Successful prediction retains the exact protection input for later gravity fusion");
        }
        break;
    case 2:
        continued = session.proof_prediction_2(interval, values);
        break;
    case 3:
        continued = session.proof_prediction_3(interval, values);
        break;
    }
    bool const hold_ok = !held || formal_eskf::succeeded(results.hold);
    bool const bias_ok = hold_ok && formal_eskf::succeeded(results.bias);
    bool const predicted = phase == 1 && bias_ok && formal_eskf::succeeded(results.prediction);
    __ESBMC_assert(seen == expected_count && same_interval(interval, before),
                   "Prediction phase executes every required stage once and preserves its complete borrowed interval");
    // Gravity failure is latched at the end of the final fragment, so its
    // fallthrough still terminates the original void function normally.
    __ESBMC_assert(continued == (!expected_fault || (phase == 3 && seen == expected_count && expected_count != 0 &&
                                                     expected[expected_count - 1] == Stage::gravity)),
                   "Prediction phase continuation preserves the original return and fallthrough decisions");
    __ESBMC_assert(session.m_statistics.gaps == gaps + (phase == 1 && held) &&
                       session.m_statistics.predictions == predictions + predicted &&
                       session.m_prediction_attempts ==
                           attempts + (phase == 1 ? unsigned(held) + unsigned(bias_ok) : 0),
                   "Prediction counters distinguish a hold, real attempt and completed real prediction");
    __ESBMC_assert(session.m_time_us == (predicted ? interval.sample.time_us : old_time) &&
                       session.m_covariance_time_us == (predicted ? interval.sample.time_us
                                                        : phase == 1 && held && hold_ok
                                                            ? interval.start_time_us + interval.hold_period_us
                                                            : old_covariance_time) &&
                       session.m_completed_fusion_us == old_completion &&
                       session.m_bias_stability_hold == (stability_hold || (phase == 0 && held)),
                   "Prediction retains partial hold progress without prematurely publishing fusion completion");
    __ESBMC_assert(
        session.m_fault == expected_fault && session.m_statistics.errors == errors + expected_fault &&
            session.m_fault_count == faults + expected_fault && session.m_failure_status == expected_failure_status &&
            session.m_failure_operation == expected_failure_operation && session.m_operation == expected_operation,
        "Prediction preserves the first failure identity, counts it once and retains metadata on success");
    preserve_estimate();
}
#endif
} // namespace prediction_protocol_proof

#if defined(FORMAL_ESKF_PROOF_PREDICTION_PHASE)
void verify_session_prediction_phase(session_proof::Session owner, unsigned slot,
                                     prediction_protocol_proof::Results results)
{
    using namespace prediction_protocol_proof;
    constexpr auto stop = static_cast<Stop>(FORMAL_ESKF_PROOF_PREDICTION_STOP);
    constexpr unsigned phase = FORMAL_ESKF_PROOF_PREDICTION_PHASE;
    static_assert(FORMAL_ESKF_PROOF_PREDICTION_ROW <= 15);
    static_assert(unsigned(Stop::count) == 11 && unsigned(stop) < unsigned(Stop::count) && phase < 4);
    static_assert(stop == Stop::none || (phase == 1 && stop >= Stop::hold && stop <= Stop::prediction) ||
                      (phase == 2 && stop >= Stop::timing && stop <= Stop::heading) ||
                      (phase == 3 && stop >= Stop::gnss && stop <= Stop::gravity),
                  "The first failure must belong to the checked phase");
    __ESBMC_assume(slot < session_proof::Layout::imu_capacity);
#if FORMAL_ESKF_PROOF_PREDICTION_ARRAY
    static_assert(std::is_same_v<decltype(owner.m_imu_history.m_samples.m_samples),
                                 std::FormalEskfPredictionArray<Interval, session_proof::Layout::imu_capacity>>);
    prediction_array_proof::forbidden_operations = 0;
    auto const & interval = owner.m_imu_history.m_samples.m_samples.witness;
#else
    auto const & interval = owner.m_imu_history.m_samples.m_samples[slot];
#endif
    if constexpr (phase != 0)
    {
        __ESBMC_assume(select_stop(results, stop, interval.hold_period_us != 0, phase));
    }
    check_phase(owner, interval, results, phase);
#if FORMAL_ESKF_PROOF_PREDICTION_ARRAY
    __ESBMC_assert(prediction_array_proof::forbidden_operations == 0,
                   "Prediction caller neither reads nor writes any abstracted ring payload");
#endif
}
#else
void verify_session_prediction_protocol(session_proof::Session owner, unsigned slot,
                                        prediction_protocol_proof::Results results)
{
    using namespace prediction_protocol_proof;
    constexpr auto stop = static_cast<Stop>(FORMAL_ESKF_PROOF_PREDICTION_STOP);
    static_assert(FORMAL_ESKF_PROOF_PREDICTION_ROW <= 15);
    static_assert(unsigned(Stop::count) == 11 && unsigned(stop) < unsigned(Stop::count));
    __ESBMC_assume(slot < session_proof::Layout::imu_capacity);
    auto const & interval = owner.m_imu_history.m_samples.m_samples[slot];
    __ESBMC_assume(select_stop(results, stop, interval.hold_period_us != 0));
    // Every first-failure partition retains the complete state and covariance.
    // Each coefficient is compared with a concrete oracle index.
    check_prediction(owner, interval, results);
}
#endif

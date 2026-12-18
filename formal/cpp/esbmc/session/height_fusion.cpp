// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#if !FORMAL_ESKF_PROOF_HEIGHT_ARRAY
#include "../initialization/support.hpp"
#include "../height_support.hpp"
// This transaction copies Result::diagnostics into the session's std::array.
// Use the actual array type on both sides; the component's two-slot operation
// model must not introduce a different assignment/conversion at this boundary.
#define private public
#define any_of formal_eskf_proof_any_of
#include <formal_eskf/runtime/sensors/height/height_aiding.hpp>
#undef any_of
#undef private
#endif
#include "frame_relation.hpp"
#include "geographic_frame.hpp"
#include "height_frame.hpp"

namespace height_fusion_proof
{
using namespace session_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Frame = formal_eskf::geodesy::NedTransform<Backend>;
using Receipt = formal_eskf::runtime::ObservationReceipt;
using Continuity = Session::continuity_type;

struct Results
{
    Session::FrameAdmission admission;
    Frame frame;
    Vector offset, rotated_offset;
    double variance;
    Session::GeographicFrame current, origin;
    double origin_msl, current_msl;
    Status frame_status, origin_msl_status, current_msl_status, reference_status, recovery_status, output_status;
    Height reference{{}}, updated{{}};
    State state;
    Covariance covariance;
    Matrix basis;
    Height::Result result;
    Continuity recovered{{}};
    bool qualified, affected, output_return;
};

Session * caller;
Results const * supplied;
Receipt const * receipt;
State before_state;
Covariance before_covariance;
Height::Sample expected_gnss;
double origin_altitude, old_height, new_height;
bool attached, reference_needed;
unsigned admissions, frames, offsets, products, squares, qualifications, geographic, conversions, references, bases,
    probes, updates, recoveries, outputs, reports;

unsigned same_sample(Height::Sample const & a, Height::Sample const & b)
{
    return (a.time_us == b.time_us) & (a.device_id == b.device_id) & (a.calibration_count == b.calibration_count) &
           frame_relation::same(a.altitude, b.altitude) & frame_relation::same(a.variance, b.variance) &
           (a.qualified == b.qualified) & (a.generation == b.generation) & (a.logical_stream_id == b.logical_stream_id);
}

unsigned same_diagnostic(Height::DiagnosticUpdate const & a, Height::DiagnosticUpdate const & b)
{
    return (a.time_us == b.time_us) & frame_relation::same(a.innovation, b.innovation) &
           frame_relation::same(a.test_ratio, b.test_ratio) & (a.valid == b.valid) &
           (a.source_changed == b.source_changed) & (a.measurement == b.measurement) & (a.reset == b.reset);
}

unsigned same_result(Height::Result const & a, Height::Result const & b)
{
    unsigned equal = (a.status == b.status) & (a.fused == b.fused) & (a.rejected == b.rejected) &
                     (a.height_resets == b.height_resets) & (a.velocity_resets == b.velocity_resets) &
                     frame_relation::same(a.height_delta, b.height_delta) &
                     frame_relation::same(a.velocity_delta, b.velocity_delta) &
                     frame_relation::same_matrix(a.position_delta_n, b.position_delta_n) &
                     frame_relation::same_matrix(a.velocity_delta_n, b.velocity_delta_n);
    for (unsigned index = 0; index < 2; ++index)
    {
        auto const & x = a.evidence[index];
        auto const & y = b.evidence[index];
        equal &= same_diagnostic(a.diagnostics[index], b.diagnostics[index]) & (x.evaluated == y.evaluated) &
                 (x.limited == y.limited) & (x.reset_attempted == y.reset_attempted) &
                 (x.reset_status == y.reset_status) & (x.fusion.status == y.fusion.status) &
                 (x.fusion.decision == y.fusion.decision) & (x.fusion.diagnostics_valid == y.fusion.diagnostics_valid) &
                 frame_relation::same_matrix(x.fusion.innovation, y.fusion.innovation) &
                 frame_relation::same_matrix(x.fusion.innovation_variance, y.fusion.innovation_variance) &
                 frame_relation::same_matrix(x.fusion.test_ratio, y.fusion.test_ratio) &
                 frame_relation::same(x.fusion_innovation, y.fusion_innovation);
    }
    return equal;
}
} // namespace height_fusion_proof

#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
namespace formal_eskf::linalg
{
template <>
template <>
height_fusion_proof::Vector Matrix<session_proof::Backend, 3, 3>::operator*
    <1>(height_fusion_proof::Vector const & right) const
{
    using namespace height_fusion_proof;
    Frame expected{};
    if (attached)
    {
        expected = supplied->frame;
    }
    __ESBMC_assert(products++ == 0 && offsets == 1 && qualifications == 0 &&
                       frame_relation::same_matrix(*this, expected.rotation) &&
                       frame_relation::same_matrix(right, supplied->offset),
                   "Height rotates the complete receiver offset in the selected or unattached identity frame");
    return supplied->rotated_offset;
}
} // namespace formal_eskf::linalg
#endif

namespace formal_eskf::runtime
{
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
template <> double session_proof::Session::square(double value)
{
    using namespace height_fusion_proof;
    auto const accuracy = caller->m_gnss.input.sample.vertical_accuracy_m;
    auto const lower = caller->m_settings.height.minimum_gnss_noise_m;
    __ESBMC_assert(squares++ == 0 && offsets == 1 && qualifications == 0 &&
                       frame_relation::same(value, accuracy < lower ? lower : accuracy),
                   "Height squares the ordered floored vertical noise before receiver qualification");
    return supplied->variance;
}
#endif

template <> bool session_proof::Session::gps_good() const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == caller && qualifications++ == 0 && offsets == 1 && updates == 0,
                   "Height queries receiver quality after preparing the selected altitude");
    return supplied->qualified;
}

template <>
session_proof::Session::FrameAdmission session_proof::Session::frame_admission(vector3_type const & position,
                                                                               vector3_type const & velocity,
                                                                               std::uint64_t time) const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == caller && admissions++ == 0 && &position == &m_state.p_n && &velocity == &m_state.v_n &&
                       time == m_output.current().time_us,
                   "Height checks frame admission with current state and output time before preparing data");
    return supplied->admission;
}

template <> Status session_proof::Session::gnss_frame(geodesy::NedTransform<backend_type> & frame) const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == caller && attached && frames++ == 0 && offsets == 0 && updates == 0,
                   "Height prepares the GNSS measurement frame before its receiver offset");
    frame = supplied->frame;
    return supplied->frame_status;
}

template <> session_proof::Session::vector3_type session_proof::Session::gnss_position_offset() const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == caller && offsets++ == 0 && (!attached || frames == 1) && updates == 0,
                   "Height obtains the current receiver offset only for an admitted altitude sample");
    return supplied->offset;
}

template <>
session_proof::Session::GeographicFrame session_proof::Session::geographic_frame(vector3_type const & position) const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == caller && attached && reference_needed && geographic < 2 && updates == 0 &&
                       (geographic == 0 ? &position == &m_state.p_n : frame_relation::same_matrix(position, Vector{})),
                   "Height converts current position then the working origin before changing altitude datum");
    if (geographic++ == 0)
    {
        return supplied->current;
    }
    return supplied->origin;
}

template <> Status HeightDatum<session_proof::Backend>::to_msl(double value, double & output) const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == &caller->m_height_datum && geographic == 2 && conversions < 2 && references == 0 &&
                       frame_relation::same(value, conversions == 0 ? supplied->origin.point.height_ellipsoid_m
                                                                    : supplied->current.point.height_ellipsoid_m),
                   "Height converts origin then current ellipsoid heights through the held datum");
    bool const first = conversions++ == 0;
    output = first ? supplied->origin_msl : supplied->current_msl;
    return first ? supplied->origin_msl_status : supplied->current_msl_status;
}

template <> Status session_proof::Height::change_reference(double origin, double old_value, double new_value)
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this != &caller->m_height_aiding && references++ == 0 && reference_needed && updates == 0 &&
                       same_height(*this, caller->m_height_aiding) &&
                       frame_relation::same(origin, height_fusion_proof::origin_altitude) &&
                       frame_relation::same(old_value, old_height) && frame_relation::same(new_value, new_height),
                   "Height changes the staged owner reference using the correct old and new altitude meanings");
    *this = supplied->reference;
    return supplied->reference_status;
}

template <> session_proof::Session::matrix3_type session_proof::Session::continuity_basis() const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == caller && bases++ == 0 && updates == 0,
                   "Height captures the current continuity basis before numerical update");
    return supplied->basis;
}

template <> bool InsContinuity<session_proof::Backend>::Subspace::affected(vector_type const & direction) const
{
    using namespace height_fusion_proof;
    __ESBMC_assert(probes++ == 0 && bases == 1 && updates == 0 &&
                       m_rank == caller->m_continuity.m_state.position.m_rank &&
                       frame_relation::same_matrix(m_axes, caller->m_continuity.m_state.position.m_axes),
                   "Height queries retained position recovery provenance before the staged update");
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        __ESBMC_assert(frame_relation::same(direction(axis), supplied->basis(2, axis)),
                       "Height recovery provenance uses the Down row of the continuity basis");
    }
    return supplied->affected;
}

template <>
session_proof::Height::Result session_proof::Height::update(
    std::uint64_t time, Sample const & barometer, Sample const & gnss, ObservationReceipt const & input, bool velocity,
    state_type & state, covariance_type & covariance, configuration::Ins::BiasUpdate const & permission,
    Acceleration const & acceleration, bool ground, Geometry const * geometry, bool numerical, GnssMode mode)
{
    using namespace height_fusion_proof;
    auto const & raw = caller->m_barometer;
    auto const & health = caller->m_vertical_health.state();
    bool const horizontal = attached || caller->m_gnss.reference_stamp.time_us != 0;
    __ESBMC_assert(
        updates++ == 0 && probes == 1 && this != &caller->m_height_aiding &&
            (reference_needed ? same_height(*this, supplied->reference)
                              : same_height(*this, caller->m_height_aiding)) &&
            &state != &caller->m_state && &covariance != &caller->m_covariance &&
            frame_relation::same_state(state, before_state) &&
            frame_relation::same_matrix(covariance, before_covariance) && time == caller->m_time_us &&
            &input == receipt && &permission == &caller->m_bias_learning_result.bias_update,
        "Height update stages the latest estimate and owner while borrowing the exact receipt and permissions");
    Height::Sample const expected_barometer{raw.time_us,
                                            raw.sample.stamp.source.device_id,
                                            raw.sample.stamp.source.calibration_count,
                                            raw.sample.altitude_m,
                                            caller->m_settings.height.barometer_variance,
                                            true,
                                            raw.generation};
    __ESBMC_assert(
        same_sample(barometer, expected_barometer) && same_sample(gnss, expected_gnss) &&
            velocity == caller->m_gnss.lifecycle.state().velocity.active &&
            acceleration.bad == health.bad_vertical_acceleration &&
            acceleration.times.update_time_us == health.last_update_time_us &&
            acceleration.times.last_good_time_us == health.last_good_time_us &&
            ground == caller->m_ground_effect.state().active && numerical == supplied->affected &&
            mode == (caller->m_gnss_fusion.height                ? GnssMode::fusion
                     : caller->m_gnss_fusion.any() && horizontal ? GnssMode::reference_only
                                                                 : GnssMode::disabled),
        "Height forwards separate source epochs, offset-corrected MSL, held health and explicit GNSS authority");
    __ESBMC_assert((geometry != nullptr) == attached,
                   "Height supplies geographic geometry only for an initialized working frame");
    if (geometry)
    {
        __ESBMC_assert(&geometry->frame == &caller->m_navigation_frame.working() &&
                           &geometry->datum == &caller->m_height_datum &&
                           frame_relation::same(geometry->relative_reference_ellipsoid_m,
                                                caller->m_origin_control.relative_height_ellipsoid_m),
                       "Height geometry retains the actual working frame, datum and relative ellipsoid anchor");
    }
    *this = supplied->updated;
    state = supplied->state;
    covariance = supplied->covariance;
    return supplied->result;
}

template <>
Status session_proof::Session::continuity_type::recover_position(matrix_type const & basis,
                                                                 std::array<bool, 3> const & axes)
{
    using namespace height_fusion_proof;
    __ESBMC_assert(recoveries++ == 0 && updates == 1 && supplied->result.status == Status::success &&
                       supplied->result.height_resets != 0 && this != &caller->m_continuity &&
                       frame_relation::same_continuity(*this, caller->m_continuity) &&
                       frame_relation::same_matrix(basis, supplied->basis) && !axes[0] && !axes[1] && axes[2],
                   "Height recovers only Down continuity after a successful staged height reset");
    *this = supplied->recovered;
    return supplied->recovery_status;
}

template <>
bool session_proof::Session::reset_output(quaternion_type const & q, vector3_type const & velocity,
                                          vector3_type const & position, OutputReset request)
{
    using namespace height_fusion_proof;
    auto const & result = supplied->result;
    __ESBMC_assert(
        this == caller && outputs++ == 0 && updates == 1 && result.status == Status::success &&
            (result.height_resets == 0 || (recoveries == 1 && supplied->recovery_status == Status::success)) &&
            frame_relation::same_state(m_state, before_state) &&
            frame_relation::same_matrix(m_covariance, before_covariance) &&
            frame_relation::same_matrix(q.coefficients(), quaternion_type{}.coefficients()) &&
            frame_relation::same_matrix(velocity, result.velocity_delta_n) &&
            frame_relation::same_matrix(position, result.position_delta_n) && !request.attitude &&
            !request.horizontal_position && !request.velocity &&
            request.vertical_velocity == (result.velocity_resets != 0) &&
            request.height_count == static_cast<std::uint8_t>(result.height_resets),
        "Height synchronizes exact reset deltas and counts before publishing the staged owners");
    (void)check(supplied->output_status);
    return supplied->output_return;
}

template <> void session_proof::Session::record_height(height_type::Result const & result, bool committed)
{
    using namespace height_fusion_proof;
    __ESBMC_assert(this == caller && reports++ == 0 && updates == 1 && same_result(result, supplied->result) &&
                       committed ==
                           (result.status == Status::success &&
                            (result.height_resets == 0 || supplied->recovery_status == Status::success) &&
                            ((result.height_resets == 0 && result.velocity_resets == 0) || supplied->output_return)),
                   "Height reports every attempted update with the complete evidence and actual transaction outcome");
    // Diagnostic-owned effects are not subsequently consumed by this caller.
    // Their complete reporting contract is a separate T-41 producer obligation.
}
} // namespace formal_eskf::runtime

namespace height_fusion_proof
{
void check(Session & owner, Receipt const & input, Results const & results)
{
    caller = &owner;
    supplied = &results;
    receipt = &input;
    before_state = owner.m_state;
    before_covariance = owner.m_covariance;
    admissions = frames = offsets = products = squares = qualifications = geographic = conversions = references =
        bases = probes = updates = recoveries = outputs = reports = 0;
    attached = owner.m_navigation_frame.m_working.m_initialized;
    bool const admitted = !attached || (results.admission.within_domain && results.admission.within_frame);
    bool const altitude = admitted && (attached || owner.m_gnss.reference_stamp.time_us != 0) &&
                          owner.m_gnss.sample.time_us != 0 && owner.m_gnss.metadata_valid &&
                          owner.m_height_datum.time_us() != 0 &&
                          owner.m_gnss.input.sample.stamp.time_us == owner.m_height_datum.time_us() &&
                          std::isfinite(owner.m_gnss.input.sample.altitude_msl_m);
    bool const prepared = admitted && (!altitude || !attached || results.frame_status == Status::success);
    bool const sample = altitude && prepared;
    expected_gnss = {};
    if (sample)
    {
#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
        double const offset = results.rotated_offset(2);
#else
        Frame frame{};
        if (attached)
        {
            frame = results.frame;
        }
        double offset = 0.;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            offset += frame.rotation(2, axis) * results.offset(axis);
        }
#endif
        auto const & gps = owner.m_gnss.input.sample;
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
        double const variance = results.variance;
#else
        double const noise = gps.vertical_accuracy_m < owner.m_settings.height.minimum_gnss_noise_m
                                 ? owner.m_settings.height.minimum_gnss_noise_m
                                 : gps.vertical_accuracy_m;
        double const variance = noise * noise;
#endif
        expected_gnss = {owner.m_gnss.sample.time_us,
                         gps.stamp.source.device_id,
                         0,
                         gps.altitude_msl_m + offset,
                         variance,
                         results.qualified,
                         owner.m_gnss.input.generation,
                         gps.stamp.source.logical_stream_id};
    }
    reference_needed = !owner.m_msl_initialized && expected_gnss.time_us != 0 && expected_gnss.qualified;
    bool const convert = reference_needed && attached;
    bool const origins_ok = results.current.status == Status::success && results.origin.status == Status::success;
    bool const first_conversion = convert && origins_ok;
    bool const second_conversion = first_conversion && results.origin_msl_status == Status::success;
    bool const change =
        reference_needed && (!attached || (second_conversion && results.current_msl_status == Status::success));
    bool const update = prepared && (!reference_needed || (change && results.reference_status == Status::success));
    origin_altitude = attached ? results.origin_msl : expected_gnss.altitude + before_state.p_n(2);
    old_height = attached
                     ? results.current.point.height_ellipsoid_m - owner.m_origin_control.relative_height_ellipsoid_m
                     : -before_state.p_n(2);
    new_height = attached ? results.current_msl : expected_gnss.altitude;
    bool const recover = update && results.result.status == Status::success && results.result.height_resets != 0;
    bool const recovered =
        update && results.result.status == Status::success && (!recover || results.recovery_status == Status::success);
    bool const output = recovered && (results.result.height_resets != 0 || results.result.velocity_resets != 0);
    bool const committed = recovered && (!output || results.output_return);
    auto const height = owner.m_height_aiding;
    auto const origin = owner.m_origin;
    auto const msl = owner.m_msl_initialized;
    auto const continuity = owner.m_continuity;
    auto const diagnostics = owner.m_innovations.height;
    auto const rejections = owner.m_statistics.rejections;
    auto const baro_updates = owner.m_statistics.baro_updates;
    auto const corrections = owner.m_gnss.corrections;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completion = owner.m_completed_fusion_us;
    auto const fault = owner.m_fault;
    auto const faults = owner.m_fault_count;
    auto const errors = owner.m_statistics.errors;
    auto const failure = owner.m_failure_status;
    auto const failed_operation = owner.m_failure_operation;
    Status const first = altitude && attached && results.frame_status != Status::success    ? results.frame_status
                         : convert && results.current.status != Status::success             ? results.current.status
                         : convert && results.origin.status != Status::success              ? results.origin.status
                         : first_conversion && results.origin_msl_status != Status::success ? results.origin_msl_status
                         : second_conversion && results.current_msl_status != Status::success
                             ? results.current_msl_status
                         : change && results.reference_status != Status::success ? results.reference_status
                         : update && results.result.status != Status::success    ? results.result.status
                         : recover && results.recovery_status != Status::success ? results.recovery_status
                         : output                                                ? results.output_status
                                                                                 : Status::success;

    owner.fuse_height(input);
#if FORMAL_ESKF_PROOF_OFFSET_CONTRACT
    __ESBMC_assert(products == unsigned(sample), "Height rotates the receiver offset exactly for an admitted sample");
#endif
#if FORMAL_ESKF_PROOF_SQUARE_CONTRACT
    __ESBMC_assert(squares == unsigned(sample), "Height squares vertical noise exactly for an admitted sample");
#endif
    __ESBMC_assert(
        admissions == unsigned(attached) && frames == unsigned(altitude && attached) && offsets == unsigned(sample) &&
            qualifications == unsigned(sample) && geographic == 2 * unsigned(convert) &&
            conversions == unsigned(first_conversion) + unsigned(second_conversion) && references == unsigned(change) &&
            bases == unsigned(update) && probes == unsigned(update) && updates == unsigned(update) &&
            recoveries == unsigned(recover) && outputs == unsigned(output) && reports == unsigned(update),
        "Height follows complete admission, datum, update, reset and reporting order with first-failure exits");
    __ESBMC_assert(
        (committed ? frame_relation::same_state(owner.m_state, results.state)
                   : frame_relation::same_state(owner.m_state, before_state)) &&
            (committed ? frame_relation::same_matrix(owner.m_covariance, results.covariance)
                       : frame_relation::same_matrix(owner.m_covariance, before_covariance)) &&
            (committed ? same_height(owner.m_height_aiding, results.updated)
                       : same_height(owner.m_height_aiding, height)) &&
            (committed && recover ? frame_relation::same_continuity(owner.m_continuity, results.recovered)
                                  : frame_relation::same_continuity(owner.m_continuity, continuity)),
        "Height publishes all staged numerical and lifecycle owners together and discards partial failed updates");
    auto expected_origin = origin;
    if (committed && reference_needed)
    {
        expected_origin.altitude_msl_m =
            attached ? origin.height_ellipsoid_m - owner.m_height_datum.separation_m() : origin_altitude;
    }
    __ESBMC_assert(geographic_frame_proof::same_origin(owner.m_origin, expected_origin) &&
                       owner.m_msl_initialized == (msl || (committed && reference_needed)),
                   "Height exposes a new MSL reference only after the entire update and output transaction succeeds");
    for (unsigned index = 0; index < 2; ++index)
    {
        __ESBMC_assert((committed
                            ? same_diagnostic(owner.m_innovations.height[index], results.result.diagnostics[index])
                            : same_diagnostic(owner.m_innovations.height[index], diagnostics[index])),
                       "Height publishes complete innovation events only on transaction commit");
    }
    __ESBMC_assert(owner.m_statistics.rejections == rejections + (committed ? results.result.rejected : 0U) &&
                       owner.m_statistics.baro_updates ==
                           baro_updates + unsigned(committed && results.updated.m_sessions[0].fused_time == time) &&
                       owner.m_gnss.corrections ==
                           corrections + unsigned(committed && results.updated.m_sessions[1].fused_time == time),
                   "Height counts committed rejections and each source fused at the actual delayed epoch");
    __ESBMC_assert(owner.m_fault == (fault || first != Status::success) &&
                       owner.m_fault_count == faults + unsigned(!fault && first != Status::success) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && first != Status::success) &&
                       owner.m_failure_status == (!fault && first != Status::success ? first : failure) &&
                       owner.m_failure_operation ==
                           (!fault && first != Status::success ? Operation::height : failed_operation) &&
                       owner.m_operation == Operation::height && owner.m_time_us == time &&
                       owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completion,
                   "Height preserves first-failure provenance and all prediction epochs");
}
} // namespace height_fusion_proof

void verify_session_height_fusion(session_proof::Session owner, height_fusion_proof::Receipt receipt,
                                  height_fusion_proof::Results results, unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    height_fusion_proof::check(owner, receipt, results);
}

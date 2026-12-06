// SPDX-License-Identifier: BSD-3-Clause

#include "origin_frame.hpp"
#include "origin_participants.hpp"
#include "height_frame.hpp"
#include "reset_report_support.hpp"

namespace origin_attachment_proof
{
using namespace geographic_frame_proof;
using namespace origin_participants_proof;
using Vector = Session::vector3_type;
using Matrix = Session::matrix3_type;
using Quaternion = Session::quaternion_type;
using Candidate = Frame::candidate_type;
using Datum = Session::height_datum_type;
using Continuity = Session::continuity_type;
using Output = Session::output_predictor_type;
using Body = Session::BodyOutput;
enum class Stage : unsigned
{
    heading_admission,
    quality,
    antenna,
    directions,
    offset,
    ecef,
    inverse,
    datum_update,
    msl,
    destination,
    destination_axes,
    height_offset,
    navigation,
    height,
    projection,
    before,
    after,
    heading,
    tilt,
    continuity,
    output_prepare,
    output_commit,
    report,
    count
};
constexpr unsigned count = unsigned(Stage::count);

#ifndef FORMAL_ESKF_PROOF_ATTACHMENT_PART
#define FORMAL_ESKF_PROOF_ATTACHMENT_PART 0
#endif
#ifndef FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT
#define FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT -1
#endif
static_assert(unsigned(Stage::output_commit) == 21, "The checkpoint inventory must cover every pre-commit participant");
#if !FORMAL_ESKF_TEST_NATIVE
static_assert(FORMAL_ESKF_PROOF_ATTACHMENT_PART == 1 || FORMAL_ESKF_PROOF_ATTACHMENT_PART == 2);
static_assert((FORMAL_ESKF_PROOF_ORIGIN_FRAME == 0 &&
               ((FORMAL_ESKF_PROOF_ATTACHMENT_PART == 1 && FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT >= 0 &&
                 FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT < 13) ||
                (FORMAL_ESKF_PROOF_ATTACHMENT_PART == 2 && FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT >= 13 &&
                 FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT < 21))) ||
                  (FORMAL_ESKF_PROOF_ORIGIN_FRAME > 0 && FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT == -2),
              "Preparation and publication cover every checkpoint and retained-owner frame");
#endif

struct Replies
{
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    Session::output_predictor_type::RebaseCandidate output_scratch;
#endif
    std::array<Status, count> status;
    bool heading_valid, quality_valid, output_prepared;
    Vector offset, ecef;
    Vector rotated_offset, height_anchor_shift, output_position, output_velocity;
    Position origin;
    Ned antenna, destination;
    Matrix axes, destination_axes;
    Datum datum;
    double msl, down;
    Candidate candidate;
    Frame::transform_type reference;
    Height height{{}};
    Session::projection_type projection{0};
    Body before, after;
    Heading heading;
    Tilt tilt;
    Continuity continuity{{}};
    Output::Sample output_current;
    Session::ResetReport reset_report;
};

struct Snapshot
{
    State state;
    Covariance covariance;
    Frame navigation;
    Height height{{}};
    Datum datum;
    Session::NavigationOrigin origin;
    Session::OriginControl control;
    Heading heading;
    Tilt tilt;
    Continuity continuity{{}};
    Output::Sample output;
    Session::Innovations innovations;
    Session::ResetReport reset_report;
    std::uint64_t epoch;
    bool msl;
};

Session * owner;
origin_frame_proof::Snapshot<origin_frame_proof::Route::attachment> const * retained_owner;
Snapshot const * prior;
Replies const * replies;
bool expected[count];
unsigned planned, seen, last_expected, last_seen;
bool called[count];
bool product_called[4];
bool final_success, deferred, prefix_ready;
unsigned handoffs;
Vector anchor;
Datum selected_datum;
double selected_msl;
Session::NavigationOrigin publication;

bool same_datum(Datum const & a, Datum const & b)
{
    return a.m_time_us == b.m_time_us && geographic_frame_proof::same(a.m_separation, b.m_separation);
}

void unpublished()
{
    auto const & nav = owner->m_navigation_frame;
    __ESBMC_assert(
        (frame_relation::same_state(owner->m_state, prior->state)) &
            (origin_participants_proof::same_covariance(owner->m_covariance, prior->covariance)) &
            (origin_participants_proof::same_origin_frame(nav.m_working, prior->navigation.m_working)) &
            (origin_participants_proof::same_origin_frame(nav.m_reference, prior->navigation.m_reference)) &
            (frame_relation::same_matrix(nav.m_to_reference.rotation, prior->navigation.m_to_reference.rotation)) &
            (frame_relation::same_matrix(nav.m_to_reference.translation,
                                         prior->navigation.m_to_reference.translation)) &
            (nav.m_generation == prior->navigation.m_generation) &
            (same_height(owner->m_height_aiding, prior->height)) & (same_datum(owner->m_height_datum, prior->datum)) &
            (same_origin(owner->m_origin, prior->origin)) & (same_heading(owner->m_magnetic.heading, prior->heading)) &
            (same_tilt(owner->m_tilt_alignment, prior->tilt)) &
            (frame_relation::same_continuity(owner->m_continuity, prior->continuity)) &
            (reset_report_proof::same_report(owner->m_resets, prior->reset_report)) &
            (owner->m_frame_epoch == prior->epoch) & (owner->m_msl_initialized == prior->msl) &
            (origin_participants_proof::same_origin_frame(owner->m_origin_control.datum_frame,
                                                          prior->control.datum_frame)) &
            (frame_relation::same_matrix(owner->m_origin_control.output_axes, prior->control.output_axes)) &
            (geographic_frame_proof::same(owner->m_origin_control.relative_height_ellipsoid_m,
                                          prior->control.relative_height_ellipsoid_m)),
        "Attachment retains every live estimate, height, datum, reference and attitude participant until commit");
}

template <Stage stage> void visit()
{
    unsigned const index = unsigned(stage);
    bool const ordered = seen < planned && expected[index] && !called[index] && (seen == 0 || index > last_seen);
    __ESBMC_assert(ordered, "Attachment preserves producer order, optional branches and first-failure precedence");
    // Establish each boundary before using it in later publication properties.
    // The asserted obligation remains part of every complete symbolic result.
    __ESBMC_assume(ordered);
    ++seen;
    last_seen = index;
    called[index] = true;
    if constexpr (stage < Stage::output_commit)
    {
#if FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT >= 0
        // Every profile executes the full transaction and failure domain.
        // Check each publication checkpoint separately from retained owners.
        if constexpr (unsigned(stage) == FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT)
        {
            unpublished();
        }
#elif FORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT == -1
        unpublished(); // Native controls retain the complete unpartitioned oracle.
#endif
    }
}

bool append(Stage stage)
{
    unsigned const index = unsigned(stage);
    __ESBMC_assert(planned < count && !expected[index] && (planned == 0 || index > last_expected),
                   "Attachment oracle plans a strictly ordered set of distinct producer stages");
    expected[index] = true;
    ++planned;
    last_expected = index;
    return replies->status[index] == Status::success;
}

Status status(Stage stage) { return replies->status[unsigned(stage)]; }

void plan_publication()
{
    bool ok = append(Stage::height);
    // These read-only output preparations execute even when height staging fails.
    append(Stage::projection);
    append(Stage::before);
    append(Stage::after);
    publication = {replies->projection, owner->m_time_us,
                   selected_datum.initialized() ? (prior->msl ? prior->origin.altitude_msl_m : selected_msl + anchor(2))
                                                : double(NAN),
                   prior->msl ? prior->origin.altitude_msl_m + selected_datum.separation_m()
                              : replies->origin.height_ellipsoid_m + anchor(2)};
    if (ok)
    {
        ok = append(Stage::heading);
    }
    if (ok)
    {
        ok = append(Stage::tilt);
    }
    if (ok)
    {
        ok = append(Stage::continuity);
    }
    if (!ok || replies->before.status != Status::success || replies->after.status != Status::success)
    {
        return;
    }
    append(Stage::output_prepare);
    if (!replies->output_prepared)
    {
        return;
    }
    append(Stage::output_commit);
    append(Stage::report);
    final_success = true;
}

void plan()
{
    planned = seen = last_expected = last_seen = 0;
    for (unsigned stage = 0; stage < count; ++stage)
    {
        expected[stage] = called[stage] = false;
    }
    final_success = deferred = prefix_ready = false;
    handoffs = 0;
    for (auto & called_product : product_called)
    {
        called_product = false;
    }
    selected_datum = prior->datum;
    selected_msl = 0.;
    anchor = prior->state.p_n;
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART == 2
    selected_datum = replies->datum;
    selected_msl = replies->msl;
    anchor = replies->offset;
    plan_publication();
    return;
#endif
    if (!owner->m_gnss_fusion.horizontal_position)
    {
        deferred = true;
        return;
    }
    append(Stage::heading_admission);
    if (!replies->heading_valid)
    {
        deferred = true;
        return;
    }
    append(Stage::quality);
    if (!replies->quality_valid || owner->m_gnss.sample.time_us == 0 ||
        owner->m_observations.gnss_generation() != owner->m_gnss.generation)
    {
        deferred = true;
        return;
    }
    if (!owner->m_output.ready() || owner->m_output.fusion_time_us() != owner->m_time_us ||
        owner->m_imu_history.fusion_time_us() != owner->m_time_us)
    {
        return;
    }
    if (!append(Stage::antenna))
    {
        return;
    }
    if (prior->navigation.axes_known() && !append(Stage::directions))
    {
        return;
    }
    append(Stage::offset);
    if (!append(Stage::ecef) || !append(Stage::inverse))
    {
        return;
    }
    auto const & gps = owner->m_gnss.input.sample;
    if (gps.stamp.time_us > prior->datum.time_us() && std::isfinite(gps.altitude_msl_m))
    {
        selected_datum = replies->datum;
        if (!append(Stage::datum_update))
        {
            return;
        }
    }
    if (selected_datum.initialized())
    {
        selected_msl = replies->msl;
        if (!append(Stage::msl))
        {
            return;
        }
    }
    if (prior->msl)
    {
        if (!append(Stage::destination))
        {
            return;
        }
        if (prior->navigation.axes_known() && !append(Stage::destination_axes))
        {
            return;
        }
        if (!append(Stage::height_offset))
        {
            return;
        }
        anchor = prior->state.p_n - replies->height_anchor_shift;
    }
    if (!append(Stage::navigation))
    {
        return;
    }
    prefix_ready = true;
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART != 1
    plan_publication();
#endif
}
} // namespace origin_attachment_proof

namespace formal_eskf::linalg
{
template <>
template <>
origin_attachment_proof::Vector Matrix<session_proof::Backend, 3, 3>::operator*
    <1>(origin_attachment_proof::Vector const & input) const
{
    using namespace origin_attachment_proof;
    unsigned index;
    Matrix expected_axes;
    origin_attachment_proof::Vector expected_input;
    if (FORMAL_ESKF_PROOF_ATTACHMENT_PART != 2 && !called[unsigned(Stage::navigation)])
    {
        index = product_called[0] ? 1U : 0U;
        auto const axes = prior->navigation.axes_known() ? (index == 0 ? replies->axes : replies->destination_axes)
                                                         : origin_attachment_proof::Matrix::identity();
        expected_axes = index == 0 ? axes : transpose(axes);
        expected_input =
            index == 0 ? replies->offset : origin_attachment_proof::Vector::from_row_major({0., 0., replies->down});
        __ESBMC_assert(index == 0 ? called[unsigned(Stage::offset)] && !called[unsigned(Stage::ecef)]
                                  : prior->msl && called[unsigned(Stage::height_offset)],
                       "Attachment applies the lever arm and height-anchor products at their source boundaries");
    }
    else
    {
        index = product_called[2] ? 3U : 2U;
        expected_axes = replies->candidate.transform.rotation;
        expected_input = index == 2 ? prior->output.p_n : prior->output.v_n;
        __ESBMC_assert(called[unsigned(Stage::projection)] && !called[unsigned(Stage::after)] &&
                           (index == 2 ? !called[unsigned(Stage::before)] : called[unsigned(Stage::before)]),
                       "Attachment transforms current position before body output and velocity before comparison");
    }
    __ESBMC_assert(!product_called[index] && frame_relation::same_matrix(*this, expected_axes) &&
                       frame_relation::same_matrix(input, expected_input),
                   "Attachment matrix products receive the exact rotation and vector once");
    product_called[index] = true;
    // Arbitrary output overapproximates every IEEE product, including NaNs and
    // infinities. The separate actual producer checks coefficients and frames.
    return index == 0   ? replies->rotated_offset
           : index == 1 ? replies->height_anchor_shift
           : index == 2 ? replies->output_position
                        : replies->output_velocity;
}
} // namespace formal_eskf::linalg

namespace formal_eskf::runtime
{
template <> bool session_proof::Session::navigation_heading_valid() const
{
    using namespace origin_attachment_proof;
    visit<Stage::heading_admission>();
    __ESBMC_assert(this == owner, "Attachment checks the current session heading qualification");
    return replies->heading_valid;
}

template <> bool session_proof::Session::gps_good() const
{
    using namespace origin_attachment_proof;
    visit<Stage::quality>();
    __ESBMC_assert(this == owner, "Attachment checks the current session GNSS qualification");
    return replies->quality_valid;
}

template <> session_proof::Session::vector3_type session_proof::Session::gnss_position_offset() const
{
    using namespace origin_attachment_proof;
    visit<Stage::offset>();
    return replies->offset;
}
} // namespace formal_eskf::runtime

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::set_origin(GeodeticPosition const & position)
{
    using namespace origin_attachment_proof;
    bool const first = !called[unsigned(Stage::antenna)];
    auto const stage = first ? Stage::antenna : Stage::destination;
    if (first)
    {
        visit<Stage::antenna>();
    }
    else
    {
        visit<Stage::destination>();
    }
    auto const & gps = owner->m_gnss.input.sample;
    Position const expected_point =
        first ? Position{gps.latitude_deg, gps.longitude_deg, gps.altitude_ellipsoid_m} : replies->origin;
    __ESBMC_assert(this != &owner->m_navigation_frame.m_working && this != &owner->m_navigation_frame.m_reference &&
                       same_position(position, expected_point),
                   "Attachment constructs antenna and IMU origins from ellipsoid height in separate scratch frames");
    *this = first ? replies->antenna : replies->destination;
    return status(stage);
}

template <> Status LocalNed<session_proof::Backend>::ned_to_ecef(vector_type const & local, vector_type & ecef) const
{
    using namespace origin_attachment_proof;
    visit<Stage::ecef>();
    __ESBMC_assert(origin_participants_proof::same_origin_frame(*this, replies->antenna) && product_called[0] &&
                       frame_relation::same_matrix(local, -replies->rotated_offset),
                   "Attachment subtracts the rotated GNSS lever arm from the antenna point");
    ecef = replies->ecef;
    return status(Stage::ecef);
}

template <>
Status ecef_to_geodetic<session_proof::Backend>(origin_attachment_proof::Vector const & ecef, GeodeticPosition & origin)
{
    using namespace origin_attachment_proof;
    visit<Stage::inverse>();
    __ESBMC_assert(frame_relation::same_matrix(ecef, replies->ecef), "Attachment inverts the prepared IMU ECEF point");
    origin = replies->origin;
    return status(Stage::inverse);
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
template <>
Status NavigationFrame<session_proof::Backend>::directions_to(frame_type const & destination,
                                                              linalg::Matrix<session_proof::Backend, 3, 3> & axes,
                                                              GeographicPrecision const & precision) const
{
    using namespace origin_attachment_proof;
    bool const first = !called[unsigned(Stage::directions)];
    auto const stage = first ? Stage::directions : Stage::destination_axes;
    if (first)
    {
        visit<Stage::directions>();
    }
    else
    {
        visit<Stage::destination_axes>();
    }
    __ESBMC_assert(
        this == &owner->m_navigation_frame && &precision == &owner->m_geographic_precision &&
            origin_participants_proof::same_origin_frame(destination, first ? replies->antenna : replies->destination),
        "Attachment preserves an existing direction reference without inventing a translation anchor");
    axes = first ? replies->axes : replies->destination_axes;
    return status(stage);
}

template <> Status HeightDatum<session_proof::Backend>::update(std::uint64_t time, double ellipsoid, double msl)
{
    using namespace origin_attachment_proof;
    visit<Stage::datum_update>();
    auto const & gps = owner->m_gnss.input.sample;
    __ESBMC_assert(this != &owner->m_height_datum && same_datum(*this, prior->datum) && time == gps.stamp.time_us &&
                       geographic_frame_proof::same(ellipsoid, gps.altitude_ellipsoid_m) &&
                       geographic_frame_proof::same(msl, gps.altitude_msl_m),
                   "Attachment updates a copied datum from one paired raw GNSS epoch");
    *this = replies->datum;
    return status(Stage::datum_update);
}

template <> Status HeightDatum<session_proof::Backend>::to_msl(double ellipsoid, double & msl) const
{
    using namespace origin_attachment_proof;
    visit<Stage::msl>();
    __ESBMC_assert(same_datum(*this, selected_datum) &&
                       geographic_frame_proof::same(ellipsoid, replies->origin.height_ellipsoid_m),
                   "Attachment converts the prepared IMU origin with its selected datum");
    msl = replies->msl;
    return status(Stage::msl);
}

template <> Status convert_scalar<double>(double input, double allowance, double & output)
{
    using namespace origin_attachment_proof;
    visit<Stage::height_offset>();
    __ESBMC_assert(
        geographic_frame_proof::same(input, selected_msl - (prior->height.origin_altitude() - prior->state.p_n(2))) &&
            geographic_frame_proof::same(allowance, owner->m_geographic_precision.position_m),
        "Attachment transports an existing height estimate instead of replacing it with a raw fix");
    output = replies->down;
    return status(Stage::height_offset);
}

template <>
Status NavigationFrame<session_proof::Backend>::prepare_attachment(geodesy::GeodeticPosition const & point,
                                                                   state_type const & state,
                                                                   covariance_type const & covariance,
                                                                   vector_type const & local_anchor, double minimum,
                                                                   GeographicPrecision const & precision)
{
    using namespace origin_attachment_proof;
    visit<Stage::navigation>();
    __ESBMC_assert(
        this == &owner->m_navigation_frame && &state == &owner->m_state && &covariance == &owner->m_covariance &&
            same_position(point, replies->origin) && frame_relation::same_matrix(local_anchor, anchor) &&
            geographic_frame_proof::same(minimum, owner->m_parameters.minimum_quaternion_norm) &&
            &precision == &owner->m_geographic_precision,
        "Attachment prepares the original state and covariance with the admitted geographic point and height anchor");
    m_candidate = replies->candidate;
    m_next_reference = replies->reference;
    m_prepared = status(Stage::navigation) == Status::success;
    return status(Stage::navigation);
}

template <> Status session_proof::Height::change_reference(double origin, double old_altitude, double new_altitude)
{
    using namespace origin_attachment_proof;
    visit<Stage::height>();
    __ESBMC_assert(
        this != &owner->m_height_aiding && same_height(*this, prior->height) &&
            geographic_frame_proof::same(origin, selected_msl) &&
            geographic_frame_proof::same(old_altitude, prior->height.origin_altitude() - prior->state.p_n(2)) &&
            geographic_frame_proof::same(new_altitude, selected_msl - replies->candidate.state.p_n(2)),
        "Attachment stages height-source offsets across the same representation change");
    *this = replies->height;
    return status(Stage::height);
}

template <>
void session_proof::Session::projection_type::set_origin(double latitude, double longitude, std::uint64_t time)
{
    using namespace origin_attachment_proof;
    visit<Stage::projection>();
    __ESBMC_assert(this != &owner->m_origin.projection &&
                       geographic_frame_proof::same(m_radius, owner->m_settings.projection_radius_m) &&
                       geographic_frame_proof::same(latitude, replies->origin.latitude_deg) &&
                       geographic_frame_proof::same(longitude, replies->origin.longitude_deg) &&
                       time == owner->m_time_us,
                   "Attachment prepares the fixed consumer map at the fusion epoch");
    *this = replies->projection;
}

template <> session_proof::Session::BodyOutput session_proof::Session::body_output() const
{
    using namespace origin_attachment_proof;
    visit<Stage::before>();
    return replies->before;
}

template <>
session_proof::Session::BodyOutput
session_proof::Session::geographic_output(vector3_type const & position, vector3_type const & velocity,
                                          quaternion_type const & attitude, vector3_type const & rate,
                                          geographic_frame_type const & working, height_datum_type const & datum,
                                          NavigationOrigin const & origin) const
{
    using namespace origin_attachment_proof;
    visit<Stage::after>();
    auto const & candidate = replies->candidate;
    __ESBMC_assert(
        this == owner && product_called[2] && product_called[3] &&
            frame_relation::same_matrix(position, replies->output_position + candidate.transform.translation) &&
            frame_relation::same_matrix(velocity, replies->output_velocity) &&
            frame_relation::same_matrix(attitude.coefficients(),
                                        (candidate.rotation * prior->output.q_nb).coefficients()) &&
            frame_relation::same_matrix(rate, m_output.angular_rate_b()) &&
            origin_participants_proof::same_origin_frame(working, candidate.frame) &&
            same_datum(datum, selected_datum) && same_origin(origin, publication),
        "Attachment compares the same current body output across the fully prepared destination representation");
    return replies->after;
}

template <>
Status MagneticHeading<session_proof::Backend>::rebase(so3::UnitQuaternion<session_proof::Backend> const & rotation)
{
    using namespace origin_attachment_proof;
    visit<Stage::heading>();
    __ESBMC_assert(this != &owner->m_magnetic.heading && same_heading(*this, prior->heading) &&
                       frame_relation::same_matrix(rotation.coefficients(), replies->candidate.rotation.coefficients()),
                   "Attachment stages heading history from the original owner and candidate rotation");
    *this = replies->heading;
    return status(Stage::heading);
}

template <>
Status TiltAlignment<session_proof::Backend>::rebase(so3::UnitQuaternion<session_proof::Backend> const & rotation,
                                                     linalg::Matrix<session_proof::Backend, 3, 3> const & covariance)
{
    using namespace origin_attachment_proof;
    visit<Stage::tilt>();
    __ESBMC_assert(
        this != &owner->m_tilt_alignment && same_tilt(*this, prior->tilt) &&
            frame_relation::same_matrix(rotation.coefficients(), replies->candidate.state.q_nb.coefficients()) &&
            frame_relation::same_matrix(covariance, replies->candidate.covariance.template block<6, 6, 3, 3>()),
        "Attachment stages tilt from the prepared attitude and complete attitude-error block");
    *this = replies->tilt;
    return status(Stage::tilt);
}

template <>
Status session_proof::Session::continuity_type::rebase(linalg::Matrix<session_proof::Backend, 3, 3> const & rotation,
                                                       std::uint64_t generation)
{
    using namespace origin_attachment_proof;
    visit<Stage::continuity>();
    __ESBMC_assert(this != &owner->m_continuity && frame_relation::same_continuity(*this, prior->continuity) &&
                       frame_relation::same_matrix(rotation, replies->candidate.transform.rotation) &&
                       generation == prior->navigation.m_generation,
                   "First attachment preserves the initial generation while transporting numerical provenance");
    *this = replies->continuity;
    return status(Stage::continuity);
}

template <>
bool session_proof::Session::output_predictor_type::prepare_rebase(quaternion_type const & rotation,
                                                                   vector3_type const & translation)
{
    using namespace origin_attachment_proof;
    visit<Stage::output_prepare>();
    __ESBMC_assert(
        this == &owner->m_output &&
            frame_relation::same_matrix(rotation.coefficients(), replies->candidate.rotation.coefficients()) &&
            frame_relation::same_matrix(translation, replies->candidate.transform.translation),
        "Attachment prepares output history only after all participant and body checks succeed");
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    origin_frame_proof::prepare_output(*this, replies->output_scratch, replies->output_prepared);
#endif
    return replies->output_prepared;
}

template <> void session_proof::Session::output_predictor_type::commit_rebase()
{
    using namespace origin_attachment_proof;
    visit<Stage::output_commit>();
    __ESBMC_assert(
        this == &owner->m_output && replies->output_prepared &&
            frame_relation::same_state(owner->m_state, replies->candidate.state) &&
            origin_participants_proof::same_covariance(owner->m_covariance, replies->candidate.covariance) &&
            owner->m_frame_epoch == prior->epoch + 1 &&
            origin_participants_proof::same_origin_frame(owner->m_navigation_frame.m_working, replies->candidate.frame),
        "Attachment commits navigation before output history without a fallible operation between them");
#if FORMAL_ESKF_PROOF_ORIGIN_FRAME == 8
    origin_frame_proof::commit_output(*this, replies->output_current);
#else
    m_current = replies->output_current;
#endif
}

template <>
void session_proof::Session::record_output_reset(BodyOutput const & before, BodyOutput const & after,
                                                 OutputReset request, bool current)
{
    using namespace origin_attachment_proof;
    visit<Stage::report>();
    __ESBMC_assert(
        this == owner && reset_report_proof::same_body(before, replies->before) &&
            reset_report_proof::same_body(after, replies->after) && current && !request.attitude &&
            !request.horizontal_position && !request.velocity && !request.vertical_velocity &&
            request.height_count == 0 && same_origin(m_origin, publication) &&
            same_datum(m_height_datum, selected_datum) && same_height(m_height_aiding, replies->height) &&
            same_heading(m_magnetic.heading, replies->heading) && same_tilt(m_tilt_alignment, replies->tilt) &&
            frame_relation::same_continuity(m_continuity, replies->continuity),
        "Attachment reports only after every prepared participant is published without claiming a new observation");
    __ESBMC_assert(reset_report_proof::same_report(m_resets, prior->reset_report),
                   "Attachment leaves the report owner unchanged before its reporting producer");
    // The matching T41 producer owns its exact numeric fields. Permit every
    // report value here, then check that the coordinator preserves that reply.
    m_resets = replies->reset_report;
}
} // namespace formal_eskf::runtime

namespace origin_attachment_proof
{
template <std::size_t Size>
void check_events(std::array<Session::InnovationEvent, Size> const & actual_events,
                  std::array<Session::InnovationEvent, Size> const & original_events, bool final)
{
    for (unsigned i = 0; i < actual_events.size(); ++i)
    {
        auto expected_event = original_events[i];
        if (final)
        {
            expected_event = {};
            expected_event.clear = true;
        }
        auto const & event = actual_events[i];
        __ESBMC_assert(event.clear == expected_event.clear && event.measurement == expected_event.measurement &&
                           event.reset == expected_event.reset && event.time_us == expected_event.time_us &&
                           geographic_frame_proof::same(event.innovation, expected_event.innovation) &&
                           geographic_frame_proof::same(event.test_ratio, expected_event.test_ratio),
                       "Attachment clears only completed position/velocity diagnostics after a committed "
                       "representation change");
    }
}

void check_publication(bool final_success)
{
    auto const & session = *owner;
    auto const & before = *prior;
    auto const & outcomes = *replies;
    retained_owner->check(session);
    auto nav = before.navigation;
    if (called[unsigned(Stage::navigation)])
    {
        nav.m_candidate = outcomes.candidate;
        nav.m_next_reference = outcomes.reference;
        nav.m_prepared = status(Stage::navigation) == Status::success;
    }
    if (final_success)
    {
        if (!nav.m_reference.m_initialized)
        {
            nav.m_reference = outcomes.candidate.frame;
        }
        nav.m_working = outcomes.candidate.frame;
        nav.m_to_reference = outcomes.reference;
        nav.m_prepared = false;
    }
    __ESBMC_assert(origin_participants_proof::same_navigation(session.m_navigation_frame, nav),
                   "Attachment preserves failed private scratch and publishes the working/fixed frame exactly once");
    __ESBMC_assert(
        frame_relation::same_state(session.m_state, final_success ? outcomes.candidate.state : before.state) &&
            origin_participants_proof::same_covariance(
                session.m_covariance, final_success ? outcomes.candidate.covariance : before.covariance) &&
            session.m_frame_epoch == before.epoch + unsigned(final_success),
        "Attachment exposes exactly the committed state, covariance and representation epoch");
    if (!final_success)
    {
        unpublished();
    }
    else
    {
        __ESBMC_assert(
            same_origin(session.m_origin, publication) &&
                origin_participants_proof::same_origin_frame(session.m_origin_control.datum_frame,
                                                             outcomes.candidate.frame) &&
                geographic_frame_proof::same(session.m_origin_control.relative_height_ellipsoid_m,
                                             outcomes.origin.height_ellipsoid_m) &&
                frame_relation::same_matrix(session.m_origin_control.output_axes, outcomes.after.rotation) &&
                session.m_msl_initialized == selected_datum.initialized(),
            "Attachment publishes the fixed reference, datum anchor and supported current output axes together");
    }
    __ESBMC_assert(session.m_origin_control.attempt_time_us == before.control.attempt_time_us &&
                       session.m_origin_control.success_time_us == before.control.success_time_us,
                   "First attachment does not fabricate a later migration attempt or success clock");
    check_events(session.m_innovations.position, before.innovations.position, final_success);
    check_events(session.m_innovations.velocity, before.innovations.velocity, final_success);
    __ESBMC_assert(
        reset_report_proof::same_report(session.m_resets, final_success ? outcomes.reset_report : before.reset_report),
        "Attachment preserves the reporting producer result or the complete uncommitted report");
}
} // namespace origin_attachment_proof

#if FORMAL_ESKF_PROOF_ATTACHMENT_PART != 0
#include "attachment_steps.hpp"

namespace attachment_steps
{
bool publish_contract(Session & session, geodesy::GeodeticPosition const & origin,
                      Session::height_datum_type const & datum, double origin_msl,
                      Session::vector3_type const & local_anchor)
{
    using namespace origin_attachment_proof;
    __ESBMC_assert(
        &session == owner && prefix_ready && handoffs++ == 0 && same_position(origin, replies->origin) &&
            same_datum(datum, selected_datum) && geographic_frame_proof::same(origin_msl, selected_msl) &&
            frame_relation::same_matrix(local_anchor, anchor) && !session.m_navigation_frame.initialized() &&
            session.m_navigation_frame.m_prepared,
        "Attachment hands off the prepared origin, datum, height and anchor without an intervening publication");
    check_publication(false);
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART == 3
    return publish(session, origin, datum, origin_msl, local_anchor);
#else
    // The prefix ends at this call. Its proof checks the caller state and all
    // arguments here, before any suffix work; it asserts no suffix postcondition.
    return replies->output_prepared;
#endif
}
} // namespace attachment_steps
#endif

void check_session_origin_attachment(session_proof::Session & session, origin_attachment_proof::Replies outcomes)
{
    origin_frame_proof::Snapshot<origin_frame_proof::Route::attachment> retained(session);
    using namespace origin_attachment_proof;
    // The caller invokes this transaction only before a working origin exists.
    __ESBMC_assume(!session.m_navigation_frame.initialized());
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART == 2
    // Established by the separately checked successful preparation. Candidate
    // contents remain arbitrary and are read from this same live workspace.
    __ESBMC_assume(session.m_navigation_frame.m_prepared);
    outcomes.candidate = session.m_navigation_frame.m_candidate;
    outcomes.reference = session.m_navigation_frame.m_next_reference;
#endif
    owner = &session;
    retained_owner = &retained;
    replies = &outcomes;
    Snapshot before{session.m_state,          session.m_covariance,       session.m_navigation_frame,
                    session.m_height_aiding,  session.m_height_datum,     session.m_origin,
                    session.m_origin_control, session.m_magnetic.heading, session.m_tilt_alignment,
                    session.m_continuity,     session.m_output.current(), session.m_innovations,
                    session.m_resets,         session.m_frame_epoch,      session.m_msl_initialized};
    prior = &before;
    plan();
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART == 1 || FORMAL_ESKF_PROOF_ATTACHMENT_PART == 3
    bool const actual = attachment_steps::prepare(session);
#elif FORMAL_ESKF_PROOF_ATTACHMENT_PART == 2
    auto const origin = outcomes.origin;
    auto const datum = selected_datum;
    auto const msl = selected_msl;
    auto const local_anchor = anchor;
    bool const actual = attachment_steps::publish(session, origin, datum, msl, local_anchor);
    __ESBMC_assert(same_position(origin, outcomes.origin) && same_datum(datum, selected_datum) &&
                       geographic_frame_proof::same(msl, selected_msl) &&
                       frame_relation::same_matrix(local_anchor, anchor),
                   "Attachment publication retains the independently captured handoff values");
#else
    bool const actual = session.attach_navigation();
#endif
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART == 1
    bool const protocol = actual == (deferred || (prefix_ready && outcomes.output_prepared)) && seen == planned &&
                          handoffs == unsigned(prefix_ready);
#else
    bool const protocol = actual == (deferred || final_success) && seen == planned &&
                          called[unsigned(Stage::output_commit)] == final_success &&
                          called[unsigned(Stage::report)] == final_success;
#endif
    bool const prepare_part = FORMAL_ESKF_PROOF_ATTACHMENT_PART != 2;
    __ESBMC_assert(product_called[0] == (prepare_part && called[unsigned(Stage::ecef)]) &&
                       product_called[1] == (prepare_part && prior->msl && called[unsigned(Stage::navigation)]) &&
                       product_called[2] == called[unsigned(Stage::after)] &&
                       product_called[3] == called[unsigned(Stage::after)],
                   "Attachment uses every required matrix result without extra numerical calls");
    __ESBMC_assert(protocol,
                   "Attachment distinguishes harmless deferral, preparation failure and complete publication");
    __ESBMC_assume(protocol);
#if FORMAL_ESKF_PROOF_ATTACHMENT_PART == 1
    if (prefix_ready)
    {
        // All frame checks were made at the handoff, before the arbitrary
        // suffix result. No suffix-owned state is asserted after delegation.
        return;
    }
#endif
    check_publication(final_success);
}

void verify_session_origin_attachment(session_proof::Session session, origin_attachment_proof::Replies outcomes,
                                      unsigned witness_row, unsigned witness_column)
{
#if FORMAL_ESKF_PROOF_COVARIANCE_WITNESS
    __ESBMC_assume(witness_row < 15 && witness_column < 15);
    frame_relation::select_covariance(witness_row, witness_column);
#else
    (void)witness_row;
    (void)witness_column;
#endif
    check_session_origin_attachment(session, outcomes);
}

#ifndef FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif

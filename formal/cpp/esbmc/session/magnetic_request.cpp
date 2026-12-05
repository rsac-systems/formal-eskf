// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "support.hpp"
#include "geographic_frame.hpp"

namespace magnetic_request_proof
{
using namespace session_proof;
using Frame = formal_eskf::runtime::NavigationFrame<Backend>;
using Geographic = formal_eskf::geodesy::GeodeticPosition;
using Request = Session::ModelRequest;
using Phase = Session::Phase;
using Model = Session::magnetic_model_type;
static_assert(Layout::magnetic_model && !Layout::ground_effect);

struct Results
{
    Session::FrameAdmission admission;
    bool position_valid;
    Geographic geographic;
    Status status;
};

struct Response
{
    Session::vector3_type rotation;
    Model candidate{1};
    Status initialization;
    Model::result_type update;
};

Session const * caller;
Results supplied;
unsigned admission_calls, position_calls, quality_calls, geographic_calls;
Response response;
std::optional<Model::sample_type> const * provider;
unsigned rotations, initializations, updates;

bool same_request(Request const & a, Request const & b)
{
    return a.required == b.required && same(a.latitude_deg, b.latitude_deg) && same(a.longitude_deg, b.longitude_deg) &&
           same(a.origin_latitude_deg, b.origin_latitude_deg) && same(a.origin_longitude_deg, b.origin_longitude_deg);
}

bool same_model(Model const & a, Model const & b)
{
    auto const & x = a.m_model.m_state;
    auto const & y = b.m_model.m_state;
    return a.m_lookup_interval_us == b.m_lookup_interval_us && same(x.model.declination, y.model.declination) &&
           same(x.model.inclination, y.model.inclination) && same(x.model.strength, y.model.strength) &&
           covariance_oracle::same_matrix(x.field_n, y.field_n) && x.reference_id == y.reference_id &&
           x.last_check_time_us == y.last_check_time_us && a.m_model.m_update_time_us == b.m_model.m_update_time_us &&
           a.m_settings.geographic_heading == b.m_settings.geographic_heading &&
           a.m_settings.saved_heading == b.m_settings.saved_heading &&
           same(a.m_settings.saved_declination, b.m_settings.saved_declination) &&
           covariance_oracle::same_matrix(a.m_observation, b.m_observation) && same(a.m_declination, b.m_declination) &&
           a.m_heading_source == b.m_heading_source && a.m_reference_id == b.m_reference_id &&
           a.m_last_lookup_time == b.m_last_lookup_time && a.m_lookup_count == b.m_lookup_count;
}

bool same_sample(std::optional<Model::sample_type> const & a, std::optional<Model::sample_type> const & b)
{
    return a.has_value() == b.has_value() &&
           (!a || (same(a->declination, b->declination) && same(a->inclination, b->inclination) &&
                   same(a->strength, b->strength)));
}
} // namespace magnetic_request_proof

namespace formal_eskf::so3
{
template <>
session_proof::Session::vector3_type rotate<session_proof::Backend>(session_proof::Session::quaternion_type const & q,
                                                                    session_proof::Session::vector3_type const & field)
{
    using namespace magnetic_request_proof;
    __ESBMC_assert(&q == &caller->m_state.q_nb && &field == &caller->m_pending_magnetic.field_b && rotations++ == 0 &&
                       initializations == 0 && updates == 0,
                   "Magnetic response rotates the captured body field using the current attitude exactly once");
    return response.rotation;
}
} // namespace formal_eskf::so3

namespace formal_eskf::runtime
{
template <>
Status magnetic_request_proof::Model::initialize(std::uint64_t time, Settings const & settings,
                                                 vector_type const & field, std::optional<sample_type> const & model)
{
    using namespace magnetic_request_proof;
    __ESBMC_assert(this == &caller->m_magnetic_model && time == caller->m_time_us && rotations == 1 &&
                       initializations++ == 0 && updates == 0 && &settings == &caller->m_magnetic_settings &&
                       covariance_oracle::same_matrix(field, response.rotation) &&
                       same_sample(model, caller->m_model_request.required ? *provider : std::nullopt),
                   "Magnetic response seeds once from current settings, rotated field and only a requested provider");
    // initialize is failure-atomic; its actual same-type producer must discharge
    // this boundary before the complete caller chain is accepted.
    if (response.initialization == Status::success)
    {
        *this = response.candidate;
    }
    return response.initialization;
}

template <>
magnetic_request_proof::Model::result_type
magnetic_request_proof::Model::update(std::uint64_t time, std::optional<sample_type> const & model, bool position_valid,
                                      bool origin_updated)
{
    using namespace magnetic_request_proof;
    __ESBMC_assert(this == &caller->m_magnetic_model && time == caller->m_time_us && rotations == 0 &&
                       initializations == 0 && updates++ == 0 && same_sample(model, *provider) &&
                       position_valid == caller->m_pending_position_valid &&
                       origin_updated == caller->m_pending_origin_updated &&
                       caller->m_mag_model_origin_time == caller->m_origin.time_us,
                   "Magnetic response forwards the original request conditions and consumes the origin attempt once");
    // update may retain attempt-time/count writes even when adoption fails.
    // Allow a complete arbitrary model outcome on either status; no rollback
    // or successful model availability is assumed by the caller.
    *this = response.candidate;
    return response.update;
}

template <>
session_proof::Session::FrameAdmission session_proof::Session::frame_admission(vector3_type const & position,
                                                                               vector3_type const & velocity,
                                                                               std::uint64_t time) const
{
    using namespace magnetic_request_proof;
    __ESBMC_assert(this == caller && &position == &caller->m_state.p_n && &velocity == &caller->m_state.v_n &&
                       time == caller->m_output.current().time_us && admission_calls++ == 0 && position_calls == 0 &&
                       quality_calls == 0 && geographic_calls == 0,
                   "Magnetic request validates the attached state and current output epoch before lookup");
    return supplied.admission;
}

template <> bool session_proof::Session::gps_position_valid(std::uint64_t age) const
{
    using namespace magnetic_request_proof;
    __ESBMC_assert(this == caller && admission_calls == 1 && supplied.admission.within_domain &&
                       supplied.admission.within_frame && position_calls++ == 0 && quality_calls == 0 &&
                       geographic_calls == 0 && age == caller->m_settings.gnss.maximum_aiding_age_us,
                   "Magnetic request uses qualified attached position with the configured aiding age");
    return supplied.position_valid;
}

template <> bool session_proof::Session::gps_good() const
{
    using namespace magnetic_request_proof;
    __ESBMC_assert(this == caller && admission_calls == 0 && position_calls == 0 && quality_calls++ == 0 &&
                       geographic_calls == 0,
                   "Magnetic request uses GNSS quality before navigation attachment");
    return supplied.position_valid;
}

template <>
Status magnetic_request_proof::Frame::geographic(vector_type const & position, geodesy::GeodeticPosition & output) const
{
    using namespace magnetic_request_proof;
    __ESBMC_assert(this == &caller->m_navigation_frame && &position == &caller->m_state.p_n && admission_calls == 1 &&
                       position_calls == 1 && geographic_calls++ == 0,
                   "Magnetic request converts its current state through the attached frame exactly once");
    // Output is scratch; allow arbitrary writes on every status. The caller
    // must not consume a failed conversion. The frame/input-purity producer
    // remains an explicit geographic dependency.
    output = supplied.geographic;
    return supplied.status;
}
} // namespace formal_eskf::runtime

namespace magnetic_request_proof
{
void check(Session & owner, Results results)
{
    caller = &owner;
    supplied = results;
    admission_calls = position_calls = quality_calls = geographic_calls = 0;
    auto const before_request = owner.m_model_request;
    auto const before_phase = owner.m_phase;
    auto const before_state = owner.m_state;
    auto const before_covariance = owner.m_covariance;
    auto const before_frame = owner.m_navigation_frame;
    auto const before_origin = owner.m_origin;
    auto const before_model = owner.m_magnetic_model;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed_time = owner.m_completed_fusion_us;
    auto const old_model_origin = owner.m_mag_model_origin_time;
    auto const fault = owner.m_fault;
    auto const errors = owner.m_statistics.errors;
    auto const fault_count = owner.m_fault_count;
    auto const failure_status = owner.m_failure_status;
    auto const failure_operation = owner.m_failure_operation;
    auto const operation = owner.m_operation;

    bool const attached = owner.m_navigation_frame.initialized();
    bool const permitted = !attached || (results.admission.within_domain && results.admission.within_frame);
    bool const origin_updated = owner.m_origin.time_us > old_model_origin;
    bool const has_reason = results.position_valid || origin_updated;
    bool const due = time > before_model.m_last_lookup_time &&
                     (origin_updated || (results.position_valid &&
                                         time - before_model.m_last_lookup_time > before_model.m_lookup_interval_us));
    bool const prepare = permitted && has_reason && (before_model.m_reference_id == 0 || due);
    bool const convert = attached && prepare;
    bool const failed = convert && results.status != Status::success;
    bool const publish = prepare && !failed;
    Request expected = before_request;
    if (publish)
    {
        double const latitude = attached ? results.geographic.latitude_deg : owner.m_gnss.input.sample.latitude_deg;
        double longitude = attached ? results.geographic.longitude_deg : owner.m_gnss.input.sample.longitude_deg;
        longitude = longitude == 180. ? -180. : longitude;
        expected = {true, latitude, longitude, attached ? owner.m_origin.projection.latitude_deg() : latitude,
                    attached ? owner.m_origin.projection.longitude_deg() : longitude};
    }

    owner.prepare_magnetic_model();
    __ESBMC_assert(admission_calls == unsigned(attached) && position_calls == unsigned(attached && permitted) &&
                       quality_calls == unsigned(!attached) && geographic_calls == unsigned(convert),
                   "Magnetic request enforces domain, position/origin reason and strict lookup cadence");
    __ESBMC_assert(same_request(owner.m_model_request, expected) &&
                       owner.m_phase == (publish ? Phase::magnetic_model : before_phase),
                   "Magnetic request publishes all coordinates and provider phase only after successful preparation");
    __ESBMC_assert(owner.m_pending_position_valid == (permitted ? results.position_valid : false) &&
                       owner.m_pending_origin_updated == (permitted ? origin_updated : false),
                   "Magnetic request captures position and origin conditions for the later provider response");
    __ESBMC_assert(owner.m_fault == (fault || failed) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       owner.m_fault_count == fault_count + unsigned(!fault && failed) &&
                       owner.m_failure_status == (!fault && failed ? results.status : failure_status) &&
                       owner.m_failure_operation == (!fault && failed ? operation : failure_operation) &&
                       owner.m_operation == operation,
                   "Magnetic request records a conversion failure once and preserves earlier fault provenance");
    __ESBMC_assert(startup_proof::same_state(owner.m_state, before_state) &&
                       covariance_oracle::same_matrix(owner.m_covariance, before_covariance) &&
                       geographic_frame_proof::same_frame(owner.m_navigation_frame, before_frame) &&
                       geographic_frame_proof::same_origin(owner.m_origin, before_origin) && owner.m_time_us == time &&
                       owner.m_covariance_time_us == covariance_time && owner.m_completed_fusion_us == completed_time &&
                       owner.m_mag_model_origin_time == old_model_origin,
                   "Magnetic request preserves the estimate, frames and estimator/output-completion epochs");
    // Preparation must not adopt an external model or rate-limit its response.
    __ESBMC_assert(same_model(owner.m_magnetic_model, before_model),
                   "Magnetic request does not prematurely consume a model response");
}

void check_response(Session & owner, std::optional<Model::sample_type> input, Response results)
{
    caller = &owner;
    provider = &input;
    response = results;
    rotations = initializations = updates = 0;
    auto const before_model = owner.m_magnetic_model;
    auto const before_request = owner.m_model_request;
    auto const before_state = owner.m_state;
    auto const before_covariance = owner.m_covariance;
    auto const before_position = owner.m_pending_position_valid;
    auto const before_origin = owner.m_pending_origin_updated;
    auto const before_phase = owner.m_phase;
    auto const before_origin_time = owner.m_mag_model_origin_time;
    auto const missing = owner.m_statistics.mag_model_unavailable;
    auto const errors = owner.m_statistics.errors;
    auto const faults = owner.m_fault_count;
    auto const fault = owner.m_fault;
    auto const status = owner.m_failure_status;
    auto const operation = owner.m_operation;
    auto const failure_operation = owner.m_failure_operation;
    auto const time = owner.m_time_us;
    auto const covariance_time = owner.m_covariance_time_us;
    auto const completed_time = owner.m_completed_fusion_us;
    bool const initial = before_model.m_reference_id == 0;
    bool const seed = initial && owner.m_pending_magnetic.usable;
    bool const update = !initial && before_request.required;
    Status const returned = seed ? results.initialization : update ? results.update.status : Status::success;
    bool const failed = returned != Status::success;
    auto const expected = update || (seed && returned == Status::success) ? results.candidate : before_model;

    owner.apply_magnetic_model(input);
    __ESBMC_assert(rotations == unsigned(seed) && initializations == unsigned(seed) && updates == unsigned(update),
                   "Magnetic response chooses only initialization, requested update or no producer");
    __ESBMC_assert(same_model(owner.m_magnetic_model, expected),
                   "Magnetic response preserves the actual producer outcome including permitted failure-side writes");
    __ESBMC_assert(owner.m_statistics.mag_model_unavailable == missing + unsigned(update && !input.has_value()) &&
                       owner.m_mag_model_origin_time == (update ? owner.m_origin.time_us : before_origin_time),
                   "Magnetic response counts missing updates and records only attempted origin responses");
    __ESBMC_assert(owner.m_fault == (fault || failed) &&
                       owner.m_statistics.errors == errors + unsigned(!fault && failed) &&
                       owner.m_fault_count == faults + unsigned(!fault && failed) &&
                       owner.m_failure_status == (!fault && failed ? returned : status) &&
                       owner.m_failure_operation == (!fault && failed ? operation : failure_operation),
                   "Magnetic response preserves the first failure and never counts propagation as a new fault");
    __ESBMC_assert(startup_proof::same_state(owner.m_state, before_state) &&
                       covariance_oracle::same_matrix(owner.m_covariance, before_covariance) &&
                       same_request(owner.m_model_request, before_request) &&
                       owner.m_pending_position_valid == before_position &&
                       owner.m_pending_origin_updated == before_origin && owner.m_phase == before_phase &&
                       owner.m_time_us == time && owner.m_covariance_time_us == covariance_time &&
                       owner.m_completed_fusion_us == completed_time && owner.m_operation == operation,
                   "Magnetic response retains the estimate, captured request/conditions and fusion phase/epochs");
}
} // namespace magnetic_request_proof

void verify_session_magnetic_request(session_proof::Session owner, magnetic_request_proof::Results results)
{
    magnetic_request_proof::check(owner, results);
}

void verify_session_magnetic_response(session_proof::Session owner,
                                      std::optional<magnetic_request_proof::Model::sample_type> model,
                                      magnetic_request_proof::Response results)
{
    magnetic_request_proof::check_response(owner, model, results);
}

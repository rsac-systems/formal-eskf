// SPDX-License-Identifier: BSD-3-Clause

#include "../height_transaction_support.hpp"

namespace height_geometry_proof
{
using namespace height_transaction_proof;
using Frame = formal_eskf::geodesy::LocalNed<Backend>;
using Datum = formal_eskf::runtime::HeightDatum<Backend>;
using Point = formal_eskf::geodesy::GeodeticPosition;
using Transform = formal_eskf::geodesy::NedTransform<Backend>;
using Vector = Manager::vector_type;
using Statuses = formal_eskf::verification::ScalarArray<Status, 5>;

static_assert(FORMAL_ESKF_PROOF_BINARY64 && FORMAL_ESKF_PROOF_SESSION_SOLVE && ESKF_CODEGEN);
static_assert(std::is_same_v<Backend, startup_proof::Backend>);

struct Replies
{
    Vector ecef;
    Point geographic;
    Transform transform, converted;
    Statuses statuses;
};

Replies const * replies;
Manager const * owner;
State const * prior;
Frame const * working;
Frame const * at_estimate;
unsigned stage;

void visit(unsigned expected)
{
    __ESBMC_assert(stage == expected && (stage == 0 || replies->statuses[stage - 1] == Status::success),
                   "Height geometry: each stage follows only its successful predecessor");
    ++stage;
}

bool same_point(Point const & a, Point const & b)
{
    return same(a.latitude_deg, b.latitude_deg) && same(a.longitude_deg, b.longitude_deg) &&
           same(a.height_ellipsoid_m, b.height_ellipsoid_m);
}

bool same_transform(Transform const & a, Transform const & b)
{
    return same_matrix(a.rotation, b.rotation) && same_matrix(a.translation, b.translation);
}
} // namespace height_geometry_proof

namespace formal_eskf::geodesy
{
template <>
Status LocalNed<startup_proof::Backend>::ned_to_ecef(vector_type const & position, vector_type & output) const
{
    using namespace height_geometry_proof;
    visit(0);
    __ESBMC_assert(this == working && same_matrix(position, prior->p_n),
                   "Height geometry: convert the estimated position using the declared working frame");
    output = replies->ecef;
    return replies->statuses[0];
}

template <>
Status ecef_to_geodetic<startup_proof::Backend>(height_geometry_proof::Vector const & input, GeodeticPosition & output)
{
    using namespace height_geometry_proof;
    visit(1);
    __ESBMC_assert(same_matrix(input, replies->ecef), "Height geometry: inverse consumes the complete ECEF result");
    output = replies->geographic;
    return replies->statuses[1];
}

template <> Status LocalNed<startup_proof::Backend>::set_origin(GeodeticPosition const & input)
{
    using namespace height_geometry_proof;
    visit(2);
    __ESBMC_assert(this != working && same_point(input, replies->geographic),
                   "Height geometry: create a separate tangent frame at the estimated geographic point");
    at_estimate = this;
    return replies->statuses[2];
}

template <>
Status LocalNed<startup_proof::Backend>::transform_to(LocalNed const & destination,
                                                      NedTransform<startup_proof::Backend> & output) const
{
    using namespace height_geometry_proof;
    visit(3);
    __ESBMC_assert(this == working && &destination == at_estimate,
                   "Height geometry: transform from working axes to the newly prepared estimated-point frame");
    output = replies->transform;
    return replies->statuses[3];
}
} // namespace formal_eskf::geodesy

namespace formal_eskf::runtime
{
template <>
Status convert_transform<startup_proof::Backend, startup_proof::Backend>(height_geometry_proof::Transform const & input,
                                                                         GeographicPrecision const & precision,
                                                                         height_geometry_proof::Transform & output)
{
    using namespace height_geometry_proof;
    visit(4);
    __ESBMC_assert(same_transform(input, replies->transform) && &precision == &owner->m_precision,
                   "Height geometry: preserve transform direction and the owner's precision contract");
    if (replies->statuses[4] == Status::success)
    {
        output = replies->converted;
    }
    return replies->statuses[4];
}
} // namespace formal_eskf::runtime

void verify_session_height_geometry(height_geometry_proof::Manager owner, startup_proof::State state,
                                    height_geometry_proof::Frame frame, height_geometry_proof::Datum datum,
                                    double reference, height_geometry_proof::Transform output,
                                    height_geometry_proof::Replies outcomes)
{
    using namespace height_geometry_proof;
    auto const before = owner;
    auto const before_state = state;
    auto const before_output = output;
    Manager::Geometry geometry{frame, datum, reference};
    height_geometry_proof::owner = &owner;
    height_geometry_proof::prior = &state;
    height_geometry_proof::working = &frame;
    height_geometry_proof::replies = &outcomes;
    stage = 0;
    at_estimate = nullptr;
    Status expected = Status::success;
    unsigned count = 0;
    for (unsigned index = 0; index < 5; ++index)
    {
        if (expected == Status::success)
        {
            expected = outcomes.statuses[index];
            ++count;
        }
    }
    auto const actual = owner.height_frame(state, geometry, output);
    __ESBMC_assert(actual == expected && stage == count,
                   "Height geometry: exact five-stage order and first failure propagation");
    __ESBMC_assert(same_transform(output, expected == Status::success ? outcomes.converted : before_output),
                   "Height geometry: publish the complete transform only after final conversion succeeds");
    check_manager(owner, before);
    check_state(state, before_state);
}

int main() { return 0; }

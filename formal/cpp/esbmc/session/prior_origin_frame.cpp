// SPDX-License-Identifier: BSD-3-Clause
#define FORMAL_ESKF_PROOF_GEOGRAPHIC_FRAME 1
#include "support.hpp"

using namespace session_proof;
using Ned = formal_eskf::geodesy::LocalNed<Backend>;
using Position = formal_eskf::geodesy::GeodeticPosition;
using Unary = startup_proof::Math::Unary;

void check_session_prior_origin_frame(Ned & origin, Position position, Unary root, Unary sine, Unary cosine)
{
    root.calls = sine.calls = cosine.calls = 0;
    startup_proof::Math::sqrt = root;
    startup_proof::Math::sin = sine;
    startup_proof::Math::cos = cosine;
    auto const before = position;
    // The caller summary admits every returned status and every typed owner
    // value. Only the input frame is needed here; no geodetic accuracy or domain
    // predicate follows from this producer check. Execute the full actual chain.
    (void)origin.set_origin(position);
    __ESBMC_assert(same(position.latitude_deg, before.latitude_deg) &&
                       same(position.longitude_deg, before.longitude_deg) &&
                       same(position.height_ellipsoid_m, before.height_ellipsoid_m),
                   "Actual session origin producer preserves the full supplied geographic endpoint");
}

void verify_session_prior_origin_frame(Ned origin, Position position, Unary root, Unary sine, Unary cosine)
{
    check_session_prior_origin_frame(origin, position, root, sine, cosine);
}

void verify_session_geographic_model(Unary record, double a, double b, double c, double d)
{
    record.calls = 0;
    auto const first = record.first, second = record.second, third = record.third, fourth = record.fourth;
    auto const r0 = record(a), r1 = record(b), r2 = record(c), r3 = record(d);
    __ESBMC_assert(record.calls == 4 && same(r0, first) && same(r1, second) && same(r2, third) && same(r3, fourth) &&
                       same(record.argument0, a) && same(record.argument1, b) && same(record.argument2, c) &&
                       same(record.argument3, d),
                   "Geographic primitive records all four independent IEEE inputs and outputs in order");
}

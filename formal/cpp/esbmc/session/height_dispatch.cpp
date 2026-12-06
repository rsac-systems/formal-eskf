// SPDX-License-Identifier: BSD-3-Clause

#include "../height_transaction_support.hpp"

namespace height_dispatch_proof
{
using namespace height_transaction_proof;
using Prediction = Manager::prediction_type;
using Frame = formal_eskf::geodesy::LocalNed<Backend>;
using Datum = formal_eskf::runtime::HeightDatum<Backend>;
using Geometry = Manager::Geometry;
using Vector = Manager::vector_type;

static_assert(FORMAL_ESKF_PROOF_BINARY64 && FORMAL_ESKF_PROOF_SESSION_SOLVE && ESKF_CODEGEN);
static_assert(std::is_same_v<Backend, startup_proof::Backend>);
static_assert(std::is_same_v<Backend::rebind<double>, Backend>);

Manager const * owner;
State const * prior;
Geometry const * geometry;
Prediction const * supplied;
Status status;
unsigned calls, expected_kind;

bool same_prediction(Prediction const & a, Prediction const & b)
{
    return same(a.altitude, b.altitude) && same_matrix(a.H, b.H);
}

Status reply(unsigned kind, Vector const & position, Prediction & output)
{
    __ESBMC_assert(calls++ == 0 && kind == expected_kind && &position == &prior->p_n,
                   "Height dispatch: exactly the selected height producer receives the original position");
    if (status == Status::success)
    {
        output = *supplied;
    }
    return status;
}

void geographic_arguments(Frame const & frame, formal_eskf::runtime::GeographicPrecision const & precision)
{
    __ESBMC_assert(&frame == &geometry->frame && same_precision(precision, owner->m_precision),
                   "Height dispatch: geographic producer receives the declared frame and complete precision settings");
}
} // namespace height_dispatch_proof

namespace formal_eskf::runtime
{
template <>
Status predict_height<startup_proof::Backend, double>(startup_proof::Vector const & position, double origin,
                                                      height_dispatch_proof::Prediction & output)
{
    using namespace height_dispatch_proof;
    __ESBMC_assert(same(origin, owner->m_origin_altitude),
                   "Height dispatch: flat height uses the held altitude origin");
    return reply(0, position, output);
}

template <>
Status predict_height<startup_proof::Backend, startup_proof::Backend>(startup_proof::Vector const & position,
                                                                      height_dispatch_proof::Frame const & frame,
                                                                      height_dispatch_proof::Datum const & datum,
                                                                      height_dispatch_proof::Prediction & output,
                                                                      GeographicPrecision const & precision)
{
    using namespace height_dispatch_proof;
    geographic_arguments(frame, precision);
    __ESBMC_assert(&datum == &geometry->datum, "Height dispatch: MSL prediction retains the actual datum owner");
    return reply(1, position, output);
}

template <>
Status predict_relative_height<startup_proof::Backend, startup_proof::Backend>(
    startup_proof::Vector const & position, height_dispatch_proof::Frame const & frame, double reference,
    height_dispatch_proof::Prediction & output, GeographicPrecision const & precision)
{
    using namespace height_dispatch_proof;
    geographic_arguments(frame, precision);
    __ESBMC_assert(same(reference, geometry->relative_reference_ellipsoid_m),
                   "Height dispatch: relative height retains the explicit ellipsoid anchor");
    return reply(2, position, output);
}
} // namespace formal_eskf::runtime

void verify_session_height_dispatch(height_dispatch_proof::Manager owner, startup_proof::State state,
                                    height_dispatch_proof::Frame frame, height_dispatch_proof::Datum datum,
                                    double reference, bool has_geometry, height_dispatch_proof::Prediction output,
                                    height_dispatch_proof::Prediction supplied, formal_eskf::Status status)
{
    using namespace height_dispatch_proof;
    auto const before = owner;
    auto const before_state = state;
    auto const before_output = output;
    Geometry geometry{frame, datum, reference};
    height_dispatch_proof::owner = &owner;
    height_dispatch_proof::prior = &state;
    height_dispatch_proof::geometry = &geometry;
    height_dispatch_proof::supplied = &supplied;
    height_dispatch_proof::status = status;
    calls = 0;
    expected_kind = !has_geometry ? 0 : datum.initialized() ? 1 : std::isfinite(reference) ? 2 : 3;
    auto const actual = owner.height_prediction(state, has_geometry ? &geometry : nullptr, output);
    auto const expected = expected_kind == 3 ? Status::domain_error : status;
    __ESBMC_assert(actual == expected && calls == (expected_kind == 3 ? 0U : 1U),
                   "Height dispatch: flat, MSL, relative and missing-reference paths have exact precedence");
    __ESBMC_assert(same_prediction(output, expected == Status::success ? supplied : before_output),
                   "Height dispatch: publish the complete selected result only on success");
    check_manager(owner, before);
    check_state(state, before_state);
}

int main() { return 0; }

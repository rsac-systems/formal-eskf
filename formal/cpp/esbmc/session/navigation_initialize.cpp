// SPDX-License-Identifier: BSD-3-Clause

#if FORMAL_ESKF_PROOF_STARTUP_ARRAY
#include "startup_array.hpp"
#endif
#include "geographic_frame.hpp"

namespace navigation_initialize_proof
{
using namespace geographic_frame_proof;
Frame * owner;
Position const * point;
Ned built;
Status response;
unsigned calls;
bool directions_only;
} // namespace navigation_initialize_proof

namespace formal_eskf::geodesy
{
template <> Status LocalNed<session_proof::Backend>::set_origin(GeodeticPosition const & input)
{
    using namespace navigation_initialize_proof;
    __ESBMC_assert(calls++ == 0 && &input == point &&
                       this == (directions_only ? &owner->m_reference : &owner->m_working),
                   "Navigation initialization selects the intended owner and original geographic point");
    if (response == Status::success)
    {
        *this = built;
    }
    return response;
}
} // namespace formal_eskf::geodesy

void verify_navigation_initialize(geographic_frame_proof::Frame object, geographic_frame_proof::Position origin,
                                  geographic_frame_proof::Ned result, formal_eskf::Status status, bool axes)
{
    using namespace navigation_initialize_proof;
    auto expected = object;
    auto const old_origin = origin;
    owner = &object;
    point = &origin;
    built = result;
    response = status;
    calls = 0;
    directions_only = axes;
    bool const admitted = !object.m_reference.m_initialized;
    auto const actual = axes ? object.initialize_axes(origin) : object.initialize(origin);
    if (admitted && status == Status::success)
    {
        expected.m_reference = result;
        if (!axes)
        {
            expected.m_working = result;
        }
    }
    __ESBMC_assert(actual == (admitted ? status : Status::domain_error) && calls == unsigned(admitted),
                   "Navigation initialization requires unknown axes and propagates the sole producer result");
    __ESBMC_assert(same_frame(object, expected) && same_position(origin, old_origin),
                   "Navigation initialization publishes only its selected frames and preserves every other field");
}

#if !FORMAL_ESKF_TEST_NATIVE
int main() { return 0; }
#endif

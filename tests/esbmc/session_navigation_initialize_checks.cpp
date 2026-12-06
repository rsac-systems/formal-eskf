// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/navigation_initialize.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace navigation_fixture;
    for (unsigned flags = 0; flags < 16; ++flags)
    {
        auto object = frame(1.);
        object.m_working.m_initialized = flags & 1;
        object.m_reference.m_initialized = flags & 2;
        auto result = ned(-17., flags & 4);
        for (auto status : {Status::success, Status::domain_error, Status::out_of_range, Status::non_finite_result})
        {
            verify_navigation_initialize(object, {23.25, -110.5, 123.}, result, status, flags & 8);
        }
    }
}

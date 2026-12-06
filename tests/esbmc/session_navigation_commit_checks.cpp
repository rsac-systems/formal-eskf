// SPDX-License-Identifier: BSD-3-Clause
#include "../../formal/cpp/esbmc/session/navigation_commit.cpp"
#include "session_navigation_fixture.hpp"

int main()
{
    using namespace navigation_fixture;
    for (unsigned flags = 0; flags < 8; ++flags)
    {
        for (auto generation : {std::uint64_t{0}, std::uint64_t{17}, std::numeric_limits<std::uint64_t>::max()})
        {
            auto object = frame(1.);
            object.m_working.m_initialized = flags & 1;
            object.m_reference.m_initialized = flags & 2;
            object.m_prepared = flags & 4;
            object.m_generation = generation;
            auto const different = frame(-1300.);
            verify_navigation_commit(object, different.m_candidate.state, different.m_candidate.covariance);
        }
    }
}

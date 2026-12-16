// SPDX-License-Identifier: BSD-3-Clause

#include <cstdlib>
#include <new>
#include <string_view>
#include "session_fixture.hpp"

// Linux host probe. The linker redirects calls from the test object, including
// the instantiated headers. Allocations inside shared libraries are out of scope.
extern "C" void * __wrap_malloc(std::size_t) { std::_Exit(71); }

extern "C" void * __wrap_calloc(std::size_t, std::size_t) { std::_Exit(72); }

extern "C" void * __wrap_realloc(void *, std::size_t) { std::_Exit(73); }

void * operator new(std::size_t) { std::_Exit(74); }

void * operator new[](std::size_t) { std::_Exit(75); }

namespace
{
struct Sample
{
    std::uint64_t time_us{};
};

bool ring_operations()
{
    formal_eskf::runtime::RingBuffer<Sample, 8> history(4);
    if (!history.allocate(8))
    {
        return false;
    }

    for (unsigned time = 1; time <= 10; ++time)
    {
        history.push({time});
    }

    Sample sample{};
    bool const selected = history.pop_first_older_than(9, &sample);
    history.reset();
    return selected && sample.time_us == 9 && history.entries() == 0;
}
} // namespace

int main(int argc, char ** argv)
{
    // Every control must reach its own hook. A broken hook must fail the test.
    if (argc == 2)
    {
        std::string_view const name = argv[1];
        if (name == "malloc")
        {
            std::free(std::malloc(1));
        }
        if (name == "calloc")
        {
            std::free(std::calloc(1, 1));
        }
        if (name == "realloc")
        {
            std::free(std::realloc(nullptr, 1));
        }
        if (name == "new")
        {
            ::operator delete(::operator new(1));
        }
        if (name == "new[]")
        {
            ::operator delete[](::operator new[](1));
        }
        return 1;
    }

    ins_test::Fixture fixture;
    auto const & session = fixture.session;
    if (!ring_operations() || !fixture.configured || !fixture.run(8000) || !session.initialized())
    {
        return 1;
    }

    bool const exercised = session.statistics().predictions > 500 && session.gnss_state().corrections > 0 &&
                           session.magnetic_state().corrections > 0 && session.statistics().baro_updates > 0 &&
                           session.gravity().corrections > 0;
    return exercised ? 0 : 1;
}

// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cstdint>

namespace formal_eskf::testing
{
// The native fixture owns the clock and assertion report for each isolated case.
extern std::uint64_t clock_us;
void expect(bool condition, char const * description);

void configuration_boundaries();
void configuration_precedence();
void configuration_restart();
} // namespace formal_eskf::testing

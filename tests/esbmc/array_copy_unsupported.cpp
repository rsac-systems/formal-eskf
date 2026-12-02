// SPDX-License-Identifier: BSD-3-Clause

#include <array>

// Fail closed: this constructor has an observable effect and cannot be lowered
// as an ordinary element load. The native behavior is defined and different.
struct Element
{
    unsigned value{};
    Element() = default;

    Element(Element const & other) : value(other.value + 1) {}
};

void verify_nontrivial_array_copy(std::array<Element, 2> input)
{
    auto copy = input;
    (void)copy;
}

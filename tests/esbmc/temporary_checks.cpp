// SPDX-License-Identifier: BSD-3-Clause

// Tool qualification: pointer temporaries must retain the decayed source.
#include <cstddef>
#include <initializer_list>
#include <utility>

#ifdef FORMAL_ESKF_NATIVE
#include <cassert>

static void __ESBMC_assert(bool condition, char const *) { assert(condition); }

#else
extern void __ESBMC_assert(bool, char const *);
#endif

template <typename T> T const * const_pointer(T const * const & value) { return value; }

template <typename T> T * mutable_pointer(T * const & value) { return value; }

char const * literal() { return const_pointer<char>("alpha"); }

void verify_temporary_literal()
{
    auto const * value = literal();
    __ESBMC_assert(value[0] == 'a' && value[1] == 'l' && value[2] == 'p' && value[3] == 'h' && value[4] == 'a' &&
                       value[5] == '\0',
                   "Decayed literal retains static storage after the helper returns");
}

void verify_temporary_array(int first, int replacement)
{
    int data[]{first, 7, 11};
    unsigned calls = 0;
    auto * value = mutable_pointer<int>((++calls, data));
    __ESBMC_assert(value == data && calls == 1 && value[0] == first,
                   "Array decay materializes the original pointer with one evaluation");
    value[2] = replacement;
    __ESBMC_assert(data[0] == first && data[1] == 7 && data[2] == replacement,
                   "Writing through the materialized pointer preserves other array elements");

    int const fixed[]{3, 5};
    __ESBMC_assert(const_pointer<int>(fixed) == fixed && const_pointer<int>(fixed)[1] == 5,
                   "Const array decay retains the original array");
}

int identity(int value) { return value; }

using Function = int (*)(int);

Function function_pointer(Function const & value) { return value; }

void verify_temporary_function(int value)
{
    auto function = function_pointer(identity);
    __ESBMC_assert(function == &identity && function(value) == value,
                   "Function decay materializes the original callable pointer");
}

// Reproduce the production shape: return a name from a temporary pair list.
char const * selected_label(unsigned selected)
{
    unsigned index = 0;
    for (auto const & [value, name] : std::initializer_list<std::pair<double, char const *>>{
             {0., "a0"},   {1., "b1"},   {2., "c2"},   {3., "d3"},   {4., "e4"},   {5., "f5"},   {6., "g6"},
             {7., "h7"},   {8., "i8"},   {9., "j9"},   {10., "k10"}, {11., "l11"}, {12., "m12"}, {13., "n13"},
             {14., "o14"}, {15., "p15"}, {16., "q16"}, {17., "r17"}, {18., "s18"}, {19., "t19"}, {20., "u20"}})
    {
        __ESBMC_assert(value == double(index), "Pair construction retains its associated value");
        if (index++ == selected)
        {
            return name;
        }
    }
    return nullptr;
}

void verify_temporary_pairs(unsigned selected)
{
    auto const * value = selected_label(selected);
    __ESBMC_assert((value == nullptr) == (selected >= 21), "Pair selection retains the complete selection domain");
    if (value)
    {
        __ESBMC_assert(value[0] == static_cast<char>('a' + selected),
                       "Pair selection retains the selected literal after return");
        if (selected < 10)
        {
            __ESBMC_assert(value[1] == static_cast<char>('0' + selected) && value[2] == '\0',
                           "Short pair literal retains its bytes");
        }
        else
        {
            __ESBMC_assert(value[1] == static_cast<char>('0' + selected / 10) &&
                               value[2] == static_cast<char>('0' + selected % 10) && value[3] == '\0',
                           "Long pair literal retains its bytes");
        }
    }
}

unsigned scalar_reference(unsigned const & value) { return value; }

void verify_temporary_scalar(unsigned char value)
{
    __ESBMC_assert(scalar_reference(value) == unsigned(value), "Scalar conversion retains its materialized value");
}

void reject_temporary_literal() { __ESBMC_assert(literal()[0] == 'z', "negative temporary literal"); }

void reject_temporary_array()
{
    int data[]{1, 2};
    *mutable_pointer<int>(data) = 3;
    __ESBMC_assert(data[0] == 1, "negative temporary array");
}

#ifdef FORMAL_ESKF_NATIVE
int main()
{
    verify_temporary_literal();
    for (unsigned i = 0; i <= 22; ++i)
    {
        verify_temporary_array(-int(i), int(i));
        verify_temporary_function(int(i));
        verify_temporary_pairs(i);
    }
    for (unsigned i = 0; i <= 255; ++i)
    {
        verify_temporary_scalar(static_cast<unsigned char>(i));
    }
}
#endif

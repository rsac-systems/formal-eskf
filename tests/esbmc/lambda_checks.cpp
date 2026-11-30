// SPDX-License-Identifier: BSD-3-Clause

// Tool qualification: distinct template-local closures, captures and instances.
#ifdef FORMAL_ESKF_NATIVE
#include <cassert>

static void __ESBMC_assert(bool condition, char const *) { assert(condition); }
#else
extern void __ESBMC_assert(bool, char const *);
#endif

template <typename T> bool positive_value(T input)
{
    auto positive = [](T value) { return value > T{0}; };
    auto nonnegative = [&](T value) { return value == T{0} || positive(value); };
    return positive(input) && nonnegative(input);
}

template <typename T> T select_capture(T first, T second, bool select)
{
    auto left = [first](bool take) { return take ? first : T{0}; };
    auto right = [&second](bool take) { return take ? second : T{0}; };
    return select ? left(true) : right(true);
}

void verify_lambda_identity(double value, float narrow)
{
    __ESBMC_assert(positive_value(value) == (value > 0.), "distinct double lambda identity");
    __ESBMC_assert(positive_value(narrow) == (narrow > 0.F), "distinct float lambda identity");
}

void verify_lambda_capture(int first, int second, bool select)
{
    __ESBMC_assert(select_capture(first, second, select) == (select ? first : second),
                   "distinct value and reference captures");
}

void verify_lambda_instances(bool select)
{
    __ESBMC_assert(select_capture(7, 9, select) == (select ? 7 : 9), "integer closure instance");
    __ESBMC_assert(select_capture(2.5, -3.5, select) == (select ? 2.5 : -3.5), "double closure instance");
    __ESBMC_assert(select_capture(1.5F, -4.5F, select) == (select ? 1.5F : -4.5F), "float closure instance");
}

void verify_negative_lambda_identity() { __ESBMC_assert(!positive_value(1.), "negative lambda identity"); }

void verify_negative_lambda_capture() { __ESBMC_assert(select_capture(7, 9, false) == 7, "negative lambda capture"); }

void verify_negative_lambda_instances()
{
    __ESBMC_assert(select_capture(2.5, -3.5, true) == 2., "negative lambda instances");
}

#ifdef FORMAL_ESKF_NATIVE
int main()
{
    verify_lambda_identity(1., 1.F);
    verify_lambda_identity(0., 0.F);
    verify_lambda_identity(-1., -1.F);
    verify_lambda_capture(7, 9, false);
    verify_lambda_capture(7, 9, true);
    verify_lambda_instances(false);
    verify_lambda_instances(true);
}
#endif

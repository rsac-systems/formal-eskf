// SPDX-License-Identifier: BSD-3-Clause

#include "../../formal/cpp/esbmc/session/prediction_array.hpp"
#include <cstdint>
#include <type_traits>

struct Payload
{
    std::uint64_t time_us;
    double value;
};

using Storage = std::FormalEskfPredictionArray<Payload, 64>;
static_assert(!__is_constructible(Storage, Storage const &) && !__is_assignable(Storage &, Storage const &));

void verify_prediction_storage(Payload value)
{
    Storage storage;
    storage.witness = value;
    prediction_array_proof::forbidden_operations = 0;
    auto const & borrowed = storage.witness;
    __ESBMC_assert(&borrowed == &storage.witness && borrowed.time_us == value.time_us &&
                       __builtin_bit_cast(std::uint64_t, borrowed.value) ==
                           __builtin_bit_cast(std::uint64_t, value.value) &&
                       prediction_array_proof::forbidden_operations == 0,
                   "Prediction storage witness is an arbitrary unchanged typed subobject reference");
}

void verify_prediction_storage_index(Storage storage, std::size_t index) { (void)storage[index]; }

void verify_prediction_storage_const(Storage storage, std::size_t index)
{
    auto const & read_only = storage;
    (void)read_only[index];
}

void verify_prediction_storage_fill(Storage storage, Payload value) { storage.fill(value); }

#if FORMAL_ESKF_TEST_NATIVE
#include <cstdio>
#include <cstdlib>
#include <limits>

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition) { __ESBMC_assert(condition, "Infeasible prediction storage witness"); }

float nondet_float() { std::abort(); }

int main(int argc, char ** argv)
{
    Storage storage;
    if (argc == 2)
    {
        switch (argv[1][0])
        {
        case 'i':
            (void)storage[0];
            break;
        case 'c':
            (void)static_cast<Storage const &>(storage)[63];
            break;
        case 'f':
            storage.fill({});
            break;
        }
        return 1;
    }
    for (double value :
         {0., -0., 1., -2., std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    {
        for (std::uint64_t time : {std::uint64_t{0}, std::uint64_t{1}, ~std::uint64_t{0}})
        {
            verify_prediction_storage({time, value});
        }
    }
}
#endif

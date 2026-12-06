// SPDX-License-Identifier: BSD-3-Clause
// Complete replay output body; geodesy/math and ostream effects are explicit
// producer contracts. Native replay exercises the real implementations.
#include "../support.hpp"
#include <array>
#include <initializer_list>
#include <cstdint>
extern bool nondet_bool();
extern double nondet_double();

namespace replay_output_proof
{
struct ReplayFailure
{
};

using Linalg = formal_eskf::verification::FixedArrayLinalg<double>;
using Vector3 = formal_eskf::linalg::Vector<Linalg, 3>;
using Vector4 = formal_eskf::linalg::Vector<Linalg, 4>;

Vector3 vector3(double x, double y, double z) { return Vector3::from_row_major({x, y, z}); }

bool same(double a, double b)
{
    return (a == b && (a != 0. || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

struct Capability
{
    bool available{};
};

struct Capabilities
{
    Capability global_position, horizontal_velocity, vertical_velocity, vertical_position, attitude;
};

struct Geographic
{
    double latitude_deg{}, longitude_deg{}, height_ellipsoid_m{};
};

struct Body
{
    struct Quaternion
    {
        Vector4 q;

        Vector4 coefficients() const { return q; }
    } q_nb;

    bool geographic_available{};
    Geographic geographic;
    Vector3 velocity_n;
};

struct Session
{
    Capabilities availability;
    Body body;

    struct State
    {
        Vector3 b_a, b_g;
    } nominal;

    std::uint64_t expected_now;

    Capabilities capabilities(std::uint64_t now) const
    {
        __ESBMC_assert(now == expected_now, "Replay evaluates current capability at the current endpoint");
        return availability;
    }

    Body body_output() const { return body; }

    State const & state() const { return nominal; }
};

struct Geometry
{
    bool origin_ok{}, transform_ok{};
    unsigned origins{}, transforms{}, rotations{};
    Geographic expected;
    unsigned target{};
    Vector3 translation, rotated, velocity;
} geometry;

struct Rotation
{
    unsigned identity{};
};

Vector3 operator*(Rotation rotation, Vector3 const & velocity)
{
    __ESBMC_assert(rotation.identity == 73, "Plot rotation comes from the prepared frame transform");
    ++geometry.rotations;
    for (unsigned i = 0; i < 3; ++i)
    {
        __ESBMC_assert(same(velocity(i), geometry.velocity(i)), "Plot rotation consumes the prepared NED velocity");
    }
    return geometry.rotated;
}

void check_status(bool success, char const *, std::uint64_t)
{
    if (!success)
    {
        throw ReplayFailure{};
    }
}
} // namespace replay_output_proof

using namespace replay_output_proof;

namespace formal_eskf::geodesy
{
template <typename Backend> struct NedTransform
{
    Vector3 translation;
    Rotation rotation;
};

template <typename Backend> struct LocalNed
{
    bool ready{};
    unsigned identity{};
    bool prepared{};

    bool initialized() const { return ready; }

    bool set_origin(Geographic const & location)
    {
        ++geometry.origins;
        __ESBMC_assert(same(location.latitude_deg, geometry.expected.latitude_deg) &&
                           same(location.longitude_deg, geometry.expected.longitude_deg) &&
                           same(location.height_ellipsoid_m, geometry.expected.height_ellipsoid_m),
                       "Plot source basis uses the prepared geographic body position");
        prepared = geometry.origin_ok;
        return geometry.origin_ok;
    }

    bool transform_to(LocalNed const & target, NedTransform<Backend> & result) const
    {
        __ESBMC_assert(prepared, "Plot transform uses the newly prepared source frame");
        ++geometry.transforms;
        __ESBMC_assert(target.identity == geometry.target, "Plot transform targets the fixed plot origin");
        result.translation = geometry.translation;
        result.rotation.identity = 73;
        return geometry.transform_ok;
    }
};
} // namespace formal_eskf::geodesy

namespace std
{
struct formal_eskf_replay_stream
{
    std::uint64_t epochs[2]{};
    double values[16]{};
    unsigned clocks{}, numbers{}, commas{}, newlines{};

    formal_eskf_replay_stream & operator<<(std::uint64_t value)
    {
        __ESBMC_assert(clocks < 2 && numbers == 0, "Replay writes endpoint and segment before numerical state");
        epochs[clocks++] = value;
        return *this;
    }

    formal_eskf_replay_stream & operator<<(double value)
    {
        __ESBMC_assert(clocks == 2 && numbers < 16, "Replay state row has sixteen numerical fields");
        values[numbers++] = value;
        return *this;
    }

    formal_eskf_replay_stream & operator<<(char value)
    {
        __ESBMC_assert(value == ',' || value == '\n', "Replay emits only reviewed separators");
        commas += value == ',';
        newlines += value == '\n';
        return *this;
    }
};
} // namespace std

namespace
{
#define ostream formal_eskf_replay_stream
#include "replay_current.inc"
#undef ostream
} // namespace

extern "C" void verify_replay_current(Session session, Geometry effects, bool plot_ready, unsigned plot_identity,
                                      std::uint64_t now, std::uint64_t segment)
{
    geometry = effects;
    geometry.origins = geometry.transforms = geometry.rotations = 0;
    geometry.expected = session.body.geographic;
    geometry.target = plot_identity;
    geometry.velocity = session.body.velocity_n;
    session.expected_now = now;
    formal_eskf::geodesy::LocalNed<Linalg> plot{plot_ready, plot_identity};
    std::formal_eskf_replay_stream stream;
    bool failed = false;
    try
    {
        write_current(stream, session, now, segment, plot);
    }
    catch (...)
    {
        failed = true;
    }
    bool const geographic =
        plot_ready && session.availability.global_position.available && session.body.geographic_available;
    bool const transformed = geographic && geometry.origin_ok && geometry.transform_ok;
    __ESBMC_assert(failed == (geographic && !transformed) && geometry.origins == unsigned(geographic) &&
                       geometry.transforms == unsigned(geographic && geometry.origin_ok) &&
                       geometry.rotations == unsigned(transformed),
                   "Plot conversion is ordered and failures stop before publishing a state row");
    __ESBMC_assert(stream.clocks == (failed ? 0 : 2) && stream.numbers == (failed ? 0 : 16) &&
                       stream.commas == (failed ? 0 : 17) && stream.newlines == unsigned(!failed),
                   "Replay emits exactly one complete typed state row only after successful preparation");
    if (failed)
    {
        return;
    }
    __ESBMC_assert(stream.epochs[0] == now && stream.epochs[1] == segment,
                   "Replay output uses current time and original segment identity");
    for (unsigned i = 0; i < 3; ++i)
    {
        bool const p = transformed && (i != 2 || session.availability.vertical_position.available);
        bool const v = transformed && (i == 2 ? session.availability.vertical_velocity.available
                                              : session.availability.horizontal_velocity.available);
        __ESBMC_assert(p ? same(stream.values[i], geometry.translation(i)) : std::isnan(stream.values[i]),
                       "Replay publishes fixed-frame position only when available");
        __ESBMC_assert(v ? same(stream.values[3 + i], geometry.rotated(i)) : std::isnan(stream.values[3 + i]),
                       "Replay masks every unavailable velocity axis");
        __ESBMC_assert(same(stream.values[10 + i], session.nominal.b_a(i)) &&
                           same(stream.values[13 + i], session.nominal.b_g(i)),
                       "Replay retains accelerometer then gyroscope bias field order");
    }
    for (unsigned i = 0; i < 4; ++i)
    {
        __ESBMC_assert(session.availability.attitude.available ? same(stream.values[6 + i], session.body.q_nb.q(i))
                                                               : std::isnan(stream.values[6 + i]),
                       "Replay retains scalar-first attitude or explicitly marks it unavailable");
    }
}

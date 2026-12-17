// SPDX-License-Identifier: BSD-3-Clause

#include "observation_frame.hpp"

namespace receipt_proof
{
using namespace session_proof;
using Stamp = Observations::SourceStamp;
using Push = Observations::PushResult;
using Model = Session::barometric_type;

struct Disabled : Layout
{
    static constexpr bool barometer_aiding = false;
};

using DisabledSession = formal_eskf::runtime::InsSession<Backend, Disabled>;
static_assert(Layout::barometer_aiding && std::is_same_v<DisabledSession::observation_history_type, Observations> &&
              std::is_same_v<DisabledSession::barometric_type, Model>);

enum class Route
{
    gnss,
    magnetic,
    altitude,
    pressure,
    off
};

struct Conversion
{
    Status status;
    double value;
};

struct Receipt
{
    Route route;
    Session * session;
    Stamp stamp;
    std::uint64_t arrival;
    Push reply;
    unsigned conversions{}, pushes{}, reports{};
};

Receipt expected;
Observations::GnssObservation gnss;
Observations::MagneticSample magnetic;
double supplied;
Conversion conversion;

bool original(Stamp const & stamp)
{
    return stamp.time_us == expected.stamp.time_us &&
           observation_configuration_proof::same_source(stamp.source, expected.stamp.source);
}

Status convert(Model const * owner, Route route, double value, double & altitude)
{
    __ESBMC_assert(route == expected.route && expected.session && owner == &expected.session->m_barometric &&
                       expected.conversions == 0 && expected.pushes == 0 &&
                       geographic_frame_proof::same(supplied, value),
                   "Use precisely one matching conversion on the supplied value before queuing");
    ++expected.conversions;
    if (conversion.status == Status::success)
    {
        altitude = conversion.value;
    }
    return conversion.status;
}

Push push(Observations * owner, Stamp const & stamp, std::uint64_t now)
{
    __ESBMC_assert(expected.session && owner == &expected.session->m_observations && original(stamp) &&
                       now == expected.arrival && expected.pushes == 0 && expected.reports == 0,
                   "Queue the original source and sample at the receiver arrival time exactly once");
    ++expected.pushes;
    return expected.reply;
}

void finish()
{
    __ESBMC_assert(expected.pushes == 1 && expected.reports == 1, "Every enabled receipt reports even a rejection");
    expected.session = nullptr;
}
} // namespace receipt_proof

namespace formal_eskf::runtime
{
using namespace receipt_proof;

template <> Status Model::admit_altitude(double value, double & altitude) const
{
    return convert(this, Route::altitude, value, altitude);
}

template <> Status Model::from_pressure(double value, double & altitude) const
{
    return convert(this, Route::pressure, value, altitude);
}

template <> Push Observations::push_gnss(GnssSample const & sample, std::uint64_t now)
{
    GnssObservation actual{};
    actual.sample = sample;
    __ESBMC_assert(expected.route == Route::gnss && observation_configuration_proof::same_gnss(actual, gnss),
                   "Pass complete GNSS payload to GNSS history");
    return push(this, sample.stamp, now);
}

template <> Push Observations::push_magnetic(MagneticSample const & sample, std::uint64_t now)
{
    __ESBMC_assert(expected.route == Route::magnetic &&
                       geographic_frame_proof::same_matrix(sample.field_b, magnetic.field_b),
                   "Pass all three body field coefficients to magnetic history");
    return push(this, sample.stamp, now);
}

template <> Push Observations::push_barometer(BarometerSample const & sample, std::uint64_t now, Status status)
{
    auto const initial = expected.route == Route::pressure ? 0. : supplied;
    auto const altitude = conversion.status == Status::success ? conversion.value : initial;
    __ESBMC_assert(expected.conversions == 1 && status == conversion.status &&
                       geographic_frame_proof::same(sample.altitude_m, altitude),
                   "Preserve the conversion status and payload even when the sensor domain rejects input");
    return push(this, sample.stamp, now);
}

template <>
void Session::record_admission(std::size_t index, Stamp const & stamp, std::uint64_t now, Push const & result)
{
    auto const channel = expected.route == Route::gnss ? 0U : expected.route == Route::magnetic ? 1U : 2U;
    auto const & reply = expected.reply;
    __ESBMC_assert(this == expected.session && expected.pushes == 1 && !expected.reports && index == channel &&
                       original(stamp) && now == expected.arrival && result.decision == reply.decision &&
                       result.source_changed == reply.source_changed &&
                       result.source_discarded == reply.source_discarded && result.overwritten == reply.overwritten,
                   "Report the queue decision, replacement and discard facts on the correct channel");
    ++expected.reports;
}

template <> void DisabledSession::record_admission(std::size_t, Stamp const &, std::uint64_t, Push const &)
{
    __ESBMC_assert(false, "A disabled barometer cannot publish an admission");
}
} // namespace formal_eskf::runtime

using namespace receipt_proof;

void verify_session_receive_gnss(Session session, Observations::GnssSample sample, std::uint64_t now, Push reply)
{
    expected = {Route::gnss, &session, sample.stamp, now, reply};
    gnss.sample = sample;
    session.receive_gnss(sample, now);
    finish();
}

void verify_session_receive_magnetic(Session session, Observations::MagneticSample sample, std::uint64_t now,
                                     Push reply)
{
    expected = {Route::magnetic, &session, sample.stamp, now, reply};
    magnetic = sample;
    session.receive_magnetic(sample, now);
    finish();
}

void verify_session_receive_barometer(Session session, Observations::BarometerSample sample, std::uint64_t now,
                                      Push reply, Conversion response)
{
    expected = {Route::altitude, &session, sample.stamp, now, reply};
    supplied = sample.altitude_m;
    conversion = response;
    session.receive_barometer(sample, now);
    finish();
}

void verify_session_receive_pressure(Session session, Stamp stamp, double pressure, std::uint64_t now, Push reply,
                                     Conversion response)
{
    expected = {Route::pressure, &session, stamp, now, reply};
    supplied = pressure;
    conversion = response;
    session.receive_barometer_pressure(stamp, pressure, now);
    finish();
}

void verify_session_barometer_disabled(DisabledSession session, Observations::BarometerSample sample, double pressure,
                                       std::uint64_t now)
{
    expected = {Route::off, nullptr, sample.stamp, now, {}};
    session.receive_barometer(sample, now);
    session.receive_barometer_pressure(sample.stamp, pressure, now);
    __ESBMC_assert(!expected.conversions && !expected.pushes && !expected.reports,
                   "Both disabled entry points are silent");
}

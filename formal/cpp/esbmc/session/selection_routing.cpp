// SPDX-License-Identifier: BSD-3-Clause

#include "selection_contract.hpp"
#include "diagnostic_records.cpp"

namespace selection_routing_proof
{
using session_proof::Context;
using session_proof::Layout;
using session_proof::Observations;
using session_proof::same_context;
using session_proof::Session;
using Selection = Observations::Selection;

struct Results
{
    Observations::PopResult gnss, magnetic, barometer;
    Observations::GnssObservation gnss_output;
    Observations::MagneticObservation magnetic_output;
    Observations::BarometerObservation barometer_output;
    Context gnss_context, magnetic_context;
};

Session * expected_owner;
Results supplied;
Observations::GnssObservation retained_gnss;
Session::AdmissionReport admissions[3];
std::uint64_t retired;
unsigned calls, quality_calls;

void expect(unsigned index)
{
    __ESBMC_assert(calls++ == index, "Observation routing queries each source and context exactly once in order");
}

void expected_admission(unsigned source, Observations::PopResult const & result)
{
    auto & report = admissions[source];
    report.selected += result.decision == Selection::selected;
    report.superseded += result.decision == Selection::selected ? result.retired : 0;
    report.expired += result.decision == Selection::empty ? result.retired : 0;
}

void before_quality(Session const & owner)
{
    auto const & gps = supplied.gnss.decision == Selection::selected ? supplied.gnss_output : retained_gnss;
    Observations::MagneticObservation const magnetic = supplied.magnetic.decision == Selection::selected
                                                           ? supplied.magnetic_output
                                                           : Observations::MagneticObservation{};
    Observations::BarometerObservation const barometer = supplied.barometer.decision == Selection::selected
                                                             ? supplied.barometer_output
                                                             : Observations::BarometerObservation{};
    __ESBMC_assert(selection_proof::same(owner.m_gnss.input, gps) &&
                       selection_proof::same(owner.m_magnetic.input, magnetic) &&
                       selection_proof::same(owner.m_barometer, barometer),
                   "Routing retains missed GNSS for its watermark but clears missed magnetic and barometer records");
    __ESBMC_assert(same_context(owner.m_gnss.context, supplied.gnss_context) &&
                       same_context(owner.m_magnetic.context, supplied.magnetic_context),
                   "Routing forwards complete returned contexts before quality assessment");
    for (unsigned source = 0; source < 3; ++source)
    {
        __ESBMC_assert(reporting_proof::same(owner.m_admissions[source], admissions[source]),
                       "Routing reports each source selection without modifying unrelated admission fields");
    }
    __ESBMC_assert(owner.m_statistics.retired_observations == retired,
                   "Routing counts all retired observations exactly once with unsigned counter semantics");
}
} // namespace selection_routing_proof

namespace formal_eskf::runtime
{
using selection_routing_proof::before_quality;
using selection_routing_proof::calls;
using selection_routing_proof::expect;
using selection_routing_proof::expected_owner;
using selection_routing_proof::quality_calls;
using selection_routing_proof::Selection;
using selection_routing_proof::supplied;
using session_proof::Observations;
using session_proof::Session;

template <> Observations::PopResult Observations::pop_gnss(GnssObservation & output)
{
    expect(0);
    __ESBMC_assert(this == &expected_owner->m_observations && &output == &expected_owner->m_gnss.input,
                   "GNSS selection receives the actual history and retained GNSS output");
    if (supplied.gnss.decision == Selection::selected)
    {
        output = supplied.gnss_output;
    }
    return supplied.gnss;
}

template <> Observations::PopResult Observations::pop_magnetic(MagneticObservation & output)
{
    expect(1);
    __ESBMC_assert(this == &expected_owner->m_observations && &output == &expected_owner->m_magnetic.input &&
                       selection_proof::same(output, MagneticObservation{}),
                   "Magnetic selection receives the actual history and a cleared output");
    if (supplied.magnetic.decision == Selection::selected)
    {
        output = supplied.magnetic_output;
    }
    return supplied.magnetic;
}

template <> Observations::PopResult Observations::pop_barometer(BarometerObservation & output)
{
    expect(2);
    __ESBMC_assert(this == &expected_owner->m_observations && &output == &expected_owner->m_barometer &&
                       selection_proof::same(output, BarometerObservation{}),
                   "Barometer selection receives the actual history and a cleared output");
    if (supplied.barometer.decision == Selection::selected)
    {
        output = supplied.barometer_output;
    }
    return supplied.barometer;
}

template <> Observations::Context Observations::context(std::uint64_t time, std::uint64_t age) const
{
    __ESBMC_assert(this == &expected_owner->m_observations, "Context lookup uses the same observation history");
    if (calls == 3)
    {
        expect(3);
        __ESBMC_assert(time == expected_owner->m_gnss.input.time_us &&
                           age == expected_owner->m_settings.gnss.context_maximum_age_us,
                       "GNSS context uses the retained or selected GNSS epoch and GNSS-specific age limit");
        return supplied.gnss_context;
    }
    expect(4);
    auto const selected_time = expected_owner->m_magnetic.input.time_us;
    __ESBMC_assert(time == (selected_time == 0 ? expected_owner->m_time_us : selected_time) &&
                       age == expected_owner->m_settings.magnetic.context_maximum_age_us,
                   "Magnetic context uses the selected epoch or estimator fallback with its own age limit");
    return supplied.magnetic_context;
}

template <> void Session::update_gps_quality()
{
    __ESBMC_assert(this == expected_owner && calls == 5 && quality_calls++ == 0,
                   "Quality assessment follows all selection and context queries on the same session");
    before_quality(*this);
    // This is the final call in select_observations(). The claim ends at its
    // entry, without assuming rollback, numerical validity or any post-state
    // of actual GNSS quality assessment/attachment.
}
} // namespace formal_eskf::runtime

namespace selection_routing_proof
{
void check_routing(Session & owner, Results const & results)
{
    static_assert(Layout::barometer_aiding);
    expected_owner = &owner;
    supplied = results;
    retained_gnss = owner.m_gnss.input;

    calls = quality_calls = 0;
    for (unsigned source = 0; source < 3; ++source)
    {
        admissions[source] = owner.m_admissions[source];
    }
    expected_admission(0, supplied.gnss);
    expected_admission(1, supplied.magnetic);
    expected_admission(2, supplied.barometer);
    retired = owner.m_statistics.retired_observations;
    retired += supplied.gnss.retired + supplied.magnetic.retired;
    retired += supplied.barometer.retired;

    owner.select_observations();
    __ESBMC_assert(calls == 5 && quality_calls == 1, "Selection reaches its terminal quality call exactly once");
}
} // namespace selection_routing_proof

void verify_session_selection_routing(session_proof::Session owner, selection_routing_proof::Results results)
{
    selection_routing_proof::check_routing(owner, results);
}

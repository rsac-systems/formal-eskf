// SPDX-License-Identifier: BSD-3-Clause

#include "aggregate_scan.hpp"

namespace integrated_proof
{
Scan<Group> scan;
Scan<Sample> outputs;
} // namespace integrated_proof

namespace formal_eskf::runtime
{
template <> integrated_proof::Group const & integrated_proof::Ring::operator[](std::size_t index) const
{
    return integrated_proof::scan.read(this, index);
}

template <> integrated_proof::Sample const & integrated_proof::Snapshots::operator[](std::size_t index) const
{
    return integrated_proof::outputs.read(this, index);
}

template <> integrated_proof::Sample & integrated_proof::Snapshots::operator[](std::size_t index)
{
    return integrated_proof::outputs.read(this, index);
}

// No segment outcome can affect the scan that precedes the first call.
template <>
bool integrated_proof::Predictor::advance_integrated(Sample &, IntegratedImu<integrated_proof::Linalg>) const
{
    return false;
}
} // namespace formal_eskf::runtime

namespace integrated_proof
{
void check(History & history, Cursors bounds, Search request, Group const & next, std::uint64_t time)
{
    auto & ring = history.m_samples;
    populate(ring, bounds);
    auto const fusion = history.m_fusion_time_us;
    auto const latest = history.m_previous.time_us;
    bool const good = history.m_fault == Fault::none;
    auto const status = history.m_status;
    scan.start(ring, request, fusion, latest, next);
    bool const pending = scan.found();
    bool const ready = good && pending && latest - next.time_us >= history.m_configuration.minimum_lag_us;
    bool const match = ready && time == next.time_us && next.start_time_us == fusion;
    bool const completed = history.complete(time);
    scan.finish();
    __ESBMC_assert(completed == match && history.fusion_time_us() == (match ? time : fusion) &&
                       history.status() == (match ? status : Status::out_of_range) &&
                       history.fault() == (match ? Fault::none : Fault::invalid_completion),
                   "Only the matching contiguous interval advances fusion; invalid completion latches its fault");
}

template <typename T, typename R, typename Element>
void delayed(T const & owner, R & ring, Scan<Element> & reader, Search search, std::uint64_t latest,
             Element const & next, bool enabled)
{
    reader.start(ring, search, owner.m_fusion_time_us, latest, next);
    bool const visible = owner.m_fault == T::Fault::none && reader.found() &&
                         latest - next.time_us >= owner.m_configuration.minimum_lag_us;
    auto const * result = owner.delayed();
    if (enabled)
    {
        reader.finish();
    }
    else
    {
        __ESBMC_assert(reader.visits == 0, "Faulted predictor cannot read history");
    }
    __ESBMC_assert(result == (visible ? &reader.selected : nullptr),
                   "Expose exactly the earliest pending sample at or beyond minimum actual lag");
}

void order(Predictor & p, Cursors c, Search search, Interval const & interval, Sample const & next)
{
    populate(p.m_history, c);
    auto const latest = p.m_current.time_us;
    __ESBMC_assume(interval.time_us > latest);
    __ESBMC_assume(interval.start_time_us == latest);
    outputs.start(p.m_history, search, p.m_fusion_time_us, latest, next);
    bool const expired = outputs.found() && interval.time_us - next.time_us > p.m_retention.maximum_lag_us;
    // Endpoint checks precede this loop. A partial group reaches it at
    // every count and every cursor, regardless of the overwrite guard.
    bool const success = p.predict_integrated(interval, nullptr);
    outputs.finish();
    __ESBMC_assert(!success && p.fault() ==
                                   (expired ? Predictor::Fault::lag_out_of_range : Predictor::Fault::numerical_failure),
                   "Only excess lag stops this scan before the rejecting segment");
}
} // namespace integrated_proof

using namespace integrated_proof;

void verify_session_aggregate_cursor(History history, Cursors bounds, Search request, Group next, std::uint64_t time)
{
    check(history, bounds, request, next, time);
}

void verify_session_aggregate_delayed(History h, Cursors c, Search search, Group next)
{
    populate(h.m_samples, c);
    delayed(h, h.m_samples, scan, search, h.m_previous.time_us, next, true);
}

void verify_session_integrated_delayed(Predictor p, Cursors c, Search search, Sample next)
{
    populate(p.m_history, c);
    delayed(p, p.m_history, outputs, search, p.m_current.time_us, next, p.m_fault == Predictor::Fault::none);
}

void verify_session_integrated_order(Predictor p, Cursors c, Search search, Interval interval, Sample next)
{
    order(p, c, search, interval, next);
}

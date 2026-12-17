// SPDX-License-Identifier: BSD-3-Clause

#include "reset_report_support.hpp"

namespace publication_proof
{
using namespace session_proof;
using reset_report_proof::Body;
using reset_report_proof::same_body;

Session const * owner;
Body const * reply;
unsigned calls;
} // namespace publication_proof

namespace formal_eskf::runtime
{
template <> session_proof::Session::BodyOutput session_proof::Session::body_output() const
{
    using namespace publication_proof;
    __ESBMC_assert(this == owner && !calls && m_operation == Operation::output_preparation,
                   "Prepare exactly one body candidate under the output operation");
    ++calls;
    return *reply;
}
} // namespace formal_eskf::runtime

namespace publication_proof
{
void check(Session & session, Body & output, Body const & candidate)
{
    owner = &session;
    reply = &candidate;
    calls = 0;
    auto const before = output;
    auto const fault = session.m_fault;
    auto const faults = session.m_fault_count;
    auto const errors = session.m_statistics.errors;
    auto const operation = session.m_failure_operation;
    auto const status = session.m_failure_status;
    bool const success = candidate.status == Status::success;
    bool const latch = !fault && !success;
    auto const accepted = session.prepare_output(output);
    __ESBMC_assert(calls == 1 && accepted == success && session.m_operation == Operation::output_preparation,
                   "Output preparation returns only the body candidate status");
    if (success)
    {
        __ESBMC_assert(same_body(output, candidate),
                       "Publish all epochs, binding, local and global output fields on success");
    }
    else
    {
        __ESBMC_assert(same_body(output, before), "Preserve the full previous destination after candidate failure");
    }
    __ESBMC_assert(session.m_fault == (fault || !success) && session.m_fault_count == faults + latch &&
                       session.m_statistics.errors == errors + latch &&
                       session.m_failure_operation == (latch ? Operation::output_preparation : operation) &&
                       session.m_failure_status == (latch ? candidate.status : status),
                   "Latch only the first output failure, without clearing or replacing a prior fault");
    owner = nullptr;
    reply = nullptr;
}
} // namespace publication_proof

void verify_session_publication(session_proof::Session session, publication_proof::Body output,
                                publication_proof::Body candidate)
{
    publication_proof::check(session, output, candidate);
}

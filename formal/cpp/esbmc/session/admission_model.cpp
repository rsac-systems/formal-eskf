// SPDX-License-Identifier: BSD-3-Clause

// Apply the exact same independent oracles to the fieldwise caller contract.
// These are model checks; admission.cpp/admission_frame.cpp separately execute
// the production method and are mandatory dependencies of caller acceptance.
#include "admission_contract.hpp"
#include "admission.cpp"
#include "admission_frame.cpp"

void verify_session_admission_model(session_proof::Session owner, session_proof::Input input, std::uint64_t arrival)
{
    check_session_startup_admission(owner, input, arrival);
}

void verify_session_admission_frame_model(session_proof::Session owner, session_proof::Input input,
                                          std::uint64_t arrival, unsigned cell)
{
    check_session_admission_frame(owner, input, arrival, cell);
}

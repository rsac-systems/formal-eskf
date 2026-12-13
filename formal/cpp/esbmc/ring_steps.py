#!/usr/bin/env python3
"""Extract pinned ring/context-loop steps for typed, source-compositional verification.

The original class and public methods remain byte-for-byte present. Added
nonvirtual methods introduce no data. This source correspondence is reviewed;
the generator is not a C++ refinement prover. See the verification guide.
"""

import argparse
import hashlib
import json
from pathlib import Path
import sys

REPO_DIR = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_DIR / "scripts"))
from output_paths import check_outputs

# Changes to source structure, record/storage types or the complete field oracle
# require correspondence review. Do not update these solely to make a run pass.
PINS = {
    "apps/px4/module/DeploymentProfile.hpp": "c12dcc3ccf0a8426461236067c849c0a9893e99906678ce5396bceab472dc0a2",
    "include/formal_eskf/runtime/history/imu_history.hpp": "4516f6d8d890625acbcdb58ed493b8c4064286212d0159d12b84241412c7bd93",
    "include/formal_eskf/runtime/history/timing.hpp": "1a707281bab0b8dde664c1a1aed32a149c647c7620582604bb19322e0dabee6a",
    "include/formal_eskf/runtime/history/ring_buffer.hpp": "4e14776bcf6f1d4ba499c93a289a9ec6ceab1dc2b24173c7920f988bba9a0ac5",
    "include/formal_eskf/runtime/history/observation_history.hpp": "c4ced2f72cd1176fd3bc08655b3040c25ea41a8572ac61a47af077b86c8700d2",
    "include/formal_eskf/linalg/matrix.hpp": "09ad7208f3d44d6686a41eb8eabc3e4963562f3f5c2d175493db1a38c402cddc",
    "formal/cpp/esbmc/support.hpp": "067c556f362de8f5ad21e8672b8711ce00311fe85f9898c8091e8ca6dbc8962e",
    "formal/cpp/esbmc/contracts.hpp": "6c5ba84e914ccb08b98acf02b204bbb07e455b166ad754f2634e6c3c65f0180c",
    "formal/cpp/esbmc/imu_owner_support.hpp": "a1a844da838694b3c6e88232e735faec690ebaf0983567dad49209905a26da3b",
    "formal/cpp/esbmc/observation_support.hpp": "8d463aa732cde085845d068f3341ccd419db6d09c9e6785548ba1372b895f4d3",
    "formal/cpp/esbmc/observation_ring.cpp": "0fab79c33184065f7641079be50d5102d8bd5de0f246c2f933fa79c3b70ea8f0",
}


# Current selection scope: reviewed loop bodies only. Legacy consumer pins above
# remain unchanged and fail closed independently.
SELECTION_PINS = {
    "include/formal_eskf/runtime/history/ring_buffer.hpp": "a62489c35672161ec2b118b395fee9b9680bd5833e8b11a5b3804015e0c458cd",
    "include/formal_eskf/runtime/history/observation_history.hpp": "ee160aa3952fe514d2870a1edc1a31031aef5a3cb292bc25792a766600fa331f",
}


def sha256(DATA):
    return hashlib.sha256(DATA).hexdigest()


def check_sources(PIN_SET=None):
    for NAME, EXPECTED in (PINS if PIN_SET is None else PIN_SET).items():
        if sha256((REPO_DIR / NAME).read_bytes()) != EXPECTED:
            raise ValueError(f"source correspondence requires review: {NAME}")


def extract_body(SOURCE, MARKER):
    # This deliberately handles only the exact pinned source, not general C++.
    if SOURCE.count(MARKER) != 1:
        raise ValueError(f"ambiguous source marker: {MARKER}")
    START = SOURCE.index("{", SOURCE.index(MARKER))
    DEPTH = 1
    END = START + 1
    while DEPTH:
        DEPTH += (SOURCE[END] == "{") - (SOURCE[END] == "}")
        END += 1
    return SOURCE[START + 1:END - 1]


def generate(OUTPUT_DIR, PIN_SET=None):
    PIN_SET = PINS if PIN_SET is None else PIN_SET
    check_sources(PIN_SET)
    ORIGINAL = REPO_DIR / "include/formal_eskf/runtime/history/ring_buffer.hpp"
    OUTPUT = OUTPUT_DIR / "formal_eskf/runtime/history/ring_buffer.hpp"
    MANIFEST_FILE = OUTPUT_DIR / "ring-steps.json"
    check_outputs(REPO_DIR, [OUTPUT, MANIFEST_FILE], MANIFEST=MANIFEST_FILE)
    SOURCE = ORIGINAL.read_text()
    SEARCH = extract_body(SOURCE, "for (std::size_t inspected = 0; inspected < m_count; ++inspected)")
    RETIRE = extract_body(SOURCE, "for (std::size_t retired = 0; retired < removed; ++retired)")
    POP = extract_body(SOURCE, "bool RingBuffer<Sample, Capacity>::pop_first_older_than(")
    if SEARCH.count("break;") != 1 or "break;" in RETIRE or POP.count("    m_count -= removed;") != 1:
        raise ValueError("unexpected loop or return structure")
    FINISH = POP[POP.index("    m_count -= removed;"):]
    INITIALIZE = POP[POP.index("    bool selected = false;"):POP.index("    for (std::size_t inspected")]
    DECLARATIONS = """
    // Verification-only entry points; no object data or original method changes.
    struct SearchState { bool selected; std::size_t removed, index; };
    SearchState proof_initialize() const;
    bool proof_search_step(std::size_t & index, std::size_t inspected,
                           std::uint64_t const & timestamp, Sample * output,
                           std::uint64_t max_age_us, bool & selected, std::size_t & removed);
    void proof_retire_step();
    bool proof_finish(std::size_t removed, bool selected);

"""
    DEFINITIONS = """
template <typename Sample, std::size_t Capacity>
typename RingBuffer<Sample, Capacity>::SearchState RingBuffer<Sample, Capacity>::proof_initialize() const
{
""" + INITIALIZE + """
    return {selected, removed, index};
}

template <typename Sample, std::size_t Capacity>
bool RingBuffer<Sample, Capacity>::proof_search_step(
    std::size_t & index, std::size_t inspected, std::uint64_t const & timestamp,
    Sample * output, std::uint64_t max_age_us, bool & selected, std::size_t & removed)
{
""" + SEARCH.replace("break;", "return true;") + """
    return false;
}

template <typename Sample, std::size_t Capacity>
void RingBuffer<Sample, Capacity>::proof_retire_step()
{
""" + RETIRE + """
}

template <typename Sample, std::size_t Capacity>
bool RingBuffer<Sample, Capacity>::proof_finish(std::size_t removed, bool selected)
{
""" + FINISH + """
}

"""
    END_MARKER = "} /* end namespace formal_eskf::runtime */"
    if SOURCE.count("private:\n") != 1 or SOURCE.count(END_MARKER) != 1:
        raise ValueError("unexpected class or namespace structure")
    OVERLAY = SOURCE.replace("private:\n", DECLARATIONS + "private:\n")
    OVERLAY = OVERLAY.replace(END_MARKER, DEFINITIONS + END_MARKER)
    if OVERLAY.replace(DECLARATIONS, "").replace(DEFINITIONS, "") != SOURCE:
        raise ValueError("original source changed during extraction")
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(OVERLAY)
    MANIFEST = {
        "claim": "Typed source steps; requires Lean induction and reviewed source correspondence.",
        "generator_sha256": sha256(Path(__file__).read_bytes()),
        "source_sha256": PIN_SET,
        "original_pop_sha256": sha256(POP.encode()),
        "initialization_body_sha256": sha256(INITIALIZE.encode()),
        "search_body_sha256": sha256(SEARCH.encode()),
        "retirement_body_sha256": sha256(RETIRE.encode()),
        "finish_body_sha256": sha256(FINISH.encode()),
        "overlay_sha256": sha256(OUTPUT.read_bytes()),
        "transformation": "Add data-free member methods; map search break to stop=true and fallthrough to stop=false; copy retirement body and final suffix exactly.",
    }
    (OUTPUT_DIR / "ring-steps.json").write_text(json.dumps(MANIFEST, indent=2) + "\n")


def check_context_outputs(OUTPUT_DIR):
    MANIFEST_FILE = OUTPUT_DIR / "context-steps.json"
    check_outputs(REPO_DIR, [OUTPUT_DIR / "context/context_step.hpp", MANIFEST_FILE], MANIFEST=MANIFEST_FILE)


def generate_context(OUTPUT_DIR, PIN_SET=None, SELECTION=False):
    PIN_SET = PINS if PIN_SET is None else PIN_SET
    SOURCE = (REPO_DIR / "include/formal_eskf/runtime/history/observation_history.hpp").read_text()
    LOOKUP = extract_body(
        SOURCE,
        "::lookup_context(",
    )
    BODY = extract_body(LOOKUP, "for (std::size_t count = 0; count < m_context.entries(); ++count)")
    INITIALIZE = LOOKUP[:LOOKUP.index("    for (std::size_t count = 0;")]
    if BODY.count("continue;") != 1 or BODY.count("return {};") != 1 or BODY.count("return result;") != 1:
        raise ValueError("unexpected context control structure")
    STEP = BODY.replace("continue;", "return false;")
    STEP = STEP.replace("return {};", "output = {};\n            return true;")
    STEP = STEP.replace("return result;", "output = result;\n        return true;")
    TEXT = """// Verification-only source step, not an independent implementation.
#pragma once
#include "observation_support.hpp"
namespace observation_steps
{
inline std::size_t context_initialize(observation_proof::Observations const & owner)
{
    auto const & m_context = owner.m_context;
""" + INITIALIZE + """
    return index;
}

inline bool context_step(observation_proof::Observations const & owner, std::size_t & index,
                         std::uint64_t time_us, std::uint64_t maximum_age_us,
                         observation_proof::Observations::Context & output)
{
    auto const & m_context = owner.m_context;
    auto const & m_timing = owner.m_timing;
""" + STEP + "\n}\n} // namespace observation_steps\n"
    if SELECTION:
        TEXT = TEXT.replace('"observation_support.hpp"', '"selection_contract.hpp"')
        TEXT = TEXT.replace('observation_proof::Observations', 'session_proof::Observations')
    # Separate include directory: context profiles execute the original ring,
    # without accidentally importing the augmented ring-step class.
    OUTPUT = OUTPUT_DIR / "context/context_step.hpp"
    check_context_outputs(OUTPUT_DIR)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(TEXT)
    MANIFEST = {
        "claim": "Typed context source step; requires loop induction and reviewed source correspondence.",
        "generator_sha256": sha256(Path(__file__).read_bytes()),
        "source_sha256": PIN_SET,
        "lookup_body_sha256": sha256(LOOKUP.encode()),
        "initialization_body_sha256": sha256(INITIALIZE.encode()),
        "step_body_sha256": sha256(BODY.encode()),
        "extracted_sha256": sha256(TEXT.encode()),
        "transformation": "Copy the cursor initialization exactly; bind the unchanged receiver member by const reference; continue returns stop=false; original returns publish output and stop=true. No arithmetic or branch changes.",
    }
    (OUTPUT_DIR / "context-steps.json").write_text(json.dumps(MANIFEST, indent=2) + "\n")


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("output_dir", type=Path, help="Verification-only include directory.")
    PARSER.add_argument("--selection", action="store_true", help="Current session selection loop binding only.")
    ARGS = PARSER.parse_args()
    try:
        PIN_SET = SELECTION_PINS if ARGS.selection else PINS
        check_context_outputs(ARGS.output_dir)
        generate(ARGS.output_dir, PIN_SET)
        generate_context(ARGS.output_dir, PIN_SET, ARGS.selection)
    except (OSError, ValueError, IndexError) as ERROR:
        print(f"error: {ERROR}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

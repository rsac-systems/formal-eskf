#!/usr/bin/env python3
"""Extract the pinned translation axis and its original six-axis control loop.

Source contracts and correspondence are separate obligations. This generator
preserves the numerical body; it is not a C++ compiler/refinement proof.
"""

import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from output_steps import body, body_range, replace_once, sha256

REPO_DIR = Path(__file__).resolve().parents[4]
SOURCE = 'include/formal_eskf/runtime/session/ins_continuity.hpp'
SOURCE_SHA = '37d10bc10b514beb3bd6b7915d0988043a8aa1260d5fcf320caf2893cb2e0ef8'
HEADER = '''// Verification-only extracted source; production methods are unchanged.
#pragma once
#include "session/support.hpp"
namespace continuity_steps
{
using namespace session_proof;
using Owner = Session::continuity_type;
using Matrix = Owner::matrix_type;
using covariance_type = Covariance;
using formal_eskf::runtime::regularize_translation_covariance;
using formal_eskf::succeeded;
'''
SIGNATURE = '(Owner & owner, Covariance & covariance, Matrix const & basis,\n' \
            '                   std::array<bool, 6> const & unavailable'
BINDINGS = '    auto & m_state = owner.m_state;\n    auto & m_parameters = owner.m_parameters;\n'


def extract(TEXT):
    WHOLE = body(TEXT, '[[nodiscard]] Status translation(')
    MARKER = 'for (std::size_t axis = 0; axis < 6; ++axis)'
    START, END = body_range(WHOLE, MARKER)
    PREFIX = WHOLE[:WHOLE.index(MARKER)]
    STEP = WHOLE[START:END]
    CONTROL = WHOLE[WHOLE.index(MARKER):START]
    SUFFIX = WHOLE[END + 1:]
    if PREFIX + CONTROL + STEP + '}' + SUFFIX != WHOLE:
        raise ValueError('translation fragments do not cover the complete source body')
    if STEP.count('return result.status;') != 1 or STEP.count('return status;') != 1:
        raise ValueError('translation failure exits changed')
    AXIS = replace_once(STEP, 'direction(basis, i % 3)', 'Owner::direction(basis, i % 3)')
    OUTPUT = HEADER
    OUTPUT += 'inline Status axis' + SIGNATURE + ', std::size_t axis)\n{\n' + BINDINGS + AXIS
    OUTPUT += '\n    return Status::success;\n}\n\n'
    OUTPUT += 'Status axis_contract' + SIGNATURE + ', std::size_t axis);\n\n'
    OUTPUT += 'inline Status sweep' + SIGNATURE + ')\n{\n    auto & m_state = owner.m_state;\n'
    OUTPUT += PREFIX + CONTROL + '''
            auto const status = axis_contract(owner, covariance, basis, unavailable, axis);
            if (!succeeded(status))
            {
                return status;
            }
        }''' + SUFFIX + '\n}\n} // namespace continuity_steps\n'
    return OUTPUT, dict(complete=WHOLE, prefix=PREFIX, control=CONTROL, axis=STEP, suffix=SUFFIX)


def generate(OUTPUT_DIR):
    TEXT = (REPO_DIR / SOURCE).read_text()
    if sha256(TEXT.encode()) != SOURCE_SHA:
        raise ValueError('translation source correspondence requires review')
    CONTENT, FRAGMENTS = extract(TEXT)
    TARGETS = [OUTPUT_DIR / 'continuity_steps.hpp', OUTPUT_DIR / 'continuity-steps.json']
    for TARGET in TARGETS:
        if TARGET.is_symlink() or (TARGET.exists() and TARGET.stat().st_nlink != 1):
            raise ValueError('verification output must not use symlinks or hardlinks')
        if any(TARGET.resolve().is_relative_to((REPO_DIR / NAME).resolve())
               for NAME in ('include', 'src', 'integrations', 'formal', 'tests', 'scripts', 'configs')):
            raise ValueError('verification output must not replace production or proof sources')
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    TARGETS[0].write_text(CONTENT)
    TARGETS[1].write_text(json.dumps({
        'source': SOURCE, 'source_sha256': SOURCE_SHA,
        'generator_sha256': sha256(Path(__file__).read_bytes()),
        'fragments': {NAME: sha256(PART.encode()) for NAME, PART in FRAGMENTS.items()},
        'generated_sha256': sha256(CONTENT.encode()),
        'claim': 'Complete source fragments plus reviewed axis/loop composition, not automatic C++ refinement.',
        'transformation': 'Bind owner members by reference, qualify the unchanged direction helper, return success on axis fallthrough, and propagate each axis result in the original six-iteration loop.'
    }, indent=2) + '\n')


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('output_dir', type=Path)
    ARGS = PARSER.parse_args()
    try:
        generate(ARGS.output_dir)
    except (OSError, ValueError, IndexError) as ERROR:
        PARSER.error(str(ERROR))


if __name__ == '__main__':
    main()

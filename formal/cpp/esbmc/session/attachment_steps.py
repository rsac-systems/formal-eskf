#!/usr/bin/env python3
"""Extract the pinned first-origin preparation and publication source boundaries."""

import argparse
import json
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from output_steps import body, sha256

REPO_DIR = Path(__file__).resolve().parents[4]
SOURCE = 'include/formal_eskf/runtime/session/ins_session_frames.hpp'
SOURCE_SHA = '4ae2f9728e00bb4f2a898e7bcda059fa28d5cccb6d9751c349b345355d4eadb6'
HEADER = """// Verification-only extracted source; production methods are unchanged.
#pragma once
#include "session/support.hpp"
namespace attachment_steps
{
using namespace formal_eskf;
using namespace formal_eskf::runtime;
using session_proof::Session;
using geographic_frame_type = Session::geographic_frame_type;
using geographic_vector_type = Session::geographic_vector_type;
using geographic_backend_type = Session::geographic_backend_type;
using matrix3_type = Session::matrix3_type;
using value_type = Session::value_type;
using NavigationOrigin = Session::NavigationOrigin;
using projection_type = Session::projection_type;
"""
SIGNATURE = '(Session & owner, geodesy::GeodeticPosition const & origin,\n' \
            '                  Session::height_datum_type const & datum, double origin_msl,\n' \
            '                  Session::vector3_type const & anchor)'


def qualify(TEXT):
    # The pinned body contains direct members and these unqualified member calls.
    # Keep every expression and statement; qualify only its enclosing owner.
    TEXT = re.sub(r'\bm_[a-zA-Z0-9_]+\b', lambda M: 'owner.' + M[0], TEXT)
    for NAME in ('navigation_heading_valid', 'gps_good', 'gnss_position_offset',
                 'body_output', 'geographic_output', 'record_output_reset',
                 'vector3', 'clear_innovations'):
        TEXT = re.sub(r'(?<![.\w:])\b' + NAME + r'(?=\()', 'owner.' + NAME, TEXT)
    return TEXT


def extract(TEXT):
    WHOLE = body(TEXT, 'bool InsSession<Linalg, Layout>::attach_navigation()')
    MARK = '    auto const & candidate = m_navigation_frame.candidate();'
    if WHOLE.count(MARK) != 1:
        raise ValueError('attachment preparation/publication boundary changed')
    INDEX = WHOLE.index(MARK)
    PREFIX, SUFFIX = WHOLE[:INDEX], WHOLE[INDEX:]
    if PREFIX + SUFFIX != WHOLE or PREFIX.count('prepare_attachment(') != 1:
        raise ValueError('attachment fragments do not cover the complete body')
    CONTENT = HEADER + 'bool publish_contract' + SIGNATURE + ';\n\n'
    CONTENT += 'inline bool prepare(Session & owner)\n{\n' + qualify(PREFIX)
    CONTENT += '    return publish_contract(owner, origin, datum, origin_msl, anchor);\n}\n\n'
    CONTENT += 'inline bool publish' + SIGNATURE + '\n{\n'
    CONTENT += '    auto status = Status::success;\n' + qualify(SUFFIX)
    CONTENT += '\n}\n} // namespace attachment_steps\n'
    return CONTENT, dict(complete=WHOLE, prepare=PREFIX, publish=SUFFIX)


def generate(OUTPUT_DIR):
    TEXT = (REPO_DIR / SOURCE).read_text()
    if sha256(TEXT.encode()) != SOURCE_SHA:
        raise ValueError('attachment source correspondence requires review')
    CONTENT, FRAGMENTS = extract(TEXT)
    TARGETS = [OUTPUT_DIR / 'attachment_steps.hpp', OUTPUT_DIR / 'attachment-steps.json']
    for TARGET in TARGETS:
        if TARGET.is_symlink() or (TARGET.exists() and TARGET.stat().st_nlink != 1):
            raise ValueError('verification output must not use symlinks or hardlinks')
        if any(TARGET.resolve().is_relative_to((REPO_DIR / NAME).resolve())
               for NAME in ('include', 'src', 'integrations', 'formal', 'tests', 'scripts', 'configs')):
            raise ValueError('verification output must not replace sources')
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    TARGETS[0].write_text(CONTENT)
    TARGETS[1].write_text(json.dumps({
        'source': SOURCE, 'source_sha256': SOURCE_SHA,
        'generator_sha256': sha256(Path(__file__).read_bytes()),
        'fragments': {NAME: sha256(PART.encode()) for NAME, PART in FRAGMENTS.items()},
        'generated_sha256': sha256(CONTENT.encode()),
        'claim': 'Complete source fragments and reviewed composition, not automatic C++ refinement.',
        'transformation': 'Qualify enclosing members/calls. Pass unchanged live locals across the split after successful navigation preparation. Publication initializes its status to the success established at that boundary.'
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

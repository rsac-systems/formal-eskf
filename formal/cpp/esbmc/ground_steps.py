#!/usr/bin/env python3
"""Extract the complete pinned ground-effect update phases and ring loop steps.

No original method or owner data changes. The step contracts, loop induction
and reviewed correspondence are separate obligations, not a C++ refinement proof.
"""

import argparse
import hashlib
import json
from pathlib import Path
import sys

import ring_steps

REPO_DIR = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_DIR / "scripts"))
from output_paths import check_outputs

HEADER = 'include/formal_eskf/runtime/sensors/height/ground_effect.hpp'
RING = 'include/formal_eskf/runtime/history/ring_buffer.hpp'
PINS = {
    HEADER: '4dfc81663e34505971b5609d7d50182a691a3ccbf5e01546fde4dbd1d1b114fd',
    RING: 'a62489c35672161ec2b118b395fee9b9680bd5833e8b11a5b3804015e0c458cd',
}


def digest(DATA):
    return hashlib.sha256(DATA).hexdigest()


def phases(SOURCE):
    BODY = ring_steps.extract_body(SOURCE, 'bool update(std::uint64_t time_us)')
    LOOP = '        std::size_t due = 0;'
    SELECT = '        GroundEffectEvent event;'
    FINISH = '        if (selected)'
    if any(BODY.count(MARKER) != 1 for MARKER in (LOOP, SELECT, FINISH)):
        raise ValueError('ground-effect phase boundaries require review')
    CUTS = [0, BODY.index(LOOP), BODY.index(SELECT), BODY.index(FINISH), len(BODY)]
    if CUTS != sorted(CUTS):
        raise ValueError('ground-effect phases changed order')
    PARTS = [BODY[A:B] for A, B in zip(CUTS, CUTS[1:])]
    if ''.join(PARTS) != BODY:
        raise ValueError('ground-effect phases do not cover the complete method')
    if [PART.count('return ') for PART in PARTS] != [1, 0, 0, 1]:
        raise ValueError('ground-effect return structure requires review')
    return PARTS


def generate(OUTPUT):
    for NAME, EXPECTED in PINS.items():
        if digest((REPO_DIR / NAME).read_bytes()) != EXPECTED:
            raise ValueError(f'source correspondence requires review: {NAME}')
    SOURCE = (REPO_DIR / HEADER).read_text()
    INITIALIZE, LOOP, SELECT, FINISH = phases(SOURCE)
    HEAD = '        std::size_t due = 0;\n        for (; due < m_history.entries(); ++due)'
    COUNT = ring_steps.extract_body(LOOP, HEAD)
    if LOOP != HEAD + '\n        {' + COUNT + '}\n\n' or COUNT.count('break;') != 1:
        raise ValueError('ground-effect prefix loop requires review')
    if SELECT != ('        GroundEffectEvent event;\n'
                  '        bool const selected = due != 0 && m_history.pop_first_older_than(time_us, &event);\n'):
        raise ValueError('ground-effect ring call/default age requires review')
    METHODS = '''
    // Verification-only data-free phases; original update remains unchanged.
    bool proof_initialize(std::uint64_t time_us, std::size_t & output) const
    {
''' + INITIALIZE + '''
        output = eligible;
        return true;
    }
    bool proof_count_step(std::uint64_t time_us, std::size_t due, std::size_t & eligible)
    {
        do
        {''' + COUNT + '''    return true;
        } while (false);
        return false;
    }
    bool proof_select(std::uint64_t time_us, std::size_t due, GroundEffectEvent & event)
    {
''' + SELECT.removeprefix('        GroundEffectEvent event;\n') + '''
        return selected;
    }
    bool proof_finish(std::uint64_t time_us, GroundEffectEvent const & event,
                      bool selected, std::size_t eligible)
    {
''' + FINISH + '''
    }

'''
    if SOURCE.count('private:\n') != 1:
        raise ValueError('ground-effect class boundary requires review')
    OVERLAY = SOURCE.replace('private:\n', METHODS + 'private:\n')
    if OVERLAY.replace(METHODS, '') != SOURCE:
        raise ValueError('ground-effect original source was changed')
    TARGET = OUTPUT / HEADER.removeprefix('include/')
    MANIFEST_FILE = OUTPUT / "ground-steps.json"
    check_outputs(REPO_DIR, [TARGET, MANIFEST_FILE], MANIFEST=MANIFEST_FILE)
    ring_steps.generate(OUTPUT, {RING: PINS[RING]})
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    TARGET.write_text(OVERLAY)
    MANIFEST = {
        'claim': 'Typed complete source phases; requires ring/count induction and reviewed correspondence.',
        'source_sha256': PINS,
        'generator_sha256': digest(Path(__file__).read_bytes()),
        'phase_sha256': {NAME: digest(PART.encode()) for NAME, PART in
                         zip(('initialize', 'count_loop', 'select', 'finish'), phases(SOURCE))},
        'overlay_sha256': digest(OVERLAY.encode()),
        'transformation': 'Add data-free methods. Copy the prelude, counting body, guarded ring call and suffix. In one iteration a break returns false and fallthrough returns true. Expose locals as parameters/results; preserve every arithmetic expression, branch and original method.',
    }
    (OUTPUT / 'ground-steps.json').write_text(json.dumps(MANIFEST, indent=2) + '\n')


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('output_dir', type=Path)
    ARGS = PARSER.parse_args()
    try:
        generate(ARGS.output_dir)
    except (OSError, ValueError, IndexError) as ERROR:
        print(f'error: {ERROR}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

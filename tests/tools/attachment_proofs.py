#!/usr/bin/env python3
"""Source binding and native controls for first-origin transaction composition."""

import argparse
import importlib.util
from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

GENERATOR = REPO_DIR / 'formal/cpp/esbmc/session/attachment_steps.py'
SPEC = importlib.util.spec_from_file_location('attachment_steps', GENERATOR)
STEPS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(STEPS)
MUTATIONS = (
    ('prefix-rotation-direction', 1, 'axes * owner.gnss_position_offset()',
     'linalg::transpose(axes) * owner.gnss_position_offset()',
     'Attachment matrix products receive the exact rotation'),
    ('suffix-velocity-input', 2, 'candidate.transform.rotation * current.v_n',
     'candidate.transform.rotation * current.p_n',
     'Attachment matrix products receive the exact rotation'),
    ('prefix-early-report', 1, 'auto const & gps = owner.m_gnss.input.sample;',
     '++owner.m_resets.position_count;\n    auto const & gps = owner.m_gnss.input.sample;',
     'Attachment retains every live estimate'),
    ('suffix-after-report', 2, 'owner.record_output_reset(before, after, {});',
     'owner.record_output_reset(before, after, {});\n    ++owner.m_resets.odometry_count;',
     'Attachment preserves the reporting producer result'),
    ('handoff-height', 1, 'publish_contract(owner, origin, datum, origin_msl, anchor)',
     'publish_contract(owner, origin, datum, origin_msl + 1., anchor)',
     'Attachment hands off the prepared origin'),
    ('prefix-lever-arm', 1, 'geographic_matrix<geographic_backend_type>(-(axes * owner.gnss_position_offset()))',
     'geographic_matrix<geographic_backend_type>(axes * owner.gnss_position_offset())',
     'Attachment subtracts the rotated GNSS lever arm'),
    ('prefix-datum-epoch', 1, 'datum.update(gps.stamp.time_us, gps.altitude_ellipsoid_m, gps.altitude_msl_m)',
     'datum.update(owner.m_time_us, gps.altitude_ellipsoid_m, gps.altitude_msl_m)',
     'Attachment updates a copied datum from one paired raw GNSS epoch'),
    ('suffix-generation', 2, 'continuity.rebase(candidate.transform.rotation, owner.m_navigation_frame.generation());',
     'continuity.rebase(candidate.transform.rotation, owner.m_navigation_frame.generation() + 1);',
     'First attachment preserves the initial generation'),
    ('suffix-height-publication', 2, 'owner.m_height_aiding = height;', '(void)height;',
     'Attachment reports only after every prepared participant'),
    ('suffix-innovation-clear', 2, 'owner.clear_innovations(owner.m_innovations.position);', '',
     'Attachment clears only completed position/velocity diagnostics'),
    ('composition-early-publication', 3, 'auto const & candidate = owner.m_navigation_frame.candidate();',
     'auto const & candidate = owner.m_navigation_frame.candidate();\n    owner.m_state = candidate.state;',
     'Attachment retains every live estimate'),
)


def source_binding(WORK):
    ORIGINAL = (REPO_DIR / STEPS.SOURCE).read_text()
    GENERATED, FRAGMENTS = STEPS.extract(ORIGINAL)
    if FRAGMENTS['prepare'] + FRAGMENTS['publish'] != FRAGMENTS['complete']:
        raise RuntimeError('incomplete attachment source coverage')
    STEPS.generate(WORK)
    if (WORK / 'attachment_steps.hpp').read_text() != GENERATED:
        raise RuntimeError('non-reproducible attachment extraction')
    OLD_ROOT = STEPS.REPO_DIR
    try:
        SHADOW = WORK / 'changed-source'
        FILE = SHADOW / STEPS.SOURCE
        FILE.parent.mkdir(parents=True)
        FILE.write_text(ORIGINAL + '\n// source changed\n')
        STEPS.REPO_DIR = SHADOW
        try:
            STEPS.generate(WORK / 'rejected')
        except ValueError as ERROR:
            if 'correspondence requires review' not in str(ERROR):
                raise
        else:
            raise RuntimeError('changed attachment source bypassed its pin')
    finally:
        STEPS.REPO_DIR = OLD_ROOT
    MARK = '    auto const & candidate = m_navigation_frame.candidate();'
    for TEXT in (ORIGINAL.replace(MARK, ''), ORIGINAL.replace(MARK, MARK + '\n' + MARK)):
        try:
            STEPS.extract(TEXT)
        except (ValueError, IndexError):
            pass
        else:
            raise RuntimeError('changed attachment split bypassed source review')
    print('Attachment source binding: pass (complete fragments, source pin and split rejection)', flush=True)


def run(WORK, GENERATED, NAME, PART, COMPILER='g++-11', OPTIMIZATION='-O2', EXTRA=()):
    FLAGS = ['-fno-fast-math', '-ffp-contract=off',
             f'-DFORMAL_ESKF_PROOF_ATTACHMENT_PART={PART}',
             '-I', str(GENERATED), '-I', str(REPO_DIR / 'formal/cpp/esbmc'), *EXTRA]
    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'origin_attachment', FLAGS, WORK, NAME)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 45)


def partitions(WORK, GENERATED):
    COUNT = 0
    for COMPILER in ('g++-11', 'clang++-18'):
        for CHECKPOINT in range(21):
            PART = 1 if CHECKPOINT < 13 else 2
            NAME = f'{COMPILER}-checkpoint-{CHECKPOINT}'
            CODE, TEXT = run(WORK, GENERATED, NAME, PART, COMPILER,
                             EXTRA=[f'-DFORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT={CHECKPOINT}'])
            if CODE:
                raise RuntimeError(f'{NAME}: {TEXT}')
            COUNT += 1
        for FRAME in range(1, 9):
            for PART in (1, 2):
                NAME = f'{COMPILER}-frame-{FRAME}-part-{PART}'
                CODE, TEXT = run(WORK, GENERATED, NAME, PART, COMPILER, EXTRA=[
                    f'-DFORMAL_ESKF_PROOF_ORIGIN_FRAME={FRAME}', '-DFORMAL_ESKF_PROOF_ATTACHMENT_CHECKPOINT=-2'])
                if CODE:
                    raise RuntimeError(f'{NAME}: {TEXT}')
                COUNT += 1
    print(f'Attachment checkpoint/frame controls: pass ({COUNT} compiler/profile runs)', flush=True)


def matrix_product(WORK):
    FLAGS = ['-fno-fast-math', '-ffp-contract=off']
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            NAME = f'product-{COMPILER}-{OPTIMIZATION[1:]}'
            BINARY = compile_witness(COMPILER, OPTIMIZATION, 'origin_product', FLAGS, WORK, NAME)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 45)
            if CODE:
                raise RuntimeError(f'{NAME}: {TEXT}')
    HEADER = Path('include/formal_eskf/linalg/matrix.hpp')
    ORIGINAL = (REPO_DIR / HEADER).read_text()
    BEFORE = 'Linalg::template multiply<Rows, Columns, OtherColumns>(m_storage, other.m_storage, result.m_storage);'
    if ORIGINAL.count(BEFORE) != 1:
        raise RuntimeError('matrix action mutation no longer uniquely binds production')
    OVERLAY = WORK / 'product-mutation'
    TARGET = OVERLAY / HEADER
    TARGET.parent.mkdir(parents=True)
    TARGET.write_text(ORIGINAL.replace(BEFORE, BEFORE + '\n    result(0, 0) = 0;'))
    BINARY = compile_witness('g++-11', '-O2', 'origin_product', FLAGS, WORK, 'product-mutation', OVERLAY)
    CODE, TEXT = invoke([str(BINARY)], WORK / 'product-mutation.run.log', 45)
    if CODE == 0 or 'Origin matrix action preserves all ordered IEEE coefficients' not in TEXT:
        raise RuntimeError(f'matrix action mutation missed its intended assertion: {TEXT}')
    print('Origin matrix product controls: pass (4 compiler profiles, 81 fixtures each, 1 mutation)', flush=True)


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('--source-binding', action='store_true')
    PARSER.add_argument('--partitions', action='store_true')
    ARGS = PARSER.parse_args()
    with tempfile.TemporaryDirectory(prefix='formal-eskf-attachment-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        GENERATED = WORK / 'generated'
        source_binding(GENERATED)
        if ARGS.source_binding:
            return
        if ARGS.partitions:
            partitions(WORK, GENERATED)
            return
        matrix_product(WORK)
        COUNT = 0
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for PART in range(4):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-part-{PART}'
                    CODE, TEXT = run(WORK, GENERATED, NAME, PART, COMPILER, OPTIMIZATION)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
                    COUNT += 1
        print(f'Attachment original/composed/segment controls: pass ({COUNT} compiler/profile runs)', flush=True)
        ORIGINAL = (GENERATED / 'attachment_steps.hpp').read_text()
        for NAME, PART, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique extracted-source mutation: {NAME}')
            OVERLAY = WORK / NAME
            OVERLAY.mkdir()
            (OVERLAY / 'attachment_steps.hpp').write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, OVERLAY, NAME, PART)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} missed its intended assertion: {TEXT}')
        print(f'Attachment composition semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()

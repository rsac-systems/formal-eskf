#!/usr/bin/env python3
"""Source binding and native negative controls for translation proof composition."""

import argparse
import importlib.util
from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

GENERATOR = REPO_DIR / 'formal/cpp/esbmc/session/continuity_steps.py'
SPEC = importlib.util.spec_from_file_location('continuity_steps', GENERATOR)
STEPS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(STEPS)

CASES = {
    'production': ('continuity_translation', []),
    'extracted': ('continuity_translation', ['-DFORMAL_ESKF_PROOF_TRANSLATION_EXTRACTED=1']),
    'axis': ('continuity_translation', ['-DFORMAL_ESKF_PROOF_TRANSLATION_STEP=1']),
    'axis-witness': ('continuity_translation', ['-DFORMAL_ESKF_PROOF_TRANSLATION_STEP=1',
                       '-DFORMAL_ESKF_PROOF_TRANSLATION_WITNESS=1', '-DFORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1']),
    'loop': ('continuity_loop', []),
    'loop-witness': ('continuity_loop', ['-DFORMAL_ESKF_PROOF_TRANSLATION_WITNESS=1',
                                       '-DFORMAL_ESKF_PROOF_COVARIANCE_WITNESS=1']),
}
MUTATIONS = [
    ('omit-last-axis', 'loop', 'axis < 6; ++axis', 'axis < 5; ++axis',
     'Translation sweep admits once per epoch'),
    ('continue-after-failure', 'loop', 'return status;\n            }\n        }',
     'continue;\n            }\n        }', 'Translation sweep invokes each original axis once'),
    ('wrong-variance-class', 'axis', 'axis < 3 ? m_parameters.position_variance_limit',
     'axis < 2 ? m_parameters.position_variance_limit', 'Translation visits each of six original covariance directions'),
    ('drop-covariance-publication', 'axis', 'covariance = candidate;', '(void)candidate;',
     'Translation publishes covariance with complete provenance'),
    ('drop-provenance-failure', 'axis', 'return status;\n                    }',
     'return Status::success;\n                    }', 'Translation axis stops at its first guard or provenance failure'),
]


def source_binding(WORK):
    ORIGINAL = (REPO_DIR / STEPS.SOURCE).read_text()
    GENERATED, FRAGMENTS = STEPS.extract(ORIGINAL)
    if STEPS.sha256(ORIGINAL.encode()) != STEPS.SOURCE_SHA:
        raise RuntimeError('translation source changed without correspondence review')
    if FRAGMENTS['control'].count('for (std::size_t axis = 0; axis < 6; ++axis)') != 1:
        raise RuntimeError('original loop control is missing')
    STEPS.generate(WORK)
    if (WORK / 'continuity_steps.hpp').read_text() != GENERATED:
        raise RuntimeError('non-reproducible translation source extraction')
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
            raise RuntimeError('changed source bypassed the correspondence gate')
    finally:
        STEPS.REPO_DIR = OLD_ROOT
    for BEFORE, AFTER in [('axis < 6; ++axis', 'axis < 5; ++axis'),
                          ('return result.status;', 'return Status::success;')]:
        try:
            STEPS.extract(ORIGINAL.replace(BEFORE, AFTER, 1))
        except (ValueError, IndexError):
            pass
        else:
            raise RuntimeError('changed source fragments bypassed the extraction gate')
    print('Translation source binding: pass (complete fragments, source pin and changed-control rejection)', flush=True)


def run(WORK, NAME, CASE, GENERATED, COMPILER='g++-11', OPTIMIZATION='-O2'):
    KIND, DEFINES = CASES[CASE]
    FLAGS = [*DEFINES, '-fno-fast-math', '-ffp-contract=off', '-I', str(GENERATED),
             '-I', str(REPO_DIR / 'formal/cpp/esbmc')]
    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, FLAGS, WORK, NAME)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 45)


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument('--source-binding', action='store_true')
    ARGS = PARSER.parse_args()
    with tempfile.TemporaryDirectory(prefix='formal-eskf-continuity-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        GENERATED = WORK / 'generated'
        source_binding(GENERATED)
        if ARGS.source_binding:
            return
        COUNT = 0
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for CASE in CASES:
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{CASE}'
                    CODE, TEXT = run(WORK, NAME, CASE, GENERATED, COMPILER, OPTIMIZATION)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
                    COUNT += 1
        print(f'Translation composition native controls: pass ({COUNT} compiler/profile runs)', flush=True)
        ORIGINAL = (GENERATED / 'continuity_steps.hpp').read_text()
        for NAME, CASE, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique generated-source mutation: {NAME}')
            OVERLAY = WORK / NAME
            OVERLAY.mkdir()
            (OVERLAY / 'continuity_steps.hpp').write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, NAME, CASE, OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
        print(f'Translation composition semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()

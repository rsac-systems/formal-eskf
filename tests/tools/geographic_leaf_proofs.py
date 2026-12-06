#!/usr/bin/env python3
"""Native controls for geography contracts instantiated by the INS session."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

COMMON = ['-DFORMAL_ESKF_PROOF_SESSION_GEOGRAPHY=1', '-fno-fast-math', '-ffp-contract=off']


def flags(LEAF, **OPTIONS):
    return [*COMMON, f'-DFORMAL_ESKF_PROOF_GEOGRAPHY_LEAF={LEAF}',
            *(f'-DFORMAL_ESKF_PROOF_{KEY}={VALUE}' for KEY, VALUE in OPTIONS.items())]


CASES = [(f'precision-{ALIAS}-{COLUMNS}', flags(0, ALIAS=ALIAS, COLUMNS=COLUMNS))
         for ALIAS in (0, 1) for COLUMNS in (1, 3)]
CASES += [(f'observation-{ROWS}-{VELOCITY}', flags(0, ROWS=ROWS, VELOCITY=VELOCITY))
          for ROWS in (1, 2, 3) for VELOCITY in (0, 1)]
CASES += [(f'{NAME}-{REVERSE}-{ALIAS}', flags(LEAF, REVERSE=REVERSE, ALIAS=ALIAS))
          for LEAF, NAME in ((1, 'datum'), (2, 'ned'))
          for REVERSE in (0, 1) for ALIAS in (0, 1)]
CASES += [(f'transform-{ALIAS}', flags(3, ALIAS=ALIAS)) for ALIAS in (0, 1)]
CASES += [('msl', flags(3, MSL_CONTRACT=1))]

PRECISION = 'include/formal_eskf/runtime/frames/precision.hpp'
DATUM = 'include/formal_eskf/runtime/frames/height_datum.hpp'
NED = 'include/formal_eskf/geodesy/local_ned.hpp'
MUTATIONS = [
    ('precision-equality', PRECISION, flags(0),
     'std::abs(static_cast<double>(candidate) - input) > maximum_error',
     'std::abs(static_cast<double>(candidate) - input) >= maximum_error',
     'precision: finite, domain, representability and inclusive error budget'),
    ('precision-failure-write', PRECISION, flags(0),
     '    if (!std::isfinite(input) || !std::isfinite(maximum_error))',
     '    output = 7;\n    if (!std::isfinite(input) || !std::isfinite(maximum_error))',
     'precision: rejected cast preserves prior output'),
    ('datum-sign', DATUM, flags(1),
     'value_type candidate = ellipsoid_m - msl_m;',
     'value_type candidate = ellipsoid_m + msl_m;',
     'datum: first difference or ordered ten-second recurrence and finite state invariant'),
    ('datum-duplicate-time', DATUM, flags(1),
     'sample_time_us <= m_time_us', 'sample_time_us < m_time_us',
     'datum: input, strictly increasing epoch and finite-result precedence'),
    ('msl-sign', DATUM, flags(1),
     'value_type const candidate = ellipsoid_m - m_separation;',
     'value_type const candidate = ellipsoid_m + m_separation;',
     'datum: signed height conversion or complete failed output frame'),
    ('ned-offset', NED, flags(2),
     'm_C_ne * (position_e - m_origin_e)', 'm_C_ne * (position_e + m_origin_e)',
     'F-GEO-NED: ordered affine position equations or complete output rollback, including aliases'),
    ('ned-inverse-offset', NED, flags(2, REVERSE=1),
     'm_origin_e + linalg::transpose(m_C_ne) * position_n',
     'm_origin_e - linalg::transpose(m_C_ne) * position_n',
     'F-GEO-NED: ordered affine position equations or complete output rollback, including aliases'),
    ('transform-direction', NED, flags(3),
     'destination.m_C_ne * (m_origin_e - destination.m_origin_e)',
     'destination.m_C_ne * (destination.m_origin_e - m_origin_e)',
     'NED transform: target basis times source-minus-target origin'),
]


def native_controls(WORK):
    for COMPILER in ('g++-11', 'clang++-18'):
        for OPTIMIZATION in ('-O0', '-O2'):
            for LABEL, DEFINES in CASES:
                NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{LABEL}'
                BINARY = compile_witness(COMPILER, OPTIMIZATION, 'geographic_leaves', DEFINES, WORK, NAME)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 20)
                if CODE:
                    raise RuntimeError(f'geographic native control failed: {NAME}\n{TEXT}')
    print(f'Session geographic leaf native controls: pass ({4 * len(CASES)} profiles)', flush=True)


def semantic_controls(WORK):
    for NAME, HEADER, DEFINES, BEFORE, AFTER, PROPERTY in MUTATIONS:
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        if ORIGINAL.count(BEFORE) != 1:
            raise RuntimeError(f'geographic mutation does not uniquely bind: {NAME}')
        OVERLAY = WORK / NAME
        TARGET = OVERLAY / HEADER
        TARGET.parent.mkdir(parents=True)
        TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
        BINARY = compile_witness('g++-11', '-O2', 'geographic_leaves', DEFINES, WORK, NAME, OVERLAY)
        CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 20)
        if CODE == 0 or PROPERTY not in TEXT:
            raise RuntimeError(f'geographic mutation missed its assertion: {NAME}\n{TEXT}')
        print(f'Session geographic leaf control: detected {NAME}', flush=True)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-geographic-leaves-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        native_controls(WORK)
        semantic_controls(WORK)


if __name__ == '__main__':
    main()

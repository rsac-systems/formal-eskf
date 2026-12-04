#!/usr/bin/env python3
"""Native witnesses and semantic controls for current IMU-history proofs."""

import tempfile
from pathlib import Path

from session_seed_proofs import REPO_DIR, invoke

HISTORY = 'include/formal_eskf/runtime/history/'
CASES = [(NAME, 0, 0) for NAME in ('SEED', 'STORAGE', 'PUSH', 'CONFIGURATION', 'BORROWED', 'RESET', 'LIFECYCLE')]
CASES += [('PUSH', 1, SLOT) for SLOT in (0, 63)]
CASES += [('CONFIGURATION', 1, SLOT) for SLOT in (0, 63)]
CASES += [('STORAGE', 0, 63), ('BORROWED', 0, 63)]
MUTATIONS = [
    ('arrival-forward', 'imu_input.hpp', 'PUSH', 0,
     '    interval.arrival_time_us = now_us;', '    static_cast<void>(now_us);\n    interval.arrival_time_us = 0;',
     'IMU push complete interval forwarding'),
    ('source-continuation', 'imu_input.hpp', 'PUSH', 0,
     '    if (elapsed < timing.minimum_period_us || elapsed > timing.maximum_interval_us)',
     '    if (!previous.source.matches(sample.source) || elapsed < timing.minimum_period_us || elapsed > timing.maximum_interval_us)',
     'IMU push exact status and first fault'),
    ('stored-arrival', 'ring_buffer.hpp', 'STORAGE', 0,
     '    m_samples[m_write] = sample;',
     '    m_samples[m_write] = sample; m_samples[m_write].arrival_time_us = 0;',
     'typed push frame arrival_time_us'),
    ('stored-clipping-availability', 'ring_buffer.hpp', 'STORAGE', 0,
     '    m_samples[m_write] = sample;',
     '    m_samples[m_write] = sample; m_samples[m_write].sample.accelerometer_clipping_available = false;',
     'typed push frame sample.accelerometer_clipping_available'),
    ('seed-arrival-frame', 'imu_history.hpp', 'SEED', 0,
     '    m_previous = sample;\n    m_fusion_time_us = sample.time_us;',
     '    m_samples[63].arrival_time_us = 0;\n    m_previous = sample;\n    m_fusion_time_us = sample.time_us;',
     'seed preserves arrival_time_us'),
    ('reset-arrival', 'ring_buffer.hpp', 'RESET', 0,
     '    m_samples.fill(Sample{});',
     '    m_samples.fill(Sample{}); m_samples[63].arrival_time_us = 19;',
     'IMU empty interval integers'),
    ('reset-clipping-default', 'ring_buffer.hpp', 'RESET', 0,
     '    m_samples.fill(Sample{});',
     '    m_samples.fill(Sample{}); m_samples[63].sample.accelerometer_clipping_available = false;',
     'IMU empty input has zero integer fields'),
    ('reset-sample-negative-zero', 'ring_buffer.hpp', 'RESET', 0,
     '    m_samples.fill(Sample{});',
     '    m_samples.fill(Sample{}); m_samples[63].sample.delta_angle_b(0) = -0.0;',
     'IMU empty input has positive-zero coefficients'),
    ('reset-rate-negative-zero', 'ring_buffer.hpp', 'RESET', 0,
     '    m_samples.fill(Sample{});',
     '    m_samples.fill(Sample{}); m_samples[63].held_rate.angular_rate_b(2) = -0.0;',
     'IMU empty interval held-rate coefficients'),
    ('completion-arrival-frame', 'imu_history.hpp', 'LIFECYCLE', 0,
     '    m_fusion_time_us = time_us;\n    return true;',
     '    m_samples[63].arrival_time_us = 0;\n    m_fusion_time_us = time_us;\n    return true;',
     'IMU owner preserves storage arrival time'),
]


def build(COMPILER, OPTIMIZATION, BINARY64, CASE, WORK, NAME, OVERLAY=None):
    KIND, FRAME, SLOT = CASE
    BINARY = WORK / (NAME + '.bin')
    COMMAND = [COMPILER]
    if COMPILER.startswith('clang'):
        CODE, TEXT = invoke(['g++-11', '-print-file-name=libstdc++.a'], WORK / 'gcc-library.log', 10)
        if CODE:
            raise RuntimeError(TEXT)
        COMMAND += [f'--gcc-install-dir={Path(TEXT.strip()).parent}']
    COMMAND += ['-std=c++20', OPTIMIZATION, '-Wall', '-Wextra', '-Werror', '-fno-fast-math', '-ffp-contract=off',
                '-DESKF_CODEGEN=1', f'-DFORMAL_ESKF_PROOF_BINARY64={BINARY64}', f'-DIMU_{KIND}_CHECK',
                f'-DFORMAL_ESKF_PROOF_FRAME={FRAME}', f'-DFORMAL_ESKF_PROOF_SLOT={SLOT}',
                f'-DFORMAL_ESKF_PROOF_WRITE={SLOT}']
    if OVERLAY:
        COMMAND += ['-I', str(OVERLAY / 'include')]
    COMMAND += ['-I', str(REPO_DIR / 'include'), str(REPO_DIR / 'tests/esbmc/imu_history_checks.cpp'), '-o', str(BINARY)]
    CODE, TEXT = invoke(COMMAND, WORK / (NAME + '.build.log'), 90)
    if CODE:
        raise RuntimeError(f'{NAME} compile failed: {TEXT}')
    return BINARY


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-imu-history-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        # Session proofs include Matrix before this helper; access must not
        # depend on the history-only witness's private/public test seam.
        SOURCE = WORK / 'include_order.cpp'
        SOURCE.write_text('#include <cstdlib>\n'
                          '#include <formal_eskf/linalg/matrix.hpp>\n'
                          '#include "formal/cpp/esbmc/imu_owner_support.hpp"\n'
                          'void __ESBMC_assert(bool value, char const *) { if (!value) std::abort(); }\n'
                          'void __ESBMC_assume(bool value) { if (!value) std::abort(); }\n'
                          'float nondet_float() { std::abort(); }\n'
                          'int main() {\n'
                          '    formal_eskf::linalg::Matrix<imu_proof::Backend, 3, 1> vector;\n'
                          '    return imu_proof::zero_vector(vector) ? 0 : 1;\n'
                          '}\n')
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for BINARY64 in (0, 1):
                    for INDEX, CASE in enumerate(CASES):
                        NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{BINARY64}-{INDEX}'
                        BINARY = build(COMPILER, OPTIMIZATION, BINARY64, CASE, WORK, NAME)
                        CODE, TEXT = invoke([str(BINARY)], WORK / (NAME + '.run.log'), 30)
                        if CODE or 'IMU history native cases: ' not in TEXT:
                            raise RuntimeError(f'{NAME} failed: {TEXT}')
                    print(f'IMU history {COMPILER} {OPTIMIZATION} binary{32 + 32 * BINARY64}: pass', flush=True)

                    NAME = f'include-order-{COMPILER}-{OPTIMIZATION[1:]}-{BINARY64}'
                    COMMAND = [COMPILER, '-std=c++20', OPTIMIZATION, '-Wall', '-Wextra', '-Werror',
                               '-DESKF_CODEGEN=1', f'-DFORMAL_ESKF_PROOF_BINARY64={BINARY64}',
                               '-I', str(REPO_DIR / 'include'), '-I', str(REPO_DIR), str(SOURCE),
                               '-o', str(WORK / NAME)]
                    if COMPILER.startswith('clang'):
                        CODE, TEXT = invoke(['g++-11', '-print-file-name=libstdc++.a'],
                                            WORK / 'gcc-library.log', 10)
                        if CODE:
                            raise RuntimeError(TEXT)
                        COMMAND.insert(1, f'--gcc-install-dir={Path(TEXT.strip()).parent}')
                    CODE, TEXT = invoke(COMMAND, WORK / (NAME + '.build.log'), 90)
                    if CODE:
                        raise RuntimeError(f'{NAME} compile failed: {TEXT}')
                    CODE, TEXT = invoke([str(WORK / NAME)], WORK / (NAME + '.run.log'), 30)
                    if CODE:
                        raise RuntimeError(f'{NAME} failed: {TEXT}')
                    print(f'IMU history include-order {COMPILER} {OPTIMIZATION} '
                          f'binary{32 + 32 * BINARY64}: pass', flush=True)

        for NAME, HEADER, KIND, FRAME, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HISTORY / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME} no longer binds a unique source fragment')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HISTORY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = build('g++-11', '-O2', 1, (KIND, FRAME, 0), WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / (NAME + '.run.log'), 30)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} missed its named assertion: {TEXT}')
            print(f'IMU history semantic control: detected {NAME}', flush=True)


if __name__ == '__main__':
    main()

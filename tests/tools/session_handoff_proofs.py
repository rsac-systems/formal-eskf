#!/usr/bin/env python3
"""Actual selected-IMU handoff witnesses and independent source mutations."""

import tempfile
from pathlib import Path

from session_seed_proofs import REPO_DIR, compile_witness, invoke

SESSION = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
HISTORY = 'include/formal_eskf/runtime/history/imu_history.hpp'
MUTATIONS = [
    ('wrong-slot', HISTORY, '    auto const & interval = m_samples.get_oldest();',
     '    auto const & interval = m_samples.get_newest();',
     'IMU handoff forwards the exact oldest'),
    ('completed-equality', HISTORY, 'return interval.time_us > m_fusion_time_us ? &interval : nullptr;',
     'return interval.time_us >= m_fusion_time_us ? &interval : nullptr;',
     'IMU handoff forwards the exact oldest'),
    ('copied-input', SESSION, '    predict_and_fuse(*interval);',
     '    auto copy = *interval; predict_and_fuse(copy);',
     'IMU handoff forwards the exact oldest'),
    ('duplicate-prediction', SESSION, '    predict_and_fuse(*interval);',
     '    predict_and_fuse(*interval); predict_and_fuse(*interval);',
     'IMU handoff forwards the exact oldest'),
    ('ignore-fault', SESSION, '    if (m_fault || !check_timing(m_phase == Phase::idle))',
     '    if (!check_timing(m_phase == Phase::idle))',
     'IMU handoff forwards the exact oldest'),
    ('skip-ready', SESSION, '    predict_and_fuse(*interval);',
     '    (void)interval;', 'IMU handoff predicts exactly when'),
    ('early-completion', SESSION, '    predict_and_fuse(*interval);',
     '    m_imu_history.m_fusion_time_us = interval->time_us; predict_and_fuse(*interval);',
     'IMU handoff preserves complete history'),
    ('inactive-payload', SESSION, '    auto const * interval = m_imu_history.delayed();',
     '    m_imu_history.m_samples.m_samples[63].sample.delta_angle_b(1) = 0.;\n'
     '    auto const * interval = m_imu_history.delayed();',
     'IMU handoff preserves every physical interval'),
    ('arrival-time', SESSION, '    auto const * interval = m_imu_history.delayed();',
     '    m_imu_history.m_samples.m_samples[31].arrival_time_us = 0;\n'
     '    auto const * interval = m_imu_history.delayed();',
     'IMU handoff preserves every physical interval'),
    ('first-fault', SESSION, '    if (m_fault || !check_timing(m_phase == Phase::idle))',
     '    m_failure_status = Status::success;\n'
     '    if (m_fault || !check_timing(m_phase == Phase::idle))',
     'IMU handoff retains first fault'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-handoff-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                NAME = f'{COMPILER}-{OPTIMIZATION[1:]}'
                BINARY = compile_witness(COMPILER, OPTIMIZATION, 'imu_handoff', [], WORK, NAME)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                if CODE or 'IMU handoff native cases: ' not in TEXT:
                    raise RuntimeError(f'{NAME} witness failed: {TEXT}')
                print(f'{NAME}: {TEXT.strip()}', flush=True)

        for NAME, HEADER, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'{NAME} no longer binds a unique source fragment')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', 'imu_handoff', [], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} missed its intended assertion: {TEXT}')
            print(f'IMU handoff semantic control: detected {NAME}', flush=True)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Native witnesses and semantic controls for external attitude startup."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

HEADER = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
MUTATIONS = [
    ('prior-entry',
     '    if (!m_configured || !m_parameters_valid || m_fault || m_initialized || m_phase != Phase::idle ||',
     '    if (!m_parameters_valid || m_fault || m_initialized || m_phase != Phase::idle ||',
     'Attitude prior enforces entry'),
    ('prior-source',
     'm_imu_admissions != 0 || sample.source.accelerometer_id == 0 || sample.source.gyroscope_id == 0)',
     'm_imu_admissions != 0 || sample.source.accelerometer_id == 0)',
     'Attitude prior enforces entry'),
    ('prior-quaternion',
     '    if (!std::isfinite(norm_squared) || std::abs(norm_squared - 1.) > m_parameters.quaternion_squared_norm_tolerance)',
     '    if (std::isfinite(norm_squared) && false)',
     'Attitude prior enforces entry'),
    ('prior-tilt-block',
     'tilt.update(seed_state.q_nb, seed_covariance.template block<6, 6, 3, 3>())',
     'tilt.update(seed_state.q_nb, seed_covariance.template block<3, 3, 3, 3>())',
     'Attitude prior passes the complete body-error'),
    ('prior-height',
     'seed(seed_state, seed_covariance, sample, arrival_us, navigation != nullptr ? &height : nullptr)',
     'seed(seed_state, seed_covariance, sample, arrival_us, &height)',
     'Attitude-only initialization hands off'),
    ('prior-arrival',
     'seed(seed_state, seed_covariance, sample, arrival_us, navigation != nullptr ? &height : nullptr)',
     'seed(seed_state, seed_covariance, sample, arrival_us + 1, navigation != nullptr ? &height : nullptr)',
     'Attitude-only initialization hands off'),
    ('prior-seed-failure',
     '    if (!seed(seed_state, seed_covariance, sample, arrival_us, navigation != nullptr ? &height : nullptr))',
     '    if (seed(seed_state, seed_covariance, sample, arrival_us, navigation != nullptr ? &height : nullptr))',
     'Attitude prior enforces entry'),
    ('prior-tilt-publication',
     '    m_tilt_alignment = tilt;\n    m_heading_aligned = true;',
     '    m_heading_aligned = true;',
     'A successful prior publishes'),
    ('prior-heading',
     '    m_tilt_alignment = tilt;\n    m_heading_aligned = true;',
     '    m_tilt_alignment = tilt;\n    m_heading_aligned = false;',
     'A successful prior publishes'),
    ('prior-early-publication',
     '    if (!succeeded(m_startup.seed_attitude(prior.q_nb, prior.variance_n, seed_state, seed_covariance)) ||',
     '    m_initialized = true;\n    if (!succeeded(m_startup.seed_attitude(prior.q_nb, prior.variance_n, seed_state, seed_covariance)) ||',
     'Attitude prior publishes no main estimate'),
]


NORM_HEADER = 'include/formal_eskf/linalg/operations.hpp'
NORM_MUTATIONS = [
    ('prior-norm-value',
     '    return Linalg::template squared_norm<Size>(detail::MatrixAccess::storage(vector));',
     '    (void)vector;\n    return typename Linalg::value_type{0};',
     'Prior norm producer uses all four'),
    ('prior-norm-input',
     '    return Linalg::template squared_norm<Size>(detail::MatrixAccess::storage(vector));',
     '    auto result = Linalg::template squared_norm<Size>(detail::MatrixAccess::storage(vector));\n'
     '    const_cast<Vector<Linalg, Size> &>(vector)(0) = 0;\n    return result;',
     'Prior norm producer preserves every input'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-prior-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for NORM in (0, 1):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{NORM}'
                    DEFINES = [f'-DFORMAL_ESKF_TEST_PRIOR_NORM={NORM}']
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'prior', DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                    if CODE:
                        raise RuntimeError(f'native prior witness failed: {NAME}\n{TEXT}')
        print('Session prior native witnesses: pass (8 compiler/profile runs)', flush=True)

        for SOURCE, DEFINES, MUTANTS in [
                (HEADER, [], MUTATIONS),
                (NORM_HEADER, ['-DFORMAL_ESKF_TEST_PRIOR_NORM=1'], NORM_MUTATIONS)]:
            ORIGINAL = (REPO_DIR / SOURCE).read_text()
            for NAME, BEFORE, AFTER, PROPERTY in MUTANTS:
                if ORIGINAL.count(BEFORE) != 1:
                    raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
                OVERLAY = WORK / NAME
                TARGET = OVERLAY / SOURCE
                TARGET.parent.mkdir(parents=True)
                TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
                BINARY = compile_witness('g++-11', '-O2', 'prior', DEFINES, WORK, NAME, OVERLAY)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                if CODE == 0 or PROPERTY not in TEXT:
                    raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
                print(f'Session prior semantic mutation: detected {NAME}', flush=True)
        print(f'Session prior semantic controls: pass ({len(MUTATIONS) + len(NORM_MUTATIONS)} mutations)', flush=True)



if __name__ == '__main__':
    main()

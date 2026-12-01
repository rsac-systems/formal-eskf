#!/usr/bin/env python3
"""Native constructor/dependency witnesses and semantic mutation controls."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

CASES = [[f'-DFORMAL_ESKF_TEST_CONSTRUCTION={KIND}'] for KIND in (0, 1, 3)]
CASES += [['-DFORMAL_ESKF_TEST_CONSTRUCTION=2', f'-DFORMAL_ESKF_PROOF_ROWS={ROWS}',
           f'-DFORMAL_ESKF_PROOF_COLUMNS={COLUMNS}', f'-DFORMAL_ESKF_PROOF_CONSTRUCTION_SUMMARIES={MODEL}']
          for ROWS, COLUMNS in ((1, 1), (3, 1), (3, 3), (15, 15)) for MODEL in (0, 1)]
SESSION = 'include/formal_eskf/runtime/session/'
MUTATIONS = [
    ('construction-readiness', SESSION + 'ins_session.hpp', 0,
     'bool m_initialized{}, m_fault{}, m_parameters_valid{}, m_configured{};',
     'bool m_initialized{true}, m_fault{}, m_parameters_valid{}, m_configured{};',
     'unseeded epochs and the idle startup'),
    ('construction-timing', SESSION + 'ins_session.hpp', 0,
     'bool m_initialized{}, m_fault{}, m_parameters_valid{}, m_configured{};',
     'bool m_initialized{}, m_fault{}, m_parameters_valid{}, m_configured{true};',
     'unseeded epochs and the idle startup'),
    ('construction-epoch', SESSION + 'ins_session.hpp', 0,
     'std::uint64_t m_time_us{};', 'std::uint64_t m_time_us{1};',
     'unseeded epochs and the idle startup'),
    ('construction-context', 'include/formal_eskf/runtime/history/observation_history.hpp', 0,
     'm_context{ContextCapacity};', 'm_context{ContextCapacity - 1};',
     'fresh context-ring metadata'),
    ('construction-output', SESSION + 'output_predictor.hpp', 0,
     '        m_filter_interval_s = initial_interval();',
     '        m_filter_interval_s = initial_interval();\n        m_current.time_us = 1;',
     'every seed participant without an epoch'),
    ('construction-power', 'include/formal_eskf/scalar/backend/standard.hpp', 3,
     'return std::pow(base, exponent);', 'return std::pow(exponent, base);',
     'power forwarding preserves both argument pairs'),
]


# A const reference does not establish implementation non-interference.
# Distinct controls exercise identities, coefficients, inactive optional settings,
# signed zero, flags and atmosphere inputs; each must fail the same full frame.
for NAME, WRITE in (
    ('identity', '++const_cast<Parameters &>(p).session_id;'),
    ('noise', 'const_cast<Parameters &>(p).estimator.process_noise.angular_rate_variance(2) = -1.;'),
    ('optional', 'const_cast<Parameters &>(p).accumulation.effective_noise.reset();'),
    ('signed-zero', 'const_cast<Parameters &>(p).accumulation.limits.raw_angle_rad = 0.;'),
    ('flag', 'const_cast<Parameters &>(p).gnss_quality.enabled_checks.spoofed = !p.gnss_quality.enabled_checks.spoofed;'),
    ('atmosphere', 'const_cast<Parameters &>(p).barometer_sensor.minimum_altitude_m = 1.;'),
):
    BEFORE = '    auto const & e = p.estimator;'
    MUTATIONS.append((
        f'validator-input-{NAME}', SESSION + 'ins_session_configuration.hpp', 1,
        BEFORE, f'    {WRITE}\n{BEFORE}',
        'Actual static validation preserves the complete caller profile',
    ))


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-construction-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, DEFINES in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, 'construction', DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
                    if CODE:
                        raise RuntimeError(f'native construction witness failed: {NAME}\n{TEXT}')
        print(f'Construction native witnesses: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        for NAME, HEADER, KIND, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'mutation no longer uniquely binds production: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', 'construction',
                                     [f'-DFORMAL_ESKF_TEST_CONSTRUCTION={KIND}'], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
            print(f'Construction semantic mutation: detected {NAME}', flush=True)
        print(f'Construction semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Native constructor/dependency witnesses and semantic mutation controls."""

from pathlib import Path
import tempfile

from session_seed_proofs import compile_witness, invoke, REPO_DIR

CASES = [[f'-DFORMAL_ESKF_TEST_CONSTRUCTION={KIND}'] for KIND in (0, 1, 3, 4)]
CASES.append(['-DFORMAL_ESKF_TEST_CONSTRUCTION=4', '-DFORMAL_ESKF_PROOF_PARAMETER_DOMAIN_CALLER=1'])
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


DOMAIN_HEADER = SESSION + 'ins_session_configuration.hpp'
for NAME, BEFORE, AFTER in (
    ('domain-norm-bound', 'e.minimum_quaternion_norm > 1', 'e.minimum_quaternion_norm > 2'),
    ('domain-dt-equality', 'e.dt_min > smallest_step', 'e.dt_min >= smallest_step'),
    ('domain-noise-zero', '!nonnegative(noise.specific_force_variance(i))', '!positive(noise.specific_force_variance(i))'),
    ('domain-noise-negative', '!nonnegative(noise.angular_rate_variance(i))', 'false'),
    ('domain-gate-square', 'return positive(value * value);', 'return positive(value);'),
    ('domain-required-duration', 'return value > 0;', 'return value != std::numeric_limits<std::uint64_t>::max();'),
    ('domain-geographic-height', 's.origin.minimum_height_m >= s.origin.maximum_height_m', 's.origin.minimum_height_m > s.origin.maximum_height_m'),
    ('domain-overflow', 's.gnss.timing.horizontal_timeout_us > std::numeric_limits<std::uint64_t>::max() / 2', 'false'),
    ('domain-trigger-equality', 's.origin.trigger_distance_m > s.origin.maximum_distance_m', 's.origin.trigger_distance_m >= s.origin.maximum_distance_m'),
    ('domain-order', '{s.projection_radius_m, "projection_radius_m"},\n             {s.gnss.gate_sigma, "gnss.gate_sigma"}',
     '{s.gnss.gate_sigma, "gnss.gate_sigma"},\n             {s.projection_radius_m, "projection_radius_m"}'),
    ('domain-square-field', 'std::array const deviations{s.gnss.gate_sigma,',
     'std::array const deviations{s.gnss.minimum_position_noise_m,'),
    ('domain-duration-field', 'std::array const required_ages{s.gnss.context_maximum_age_us,',
     'std::array const required_ages{s.gnss.maximum_sample_age_us,'),
    ('domain-label', 'return "bias limits";', 'return "geographic precision bounds";'),
):
    PROPERTY = ('Static session validation reports the first rejected' if NAME in ('domain-label', 'domain-order')
                else 'Static session validation accepts exactly')
    MUTATIONS.append((NAME, DOMAIN_HEADER, 4, BEFORE, AFTER, PROPERTY))


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-session-construction-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, DEFINES in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    WITNESS = 'parameter_domain' if '-DFORMAL_ESKF_TEST_CONSTRUCTION=4' in DEFINES else 'construction'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, WITNESS, DEFINES, WORK, NAME)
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
            WITNESS = 'parameter_domain' if KIND == 4 else 'construction'
            BINARY = compile_witness('g++-11', '-O2', WITNESS,
                                     [f'-DFORMAL_ESKF_TEST_CONSTRUCTION={KIND}'], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'mutation did not fail its intended assertion: {NAME}\n{TEXT}')
            print(f'Construction semantic mutation: detected {NAME}', flush=True)
        print(f'Construction semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()

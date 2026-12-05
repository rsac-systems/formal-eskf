#!/usr/bin/env python3
"""Native controls for numerical guard source contracts."""

from pathlib import Path
import tempfile

from session_seed_proofs import REPO_DIR, compile_witness, invoke

HEADER = 'include/formal_eskf/runtime/fusion/covariance_guard.hpp'
CASES = {'input': ('guard_input', [])}
CASES.update({f'caller-{MODE}-{ALIAS}': ('guard_callers', [f'-DFORMAL_ESKF_PROOF_GUARD_HEADING={MODE}', f'-DFORMAL_ESKF_PROOF_GUARD_ALIAS={ALIAS}']) for MODE in range(2) for ALIAS in range(2)})
MUTATIONS = [
    ('finite-precedence', 'input', 'if (!linalg::all_finite(covariance))', 'if (false)',
     'Covariance guard admission prioritizes'),
    ('symmetry', 'input', 'if (!linalg::detail::is_symmetric_finite(covariance, typename Linalg::value_type{0}))',
     'if (false)', 'Covariance guard admission prioritizes'),
    ('diagonal', 'input', 'if (covariance(i, i) < 0)', 'if (false)',
     'Covariance guard admission prioritizes'),
    ('borrowed-input', 'input', '    return Status::success;\n}\n} // namespace detail',
     '    const_cast<linalg::Matrix<Linalg, 15, 15> &>(covariance)(14, 14) = 42;\n'
     '    return Status::success;\n}\n} // namespace detail',
     'Covariance guard admission preserves'),
    ('translation-noise', 'caller-0-0', 'auto const noise = value_type{10} * variance;',
     'auto const noise = value_type{11} * variance;',
     'Translation gain applies the mask'),
    ('translation-mask', 'caller-0-0',
     'gain(i) = unavailable[3 * block + i] ? gain(i) / innovation : value_type{0};',
     'gain(i) = !unavailable[3 * block + i] ? gain(i) / innovation : value_type{0};',
     'Translation gain applies the mask'),
    ('translation-basis', 'caller-0-0', 'auto const working = linalg::transpose(basis) * gain;',
     'auto const working = basis * gain;', 'Translation gain applies the mask'),
    ('translation-publish', 'caller-0-0', 'auto const cross = covariance * linalg::transpose(H);',
     'output = covariance; auto const cross = covariance * linalg::transpose(H);',
     'Numerical guard preserves prior and output'),
    ('translation-failed-directions', 'caller-0-1', 'result.affected = {};',
     '(void)result.affected;', 'Numerical guard preserves admission/no-op/failure precedence'),
    ('heading-gain-block', 'caller-1-0', 'K(6 + i) = R(2, i) * (variance / innovation);',
     'K(3 + i) = R(2, i) * (variance / innovation);',
     'Guard correction uses zero innovation'),
    ('heading-noise', 'caller-1-1', 'linalg::Matrix<Linalg, 1, 1>::from_row_major({noise_variance})',
     'linalg::Matrix<Linalg, 1, 1>::from_row_major({variance_limit})',
     'Guard correction uses zero innovation'),
]


def run(WORK, NAME, CASE='input', COMPILER='g++-11', OPTIMIZATION='-O2', OVERLAY=None):
    KIND, DEFINES = CASES[CASE]
    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND,
                             [*DEFINES, '-fno-fast-math', '-ffp-contract=off'], WORK, NAME, OVERLAY)
    return invoke([str(BINARY)], WORK / f'{NAME}.run.log', 30)


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-guard-proof-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for CASE in CASES:
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{CASE}'
                    CODE, TEXT = run(WORK, NAME, CASE, COMPILER, OPTIMIZATION)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print(f'Guard source controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, CASE, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique guard mutation: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            CODE, TEXT = run(WORK, NAME, CASE, OVERLAY=OVERLAY)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
        print(f'Guard semantic controls: pass ({len(MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()

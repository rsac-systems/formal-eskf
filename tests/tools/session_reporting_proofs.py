#!/usr/bin/env python3
"""Native and semantic negative controls for diagnostic source proofs."""

import tempfile
from pathlib import Path

from session_seed_proofs import REPO_DIR, compile_witness, invoke

CASES = [('diagnostic_events', [f'-DFORMAL_ESKF_PROOF_BINARY64={BINARY64}',
                                f'-DFORMAL_ESKF_PROOF_MEASUREMENT_SIZE={SIZE}'])
         for BINARY64 in (0, 1) for SIZE in (1, 2, 3)]
CASES += [('diagnostic_records', []), ('diagnostic_view', [])]

MUTATIONS = [
    ('source-totals', '        counts = totals;', '        counts = {}; (void)totals;',
     'Source replacement clears old evidence'),
    ('failed-success-clock', 'if (result == Outcome::corrected)', 'if (true)',
     'Evaluation replaces complete evidence'),
    ('check-counted-as-attempt', 'result.status, false);', 'result.status, true);',
     'A diagnostic-only check does not count'),
    ('rollback-counted-as-correction', '(committed ? Outcome::corrected : Outcome::rolled_back)',
     '(committed ? Outcome::corrected : Outcome::corrected)', 'Fusion reporting distinguishes'),
    ('failed-reset-clock', '        if (committed)', '        if (true)',
     'Reset reporting retains ordinary evaluation evidence'),
    ('invalid-evidence-retained', 'innovation = variance = test_ratio = fusion_innovation = {};',
     'variance = test_ratio = fusion_innovation = {};', 'Evaluation replaces complete evidence'),
]


SESSION = 'include/formal_eskf/runtime/session/'
RECORD_MUTATIONS = [
    ('raw-epoch', 'ins_session_diagnostics.hpp', 'diagnostic_records',
     'epoch.raw_time_us = input.sample.stamp.time_us;', 'epoch.raw_time_us = input.time_us;',
     'Evaluation epochs retain raw'),
    ('epoch-order', 'ins_session_diagnostics.hpp', 'diagnostic_records',
     'epoch.order = ++m_evaluation_order;\n    epoch.device_id', 'epoch.order = m_evaluation_order++;\n    epoch.device_id',
     'Evaluation epochs retain raw'),
    ('gravity-source', 'ins_session_diagnostics.hpp', 'diagnostic_records',
     'epoch.device_id = input.source.accelerometer_id;', 'epoch.device_id = input.source.gyroscope_id;',
     'Gravity reporting binds'),
    ('selection-expiry', 'ins_session_diagnostics.hpp', 'diagnostic_records',
     'entry.expired += result.decision == Selection::empty ? result.retired : 0;',
     'entry.expired += result.retired;', 'Selection counts only'),
    ('quality-source', 'ins_session_steps.hpp', 'diagnostic_records',
     '            m_gnss_quality_evaluated = false;', '            m_gnss_quality_evaluated = true;',
     'Source replacement invalidates only'),
    ('height-reset-commit', 'ins_session_diagnostics.hpp', 'diagnostic_records',
     'committed && succeeded(evidence.reset_status)', 'committed || succeeded(evidence.reset_status)',
     'Height reporting preserves attempted evidence'),
    ('innovation-replay', 'ins_session_steps.hpp', 'diagnostic_records',
     '    m_innovations = {};', '    /* Do not consume. */', 'Innovation drain preserves the height clear flag'),
    ('snapshot-watermark', 'ins_session_diagnostics.hpp', 'diagnostic_view',
     'view.gnss_quality_epoch = m_gnss_quality_epoch;',
     'view.gnss_quality_epoch = m_gnss_quality_epoch; view.gnss_quality_epoch.raw_time_us = m_gnss.sample_time_us;',
     'Snapshot does not retimestamp'),
    ('drain-nominal-write', 'ins_session_steps.hpp', 'diagnostic_view',
     '    m_innovations = {};', '    m_innovations = {}; m_state.b_a(0) = 42.;',
     'Session configuration preserves every nominal-state'),
    ('drain-inactive-history', 'ins_session_steps.hpp', 'diagnostic_view',
     '    m_innovations = {};', '    m_innovations = {}; m_observations.m_context.m_samples[127].time_us = 42;',
     'Session settings preserve all physical GNSS'),
    ('drain-workspace', 'ins_session_steps.hpp', 'diagnostic_view',
     '    m_innovations = {};', '    m_innovations = {}; m_output.m_staged[63].time_us = 42;',
     'Session settings preserve all physical output workspace'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-reporting-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, (KIND, DEFINES) in enumerate(CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print(f'Reporting native controls: pass ({4 * len(CASES)} compiler/profile runs)', flush=True)

        HEADER = 'include/formal_eskf/runtime/session/ins_diagnostics.hpp'
        ORIGINAL = (REPO_DIR / HEADER).read_text()
        for NAME, BEFORE, AFTER, PROPERTY in MUTATIONS:
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', 'diagnostic_events', [], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Reporting semantic control: detected {NAME}', flush=True)
        for NAME, HEADER, KIND, BEFORE, AFTER, PROPERTY in RECORD_MUTATIONS:
            ORIGINAL = (REPO_DIR / SESSION / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / SESSION / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            BINARY = compile_witness('g++-11', '-O2', KIND, [], WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 15)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Reporting semantic control: detected {NAME}', flush=True)
        print(f'Reporting semantic controls: pass ({len(MUTATIONS) + len(RECORD_MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()

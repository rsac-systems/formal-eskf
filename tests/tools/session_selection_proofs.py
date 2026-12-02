#!/usr/bin/env python3
"""Native witnesses and semantic negative controls for observation selection."""

import tempfile
from pathlib import Path

from session_seed_proofs import REPO_DIR, compile_witness, invoke
import subprocess
import sys

CASES = [('observation_selection', [f'-DFORMAL_ESKF_PROOF_OBSERVATION_SOURCE={SOURCE}'])
         for SOURCE in range(3)]
CASES += [('context_selection', []), ('selection_routing', [])]
HISTORY = 'include/formal_eskf/runtime/history/'
SESSION = 'include/formal_eskf/runtime/session/ins_session_steps.hpp'
MUTATIONS = [
    ('context-slot-frame', HISTORY + 'ring_buffer.hpp', 'context_step',
     'Sample const & operator[](std::size_t index) const { return m_samples[index]; }',
     'Sample const & operator[](std::size_t index) const { '
     'const_cast<RingBuffer *>(this)->m_oldest = (m_oldest + 1) % m_length; return m_samples[index]; }',
     'Context getter preserves every physical record'),
    ('context-slot-reference', HISTORY + 'ring_buffer.hpp', 'context_step',
     'Sample const & operator[](std::size_t index) const { return m_samples[index]; }',
     'Sample const & operator[](std::size_t index) const { return m_samples[(index + 1) % Capacity]; }',
     'Context getter returns the exact physical record'),
    ('caller-suffix-storage', HISTORY + 'observation_history.hpp', 'selection_step',
     '        result.retired = count - m_gnss.entries() - static_cast<std::size_t>(selected);',
     '        result.retired = count - m_gnss.entries() - static_cast<std::size_t>(selected);\n'
     '        m_gnss[0].sample.stamp.source.device_id = 0;',
     'Selection retains every payload field'),
    ('caller-unrelated-frame', HISTORY + 'observation_history.hpp', 'selection_step',
     '    auto result = select(m_gnss_time);',
     '    ++m_magnetic_time.generation;\n    auto result = select(m_gnss_time);',
     'Selection preserves complete configuration'),
    ('age-equality', HISTORY + 'ring_buffer.hpp', 'observation_selection',
     'timestamp - time_us < max_age_us', 'timestamp - time_us <= max_age_us',
     'Observation selection has exact'),
    ('wrong-search-direction', HISTORY + 'ring_buffer.hpp', 'observation_selection',
     '        index = previous(index);', '        index = next(index);',
     'Observation selection has exact'),
    ('retire-prefix', HISTORY + 'ring_buffer.hpp', 'observation_selection',
     '            removed = m_count - inspected;', '            removed = 1;',
     'Observation selection has exact'),
    ('retired-timestamp', HISTORY + 'ring_buffer.hpp', 'observation_selection',
     '        m_samples[m_oldest].time_us = 0;', '        /* retain retired timestamp */',
     'Selection retains every payload field'),
    ('logical-source-copy', HISTORY + 'ring_buffer.hpp', 'observation_selection',
     '                *output = m_samples[index];',
     '                *output = m_samples[index]; output->sample.stamp.source.logical_stream_id = 0;',
     'Selection copies the complete newest'),
    ('readiness', HISTORY + 'observation_history.hpp', 'observation_selection',
     '    if (m_advanced_at_us == 0)', '    if (false)',
     'Observation selection has exact'),
    ('duplicate-selection', HISTORY + 'observation_history.hpp', 'observation_selection',
     '    if (timeline.selection_time_us == m_fusion_time_us)', '    if (false)',
     'Observation selection has exact'),
    ('selection-clock', HISTORY + 'observation_history.hpp', 'observation_selection',
     '    timeline.selection_time_us = m_fusion_time_us;', '    timeline.selection_time_us = m_latest_time_us;',
     'Selection preserves complete configuration'),
    ('context-age-equality', HISTORY + 'observation_history.hpp', 'context_selection',
     'time_us - sample.time_us >= m_timing.imu.maximum_interval_us',
     'time_us - sample.time_us > m_timing.imu.maximum_interval_us',
     'Context selects the latest eligible'),
    ('context-independent-freshness', HISTORY + 'observation_history.hpp', 'context_selection',
     'result.vehicle.known && time_us - result.vehicle.time_us < maximum_age_us',
     'result.vehicle.known && time_us - result.land.time_us < maximum_age_us',
     'Context selects the latest eligible'),
    ('gnss-output-reuse', SESSION, 'selection_routing',
     '    auto const gps = m_observations.pop_gnss(m_gnss.input);',
     '    m_gnss.input = {}; auto const gps = m_observations.pop_gnss(m_gnss.input);',
     'Routing retains missed GNSS'),
    ('magnetic-output-reuse', SESSION, 'selection_routing',
     '    m_magnetic.input = {};\n    auto const magnetic', '    auto const magnetic',
     'Magnetic selection receives'),
    ('context-age-routing', SESSION, 'selection_routing',
     'm_observations.context(m_gnss.input.time_us, m_settings.gnss.context_maximum_age_us)',
     'm_observations.context(m_gnss.input.time_us, m_settings.magnetic.context_maximum_age_us)',
     'GNSS context uses'),
    ('selection-retirement-accounting', SESSION, 'selection_routing',
     '        m_statistics.retired_observations += barometer.retired;',
     '        m_statistics.retired_observations += 0;',
     'Routing counts all retired'),
]


def main():
    with tempfile.TemporaryDirectory(prefix='formal-eskf-selection-') as DIRECTORY:
        WORK = Path(DIRECTORY)
        OVERLAY = WORK / 'steps'
        subprocess.run([sys.executable, str(REPO_DIR / 'formal/cpp/esbmc/ring_steps.py'),
                        str(OVERLAY), '--selection'], check=True)
        STEP_CASES = [('selection_step', [f'-DFORMAL_ESKF_PROOF_OBSERVATION_SOURCE={SOURCE}',
                                         f'-DFORMAL_ESKF_PROOF_SELECTION_CALLER={CALLER}',
                                         *([] if CALLER else ['-I', str(OVERLAY)])])
                      for SOURCE in range(3) for CALLER in (0, 1)]
        STEP_CASES += [('context_step', ['-I', str(OVERLAY / 'context'),
                                        '-I', str(REPO_DIR / 'formal/cpp/esbmc/session')]),
                       ('context_caller', []),
                       ('context_step', ['-DFORMAL_ESKF_PROOF_CONTEXT_SLOT=1'])]
        for COMPILER in ('g++-11', 'clang++-18'):
            for OPTIMIZATION in ('-O0', '-O2'):
                for INDEX, (KIND, DEFINES) in enumerate(CASES + STEP_CASES):
                    NAME = f'{COMPILER}-{OPTIMIZATION[1:]}-{INDEX}'
                    BINARY = compile_witness(COMPILER, OPTIMIZATION, KIND, DEFINES, WORK, NAME)
                    CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 60)
                    if CODE:
                        raise RuntimeError(f'{NAME}: {TEXT}')
        print(f'Selection native controls: pass ({4 * (len(CASES) + len(STEP_CASES))} compiler/profile runs)', flush=True)

        for NAME, HEADER, KIND, BEFORE, AFTER, PROPERTY in MUTATIONS:
            ORIGINAL = (REPO_DIR / HEADER).read_text()
            if ORIGINAL.count(BEFORE) != 1:
                raise RuntimeError(f'Nonunique mutation anchor: {NAME}')
            OVERLAY = WORK / NAME
            TARGET = OVERLAY / HEADER
            TARGET.parent.mkdir(parents=True)
            TARGET.write_text(ORIGINAL.replace(BEFORE, AFTER))
            DEFINES = ['-DFORMAL_ESKF_PROOF_OBSERVATION_SOURCE=0'] if KIND == 'observation_selection' else []
            if NAME in ('context-slot-reference', 'context-slot-frame'):
                DEFINES = ['-DFORMAL_ESKF_PROOF_CONTEXT_SLOT=1']
            if KIND == 'selection_step':
                DEFINES = ['-DFORMAL_ESKF_PROOF_OBSERVATION_SOURCE=0', '-DFORMAL_ESKF_PROOF_SELECTION_CALLER=1']
            BINARY = compile_witness('g++-11', '-O2', KIND, DEFINES, WORK, NAME, OVERLAY)
            CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 60)
            if CODE == 0 or PROPERTY not in TEXT:
                raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            print(f'Selection semantic control: detected {NAME}', flush=True)
        STEP_MUTATIONS = [
            ('context-initialize', 'context/context_step.hpp', 'context_step',
             'auto index = (m_context.get_oldest_index() + m_context.entries()) % m_context.get_length();',
             'auto index = m_context.get_oldest_index();',
             'Context initialization uses the exact bounded write cursor'),
            ('initialize-cursor', 'formal_eskf/runtime/history/ring_buffer.hpp', 'selection_step',
             'std::size_t index = m_write;', 'std::size_t index = m_oldest + 1;',
             'Search initialization binds'),
            ('search-age', 'formal_eskf/runtime/history/ring_buffer.hpp', 'selection_step',
             'timestamp - time_us < max_age_us', 'timestamp - time_us <= max_age_us',
             'Search step preserves exact'),
            ('retire-payload', 'formal_eskf/runtime/history/ring_buffer.hpp', 'selection_step',
             'm_samples[m_oldest].time_us = 0;', 'm_samples[m_oldest].time_us = 1;',
             'Retirement step clears only'),
            ('finish-count', 'formal_eskf/runtime/history/ring_buffer.hpp', 'selection_step',
             'm_count -= removed;', '(void)removed; m_count -= 0;', 'Selection suffix publishes'),
            ('context-age', 'context/context_step.hpp', 'context_step',
             'time_us - sample.time_us >= m_timing.imu.maximum_interval_us',
             'time_us - sample.time_us > m_timing.imu.maximum_interval_us',
             'Context step retains future'),
        ]
        for NAME, RELATIVE, KIND, BEFORE, AFTER, PROPERTY in STEP_MUTATIONS:
            # Only the added extracted body is corrupted, not the original loop.
            # The same oracle must detect this independent binding error.
            STEP_FILE = (WORK / 'steps') / RELATIVE
            ORIGINAL = STEP_FILE.read_text()
            PREFIX, MATCH, SUFFIX = ORIGINAL.rpartition(BEFORE)
            if not MATCH:
                raise RuntimeError(f'Missing extracted-step mutation: {NAME}')
            STEP_FILE.write_text(PREFIX + AFTER + SUFFIX)
            DEFINES = ['-DFORMAL_ESKF_PROOF_OBSERVATION_SOURCE=0', '-I', str(WORK / 'steps')]
            if KIND == 'context_step':
                DEFINES = ['-I', str(WORK / 'steps/context'), '-I', str(REPO_DIR / 'formal/cpp/esbmc/session')]
            try:
                BINARY = compile_witness('g++-11', '-O2', KIND, DEFINES, WORK, NAME)
                CODE, TEXT = invoke([str(BINARY)], WORK / f'{NAME}.run.log', 60)
                if CODE == 0 or PROPERTY not in TEXT:
                    raise RuntimeError(f'{NAME} did not reach its intended assertion: {TEXT}')
            finally:
                STEP_FILE.write_text(ORIGINAL)
            print(f'Selection extracted-step control: detected {NAME}', flush=True)
        print(f'Selection semantic controls: pass ({len(MUTATIONS) + len(STEP_MUTATIONS)} mutations)', flush=True)


if __name__ == '__main__':
    main()

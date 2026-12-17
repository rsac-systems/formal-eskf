"""Offline correspondence and rejection checks for production source extractors."""

import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from source_binding import check_source_binding

ROOT = Path(__file__).resolve().parents[2]


def load_extractor(RELATIVE):
    SPEC = importlib.util.spec_from_file_location(RELATIVE.stem, ROOT / RELATIVE)
    MODULE = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(MODULE)
    return MODULE


def check_height_source_boundary():
    RELATIVE = Path('formal/cpp/esbmc/height_source.py')
    MODULE = load_extractor(RELATIVE)
    # Check extraction primitives independently of a live proof binding.
    assert MODULE.replace_once('before target after', 'target', 'replacement') == 'before replacement after'
    for TEXT in ('absent', 'target target'):
        try:
            MODULE.replace_once(TEXT, 'target', 'replacement')
        except ValueError:
            pass
        else:
            raise AssertionError('missing or ambiguous replacement accepted')
    # The current producer mode is independent of the stale historical caller pin.
    with tempfile.TemporaryDirectory(prefix='formal-eskf-height-model-') as TEMP:
        FIXTURE = Path(TEMP) / 'repo'
        for NAME in [*MODULE.MODEL_PINS, str(RELATIVE), "scripts/output_paths.py"]:
            TARGET = FIXTURE / NAME
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / NAME, TARGET)
        COMMAND = [sys.executable, str(FIXTURE / RELATIVE), '--library-only']
        OUTPUT = FIXTURE / 'output/esbmc'
        SOURCE = FIXTURE / next(iter(MODULE.MODEL_PINS))
        ORIGINAL = SOURCE.read_text()
        subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
        MANIFEST = json.loads((OUTPUT / 'manifest.json').read_text())
        assert MANIFEST['source_sha256'] == MODULE.MODEL_PINS
        assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
        GENERATED = (OUTPUT / 'HeightAiding.hpp').read_text()
        assert hashlib.sha256(GENERATED.encode()).hexdigest() == MANIFEST['generated_sha256']['HeightAiding.hpp']
        RESTORED = GENERATED
        for NAME in ('min', 'max', 'any_of'):
            RESTORED = RESTORED.replace('std::formal_eskf_proof_' + NAME, 'std::' + NAME)
        assert RESTORED == ORIGINAL
        assert 'std::numeric_limits<unsigned>::max()' in GENERATED
        SNAPSHOT = {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        SOURCE.write_text(ORIGINAL + '\n// changed source\n')
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'source changed' in RESULT.stderr
        assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        SOURCE.write_text(ORIGINAL)
        for NAME in ('include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs'):
            RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
        for NAME in ('HeightAiding.hpp', 'manifest.json'):
            TARGET = OUTPUT / NAME
            TARGET.unlink()
            TARGET.symlink_to(SOURCE)
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'symlinks' in RESULT.stderr
            assert SOURCE.read_text() == ORIGINAL
            TARGET.unlink()
            TARGET.write_bytes(SNAPSHOT[NAME])
        for CHANGED in (ORIGINAL.replace('std::min', 'std::other', 1),
                        ORIGINAL + '\nstd::max(0, 1);', ORIGINAL + '\nstd::formal_eskf_proof_any_of'):
            try:
                MODULE.library_models(CHANGED)
            except ValueError:
                pass
            else:
                raise AssertionError('changed library substitution accepted')
    if not check_source_binding(ROOT, RELATIVE, MODULE, 'source changed'):
        return
    with tempfile.TemporaryDirectory(prefix='formal-eskf-height-source-') as TEMP:
        FIXTURE = Path(TEMP) / 'repo'
        ORIGINALS = {}
        for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
            TARGET = FIXTURE / NAME
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / NAME, TARGET)
            ORIGINALS[NAME] = TARGET.read_text()
        COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
        OUTPUT = FIXTURE / 'output/esbmc'
        subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
        MANIFEST = json.loads((OUTPUT / 'manifest.json').read_text())
        assert MANIFEST['source_sha256'] == MODULE.PINS
        assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
        for NAME, HASH in MANIFEST['generated_sha256'].items():
            assert hashlib.sha256((OUTPUT / NAME).read_bytes()).hexdigest() == HASH
        HEIGHT = (OUTPUT / 'HeightAiding.hpp').read_text()
        START = HEIGHT.index('    static Sample const & selected_sample(')
        END = HEIGHT.index('    static constexpr std::size_t index(', START)
        RESTORED = (HEIGHT[:START] + HEIGHT[END:]).replace(
            'selected_sample(source, barometer, gnss)', 'source == Source::barometer ? barometer : gnss')
        assert RESTORED == ORIGINALS['include/formal_eskf/runtime/sensors/height/height_aiding.hpp']
        for NAME in MODULE.PINS:
            TARGET = FIXTURE / NAME
            TARGET.write_text(ORIGINALS[NAME] + '\n// changed source\n')
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'source changed' in RESULT.stderr and NAME in RESULT.stderr
            TARGET.write_text(ORIGINALS[NAME])
        for NAME in ('include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs'):
            RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
        assert all((FIXTURE / NAME).read_text() == TEXT for NAME, TEXT in ORIGINALS.items())


def check_module_source_boundary():
    RELATIVE = Path('formal/cpp/esbmc/module_source.py')
    MODULE = load_extractor(RELATIVE)
    # Check extraction primitives independently of a live proof binding.
    BODY = 'void Example::step()\n{\n    if (ready) { update(); }\n} '
    assert MODULE.method(BODY, 'void Example::step()') == BODY.rstrip()
    QUOTED = 'void Example::step()\n{\n    log("} escaped \\" { "); /* } */\n    // }\n    done();\n}'
    assert MODULE.method(QUOTED, 'void Example::step()') == QUOTED
    for BAD in ('void Example::step() {', 'void Example::step() { auto x = R"(})"; }'):
        try:
            MODULE.method(BAD, 'void Example::step()')
        except ValueError:
            pass
        else:
            raise AssertionError('unsupported/unterminated source accepted')
    for TEXT in ('', BODY + BODY):
        try:
            MODULE.method(TEXT, 'void Example::step()')
        except ValueError:
            pass
        else:
            raise AssertionError('missing or ambiguous method accepted')
    if not check_source_binding(ROOT, RELATIVE, MODULE, 'requires review'):
        return
    with tempfile.TemporaryDirectory(prefix='formal-eskf-module-source-') as TEMP:
        FIXTURE = Path(TEMP) / 'repo'
        ORIGINALS = {}
        for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
            TARGET = FIXTURE / NAME
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / NAME, TARGET)
            ORIGINALS[NAME] = TARGET.read_text()
        COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
        OUTPUT = FIXTURE / 'output/esbmc'
        subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
        MANIFEST = json.loads((OUTPUT / 'manifest.json').read_text())
        assert MANIFEST['source_sha256'] == MODULE.PINS
        assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
        assert MANIFEST['scope'] == 'review-only; caller proof bindings pending'
        PLAN = subprocess.run([str(ROOT / 'scripts/verify_esbmc.sh'), 'module-flow', '--list'],
                              check=True, capture_output=True, text=True).stdout
        ENTRIES = {LINE.split('\t')[3] for LINE in PLAN.splitlines() if LINE.startswith('PLAN\t')}
        assert len(ENTRIES) == 22 and ENTRIES == set(MANIFEST['bindings']) == set(MODULE.BINDINGS)
        for BINDING in MANIFEST['bindings'].values():
            assert BINDING['status'] == 'pending' and BINDING['work_items']
            assert all(f'{GROUP}.inc' in MANIFEST['generated_sha256'] for GROUP in BINDING['groups'])
        for NAME, HASH in MANIFEST['generated_sha256'].items():
            assert hashlib.sha256((OUTPUT / NAME).read_bytes()).hexdigest() == HASH
        for GROUP, (FILE, SIGNATURES) in MODULE.GROUPS.items():
            SOURCE = ORIGINALS[FILE]
            TEXT = (OUTPUT / f'{GROUP}.inc').read_text()
            assert 'Flow::' not in TEXT
            assert len(MANIFEST['groups'][GROUP]['methods']) == len(SIGNATURES)
            assert MANIFEST['groups'][GROUP]['file'] == FILE
            # Check copied spans against original line locations, without using the
            # extractor to construct the expected result.
            COPIES = []
            for METHOD in MANIFEST['groups'][GROUP]['methods']:
                COPY = '\n'.join(SOURCE.splitlines()[METHOD['line'] - 1:METHOD['end_line']])
                assert hashlib.sha256(COPY.encode()).hexdigest() == METHOD['sha256']
                assert METHOD['signature'] in COPY and COPY.endswith('}')
                if GROUP.startswith('session_'):
                    assert COPY.startswith('template <typename Linalg, typename Layout>')
                COPIES.append(COPY)
            assert TEXT == '// Review-only source extraction; do not edit.\n' + '\n\n'.join(COPIES) + '\n'
        assert len(MANIFEST['groups']['px4_messages']['methods']) == 7
        # Whole methods retain later serialization and reset/failure behavior;
        # the old first-three-lines/message-prefix projection is not reused.
        assert 'm_attitude_pub.publish(attitude)' in (OUTPUT / 'px4_messages.inc').read_text()
        assert 'NavigationReset::vertical_velocity' in (OUTPUT / 'session_velocity.inc').read_text()
        REPLAY = (OUTPUT / 'replay_session.inc').read_text()
        assert 'while (gps_index < gnss.size()' in REPLAY
        assert 'while (magnetic_index < magnetic.size()' in REPLAY
        assert 'session->complete_fusion(model)' in REPLAY
        assert 'write_current(states, *session' in REPLAY
        assert 'throw std::runtime_error' in REPLAY and 'ReplayFailure' not in REPLAY
        assert 'Final availability:' in REPLAY
        assert 'session->process_imu(sample, now, context)' in REPLAY
        SNAPSHOT = {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        for NAME in MODULE.PINS:
            TARGET = FIXTURE / NAME
            TARGET.write_text(ORIGINALS[NAME] + '\n// stale correspondence\n')
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
            assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
            TARGET.write_text(ORIGINALS[NAME])
            TARGET.unlink()
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and NAME in RESULT.stderr
            assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
            TARGET.write_text(ORIGINALS[NAME])
        for NAME in ('.', 'include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs', 'docs', 'codegen', 'examples', '.agents', '.github', '.git'):
            RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
        RESULT = subprocess.run([*COMMAND, str(OUTPUT), '--for-proof'], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'bindings are pending' in RESULT.stderr
        assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        # Obsolete files must not be mixed with a new manifest or removed silently.
        OLD = OUTPUT / 'module_startup.inc'
        OLD.write_text('legacy artifact')
        RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'obsolete artifacts' in RESULT.stderr
        assert OLD.read_text() == 'legacy artifact'
        OLD.unlink()
        assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}

        LINK = OUTPUT / 'px4_messages.inc'
        for KIND in ('symlink', 'hardlink'):
            LINK.unlink()
            TARGET = FIXTURE / 'apps/px4/module/FormalEskfOutput.cpp'
            if KIND == 'symlink':
                LINK.symlink_to(TARGET)
            else:
                LINK.hardlink_to(TARGET)
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and KIND in RESULT.stderr
            LINK.unlink()
            LINK.write_bytes(SNAPSHOT[LINK.name])
        assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}

        # Allocation errors cannot publish a partial replacement.
        MODULE.REPO_DIR = FIXTURE
        SAVED = MODULE.BINDINGS.copy()
        MODULE.BINDINGS['verify_module_callback'] = (('unknown_owner',), ('P11',))
        try:
            MODULE.generate(OUTPUT)
        except ValueError as ERROR:
            assert 'allocation' in str(ERROR)
        else:
            raise AssertionError('unknown caller owner accepted')
        MODULE.BINDINGS = SAVED
        assert SNAPSHOT == {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        assert all((FIXTURE / NAME).read_text() == TEXT for NAME, TEXT in ORIGINALS.items())


def check_output_step_extraction():
    RELATIVE = Path('formal/cpp/esbmc/output_steps.py')
    MODULE = load_extractor(RELATIVE)
    BODY = 'void step() { if (ready) { update(); } }'
    assert MODULE.body(BODY, 'void step()') == ' if (ready) { update(); } '
    for TEXT in ('', BODY + BODY):
        try:
            MODULE.body(TEXT, 'void step()')
        except ValueError:
            pass
        else:
            raise AssertionError('missing or ambiguous method accepted')
    # Current output suites require these pins. A stale binding must fail the test.
    assert check_source_binding(ROOT, RELATIVE, MODULE, 'requires review')
    with tempfile.TemporaryDirectory(prefix='formal-eskf-output-steps-') as TEMP:
        FIXTURE = Path(TEMP) / 'repo'
        for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
            DESTINATION = FIXTURE / NAME
            DESTINATION.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / NAME, DESTINATION)
        COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
        OUTPUT = FIXTURE / 'output/esbmc'
        subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
        MANIFEST = json.loads((OUTPUT / 'output-steps.json').read_text())
        assert MANIFEST['source_sha256'] == MODULE.PINS
        assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
        for NAME, HASH in MANIFEST['generated_sha256'].items():
            assert hashlib.sha256((OUTPUT / NAME).read_bytes()).hexdigest() == HASH
        SOURCE = (FIXTURE / 'include/formal_eskf/runtime/session/output_predictor.hpp').read_text()
        assert MANIFEST['feedback_fragments']['correct'] == MODULE.sha256(
            MODULE.body(SOURCE, 'bool OutputPredictor<Linalg, Capacity, Integrated>::correct(').encode())
        RESET = MODULE.body(SOURCE, 'bool OutputPredictor<Linalg, Capacity, Integrated>::apply_reset(')
        assert MANIFEST['history_fragments']['reset'] == MODULE.sha256(RESET.encode())
        for NAME in MODULE.PINS:
            SOURCE_FILE = FIXTURE / NAME
            ORIGINAL = SOURCE_FILE.read_bytes()
            SOURCE_FILE.write_bytes(ORIGINAL + b'\n// changed source\n')
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
            SOURCE_FILE.write_bytes(ORIGINAL)
        for NAME in ['include', 'apps', 'integrations', 'formal', 'tests', 'scripts', 'configs']:
            RESULT = subprocess.run([*COMMAND, str(FIXTURE / NAME)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'must not replace' in RESULT.stderr
        ORIGINAL_OUTPUT = {P.name: P.read_bytes() for P in OUTPUT.iterdir()}
        for NAME in ('source_steps.hpp', 'feedback_steps.hpp', 'interval_step.hpp', 'output-steps.json'):
            TARGET = OUTPUT / NAME
            for HARDLINK in (False, True):
                TARGET.unlink()
                INPUT = FIXTURE / 'include/formal_eskf/runtime/session/output_predictor.hpp'
                if HARDLINK:
                    TARGET.hardlink_to(INPUT)
                else:
                    TARGET.symlink_to(INPUT)
                RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
                assert RESULT.returncode == 1 and 'must not use symlinks or hardlinks' in RESULT.stderr
                assert INPUT.read_text() == SOURCE
                for OTHER, CONTENT in ORIGINAL_OUTPUT.items():
                    if OTHER != NAME:
                        assert (OUTPUT / OTHER).read_bytes() == CONTENT
                TARGET.unlink()
                TARGET.write_bytes(ORIGINAL_OUTPUT[NAME])
        assert (FIXTURE / 'include/formal_eskf/runtime/session/output_predictor.hpp').read_text() == SOURCE


def check_ring_step_extraction():
    RELATIVE = Path('formal/cpp/esbmc/ring_steps.py')
    MODULE = load_extractor(RELATIVE)
    BODY = 'void step() { if (ready) { update(); } }'
    assert MODULE.extract_body(BODY, 'void step()') == ' if (ready) { update(); } '
    for TEXT in ('', BODY + BODY):
        try:
            MODULE.extract_body(TEXT, 'void step()')
        except ValueError:
            pass
        else:
            raise AssertionError('missing or ambiguous method accepted')
    if not check_source_binding(ROOT, RELATIVE, MODULE, 'requires review'):
        return
    with tempfile.TemporaryDirectory(prefix='formal-eskf-ring-steps-') as TEMP:
        FIXTURE = Path(TEMP) / 'repo'
        for NAME in [*MODULE.PINS, str(RELATIVE), "scripts/output_paths.py"]:
            DESTINATION = FIXTURE / NAME
            DESTINATION.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / NAME, DESTINATION)
        COMMAND = [sys.executable, str(FIXTURE / RELATIVE)]
        OUTPUT = FIXTURE / 'output/esbmc'
        subprocess.run([*COMMAND, str(OUTPUT)], check=True, capture_output=True)
        MANIFEST = json.loads((OUTPUT / 'ring-steps.json').read_text())
        OVERLAY = OUTPUT / 'formal_eskf/runtime/history/ring_buffer.hpp'
        assert MANIFEST['source_sha256'] == MODULE.PINS
        assert MANIFEST['overlay_sha256'] == hashlib.sha256(OVERLAY.read_bytes()).hexdigest()
        assert 'proof_search_step' in OVERLAY.read_text()
        CONTEXT = OUTPUT / 'context/context_step.hpp'
        CONTEXT_MANIFEST = json.loads((OUTPUT / 'context-steps.json').read_text())
        assert CONTEXT_MANIFEST['source_sha256'] == MODULE.PINS
        assert CONTEXT_MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
        assert CONTEXT_MANIFEST['extracted_sha256'] == hashlib.sha256(CONTEXT.read_bytes()).hexdigest()
        assert 'auto const & m_context = owner.m_context;' in CONTEXT.read_text()
        assert 'auto const & m_timing = owner.m_timing;' in CONTEXT.read_text()
        assert 'return false;' in CONTEXT.read_text()
        assert 'output = result;' in CONTEXT.read_text()
        assert not (OUTPUT / 'context/formal_eskf/runtime/history/ring_buffer.hpp').exists()
        for NAME in MODULE.PINS:
            SOURCE = FIXTURE / NAME
            ORIGINAL = SOURCE.read_bytes()
            SOURCE.write_bytes(ORIGINAL + b'\n// changed source\n')
            RESULT = subprocess.run([*COMMAND, str(OUTPUT)], capture_output=True, text=True)
            assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
            SOURCE.write_bytes(ORIGINAL)
        ORIGINAL = (FIXTURE / 'include/formal_eskf/runtime/history/ring_buffer.hpp').read_bytes()
        RESULT = subprocess.run([*COMMAND, str(FIXTURE / 'include')], capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'must not replace production' in RESULT.stderr
        assert (FIXTURE / 'include/formal_eskf/runtime/history/ring_buffer.hpp').read_bytes() == ORIGINAL


def check_selection_step_extraction():
    RELATIVE = Path('formal/cpp/esbmc/ring_steps.py')
    MODULE = load_extractor(RELATIVE)
    MODULE.check_sources(MODULE.SELECTION_PINS)
    with tempfile.TemporaryDirectory(prefix='formal-eskf-selection-binding-') as TEMP:
        FIXTURE = Path(TEMP)
        for NAME in [*MODULE.SELECTION_PINS, str(RELATIVE), "scripts/output_paths.py"]:
            TARGET = FIXTURE / NAME
            TARGET.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / NAME, TARGET)
        OUTPUT = FIXTURE / 'output/esbmc'
        COMMAND = [sys.executable, str(FIXTURE / RELATIVE), str(OUTPUT), '--selection']
        subprocess.run(COMMAND, check=True, capture_output=True)
        MANIFEST = json.loads((OUTPUT / 'ring-steps.json').read_text())
        CONTEXT = json.loads((OUTPUT / 'context-steps.json').read_text())
        assert MANIFEST['source_sha256'] == MODULE.SELECTION_PINS
        assert CONTEXT['source_sha256'] == MODULE.SELECTION_PINS
        assert MANIFEST['generator_sha256'] == hashlib.sha256((FIXTURE / RELATIVE).read_bytes()).hexdigest()
        TEXT = (OUTPUT / 'context/context_step.hpp').read_text()
        assert 'session_proof::Observations' in TEXT and 'observation_proof::' not in TEXT
        assert CONTEXT['extracted_sha256'] == hashlib.sha256(TEXT.encode()).hexdigest()
        SAVED = {P.relative_to(OUTPUT): P.read_bytes() for P in OUTPUT.rglob('*') if P.is_file()}
        for NAME in MODULE.SELECTION_PINS:
            SOURCE = FIXTURE / NAME
            ORIGINAL = SOURCE.read_bytes()
            SOURCE.write_bytes(ORIGINAL + b'\n// changed binding\n')
            RESULT = subprocess.run(COMMAND, text=True, capture_output=True)
            assert RESULT.returncode == 1 and 'requires review' in RESULT.stderr and NAME in RESULT.stderr
            assert SAVED == {P.relative_to(OUTPUT): P.read_bytes() for P in OUTPUT.rglob('*') if P.is_file()}
            SOURCE.write_bytes(ORIGINAL)
        PRODUCTION = FIXTURE / 'include/formal_eskf/runtime/history/ring_buffer.hpp'
        BEFORE = PRODUCTION.read_bytes()
        RESULT = subprocess.run([sys.executable, str(FIXTURE / RELATIVE), str(FIXTURE / 'include'), '--selection'],
                                capture_output=True, text=True)
        assert RESULT.returncode == 1 and 'must not replace production' in RESULT.stderr
        # A blocked context destination must prevent publishing the ring first.
        BLOCKED = FIXTURE / "output/esbmc/bad"
        BLOCKED.mkdir()
        NOTE = BLOCKED / "context-steps.json"
        NOTE.write_text("keep")
        RESULT = subprocess.run([sys.executable, str(FIXTURE / RELATIVE), str(BLOCKED), '--selection'],
                                capture_output=True, text=True)
        assert RESULT.returncode == 1 and list(BLOCKED.iterdir()) == [NOTE] and NOTE.read_text() == "keep"

        assert PRODUCTION.read_bytes() == BEFORE
    print('Current selection extraction: pass; legacy bindings retain independent rejection')


if __name__ == "__main__":
    if not __debug__:
        sys.exit("Source extraction checks require Python assertions")
    check_height_source_boundary()
    check_module_source_boundary()
    check_output_step_extraction()
    check_ring_step_extraction()
    check_selection_step_extraction()

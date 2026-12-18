#!/usr/bin/env python3
"""Offline negative controls for the planned-test runner."""

import contextlib
import importlib.util
import io
import itertools
import json
import os
from pathlib import Path
import re
import sys
import tempfile
import unittest
from unittest.mock import patch

REPO_DIR = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("verify_tests", REPO_DIR / "scripts/verify_tests.py")
RUNNER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(RUNNER)
ID = "TC-C-FAILURE-STATUS"
SOURCE = "tests/common/test_contracts.cpp"


class RetainedRun(unittest.TestCase):
    def setUp(SELF):
        TEMP = tempfile.TemporaryDirectory()
        SELF.addCleanup(TEMP.cleanup)
        SELF.ROOT = Path(TEMP.name)
        SPEC = importlib.util.spec_from_file_location("run_evidence", REPO_DIR / "scripts/run_evidence.py")
        SELF.E = importlib.util.module_from_spec(SPEC)
        SPEC.loader.exec_module(SELF.E)
        MODULES = patch.dict(sys.modules, {"verify_tests": RUNNER})
        MODULES.start()
        SELF.addCleanup(MODULES.stop)
        SELF.E.ROOT = SELF.ROOT
        # Exercise tool selection independently of installed verifiers or build tools.
        BIN = SELF.ROOT / "bin"
        BIN.mkdir()
        for PROGRAM in ("c++", "cmake", "ctest", "ninja", "ldd", "esbmc", "cppcheck", "lake", "codex"):
            TOOL = BIN / PROGRAM
            TOOL.write_text("#!/bin/sh\nexit 1\n")
            TOOL.chmod(0o700)
        ENV = patch.dict(os.environ, PATH=str(BIN) + os.pathsep + os.environ["PATH"],
                         FORMAL_ESKF_ELAN_HOME="", FORMAL_ESKF_ESBMC="", FORMAL_ESKF_CPPCHECK="", FORMAL_ESKF_CODEX="")
        ENV.start()
        SELF.addCleanup(ENV.stop)
        SELF.SOURCE = SELF.ROOT / "source.hpp"
        SELF.SOURCE.write_text("original")
        SELF.E.source_files = lambda: [SELF.SOURCE]
        with patch.object(SELF.E.subprocess, "check_output", return_value="fixture"):
            SELF.RUN = SELF.E.begin("fixture", ["verify_tests.py"])
        SELF.PLAN = SELF.ROOT / "plan"
        SELF.PLAN.mkdir()
        (SELF.ROOT / SOURCE).parent.mkdir(parents=True)
        (SELF.ROOT / SOURCE).touch()
        (SELF.PLAN / "case.md").write_text(
            f"| {ID} | Frame | C-FAILURE | Inputs | Oracle | Native: [source](../{SOURCE}) |\n")
        (SELF.PLAN / "registrations.md").write_text(f"| {SOURCE} | fixture | host | any | * | binary64 |\n")
        CONSTANTS = patch.multiple(RUNNER, PLAN_DIR=SELF.PLAN, REPO_DIR=SELF.ROOT)
        CONSTANTS.start()
        SELF.addCleanup(CONSTANTS.stop)
        (SELF.RUN / "formal_eskf.fixture.list.log").write_text(f"{ID} binary64\n")
        SELF.BUILD = SELF.ROOT / "build"
        SELF.BUILD.mkdir()
        SELF.CONFIG = SELF.BUILD / "CMakeCache.txt"
        SELF.BINARY = SELF.BUILD / "executable"
        SELF.BINARY.write_text("executable")
        (SELF.RUN / "executables").mkdir()
        (SELF.RUN / "executables" / SELF.BINARY.name).write_bytes(SELF.BINARY.read_bytes())
        SELF.CONFIG.write_text(f"CMAKE_CXX_COMPILER:STRING={BIN}/c++\nCMAKE_MAKE_PROGRAM:FILEPATH={BIN}/ninja\n"
                               f"CMAKE_COMMAND:INTERNAL={BIN}/cmake\nCMAKE_CTEST_COMMAND:INTERNAL={BIN}/ctest\n")
        (SELF.RUN / "configuration").mkdir()
        INPUTS = {SELF.BINARY, SELF.CONFIG, Path(sys.executable), *(BIN / N for N in ("c++", "cmake", "ninja", "ctest"))}
        for NAME in ("build.ninja", "compile_commands.json", "CTestTestfile.cmake", SELF.CONFIG.name):
            FILE = SELF.BUILD / NAME
            if FILE != SELF.CONFIG:
                FILE.write_text(NAME)
            INPUTS.add(FILE)
            (SELF.RUN / "configuration" / NAME).write_bytes(FILE.read_bytes())
        SELF.E.write(SELF.RUN / "native.json", {str(F): SELF.E.digest(F) for F in INPUTS})
        SELF.LOG = SELF.RUN / "case-0000.log"
        SELF.LOG.write_text(f"RUN {ID} binary64\nPASS {ID} binary64\n")
        SELF.E.write(SELF.RUN / "selection.json", {"cases": [["formal_eskf.fixture", ID, "binary64"]], "ctest": False})
        SELF.RESULT = {"target": "formal_eskf.fixture", "id": ID, "profile": "binary64", "passed": True, "exit_code": 0,
                       "command": [str(SELF.BINARY), "--case", ID, "--profile", "binary64"],
                       "log": str(SELF.LOG), "log_sha256": SELF.E.digest(SELF.LOG)}
        SELF.REPORT = {"head": "fixture", "results": [SELF.RESULT], "errors": [], "build_dir": str(SELF.BUILD),
                       "plan": RUNNER.read_plan(SELF.PLAN, SELF.ROOT), "not_selected_sources": [],
                       "build_performed": True, "additional_ctest": None}
        SELF.E.write(SELF.RUN / "report.json", SELF.REPORT)
        SELF.E.write(SELF.RUN / "ctest.json", {"tests": [
            {"name": "formal_eskf.fixture", "command": [str(SELF.BINARY)],
             "properties": [{"name": "LABELS", "value": ["plan-source:" + SOURCE]}]},
            {"name": "extra", "command": ["other"], "properties": []},
        ]})
        for NAME in ("build.json", "configure.log", "build.log"):
            (SELF.RUN / NAME).write_text("fixture")

    def test_consistent_truncation_is_not_a_full_selection(SELF):
        (SELF.PLAN / "registrations.md").write_text(
            f"| {SOURCE} | fixture | host | any | * | binary64 binary32 |\n")
        LIST = SELF.RUN / "formal_eskf.fixture.list.log"
        for TEXT in (f"{ID} binary64\n", f"{ID} binary64\n{ID} binary32\n"):
            LIST.write_text(TEXT)
            with SELF.assertRaisesRegex(ValueError, "retained selection"):
                SELF.E.finish(SELF.RUN, 0)
        LIST.unlink()
        with SELF.assertRaises(FileNotFoundError):
            SELF.E.finish(SELF.RUN, 0)

    def test_original_filter_and_design_are_binding(SELF):
        RECORD = SELF.RUN / "source.json"
        DATA = json.loads(RECORD.read_text())
        DATA["command"] += ["--case", "TC-OTHER"]
        RECORD.write_text(json.dumps(DATA))
        with SELF.assertRaisesRegex(ValueError, "retained selection"):
            SELF.E.finish(SELF.RUN, 0)
        DATA["command"][-1] = ID
        RECORD.write_text(json.dumps(DATA))
        (SELF.RUN / "report.json").write_text(json.dumps(dict(SELF.REPORT, plan={})))
        with SELF.assertRaisesRegex(ValueError, "retained selection"):
            SELF.E.finish(SELF.RUN, 0)

    def test_log_must_match_case_and_build_even_with_a_matching_digest(SELF):
        LOG = SELF.LOG.read_text()
        for WRONG in (LOG.replace("binary64", "binary32"), LOG.replace("PASS", "FAIL"),
                      LOG + "ERROR: no assertions\n", "Backend: PX4 matrix\n" + LOG, LOG + LOG):
            SELF.LOG.write_text(WRONG)
            SELF.RESULT["log_sha256"] = SELF.E.digest(SELF.LOG)
            (SELF.RUN / "report.json").write_text(json.dumps(SELF.REPORT))
            with SELF.subTest(log=WRONG), SELF.assertRaisesRegex(ValueError, "native log"):
                SELF.E.finish(SELF.RUN, 0)
            SELF.assertFalse((SELF.RUN / "manifest.json").exists())

    def test_script_target_uses_recorded_interpreter_and_script(SELF):
        CTEST = SELF.RUN / "ctest.json"
        INVENTORY = json.loads(CTEST.read_text())
        PROGRAM = [sys.executable, str(SELF.SOURCE)]
        INVENTORY["tests"][0]["command"] = PROGRAM
        CTEST.write_text(json.dumps(INVENTORY))
        SELF.RESULT["command"] = PROGRAM + SELF.RESULT["command"][1:]
        (SELF.RUN / "report.json").write_text(json.dumps(SELF.REPORT))
        INPUTS = SELF.RUN / "native.json"
        FILES = json.loads(INPUTS.read_text())
        with SELF.assertRaisesRegex(ValueError, "retained executable"):
            SELF.E.finish(SELF.RUN, 0)
        FILES.update({F: SELF.E.digest(Path(F)) for F in PROGRAM})
        INPUTS.write_text(json.dumps(FILES))
        SELF.E.finish(SELF.RUN, 0)

    def test_retained_copies_and_command_must_match_the_configured_build(SELF):
        for FILE in (SELF.RUN / "configuration" / SELF.CONFIG.name, SELF.RUN / "executables" / SELF.BINARY.name):
            ORIGINAL = FILE.read_bytes()
            FILE.write_bytes(b"other build")
            with SELF.subTest(file=FILE.name), SELF.assertRaisesRegex(ValueError, "retained"):
                SELF.E.finish(SELF.RUN, 0)
            FILE.write_bytes(ORIGINAL)
        SELF.RESULT["command"][-1] = "binary32"
        (SELF.RUN / "report.json").write_text(json.dumps(SELF.REPORT))
        with SELF.assertRaisesRegex(ValueError, "invalid native result"):
            SELF.E.finish(SELF.RUN, 0)

    def test_supplement_requires_every_remaining_target_and_its_passing_xml(SELF):
        SOURCE_RECORD = SELF.RUN / "source.json"
        DATA = json.loads(SOURCE_RECORD.read_text())
        DATA["command"].append("--ctest")
        SOURCE_RECORD.write_text(json.dumps(DATA))
        PLAN = SELF.RUN / "selection.json"
        PLAN.write_text(json.dumps(dict(json.loads(PLAN.read_text()), ctest=True)))
        LOG = SELF.RUN / "ctest.log"
        LOG.write_text("completed")
        XML = SELF.RUN / "ctest.xml"
        EXTRA = {"exit_code": 0, "targets": ["extra"], "log": str(LOG)}
        SELF.REPORT["additional_ctest"] = EXTRA
        (SELF.RUN / "report.json").write_text(json.dumps(SELF.REPORT))
        CASE = '<testcase name="extra" status="run"/>'
        for BAD in ("", CASE + CASE, CASE.replace("extra", "other"), CASE.replace("run", "notrun"),
                    CASE.replace("/>", "><failure/></testcase>")):
            XML.write_text(f"<testsuite>{BAD}</testsuite>")
            with SELF.subTest(xml=BAD), SELF.assertRaisesRegex(ValueError, "CTest"):
                SELF.E.finish(SELF.RUN, 0)
        XML.write_text(f"<testsuite>{CASE}</testsuite>")
        EXTRA["targets"] = ["fixture"]
        (SELF.RUN / "report.json").write_text(json.dumps(SELF.REPORT))
        with SELF.assertRaisesRegex(ValueError, "supplemental"):
            SELF.E.finish(SELF.RUN, 0)
        EXTRA["targets"] = ["extra"]
        (SELF.RUN / "report.json").write_text(json.dumps(SELF.REPORT))
        SELF.E.finish(SELF.RUN, 0)
        SELF.E.check(SELF.RUN, SELF.E.digest(SELF.RUN / "manifest.json"))

    def test_review_tool_roles_must_match_even_if_both_files_still_exist(SELF):
        RUN = SELF.review_fixture()
        with patch.dict(os.environ, FORMAL_ESKF_ESBMC=str(SELF.ROOT / "bin/cppcheck")):
            with SELF.assertRaisesRegex(ValueError, "selected tool identity"):
                SELF.E.finish(RUN, 0)

    def test_retained_inputs_bind_compiler_configuration_and_revision(SELF):
        INPUTS = SELF.RUN / "native.json"
        RECORD = json.loads(INPUTS.read_text())
        for PATH in ("bin/c++", "build/compile_commands.json", "build/build.ninja", "build/CTestTestfile.cmake"):
            OMITTED = dict(RECORD)
            del OMITTED[str(SELF.ROOT / PATH)]
            INPUTS.write_text(json.dumps(OMITTED))
            with SELF.subTest(path=PATH), SELF.assertRaisesRegex(ValueError, "configured tool|retained configuration"):
                SELF.E.finish(SELF.RUN, 0)
        INPUTS.write_text(json.dumps(RECORD))
        (SELF.RUN / "report.json").write_text(json.dumps(dict(SELF.REPORT, head="other")))
        with SELF.assertRaisesRegex(ValueError, "captured revision"):
            SELF.E.finish(SELF.RUN, 0)

    def test_reject_changed_command_selection_and_dependency_search(SELF):
        SELF.E.finish(SELF.RUN, 0)
        HASH = SELF.E.digest(SELF.RUN / "manifest.json")
        for KEY in ("LD_LIBRARY_PATH", "LD_PRELOAD", "LD_AUDIT", "LIBRARY_PATH", "CPLUS_INCLUDE_PATH", "CPATH"):
            with SELF.subTest(key=KEY), patch.dict(os.environ, {KEY: str(SELF.ROOT)}):
                with SELF.assertRaisesRegex(ValueError, "host profile"):
                    SELF.E.check(SELF.RUN, HASH)
        OTHER = SELF.ROOT / "ctest"
        OTHER.symlink_to(SELF.ROOT / "bin/ctest")
        with patch.dict(os.environ, PATH=str(SELF.ROOT) + os.pathsep + os.environ["PATH"]):
            with SELF.assertRaisesRegex(ValueError, "selected tool identity"):
                SELF.E.check(SELF.RUN, HASH)
        SELF.E.check(SELF.RUN, HASH)

    def test_matching_files_do_not_override_a_different_host_profile(SELF):
        SELF.E.finish(SELF.RUN, 0)
        HASH = SELF.E.digest(SELF.RUN / "manifest.json")
        with patch.object(SELF.E.platform, "machine", return_value="other-architecture"):
            with SELF.assertRaisesRegex(ValueError, "host profile"):
                SELF.E.check(SELF.RUN, HASH)

    def test_reject_changed_inputs_and_logs(SELF):
        SELF.E.finish(SELF.RUN, 0)
        RECORD = SELF.RUN / "manifest.json"
        HASH = SELF.E.digest(RECORD)
        SELF.E.check(SELF.RUN, HASH)
        for FILE in (SELF.SOURCE, SELF.BINARY, SELF.CONFIG, SELF.LOG, SELF.RUN / "source.json", RECORD):
            ORIGINAL = FILE.read_bytes()
            with SELF.subTest(file=FILE.name), SELF.assertRaises(ValueError):
                FILE.write_bytes(ORIGINAL + b" ")
                SELF.E.check(SELF.RUN, HASH)
            FILE.write_bytes(ORIGINAL)
        SELF.LOG.unlink()
        with SELF.assertRaises(ValueError):
            SELF.E.check(SELF.RUN, HASH)

    def test_cannot_seal_incomplete_or_changed_native_runs(SELF):
        R = SELF.RESULT
        for RESULTS in ([], [R, R], [dict(R, profile="binary32")], [dict(R, id="unknown")],
                        [dict(R, exit_code=2)], [dict(R, passed=False)], [dict(R, log_sha256="stale")]):
            (SELF.RUN / "report.json").write_text(json.dumps(dict(SELF.REPORT, results=RESULTS)))
            with SELF.subTest(results=RESULTS), SELF.assertRaises(ValueError):
                SELF.E.finish(SELF.RUN, 0)
            SELF.assertFalse((SELF.RUN / "manifest.json").exists())
        (SELF.RUN / "report.json").write_text(json.dumps(SELF.REPORT))
        (SELF.RUN / "native.json").unlink()
        with SELF.assertRaisesRegex(ValueError, "native.json"):
            SELF.E.finish(SELF.RUN, 0)

    def review_fixture(SELF, MISSING_LAYER=None):
        MAP = SELF.ROOT / "formal/agent-review/traceability-map.json"
        MAP.parent.mkdir(parents=True)
        OUTSIDE = {"runtime": ["R-OTHER"]}
        REFS = {L: [{"file": "fixture"}] for L in ("spec", "cpp", "lean", "esbmc")}
        if MISSING_LAYER:
            REFS[MISSING_LAYER] = []
        SELF.E.write(MAP, {"requirements": [{"id": ID, "references": REFS}], "outside_review": OUTSIDE})
        SELF.E.source_files = lambda: [SELF.SOURCE, MAP]
        with patch.object(SELF.E.subprocess, "check_output", return_value="fixture"):
            RUN = SELF.E.begin("review", ["run_agent_review.sh"], "review")
        for FILE in ("commands.log", "lean.log", "cppcheck.log", "sanitizers.log", "prompt.txt",
                     "codex.log", "audit-schema.json"):
            (RUN / FILE).write_text("fixture")
        ROWS = ["test.cpp\tfloat\tf", "test.cpp\tfloat\tg"]
        PLANNER = SELF.ROOT / "scripts/verify_esbmc.sh"
        PLANNER.parent.mkdir()
        PLANNER.write_text('#!/bin/sh\n[ "$*" = "current --list" ] || exit 1\n' +
                           "".join(f"echo 'PLAN\t{ROW}'\n" for ROW in reversed(ROWS)))
        PLANNER.chmod(0o700)
        for FILE in ("expected-executions.tsv", "actual-executions.tsv"):
            (RUN / FILE).write_text("".join(ROW + "\n" for ROW in ROWS))
        (RUN / "esbmc.log").write_text("".join(f"RESULT\t{ROW}\t0\n" for ROW in reversed(ROWS)))
        AUDIT = {"summary": "fixture", "requirements": [{"id": ID, "classification": "PASS"}]}
        SELF.E.write(RUN / "audit.json", AUDIT)
        TOOLS = [{"tool": T, "status": "pass", "exit_code": 0} for T in ("lean", "esbmc", "cppcheck", "asan_ubsan")]
        SCOPE = {"canonical": 2, "esbmc_selection": "current", "outside_review": OUTSIDE}
        SELF.E.write(RUN / "review.json", dict(AUDIT, tool_results=TOOLS, scope=SCOPE, overall="pass"))
        return RUN

    def test_review_requires_the_original_successful_execution_records(SELF):
        RUN = SELF.review_fixture()
        LOG = RUN / "esbmc.log"
        ORIGINAL = LOG.read_text()
        for BAD in ("", ORIGINAL + "RESULT\n", ORIGINAL * 2, ORIGINAL.replace("float", "double"), ORIGINAL.replace("\t0", "\t7"),
                    ORIGINAL.replace("\t0", ""), ORIGINAL.replace("\tg\t", "\tf\t")):
            LOG.write_text(BAD)
            with SELF.subTest(log=BAD), SELF.assertRaisesRegex(ValueError, "ESBMC"):
                SELF.E.finish(RUN, 0)
        LOG.write_text(ORIGINAL)
        (RUN / "actual-executions.tsv").write_text("different")
        with SELF.assertRaisesRegex(ValueError, "inventories"):
            SELF.E.finish(RUN, 0)
        for FILE in ("expected-executions.tsv", "actual-executions.tsv"):
            (RUN / FILE).write_text("a\tb\tc\na\tb\tc\n")
        with SELF.assertRaisesRegex(ValueError, "inventories"):
            SELF.E.finish(RUN, 0)

    def test_review_requires_a_unique_well_formed_plan(SELF):
        RUN = SELF.review_fixture()
        ROW = b"PLAN\ttest.cpp\tfloat\tf\n"
        for PLAN in (b"", ROW * 2, ROW.replace(b"float", b""), ROW.replace(b"PLAN", b"RESULT")):
            with SELF.subTest(plan=PLAN), patch.object(SELF.E.subprocess, "check_output", return_value=PLAN):
                with SELF.assertRaisesRegex(ValueError, "ESBMC plan"):
                    SELF.E.finish(RUN, 0)

    def test_review_rejects_the_same_omission_in_both_inventories_and_the_log(SELF):
        RUN = SELF.review_fixture()
        for NAME in ("expected-executions.tsv", "actual-executions.tsv"):
            (RUN / NAME).write_text("test.cpp\tfloat\tf\n")
        (RUN / "esbmc.log").write_text("RESULT\ttest.cpp\tfloat\tf\t0\n")
        with SELF.assertRaisesRegex(ValueError, "inventories"):
            SELF.E.finish(RUN, 0)

    def test_review_cannot_pass_with_a_missing_reference_layer(SELF):
        RUN = SELF.review_fixture(MISSING_LAYER="lean")
        with SELF.assertRaisesRegex(ValueError, "unmapped review layer"):
            SELF.E.finish(RUN, 0)

    def test_review_must_retain_the_matching_executions_and_outcome(SELF):
        RUN = SELF.review_fixture()
        REPORT = RUN / "review.json"
        R = json.loads(REPORT.read_text())
        TOOLS = R["tool_results"]
        for BAD in (dict(R, overall="incomplete"), dict(R, requirements=[]), dict(R, scope={}),
                    dict(R, requirements=[{"id": ID, "classification": "GAP"}]),
                    dict(R, tool_results=TOOLS[:-1]), dict(R, summary="changed"),
                    dict(R, tool_results=[dict(TOOLS[0], exit_code=1), *TOOLS[1:]])):
            REPORT.write_text(json.dumps(BAD))
            with SELF.subTest(report=BAD), SELF.assertRaises(ValueError):
                SELF.E.finish(RUN, 0)
        REPORT.write_text(json.dumps(R))
        SELF.E.finish(RUN, 0)
        RECORD = RUN / "manifest.json"
        SELF.assertGreaterEqual(json.loads(RECORD.read_text())["elapsed_ns"], 0)
        SELF.E.check(RUN, SELF.E.digest(RECORD))
        (SELF.ROOT / "bin/esbmc").write_text("changed")
        with SELF.assertRaisesRegex(ValueError, "selected tool identity"):
            SELF.E.check(RUN, SELF.E.digest(RECORD))

    def test_collision_and_failure_do_not_replace_artifacts(SELF):
        with SELF.assertRaises(FileExistsError):
            SELF.E.begin("fixture", [])
        with SELF.assertRaises(ValueError):
            SELF.E.directory("../other")
        SELF.E.finish(SELF.RUN, 2)
        with SELF.assertRaises(ValueError):
            SELF.E.check(SELF.RUN, SELF.E.digest(SELF.RUN / "manifest.json"))
        SELF.assertTrue(SELF.LOG.is_file())

    def test_input_change_during_run_prevents_success(SELF):
        SELF.SOURCE.write_text("different")
        with SELF.assertRaises(ValueError):
            SELF.E.finish(SELF.RUN, 0)
        SELF.assertFalse((SELF.RUN / "manifest.json").exists())


class TestPlan(unittest.TestCase):
    def setUp(SELF):
        SELF.TEMP = tempfile.TemporaryDirectory()
        SELF.addCleanup(SELF.TEMP.cleanup)
        SELF.ROOT = Path(SELF.TEMP.name)
        (SELF.ROOT / SOURCE).parent.mkdir(parents=True)
        (SELF.ROOT / SOURCE).write_text("// Test source fixture.\n")
        SELF.PLAN_DIR = SELF.ROOT / "docs"
        SELF.PLAN_DIR.mkdir()
        PLAN_PATCH = patch.object(RUNNER, "PLAN_DIR", SELF.PLAN_DIR)
        PLAN_PATCH.start()
        SELF.addCleanup(PLAN_PATCH.stop)
        (SELF.PLAN_DIR / "registrations.md").write_text(
            f"| {SOURCE} | fixture | host | any | * | binary64 |\n")
        SELF.PLAN = {ID: {"name": "Status classification", "kind": "Native", "sources": [SOURCE],
                         "binding": "Native", "design": "docs/cases.md"}}
        SELF.CTEST = {"tests": [{"name": "formal_eskf.fixture", "command": ["fixture-executable"],
                                "properties": [{"name": "LABELS", "value": ["plan-source:" + SOURCE]}]}]}

    def write_case(SELF, BINDING, CASE_ID=ID):
        return f"| {CASE_ID} | Status classification | requirement | inputs | oracle | {BINDING} |\n"

    def test_plan_binding_and_duplicate_detection(SELF):
        FILE = SELF.PLAN_DIR / "cases.md"
        ROW = SELF.write_case("Native: [source](../" + SOURCE + ")")
        FILE.write_text(ROW)
        PLAN = RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)
        SELF.assertEqual(PLAN[ID]["sources"], [SOURCE])
        SELF.assertEqual(PLAN[ID]["name"], "Status classification")
        FILE.write_text(ROW.replace("Status classification", ""))
        with SELF.assertRaisesRegex(ValueError, "missing case name"):
            RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)
        FILE.write_text(ROW + ROW)
        with SELF.assertRaisesRegex(ValueError, "duplicate"):
            RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)
        FILE.write_text(ROW.rstrip() + " extra |\n")
        with SELF.assertRaisesRegex(ValueError, "malformed"):
            RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)

    def test_delegation_resolves_every_named_case_without_extra_execution(SELF):
        FILE = SELF.PLAN_DIR / "cases.md"
        OWNER = SELF.write_case("Native: [source](../" + SOURCE + ")")
        OTHER = SELF.write_case("Partial: [source](../" + SOURCE + ")", "TC-OTHER")
        ROW = SELF.write_case(f"Delegated: {ID}; TC-OTHER in [owners](cases.md).", "TC-INPUT")
        FILE.write_text(ROW + OWNER + OTHER)
        PLAN = RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)
        SELF.assertEqual(PLAN["TC-INPUT"]["sources"], [])
        for TARGET in ("TC-ABSENT", "TC-INPUT", "TC-ANALYSIS"):
            FILE.write_text(ROW.replace("TC-OTHER", TARGET) + OWNER + OTHER +
                            SELF.write_case("Analysis: inspect target", "TC-ANALYSIS"))
            with SELF.subTest(target=TARGET), SELF.assertRaisesRegex(ValueError, "TC-INPUT.*" + TARGET):
                RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)

    def test_missing_source_and_false_native_binding(SELF):
        FILE = SELF.PLAN_DIR / "cases.md"
        for BINDING in ("Native: no executable", "Partial: [source](../tests/absent.cpp)"):
            FILE.write_text(SELF.write_case(BINDING))
            with SELF.assertRaises(ValueError):
                RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)
        FILE.write_text("# No case rows\n")
        with SELF.assertRaisesRegex(ValueError, "empty"):
            RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)

    def test_partial_binding_keeps_supplemental_integration_outside_native_registration(SELF):
        EXTERNAL = "tests/integration/px4/ModuleTest.cpp"
        (SELF.ROOT / EXTERNAL).parent.mkdir(parents=True)
        (SELF.ROOT / EXTERNAL).write_text("// Separately registered module test.\n")
        FILE = SELF.PLAN_DIR / "cases.md"
        FILE.write_text(SELF.write_case(f"Partial: [native](../{SOURCE}); "
                                       f"actual [module](../{EXTERNAL}) runs separately."))
        SELF.PLAN = RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)
        SELF.assertEqual(SELF.PLAN[ID]["sources"], [SOURCE])
        TESTS, ERRORS, _ = SELF.collect(f"{ID} binary64\n")
        SELF.assertEqual(ERRORS, [])
        SELF.assertEqual(len(TESTS), 1)
        SELF.CTEST["tests"] = []
        _, ERRORS, _ = SELF.collect("")
        SELF.assertTrue(any(SOURCE in ERROR for ERROR in ERRORS))
        SELF.assertTrue(any(ID in ERROR for ERROR in ERRORS))

        FILE.write_text(SELF.write_case(f"Partial: context only; [module](../{EXTERNAL})"))
        with SELF.assertRaisesRegex(ValueError, "has no test source"):
            RUNNER.read_plan(SELF.PLAN_DIR, SELF.ROOT)

    def test_registry_rejects_empty_duplicate_or_malformed_results(SELF):
        SELF.assertEqual(RUNNER.parse_registry(f"Backend: Eigen\nCompiler: GCC\n{ID} binary64\n"),
                         [(ID, "binary64")])
        for OUTPUT in ("Backend: Eigen\n", f"{ID} binary64\n{ID} binary64\n", "unparseable\n",
                       f"{ID} binary64 extra\n"):
            with SELF.assertRaises(ValueError):
                RUNNER.parse_registry(OUTPUT)

    def collect(SELF, OUTPUT, CODE=0):
        with patch.object(RUNNER, "run_command", return_value=(CODE, OUTPUT)):
            return RUNNER.collect_tests(SELF.CTEST, SELF.PLAN, SELF.ROOT, 1, SELF.ROOT)

    def test_registry_reconciles_id_and_owning_source(SELF):
        TESTS, ERRORS, NOT_SELECTED = SELF.collect(f"{ID} binary64\n")
        SELF.assertFalse(ERRORS)
        SELF.assertEqual(len(TESTS), 1)
        SELF.assertEqual(TESTS[0]["command"][-4:], ["--case", ID, "--profile", "binary64"])
        for OUTPUT, CODE in (("TC-UNKNOWN-case binary64\n", 0), (f"{ID} binary64\n", 1), ("", 0)):
            _, ERRORS, _ = SELF.collect(OUTPUT, CODE)
            SELF.assertTrue(ERRORS)
        SELF.PLAN["TC-SECOND-case"] = dict(SELF.PLAN[ID])
        _, ERRORS, _ = SELF.collect(f"{ID} binary64\n")
        SELF.assertTrue(any("TC-SECOND-case" in ERROR for ERROR in ERRORS))

    def test_build_selection_cannot_silently_default_to_off(SELF):
        for VALUE in ("unknown", "ON\nESKF_ZUPT:BOOL=OFF"):
            with SELF.assertRaisesRegex(ValueError, "ESKF_ZUPT"):
                RUNNER.build_options("ESKF_ZUPT:BOOL=" + VALUE)

    def test_profile_contract_detects_missing_precision_and_backend(SELF):
        CACHE = ("FORMAL_ESKF_BUILD_EIGEN_BACKEND:BOOL=ON\n"
                 "FORMAL_ESKF_BUILD_PX4_MATRIX_BACKEND:BOOL=ON\n")
        SETTINGS = RUNNER.build_options(CACHE)
        TABLE = SELF.PLAN_DIR / "registrations.md"
        TABLE.write_text(f"| {SOURCE} | fixture.eigen | backend | any | * | binary32 binary64 |\n")
        TESTS = [{"name": "formal_eskf.fixture." + B, "source": SOURCE, "id": ID, "profile": P, "build": [B]}
                 for B in ("eigen", "px4_matrix") for P in ("binary32", "binary64")]
        SELF.assertEqual(RUNNER.profile_gaps(TESTS, SELF.PLAN, SETTINGS, TABLE), [])
        for COUNT in (1, 2):
            ERRORS = RUNNER.profile_gaps(TESTS[COUNT:], SELF.PLAN, SETTINGS, TABLE)
            SELF.assertEqual(len(ERRORS), COUNT)
            SELF.assertIn("binary32", ERRORS[0])
            SELF.assertIn("fixture.eigen", ERRORS[0])
        SELF.assertTrue(RUNNER.profile_gaps(TESTS + TESTS[:1], SELF.PLAN, SETTINGS, TABLE))

    def test_matrix_selection_preserves_all_required_interactions(SELF):
        with patch.dict(sys.modules, verify_tests=RUNNER):
            SPEC = importlib.util.spec_from_file_location("verify_profiles", REPO_DIR / "scripts/verify_profiles.py")
            MATRIX = importlib.util.module_from_spec(SPEC)
            SPEC.loader.exec_module(MATRIX)
        BUILDS = list(MATRIX.profiles())
        # The sequence runs all four algorithm switches with ZUPT enabled.
        # Only the default build repeats with ZUPT off.
        DEFAULTS = {"CODEGEN": 1, "QUAT_APPROX": 0, "RESET_APPROX": 0, "MAG_TILT": 1, "ZUPT": 1}

        def selected(TARGET):
            return [tuple(FLAGS["ESKF_" + KEY] for KEY in DEFAULTS)
                    for FLAGS, TARGETS in BUILDS if TARGET is None or TARGET in TARGETS]

        FULL = set(itertools.product((0, 1), (0, 1), (0, 1), (0, 1), (1,)))
        SELF.assertCountEqual(selected(None), FULL | {(1, 0, 0, 1, 0)})
        # Dispatch exercises both prediction and magnetic correction. Either
        # family alone would miss a required interaction.
        PREDICTION = {(C, Q, 0, 1, 1) for C, Q in itertools.product((0, 1), repeat=2)}
        MAGNETIC = {(C, 0, R, T, 1) for C, R, T in itertools.product((0, 1), repeat=3)}
        SELF.assertCountEqual(selected("test_codegen"), PREDICTION | MAGNETIC)

        STATIONARY = {(C, 0, R, 1, 1) for C, R in itertools.product((0, 1), repeat=2)}
        for NAME in ("test_zero_velocity", "test_ins_zero_velocity"):
            SELF.assertCountEqual(selected(NAME), STATIONARY | {(1, 0, 0, 1, 0)})

        for NAME, SWITCHES in (
            ("test_eskf_sequence", ("CODEGEN", "QUAT_APPROX", "RESET_APPROX", "MAG_TILT")),
            ("test_attitude_regression", ("QUAT_APPROX", "MAG_TILT")),
            ("test_eskf_prediction", ("CODEGEN", "QUAT_APPROX")),
            ("test_eskf_covariance", ("CODEGEN", "QUAT_APPROX")),
            ("test_aggregate_prediction", ("CODEGEN", "QUAT_APPROX")),
            ("test_ins_accumulation", ("CODEGEN", "QUAT_APPROX")),
            ("test_eskf_correction", ("CODEGEN", "RESET_APPROX")),
            ("test_eskf_injection", ("CODEGEN", "RESET_APPROX")),
            ("test_navigation_measurement", ("CODEGEN", "RESET_APPROX")),
            ("test_eskf_magnetometer", ("CODEGEN", "RESET_APPROX", "MAG_TILT")),
            ("test_magnetometer_fusion", ("CODEGEN", "RESET_APPROX", "MAG_TILT")),
            ("test_navigation_configuration", ("ZUPT",)),
            ("test_ins_continuity", ("ZUPT",)),
            ("test_sensor_faults", ("ZUPT",)),
            ("test_navigation_output", ("ZUPT",)),
            ("test_ins_precision", ("CODEGEN",)),
            ("test_ins_diagnostics", ("CODEGEN",)),
            ("test_gnss_controls", ("CODEGEN",)),
            *((f"test_navigation_rate_{RATE}", ()) for RATE in (250, 400, 500)),
        ):
            with SELF.subTest(target=NAME):
                VALUES = [(0, 1) if KEY in SWITCHES else (VALUE,) for KEY, VALUE in DEFAULTS.items()]
                SELF.assertCountEqual(selected(NAME), itertools.product(*VALUES))

    def test_scoped_registration_keeps_all_cases_of_each_selected_source(SELF):
        SECOND = "tests/common/second.cpp"
        SELF.PLAN[ID]["sources"].append(SECOND)
        TABLE = SELF.PLAN_DIR / "registrations.md"
        TABLE.write_text(TABLE.read_text() + f"| {SECOND} | second | host | any | * | binary64 |\n")
        with patch.object(RUNNER, "run_command", return_value=(0, f"{ID} binary64\n")):
            ARGS = (SELF.CTEST, SELF.PLAN, SELF.ROOT, 1, SELF.ROOT)
            for INVALID in (set(), {"missing.cpp"}):
                with SELF.assertRaises(ValueError):
                    RUNNER.collect_tests(*ARGS, SCOPE=INVALID)
            _, ERRORS, _ = RUNNER.collect_tests(*ARGS, SCOPE={SOURCE})
            SELF.assertFalse(ERRORS)
            _, ERRORS, _ = RUNNER.collect_tests(*ARGS)
            SELF.assertTrue(any(SECOND in E for E in ERRORS))
            SELF.PLAN["TC-MISSING"] = dict(SELF.PLAN[ID])
            _, ERRORS, _ = RUNNER.collect_tests(*ARGS, SCOPE={SOURCE})
            SELF.assertTrue(any("TC-MISSING" in E for E in ERRORS))

    def test_shared_id_cannot_hide_one_sources_missing_case(SELF):
        SECOND = "tests/common/second.cpp"
        SELF.PLAN[ID]["sources"].append(SECOND)
        SELF.PLAN["TC-SECOND-case"] = {"kind": "Native", "sources": [SECOND], "binding": "Native"}
        SELF.CTEST["tests"].append({"name": "second", "command": ["second-executable"],
                                    "properties": [{"name": "LABELS", "value": ["plan-source:" + SECOND]}]})
        with patch.object(RUNNER, "run_command", side_effect=[(0, f"{ID} binary64\n"),
                                                                (0, "TC-SECOND-case binary64\n")]):
            _, ERRORS, _ = RUNNER.collect_tests(SELF.CTEST, SELF.PLAN, SELF.ROOT, 1, SELF.ROOT)
        SELF.assertTrue(any(f"second: missing source-bound IDs: {ID}" in ERROR for ERROR in ERRORS))

    def test_shared_id_cannot_hide_an_absent_bound_source(SELF):
        SECOND = "tests/common/second.cpp"
        SELF.PLAN[ID]["sources"].append(SECOND)
        _, ERRORS, NOT_SELECTED = SELF.collect(f"{ID} binary64\n")
        SELF.assertTrue(any(SECOND in ERROR and "no source-labeled target" in ERROR for ERROR in ERRORS))
        SELF.assertEqual(NOT_SELECTED, [])

    def test_optional_cmsis_source_requires_explicit_disabled_configuration(SELF):
        OPTIONAL = "tests/unit/math/test_cmsis_dsp_backend.cpp"
        SELF.PLAN[ID]["sources"].append(OPTIONAL)
        CACHE = SELF.ROOT / "CMakeCache.txt"
        for CONTENT in (None, "", "FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND:BOOL=ON\n",
                        "UNRELATED_FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND:BOOL=OFF\n"):
            if CONTENT is None:
                CACHE.unlink(missing_ok=True)
            else:
                CACHE.write_text(CONTENT)
            _, ERRORS, NOT_SELECTED = SELF.collect(f"{ID} binary64\n")
            SELF.assertTrue(any(OPTIONAL in ERROR for ERROR in ERRORS))
            SELF.assertEqual(NOT_SELECTED, [])
        CACHE.write_text("FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND:BOOL=OFF\n")
        TESTS, ERRORS, NOT_SELECTED = SELF.collect(f"{ID} binary64\n")
        SELF.assertEqual(ERRORS, [])
        SELF.assertEqual(len(TESTS), 1)
        SELF.assertEqual(NOT_SELECTED, [{"source": OPTIONAL, "reason": "FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND=OFF"}])

    def test_report_hashes_shared_and_production_headers(SELF):
        HEADER = SELF.ROOT / "include/formal_eskf/scalar/math.hpp"
        SUPPORT = SELF.ROOT / "tests/support/correction_reference.hpp"
        for FILE in (HEADER, SUPPORT):
            FILE.parent.mkdir(parents=True, exist_ok=True)
            FILE.write_text("// first content\n")
        NOT_SELECTED = [{"source": "tests/unit/math/test_cmsis_dsp_backend.cpp",
                         "reason": "FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND=OFF"}]
        with patch.object(RUNNER, "REPO_DIR", SELF.ROOT), \
                patch.object(RUNNER, "PLAN_DIR", SELF.PLAN_DIR), \
                patch.object(RUNNER, "run_command", return_value=(0, "same HEAD and dirty paths\n")):
            RUNNER.write_report(SELF.ROOT, SELF.PLAN, [], [], 1.0, SELF.ROOT, [], True, NOT_SELECTED)
            BEFORE = json.loads((SELF.ROOT / "report.json").read_text())
            for FILE in (HEADER, SUPPORT):
                SELF.assertIn(str(FILE), BEFORE["file_sha256"])
                FILE.write_text("// second content, same dirty path\n")
            RUNNER.write_report(SELF.ROOT, SELF.PLAN, [], [], 1.0, SELF.ROOT, [], True, NOT_SELECTED)
            AFTER = json.loads((SELF.ROOT / "report.json").read_text())
        SELF.assertEqual(BEFORE["head"], AFTER["head"])
        SELF.assertEqual(BEFORE["working_tree"], AFTER["working_tree"])
        SELF.assertEqual(AFTER["not_selected_sources"], NOT_SELECTED)
        SELF.assertEqual(AFTER["results"], [])
        SELF.assertIn(str(Path(RUNNER.__file__).resolve()), AFTER["file_sha256"])
        for FILE in (HEADER, SUPPORT):
            SELF.assertNotEqual(BEFORE["file_sha256"][str(FILE)], AFTER["file_sha256"][str(FILE)])
        SELF.assertIsNone(AFTER["additional_ctest"])

    def test_remaining_ctest_targets_do_not_repeat_planned_targets(SELF):
        INVENTORY = {"tests": [{"name": NAME} for NAME in ("planned", "planned.extra", "replay[0]+(case)")]}
        PLANNED = [{"name": "planned", "profile": PROFILE} for PROFILE in ("binary32", "binary64")]
        (SELF.ROOT / "ctest.xml").write_text(
            '<testsuite><testcase name="planned.extra" status="run"/>'
            '<testcase name="replay[0]+(case)" status="run"/></testsuite>')
        for CODE in (0, 8):
            with patch.object(RUNNER, "run_command", return_value=(CODE, "CTest output\n")) as COMMAND, \
                    contextlib.redirect_stdout(io.StringIO()):
                RESULT = RUNNER.run_remaining_tests(INVENTORY, PLANNED, SELF.ROOT, 10, SELF.ROOT)
            SELF.assertEqual(RESULT["targets"], ["planned.extra", "replay[0]+(case)"])
            SELF.assertEqual(RESULT["exit_code"], CODE)
            SELF.assertEqual(Path(RESULT["log"]).read_text(), "CTest output\n")
            ARGS = COMMAND.call_args.args[0]
            SELF.assertEqual(RESULT["command"], ARGS)
            PATTERN = ARGS[ARGS.index("-R") + 1]
            for NAME in RESULT["targets"]:
                SELF.assertIsNotNone(re.search(PATTERN, NAME))
            for NAME in ("planned", "planned.extra.more", "prefix.replay[0]+(case)"):
                SELF.assertIsNone(re.search(PATTERN, NAME))
            SELF.assertIn("--no-tests=error", ARGS)
            SELF.assertEqual(ARGS[ARGS.index("--timeout") + 1], "10")
        with patch.object(RUNNER, "run_command") as COMMAND, contextlib.redirect_stdout(io.StringIO()):
            SELF.assertIsNone(RUNNER.run_remaining_tests({"tests": [{"name": "planned"}]},
                                                       PLANNED, SELF.ROOT, 10, SELF.ROOT))
            COMMAND.assert_not_called()

    def test_supplemental_targets_follow_the_example_build(SELF):
        CACHE = SELF.ROOT / "CMakeCache.txt"
        CACHE.write_text("FORMAL_ESKF_BUILD_EXAMPLES:BOOL=OFF\n")
        SELF.CTEST["tests"].extend([{"name": "formal_eskf.test_cases.TC-TOOL-test-cases-selection.host"},
                                    {"name": "formal_eskf.tools.test_plan"}])
        SELF.assertFalse(RUNNER.supplemental_gaps(SELF.CTEST, SELF.ROOT))
        CACHE.write_text("FORMAL_ESKF_BUILD_EXAMPLES:BOOL=ON\n")
        SELF.assertEqual(len(RUNNER.supplemental_gaps(SELF.CTEST, SELF.ROOT)), 2)
        SELF.CTEST["tests"].extend([{"name": "formal_eskf.replay_session"}, {"name": "formal_eskf.replay_geodesy"}])
        SELF.assertFalse(RUNNER.supplemental_gaps(SELF.CTEST, SELF.ROOT))
        SELF.CTEST["tests"].append({"name": "formal_eskf.replay_session"})
        SELF.assertTrue(RUNNER.supplemental_gaps(SELF.CTEST, SELF.ROOT))

    def test_successful_ctest_cannot_hide_missing_or_skipped_results(SELF):
        CASE = '<testcase name="replay" status="run"/>'
        FILE = SELF.ROOT / "ctest.xml"
        for XML in (None, "", CASE * 2, CASE.replace("replay", "other"), CASE.replace("run", "disabled"),
                    CASE.replace("/>", "><skipped/></testcase>"), CASE.replace("/>", "><failure/></testcase>")):
            if XML is not None:
                FILE.write_text("<testsuite>" + XML + "</testsuite>")
            with patch.object(RUNNER, "run_command", return_value=(0, "")), contextlib.redirect_stdout(io.StringIO()):
                RESULT = RUNNER.run_remaining_tests({"tests": [{"name": "replay"}]}, [], SELF.ROOT, 1, SELF.ROOT)
                SELF.assertNotEqual(RESULT["exit_code"], 0)

    def test_remaining_ctest_failure_fails_main_and_is_reported(SELF):
        (SELF.ROOT / "CMakeCache.txt").write_text("FORMAL_ESKF_BUILD_EXAMPLES:BOOL=OFF\n")
        TARGETS = ["formal_eskf.test_cases.TC-TOOL-test-cases-selection.host", "formal_eskf.tools.test_plan", "replay"]
        SELF.CTEST["tests"].extend({"name": NAME, "command": ["fixture"]} for NAME in TARGETS)
        RESPONSES = [(0, json.dumps(SELF.CTEST)), (0, f"{ID} binary64\n"),
                     (0, f"RUN {ID} binary64\nPASS {ID} binary64\n"), (8, "Replay failed\n")]
        with patch.object(RUNNER, "REPO_DIR", SELF.ROOT), \
                patch.object(RUNNER, "read_plan", return_value=SELF.PLAN), \
                patch.object(RUNNER, "run_command", side_effect=RESPONSES), \
                patch.object(RUNNER, "write_report") as REPORT, \
                patch.object(sys, "argv", ["verify_tests.py", "--no-build", "--build-dir", str(SELF.ROOT), "--ctest"]), \
                contextlib.redirect_stdout(io.StringIO()):
            SELF.assertEqual(RUNNER.main(), 1)
        SELF.assertEqual(REPORT.call_args.args[-1]["exit_code"], 8)
        SELF.assertEqual(REPORT.call_args.args[-1]["targets"], TARGETS)
        SELF.assertTrue(REPORT.call_args.args[2][0]["passed"])

    def test_ctest_option_rejects_partial_selection(SELF):
        for ARGUMENTS in (["--list"], ["--case", ID]):
            with patch.object(sys, "argv", ["verify_tests.py", "--ctest", *ARGUMENTS]), \
                    contextlib.redirect_stderr(io.StringIO()), SELF.assertRaises(SystemExit) as ERROR:
                RUNNER.main()
            SELF.assertEqual(ERROR.exception.code, 2)

    def test_disabled_missing_and_unresolved_are_not_passes(SELF):
        SELF.CTEST["tests"][0]["properties"].append({"name": "DISABLED", "value": True})
        _, ERRORS, _ = SELF.collect(f"{ID} binary64\n")
        SELF.assertTrue(ERRORS)
        SELF.CTEST["tests"] = []
        _, ERRORS, _ = SELF.collect("")
        SELF.assertTrue(ERRORS)
        SELF.PLAN[ID] = {"kind": "Pending", "sources": [], "binding": "Pending"}
        _, ERRORS, _ = SELF.collect("")
        SELF.assertTrue(any("unresolved" in ERROR for ERROR in ERRORS))
        SELF.PLAN[ID] = {"kind": "Proved", "sources": [], "binding": "Proved: native run"}
        _, ERRORS, _ = SELF.collect("")
        SELF.assertTrue(any("unresolved" in ERROR for ERROR in ERRORS))

    def test_analysis_and_delegation_do_not_become_executable_passes(SELF):
        for KIND in ("Analysis", "Delegated"):
            SELF.PLAN[ID] = {"kind": KIND, "sources": [SOURCE], "binding": KIND + ": owner review"}
            for INVENTORY in (SELF.CTEST, {"tests": []}):
                with patch.object(RUNNER, "run_command", return_value=(0, f"{ID} binary64\n")) as COMMAND:
                    TESTS, ERRORS, _ = RUNNER.collect_tests(INVENTORY, SELF.PLAN, SELF.ROOT, 1, SELF.ROOT)
                COMMAND.assert_not_called()
                SELF.assertEqual(TESTS, [])
                SELF.assertEqual(ERRORS, [])

    def test_explicit_selection_requires_an_executable_for_every_id(SELF):
        for KIND in ("Analysis", "Delegated"):
            REVIEW_ID = "TC-REVIEW-only"
            SELF.PLAN[REVIEW_ID] = {"kind": KIND, "binding": KIND + ": review owner", "sources": []}
            for REQUEST in ([REVIEW_ID], [ID, REVIEW_ID], [ID, "TC-UNKNOWN"]):
                ARGV = ["verify_tests.py"] + [ARG for CASE in REQUEST for ARG in ("--case", CASE)]
                ERROR = io.StringIO()
                with patch.object(RUNNER, "REPO_DIR", SELF.ROOT), \
                        patch.object(RUNNER, "read_plan", return_value=SELF.PLAN), \
                        patch.object(RUNNER, "run_command") as COMMAND, \
                        patch.object(sys, "argv", ARGV), contextlib.redirect_stderr(ERROR):
                    SELF.assertEqual(RUNNER.main(), 2)
                COMMAND.assert_not_called()
                SELF.assertIn(REQUEST[-1], ERROR.getvalue())
                if REVIEW_ID in REQUEST:
                    SELF.assertIn("review owner", ERROR.getvalue())

    def test_analysis_id_cannot_register_as_a_native_case(SELF):
        ANALYSIS_ID = "TC-ANALYSIS-case"
        SELF.PLAN[ANALYSIS_ID] = {"kind": "Analysis", "sources": [SOURCE], "binding": "Analysis"}
        TESTS, ERRORS, _ = SELF.collect(f"{ID} binary64\n{ANALYSIS_ID} binary64\n")
        SELF.assertTrue(any("unbound case " + ANALYSIS_ID in ERROR for ERROR in ERRORS))
        SELF.assertFalse(any(TEST["id"] == ANALYSIS_ID for TEST in TESTS))

    def execute(SELF, TEXT, CODE=0, TIMEOUT=1):
        TEST = {"id": ID, "profile": "binary64", "name": "formal_eskf.fixture", "directory": str(SELF.ROOT),
                "environment": None, "command": [sys.executable, "-c", f"print({TEXT!r});raise SystemExit({CODE})"]}
        return RUNNER.execute_case(TEST, TIMEOUT, SELF.ROOT / "case.log")

    def test_exit_status_and_exact_selected_case_are_both_required(SELF):
        GOOD = f"RUN {ID} binary64\nPASS {ID} binary64"
        SELF.assertTrue(SELF.execute(GOOD)["passed"])
        for TEXT, CODE in ((GOOD, 1), ("", 0), (f"PASS {ID} binary64", 0),
                           (GOOD + "\n" + GOOD, 0), (GOOD + "\nERROR: no assertions", 0),
                           (GOOD + "\nRUN TC-OTHER binary64\nPASS TC-OTHER binary64", 0),
                           (f"RUN {ID} binary64\nFAIL {ID} binary64", 0)):
            SELF.assertFalse(SELF.execute(TEXT, CODE)["passed"])

    def test_cmsis_storage_requires_one_cmsis_build_even_with_other_backends(SELF):
        (SELF.PLAN_DIR / "registrations.md").write_text(
            f"| {SOURCE} | fixture.cmsis_dsp | cmsis | any | * | binary64 |\n")
        (SELF.ROOT / "CMakeCache.txt").write_text(
            "FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND:BOOL=ON\nFORMAL_ESKF_BUILD_EIGEN_BACKEND:BOOL=ON\n")
        TARGET = SELF.CTEST["tests"][0]
        TARGET["name"] += ".cmsis_dsp"
        LABELS = TARGET["properties"][0]["value"]
        LABELS.append("plan-library:formal_eskf::linalg")
        CASE = f"{ID} binary64"
        TESTS, ERRORS, _ = SELF.collect(f"Backend: CMSIS-DSP\nCompiler: GCC\n{CASE}")
        SELF.assertFalse(ERRORS)
        SELF.assertEqual([T["build"] for T in TESTS], [["Backend: CMSIS-DSP", "Compiler: GCC"]])
        for WRONG in (CASE, f"Backend: PX4 matrix\nCompiler: GCC\n{CASE}", f"Backend: CMSIS-DSP\n{CASE}",
                      f"Backend: CMSIS-DSP\nCompiler:  \n{CASE}",
                      f"Backend: CMSIS-DSP\nCompiler: GCC\nCompiler: GCC\n{CASE}"):
            SELF.assertTrue(SELF.collect(WRONG)[1])
        LABELS.pop()
        SELF.assertTrue(SELF.collect(CASE)[1])

    def test_registry_and_case_require_the_selected_build(SELF):
        (SELF.PLAN_DIR / "registrations.md").write_text(
            f"| {SOURCE} | fixture.eigen | backend | any | * | binary64 |\n")
        MARKERS = ["Backend: PX4 matrix", "ESKF_CODEGEN=1", "ESKF_QUAT_APPROX=0",
                   "ESKF_RESET_APPROX=1", "ESKF_MAG_TILT=0", "ESKF_ZUPT=1"]
        CACHE = SELF.ROOT / "CMakeCache.txt"
        CACHE.write_text("FORMAL_ESKF_BUILD_PX4_MATRIX_BACKEND:BOOL=ON\n" +
                         "".join(L.replace("=", ":BOOL=") + "\n" for L in MARKERS[1:]))
        TARGET = SELF.CTEST["tests"][0]
        TARGET["name"] += ".px4_matrix"
        LABELS = TARGET["properties"][0]["value"]
        LABELS.append("plan-library:formal_eskf::runtime")
        CASE = f"{ID} binary64"
        HEADER = MARKERS + ["Compiler: GCC"]
        TESTS, ERRORS, _ = SELF.collect("\n".join(HEADER + [CASE]))
        SELF.assertFalse(ERRORS)
        LOG = "\n".join(HEADER + [f"RUN {CASE}", f"PASS {CASE}"])
        for COMPILER in ("Compiler: Clang", "", "Compiler: GCC\nCompiler: GCC"):
            with SELF.subTest(compiler=COMPILER), patch.object(
                    RUNNER, "run_command", return_value=(0, LOG.replace("Compiler: GCC", COMPILER))):
                SELF.assertFalse(RUNNER.execute_case(TESTS[0], 1, SELF.ROOT / "log")["passed"])
        for LINE in MARKERS:
            WRONG = "Backend: CMSIS-DSP" if LINE == MARKERS[0] else LINE[:-1] + str(1 - int(LINE[-1]))
            for REPLACE in (LINE, WRONG, "", LINE + "\n" + LINE):
                TEXT = "\n".join(HEADER).replace(LINE, REPLACE) + "\n"
                _, ERRORS, _ = SELF.collect(TEXT + CASE)
                SELF.assertEqual(not ERRORS, LINE == REPLACE)
                OUTPUT = TEXT + f"RUN {CASE}\nPASS {CASE}\n"
                with patch.object(RUNNER, "run_command", return_value=(0, OUTPUT)):
                    RESULT = RUNNER.execute_case(TESTS[0], 1, SELF.ROOT / "log")
                    SELF.assertEqual(RESULT["passed"], LINE == REPLACE)

        CACHE.write_text("FORMAL_ESKF_BUILD_PX4_MATRIX_BACKEND:BOOL=ON\n")
        SELF.assertTrue(SELF.collect("\n".join(HEADER + [CASE]))[1])
        LABELS.pop()
        SELF.assertTrue(SELF.collect(CASE)[1])

    def test_missing_program_and_timeout_fail(SELF):
        TEST = {"id": ID, "profile": "binary64", "name": "formal_eskf.fixture", "directory": str(SELF.ROOT),
                "environment": None, "command": [str(SELF.ROOT / "absent")]}
        SELF.assertFalse(RUNNER.execute_case(TEST, 1, SELF.ROOT / "missing.log")["passed"])
        TEST["command"] = [sys.executable, "-c", "import time;time.sleep(5)"]
        RESULT = RUNNER.execute_case(TEST, 0.02, SELF.ROOT / "timeout.log")
        SELF.assertFalse(RESULT["passed"])
        SELF.assertEqual(RESULT["exit_code"], 124)

    def test_display_totals_and_exit_status(SELF):
        OPTIONAL = "tests/unit/math/test_cmsis_dsp_backend.cpp"
        (SELF.ROOT / "CMakeCache.txt").write_text("FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND:BOOL=OFF\n")
        for PASS, MISSING, EXPECTED in ((True, False, 0), (False, False, 1), (True, True, 2)):
            SELF.PLAN[ID]["sources"] = [SOURCE, OPTIONAL]
            if MISSING:
                SELF.PLAN[ID]["sources"].append("tests/common/unregistered.cpp")

            def COMMAND(COMMAND, *_ARGS, **_KWARGS):
                if COMMAND[0] == "ctest":
                    return 0, json.dumps(SELF.CTEST)
                if COMMAND[-1] == "--list":
                    return 0, f"{ID} binary64\n"
                return (0 if PASS else 1), f"RUN {ID} binary64\n{'PASS' if PASS else 'FAIL'} {ID} binary64\n"

            OUTPUT = io.StringIO()
            with patch.object(RUNNER, "REPO_DIR", SELF.ROOT), \
                    patch.object(RUNNER, "read_plan", return_value=SELF.PLAN), \
                    patch.object(RUNNER, "run_command", side_effect=COMMAND), \
                    patch.object(RUNNER, "write_report"), \
                    patch.object(sys, "argv", ["verify_tests.py", "--no-build", "--build-dir", str(SELF.ROOT)]), \
                    contextlib.redirect_stdout(OUTPUT):
                SELF.assertEqual(RUNNER.main(), EXPECTED)
            COLOR = "\033[32;01m" if PASS else "\033[31;01m"
            SELF.assertIn(f"{COLOR}[{'Pass' if PASS else 'Fail'}]\033[0m Status classification (binary64)",
                          OUTPUT.getvalue())
            SELF.assertIn(f"[Not selected] {OPTIONAL}: FORMAL_ESKF_BUILD_CMSIS_DSP_BACKEND=OFF", OUTPUT.getvalue())
            GAP_COLOR = "\033[31;01m" if MISSING else "\033[32;01m"
            SELF.assertIn(f"Execution: \033[32;01m{int(PASS)} passed\033[0m, "
                          f"\033[31;01m{int(not PASS)} failed\033[0m, "
                          f"{GAP_COLOR}{int(MISSING)} registration gaps\033[0m", OUTPUT.getvalue())

    def test_display_name_keeps_backend_and_profile_distinct(SELF):
        for BACKEND, DISPLAY in (("eigen", "Eigen"), ("px4_matrix", "PX4 matrix"), ("cmsis_dsp", "CMSIS-DSP")):
            TEST = {"id": ID, "profile": "binary32", "name": f"formal_eskf.common.contracts.{BACKEND}"}
            SELF.assertEqual(RUNNER.case_label(TEST, SELF.PLAN), f"Status classification ({DISPLAY}, binary32)")


if __name__ == "__main__":
    unittest.main()

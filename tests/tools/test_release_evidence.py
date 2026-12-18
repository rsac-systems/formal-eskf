#!/usr/bin/env python3
"""Exercise archive relocation and rejection using an isolated synthetic test plan."""

import json
from pathlib import Path
import shutil
import sys
import tarfile
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import release_evidence as archive
import run_evidence as local
import verify_tests as native


class ArchiveTests(unittest.TestCase):
    ID = "TC-C-FAILURE-STATUS"

    def setUp(SELF):
        TEMP = tempfile.TemporaryDirectory()
        SELF.addCleanup(TEMP.cleanup)
        SELF.ROOT = Path(TEMP.name) / "source"
        SELF.RUN = SELF.ROOT / "output/evidence/once"
        SELF.DESTINATION = SELF.ROOT.parent / "archive"
        SELF.RUN.mkdir(parents=True)
        PLAN = SELF.ROOT / "docs/spec/verification/tests"
        PLAN.mkdir(parents=True)
        TARGET = "tests/common/test_contracts.cpp"
        (PLAN / "case.md").write_text(
            f"| {SELF.ID} | Frame | C-FAILURE | Inputs | Oracle | Native: [source](../../../../{TARGET}) |\n")
        (PLAN / "registrations.md").write_text(f"| {TARGET} | fixture | host | any | * | binary64 |\n")
        for NAME in ("scripts/run_evidence.py", TARGET):
            FILE = SELF.ROOT / NAME
            FILE.parent.mkdir(parents=True)
            FILE.write_text("sample")
        FILES = [*PLAN.glob("*.md"), SELF.ROOT / TARGET, SELF.ROOT / "scripts/run_evidence.py"]
        with tarfile.open(SELF.RUN / "source.tar", "w") as TAR:
            for FILE in FILES:
                TAR.add(FILE, arcname=FILE.relative_to(SELF.ROOT))
        local.write(SELF.RUN / "source.json", {
            "files": {str(F): local.digest(F) for F in FILES}, "head": "fixture",
            "command": ["verify_tests.py", "--retain", "once"], "kind": "native", "host": {}})
        local.write(SELF.RUN / "tools.json", {K: {"sha256": "a" * 64}
                                             for K in ("python", "cmake", "ctest", "ldd", "ninja")})
        CONFIG = SELF.RUN / "configuration"
        CONFIG.mkdir()
        BUILD = SELF.ROOT / "build"
        TOOLS = ("CMAKE_CXX_COMPILER", "CMAKE_MAKE_PROGRAM", "CMAKE_COMMAND", "CMAKE_CTEST_COMMAND")
        (CONFIG / "CMakeCache.txt").write_text("".join(f"{K}:FILEPATH=/tool/{K}\n" for K in TOOLS))
        for NAME in ("compile_commands.json", "build.ninja", "CTestTestfile.cmake"):
            (CONFIG / NAME).write_text("[]")
        (SELF.RUN / "executables").mkdir()
        EXE = SELF.RUN / "executables/test"
        EXE.write_text("synthetic")
        INPUTS = {str(BUILD / F.name): local.digest(F) for F in CONFIG.iterdir()}
        INPUTS.update({"/tool/" + K: "b" * 64 for K in TOOLS})
        INPUTS[str(BUILD / "test")] = local.digest(EXE)
        local.write(SELF.RUN / "native.json", INPUTS)
        NAME = "formal_eskf.fixture"
        PROGRAM = str(BUILD / "test")
        local.write(SELF.RUN / "ctest.json", {"tests": [
            {"name": NAME, "command": [PROGRAM], "properties": [
                {"name": "LABELS", "value": ["plan-source:" + TARGET]}]}]})
        local.write(SELF.RUN / "selection.json", {"cases": [[NAME, SELF.ID, "binary64"]], "ctest": False})
        (SELF.RUN / f"{NAME}.list.log").write_text(f"{SELF.ID} binary64\n")
        local.write(SELF.RUN / "build.json", native.build_commands(SELF.ROOT, BUILD, 2, True))
        for FILE in ("configure.log", "build.log"):
            (SELF.RUN / FILE).write_text("fixture")
        SELF.LOG = SELF.RUN / "case-0000.log"
        SELF.LOG.write_text(f"RUN {SELF.ID} binary64\nPASS {SELF.ID} binary64\n")
        SELF.CASE = {"target": NAME, "id": SELF.ID, "profile": "binary64", "passed": True, "exit_code": 0,
                     "command": [PROGRAM, "--case", SELF.ID, "--profile", "binary64"], "log": str(SELF.LOG)}
        SELF.REPORT = {"head": "fixture", "working_tree": "", "build_dir": str(BUILD), "build_performed": True,
                       "file_sha256": {}, "plan": native.read_plan(PLAN, SELF.ROOT), "not_selected_sources": [],
                       "errors": [], "additional_ctest": None, "results": [SELF.CASE]}

    def seal(SELF, STATUS=0):
        SELF.CASE["log_sha256"] = local.digest(SELF.LOG)
        local.write(SELF.RUN / "report.json", SELF.REPORT)
        FILE = SELF.RUN / "manifest.json"
        local.write(FILE, {"exit_code": STATUS, "elapsed_ns": 100, "artifacts": local.outputs(SELF.RUN)})
        return archive.pack(SELF.RUN, local.digest(FILE), SELF.DESTINATION)

    def inspect(SELF, DIGEST):
        with archive.verified(SELF.DESTINATION, DIGEST) as (RECORD, _):
            return RECORD

    def test_moved_archive_survives_loss_of_original_tree(SELF):
        DIGEST = SELF.seal()
        shutil.rmtree(SELF.ROOT)
        RECORD = SELF.inspect(DIGEST)
        SELF.assertEqual(RECORD["result"], "pass")
        with SELF.assertRaisesRegex(ValueError, "distinct"):
            archive.compare(RECORD, RECORD)
        for KEY in ("profile", "tools", "host", "result", "revision", "cases", "sources"):
            with SELF.subTest(field=KEY), SELF.assertRaisesRegex(ValueError, "mismatch"):
                archive.compare(RECORD, {**RECORD, "manifest": "different", KEY: "different"})

    def test_inconsistent_index_despite_new_index_digest(SELF):
        DIGEST = SELF.seal()
        INDEX = SELF.DESTINATION / "index.json"
        RECORD = SELF.inspect(DIGEST)
        RECORD["profile"]["type"] = "changed"
        INDEX.write_text(json.dumps(RECORD))
        for EXPECTED in (DIGEST, local.digest(INDEX)):
            with SELF.assertRaises(ValueError):
                SELF.inspect(EXPECTED)

    def test_unregistered_compiler_in_result(SELF):
        SELF.LOG.write_text("Compiler: Clang\n" + SELF.LOG.read_text())
        with SELF.assertRaisesRegex(ValueError, "native log disagrees"):
            SELF.seal()

    def test_substituted_build(SELF):
        (SELF.RUN / "build.json").write_text("[]")
        with SELF.assertRaisesRegex(ValueError, "build commands"):
            SELF.seal()

    def test_substituted_selection_is_rechecked(SELF):
        (SELF.RUN / "selection.json").write_text('{"cases": [], "ctest": false}')
        with SELF.assertRaisesRegex(ValueError, "inventory"):
            SELF.seal()

    def test_missing_or_changed_inputs_invalidate_archive(SELF):
        DIGEST = SELF.seal()
        for NAME in ("native.json", "executables/test", "source.tar", "case-0000.log", "tools.json"):
            FILE = SELF.DESTINATION / "run" / NAME
            DATA = FILE.read_bytes()
            FILE.unlink()
            with SELF.subTest(name=NAME), SELF.assertRaises(ValueError):
                SELF.inspect(DIGEST)
            FILE.write_bytes(DATA + b"changed")
            with SELF.subTest(name=NAME), SELF.assertRaises(ValueError):
                SELF.inspect(DIGEST)
            FILE.write_bytes(DATA)

    def test_failed_assertion_survives_transfer(SELF):
        SELF.CASE.update(exit_code=1, passed=False)
        SELF.LOG.write_text(f"RUN {SELF.ID} binary64\nFAIL [binary64]: example\nFAIL {SELF.ID} binary64\n")
        RECORD = SELF.inspect(SELF.seal(1))
        SELF.assertEqual((RECORD["result"], RECORD["cases"]), ("fail", ["fail"]))

    def test_timeout_is_not_a_counterexample(SELF):
        SELF.CASE.update(exit_code=124, passed=False)
        SELF.LOG.write_text("ERROR: timed out\n")
        RECORD = SELF.inspect(SELF.seal(1))
        SELF.assertEqual((RECORD["result"], RECORD["cases"]), ("incomplete", ["incomplete"]))

    def test_wrong_case_failure_does_not_prove_a_counterexample(SELF):
        SELF.CASE.update(exit_code=1, passed=False)
        SELF.LOG.write_text(f"RUN DIFFERENT binary64\nFAIL [binary64]: example\nFAIL {SELF.ID} binary64\n")
        SELF.assertEqual(SELF.inspect(SELF.seal(1))["cases"], ["incomplete"])

    def test_partial_review_cannot_be_promoted(SELF):
        STEP = {"log": "lean.log", "exit_code": 124, "elapsed_seconds": 10,
                "command": ["verify_lean.sh", "--wfail"]}
        (SELF.RUN / "lean.log").touch()
        (SELF.RUN / "steps.jsonl").write_text(json.dumps(STEP))
        RESULT = archive.review_steps(SELF.RUN, 1, SELF.ROOT)
        SELF.assertEqual(RESULT["stages"], [STEP])
        SELF.assertNotIn("result", RESULT)
        with SELF.assertRaisesRegex(ValueError, "incomplete review"):
            archive.review_steps(SELF.RUN, 0, SELF.ROOT)

    def test_review_distinguishes_tools_from_semantic_gaps(SELF):
        (SELF.RUN / "source.json").write_text(json.dumps({"agent": {"requested_model": "example", "reasoning": "high"}}))
        COMMANDS = [["verify_lean.sh", "--wfail"], ["verify_esbmc.sh", "current"], ["verify_cppcheck.sh"],
                    ["verify_asan.sh"], ["codex", "--model", "example", "-c", 'model_reasoning_effort="high"']]
        STEPS = []
        for NAME, COMMAND in zip(("lean", "esbmc", "cppcheck", "sanitizers", "codex"), COMMANDS):
            LOG = NAME + ".log"
            (SELF.RUN / LOG).touch()
            STEPS.append({"log": LOG, "exit_code": 0, "elapsed_seconds": 2, "command": COMMAND})
        TOOLS = [{"tool": T, "exit_code": 0} for T in ("lean", "esbmc", "cppcheck", "asan_ubsan")]
        local.write(SELF.RUN / "review.json", {"overall": "incomplete", "tool_results": TOOLS})

        def inspect():
            (SELF.RUN / "steps.jsonl").write_text("\n".join(map(json.dumps, STEPS)))
            return archive.review_steps(SELF.RUN, 1, SELF.ROOT)

        SELF.assertNotIn("result", inspect())
        STEPS[1]["exit_code"] = 124
        with SELF.assertRaisesRegex(ValueError, "exit mismatch"):
            inspect()
        COMMANDS[-1][2] = "changed"
        with SELF.assertRaisesRegex(ValueError, "agent request"):
            inspect()

    def test_incomplete_build_has_no_execution_claim(SELF):
        local.write(SELF.RUN / "manifest.json", {"exit_code": 2, "elapsed_ns": 7, "artifacts": local.outputs(SELF.RUN)})
        DIGEST = archive.pack(SELF.RUN, local.digest(SELF.RUN / "manifest.json"), SELF.DESTINATION)
        RECORD = SELF.inspect(DIGEST)
        SELF.assertEqual(RECORD["result"], "incomplete")
        SELF.assertNotIn("cases", RECORD)


if __name__ == "__main__":
    unittest.main()

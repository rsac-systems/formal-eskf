#!/usr/bin/env python3
"""Offline negative controls for documentation structure checks."""

import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

REPO_DIR = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("verify_docs", REPO_DIR / "scripts/verify_docs.py")
CHECKER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CHECKER)
OWNER = "docs/spec/requirements/software/owner.md"
CHILD = "docs/spec/requirements/core/child.md"


class DocumentReferences(unittest.TestCase):
    def setUp(SELF):
        SELF.TEMP = tempfile.TemporaryDirectory()
        SELF.addCleanup(SELF.TEMP.cleanup)
        SELF.REPO = Path(SELF.TEMP.name)
        subprocess.run(["git", "init", "-q", str(SELF.REPO)], check=True)
        SELF.write(OWNER, "# A: Owner\n\n**ID:** `A`\n\n**Status:** Draft\n\n"
                   "## Decomposition\n\n| Child | Behavior |\n|---|---|\n"
                   "| [B](../core/child.md) | Child behavior |\n")
        SELF.write(CHILD, "# B: Child\n\n**ID:** `B`\n\n**Status:** Draft\n\n"
                   "**Parent:** [A](../software/owner.md).\n")
        SELF.write("docs/spec/README.md", "# Specifications\n\n"
                   "[A](requirements/software/owner.md) and [B](requirements/core/child.md).\n")
        SELF.write(CHECKER.MAP_FILE, json.dumps({"outside_review": {"missing_core_bindings": ["B"]}, "requirements": [
            {"id": "A", "references": {"spec": [{"file": OWNER, "symbol": "# A: Owner"}]}}]}))
        SELF.stage()

    def write(SELF, FILE, TEXT):
        PATH = SELF.REPO / FILE
        PATH.parent.mkdir(parents=True, exist_ok=True)
        PATH.write_text(TEXT)

    def stage(SELF):
        subprocess.run(["git", "-C", str(SELF.REPO), "add", "."], check=True)

    def errors(SELF, STAGED=False):
        return "\n".join(CHECKER.review(SELF.REPO, STAGED)[0])

    def test_valid_scope_and_code_examples(SELF):
        SELF.write("README.md", "# Entry\n\n```markdown\n[example](absent.md)\n```\n"
                   "Inline `[[nodiscard]](value)` and [contract](" + OWNER + ").\n")
        SELF.stage()
        SELF.assertEqual(SELF.errors(), "")
        SELF.assertEqual(CHECKER.review(SELF.REPO)[2:], (2, 1))

    def test_test_family_requires_one_allocation_even_when_linked_elsewhere(SELF):
        ROOT = "docs/spec/verification/tests/"
        INDEX = ROOT + "README.md"
        INTRO = "[Guide](runtime/owner.md)\n## Requirement and case allocation\n"
        ROW = "| [Owner](runtime/owner.md) | A |\n"
        SELF.write(ROOT + "runtime/owner.md", "| TC-A-01 | example |")
        SELF.write(ROOT + "other.md", "```markdown\n| TC-A-02 | example |\n```\n")
        SELF.write(INDEX, INTRO)
        SELF.stage()
        SELF.assertIn("expected one allocation", SELF.errors())
        SELF.write(INDEX, INTRO + ROW)
        SELF.assertEqual(SELF.errors(), "")
        SELF.assertIn("expected one allocation", SELF.errors(STAGED=True))
        SELF.write(INDEX, INTRO + ROW + ROW)
        SELF.assertIn("expected one allocation", SELF.errors())

    def test_tool_case_ids_are_unique_across_plans(SELF):
        CASE = "| TC-TOOL-BENCHMARK-08 | condition |"
        SELF.write("docs/spec/verification/a.md", CASE)
        SELF.write("docs/spec/verification/b.md", f"```\n{CASE}\n```\n| See | TC-TOOL-BENCHMARK-08 |")
        SELF.stage()
        SELF.assertEqual(SELF.errors(), "")
        SELF.write("docs/spec/verification/b.md", "|`TC-TOOL-BENCHMARK-08`| other |")
        SELF.assertIn("duplicate tool case TC-TOOL-BENCHMARK-08", SELF.errors())

    def test_existing_untracked_target_does_not_satisfy_link(SELF):
        SELF.write("README.md", "[Untracked](draft.md)\n")
        SELF.stage()
        SELF.write("draft.md", "# Local draft\n")
        SELF.assertIn("absent tracked target", SELF.errors())

    def test_headings_fragments_and_explicit_anchors(SELF):
        SELF.write("README.md", '# Repeated\n\n# Repeated\n\n<a id="fixed"></a>\n'
                   '[Heading](#repeated-1) [Explicit](#fixed)\n')
        SELF.stage()
        SELF.assertEqual(SELF.errors(), "")
        SELF.write("README.md", "# Actual\n\n[Missing](#absent)\n")
        SELF.assertIn("missing anchor", SELF.errors())

    def test_repository_escape_rejected(SELF):
        SELF.write("README.md", "[Outside](../outside.md)\n")
        SELF.stage()
        with SELF.assertRaisesRegex(ValueError, "leaves repository"):
            SELF.errors()

    def test_duplicate_requirement_id_and_missing_status(SELF):
        SELF.write(CHILD, "# A: Collision\n\n**ID:** `A`\n")
        ERRORS = SELF.errors()
        SELF.assertIn("duplicate requirement ID", ERRORS)
        SELF.assertIn("approval status", ERRORS)

    def test_nonreciprocal_allocation(SELF):
        TEXT = (SELF.REPO / OWNER).read_text()
        SELF.write(OWNER, TEXT.replace("| [B](../core/child.md) | Child behavior |", ""))
        SELF.assertIn("missing reciprocal Decomposition", SELF.errors())

    def test_legacy_named_child_allocation(SELF):
        SELF.write(OWNER, "# A: Owner\n\n**ID:** `A`\n\n**Status:** Draft\n\n"
                   "## Required behavior\n\n[B](../core/child.md) owns the child operation.\n")
        SELF.assertEqual(SELF.errors(), "")

    def test_cyclic_parent(SELF):
        TEXT = (SELF.REPO / OWNER).read_text()
        SELF.write(OWNER, TEXT + "\n**Parent:** [B](../core/child.md).\n")
        SELF.assertIn("cyclic Parent", SELF.errors())

    def test_noncanonical_dependency(SELF):
        TEXT = (SELF.REPO / CHILD).read_text()
        SELF.write(CHILD, TEXT + "\n**Uses:** [Index](../../README.md).\n")
        SELF.assertIn("noncanonical Parent/Uses", SELF.errors())

    def test_catalog_omission(SELF):
        SELF.write("docs/spec/README.md", "[A](requirements/software/owner.md)\n")
        SELF.assertIn("missing from requirement catalogs", SELF.errors())

    def test_missing_spec_symbol_and_unknown_scope(SELF):
        DATA = json.loads((SELF.REPO / CHECKER.MAP_FILE).read_text())
        DATA["requirements"][0]["references"]["spec"][0]["symbol"] = "absent symbol"
        DATA["requirements"][0]["id"] = "UNKNOWN"
        SELF.write(CHECKER.MAP_FILE, json.dumps(DATA))
        SELF.assertIn("missing specification binding", SELF.errors())
        SELF.assertIn("unknown requirement", SELF.errors())

    def test_empty_spec_binding(SELF):
        SELF.write(CHECKER.MAP_FILE, json.dumps({"requirements": [
            {"id": "A", "references": {"spec": []}}]}))
        SELF.assertIn("empty specification bindings", SELF.errors())

    def test_outside_review_is_an_exact_partition(SELF):
        DATA = json.loads((SELF.REPO / CHECKER.MAP_FILE).read_text())
        for GROUPS in ({}, {"missing_core_bindings": ["A", "B"]}, {"cross_cutting": ["B"]},
                       {"missing_core_bindings": ["B", "B"]}, {"missing_core_bindings": ["B", "C"]}):
            DATA["outside_review"] = GROUPS
            SELF.write(CHECKER.MAP_FILE, json.dumps(DATA))
            SELF.assertIn("disposition", SELF.errors())

    def test_empty_map_rejected(SELF):
        SELF.write(CHECKER.MAP_FILE, json.dumps({"requirements": []}))
        SELF.assertIn("empty mapped scope", SELF.errors())

    def test_deleted_working_source_is_not_a_valid_target(SELF):
        SELF.write("source.cpp", "// Fixture.\n")
        SELF.write("README.md", "[Source](source.cpp)\n")
        SELF.stage()
        (SELF.REPO / "source.cpp").unlink()
        SELF.assertIn("absent tracked target", SELF.errors())
        SELF.assertEqual(SELF.errors(STAGED=True), "")

    def test_staged_and_working_contents_are_separate(SELF):
        TEXT = (SELF.REPO / OWNER).read_text()
        SELF.write(OWNER, TEXT + "\n[Broken](absent.md)\n")
        SELF.assertIn("absent tracked target", SELF.errors())
        SELF.assertEqual(SELF.errors(STAGED=True), "")
        SELF.stage()
        SELF.write(OWNER, TEXT)
        SELF.assertEqual(SELF.errors(), "")
        SELF.assertIn("absent tracked target", SELF.errors(STAGED=True))


if __name__ == "__main__":
    unittest.main()

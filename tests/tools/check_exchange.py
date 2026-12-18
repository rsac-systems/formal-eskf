#!/usr/bin/env python3
"""Reconcile the RC1 exchange with a real retained snapshot, independent of the current tree."""

import argparse
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from urllib.parse import unquote

from rdflib import Graph, Namespace, RDF

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import exchange_spdx as exchange
from export_spdx import CORE, FILE, SAFETY, serialize
import release_evidence as archive
import run_evidence
import verify_docs
import verify_tests


class ExchangeTests(unittest.TestCase):
    @classmethod
    def setUpClass(CLS):
        CONTEXT = archive.verified(ARGS.archive, ARGS.digest)
        CLS.index, CLS.root = CONTEXT.__enter__()
        CLS.addClassCleanup(CONTEXT.__exit__, None, None, None)
        GRAPH = exchange.exchange(ARGS.archive, CLS.root, CLS.index, ARGS.digest, ARGS.created)
        CLS.data = serialize(GRAPH, ARGS.model)
        CLS.graph = Graph().parse(data=CLS.data, format="nt")
        if set(CLS.graph) != set(GRAPH):
            raise ValueError("lossy serialization")
        CLS.texts = {P.relative_to(CLS.root).as_posix(): P.read_text() for P in CLS.root.rglob("*.md")}

    def names(SELF, TYPE):
        G = SELF.graph
        NAMES = [str(G.value(NODE, CORE.name, any=False)) for NODE in G.subjects(RDF.type, TYPE)]
        SELF.assertEqual(len(NAMES), len(set(NAMES)))
        return set(NAMES)

    def edges(SELF, KIND):
        G = SELF.graph
        for EDGE in G.subjects(CORE.relationshipType, CORE["RelationshipType/" + KIND]):
            START = G.value(EDGE, CORE["from"], any=False)
            for END in G.objects(EDGE, CORE.to):
                yield str(G.value(START, CORE.name)), str(G.value(END, CORE.name))

    def test_requirements_and_dependencies(SELF):
        G = SELF.graph
        IDS = verify_docs.check_requirements(SELF.texts, [])
        PATHS = {V: K for K, V in IDS.items()}
        SELF.assertEqual(SELF.names(CORE.Requirement), IDS.keys())
        for N in G.subjects(RDF.type, CORE.Requirement):
            PATH = IDS[str(G.value(N, CORE.name))]
            SELF.assertEqual(str(G.value(N, CORE.requirementStatement, any=False)), SELF.texts[PATH])
        for FIELD, KIND in (("Parent", "tracedToDetail"), ("Uses", "dependsOn")):
            EXPECTED = set()
            for ID, PATH in IDS.items():
                for REF in verify_docs.links(verify_docs.field(SELF.texts[PATH], FIELD)):
                    OWNER = PATHS[verify_docs.destination(PATH, REF)[0]]
                    EXPECTED.add((OWNER, ID) if FIELD == "Parent" else (ID, OWNER))
            SELF.assertTrue(EXPECTED)
            SELF.assertEqual(set(SELF.edges(KIND)), EXPECTED)

    def test_bindings_and_methods(SELF):
        MAPPING = archive.read(SELF.root / verify_docs.MAP_FILE)
        PLAN = verify_tests.read_plan(SELF.root / "docs/spec/verification/tests", SELF.root)
        DEFS = set(PLAN)
        IMPLEMENTATIONS = set()
        for ROW in MAPPING["requirements"]:
            REFS = ROW["references"]
            for KEY in ("esbmc", "lean"):
                if REFS.get(KEY):
                    DEFS.add(ROW["id"] + "/" + KEY)
            for REF in REFS.get("cpp", []):
                if not REF["file"].startswith("tests/"):
                    IMPLEMENTATIONS.add((ROW["id"], "source/" + REF["file"]))
        SELF.assertEqual(SELF.names(SAFETY.RequirementVerification), DEFS)
        SELF.assertEqual(set(SELF.edges("implementedBy")), IMPLEMENTATIONS)
        SELF.assertEqual({D for _, D in SELF.edges("verifiedBy")}, DEFS)
        SELF.assertEqual(set(SELF.edges("hasTestCase")),
                         {(ID, "source/" + P) for ID, ITEM in PLAN.items() for P in ITEM["sources"]})

    def test_artifacts(SELF):
        G = SELF.graph
        SELF.assertNotIn(str(SELF.root).encode(), SELF.data)
        for NODE in G.subjects(RDF.type, FILE):
            NAME = unquote(str(G.value(NODE, CORE.name)))
            PATH = SELF.root / NAME[7:] if NAME.startswith("source/") else ARGS.archive / NAME
            HASH = G.value(NODE, CORE.verifiedUsing, any=False)
            SELF.assertEqual(str(G.value(HASH, CORE.hashValue, any=False)), run_evidence.digest(PATH))

    def test_safety_lineage_and_assessment_baselines(SELF):
        G = SELF.graph
        FILES = {str(G.value(F, CORE.name)): F for F in G.subjects(RDF.type, FILE)}
        REFERENCES = set(SELF.edges("hasDocumentation"))
        IDS = {P: K for K, P in verify_docs.check_requirements(SELF.texts, []).items()}
        for GROUP in ("fha", "fmea", "fta"):
            BASE = f"docs/analysis/{GROUP}"
            INPUT = BASE + "/inputs.json"
            BASELINE = archive.read(SELF.root / INPUT)["baseline_commit"]
            CASES = [P for P in SELF.texts if P.startswith(BASE + "/cases/")]
            SELF.assertTrue(CASES)
            for CASE in CASES:
                NAME = "source/" + CASE
                NOTE = str(G.value(FILES[NAME], CORE.comment, any=False))
                SELF.assertIn(BASELINE, NOTE)
                SELF.assertIn(Path(CASE).stem.upper(), NOTE)
                SELF.assertIn((NAME, "source/" + INPUT), REFERENCES)
                SELF.assertIn((NAME, "source/" + BASE + "/actions.md"), REFERENCES)
                LINKS = {verify_docs.destination(CASE, L)[0] for L in verify_docs.links(SELF.texts[CASE])}
                SELF.assertEqual({R for R, F in REFERENCES if F == NAME}, {IDS[L] for L in LINKS if L in IDS})
        with SELF.assertRaisesRegex(ValueError, "fault tree"):
            exchange.fault_tree_inputs(SELF.root, "docs/analysis/fta", "0" * 40, set())

    def test_only_observed_results(SELF):
        G = SELF.graph
        REPORT = archive.read(ARGS.archive / "run/report.json")
        EXPECTED = {(f"{R['id']} {R['target']} {R['profile']}", R["id"], "pass", "run/" + Path(R["log"]).name)
                    for R in REPORT["results"]}
        ACTUAL = set()
        for N in G.subjects(RDF.type, SAFETY.EvaluationResult):
            DEF = G.value(N, SAFETY.evaluationBasedOn, any=False)
            NAME = str(G.value(N, CORE.name))
            VALUE = str(G.value(N, SAFETY.evaluation, any=False)).split("/")[-1]
            LOG, = [F for R, F in SELF.edges("hasEvidence") if R == NAME and F.endswith(".log")]
            ACTUAL.add((NAME, str(G.value(DEF, CORE.name)), VALUE, LOG))
        SELF.assertTrue(EXPECTED)
        SELF.assertEqual(ACTUAL, EXPECTED)

    def test_rejected_substitutions(SELF):
        for OLD, NEW in ((b"tracedToDetail", b"dependsOn"), (b"INS.binary64", b"INS.binary32"),
                         (b"3.1.0-RC1", b"3.0.1"), (b"EvaluationResultType/pass", b"EvaluationResultType/fail")):
            with SELF.subTest(old=OLD), SELF.assertRaisesRegex(ValueError, "differs"):
                exchange.compare(SELF.data, SELF.data.replace(OLD, NEW), SELF.index)

    def test_review_or_interruption_adds_no_case_pass(SELF):
        with tempfile.TemporaryDirectory() as TEMP:
            ROOT = Path(TEMP)
            RUN = ROOT / "run"
            RUN.mkdir()
            for NAME in ("source.json", "tools.json", "lean.log", "steps.jsonl"):
                (RUN / NAME).write_text("fixture")
            run_evidence.write(RUN / "manifest.json", {"artifacts": run_evidence.outputs(RUN)})
            for KIND in ("review", "native"):
                DOC = exchange.Document(Namespace("urn:fixture:"), ARGS.created, "fixture", KIND)
                INDEX = {"manifest": run_evidence.digest(RUN / "manifest.json"), "elapsed_ns": 123,
                         "kind": KIND, "exit_code": 2, "result": "incomplete",
                         "stages": [{"log": "lean.log", "exit_code": 0, "elapsed_seconds": 1}]}
                exchange.observations(DOC, ROOT, INDEX, archive.fingerprint(INDEX), {})
                DATA = serialize(DOC.graph, ARGS.model)
                SELF.assertNotIn(b"EvaluationResultType/", DATA)
                SELF.assertIn(b"incomplete", DATA)
                SELF.assertEqual(b"lean.log" in DATA, KIND == "review")
                SELF.assertEqual(exchange.compare(DATA, DATA, INDEX), 2)

    def test_negative_results_round_trip(SELF):
        # A private fixture derived from two copied logs. No original evidence changes.
        with tempfile.TemporaryDirectory() as TEMP:
            BUNDLE = Path(TEMP) / "synthetic"
            RUN = BUNDLE / "run"
            shutil.copytree(ARGS.archive / "run", RUN)
            REPORT = archive.read(RUN / "report.json")
            for ROW, STATUS in zip(REPORT["results"][:2], (1, 124), strict=True):
                LOG = RUN / Path(ROW["log"]).name
                NEW = "FAIL " if STATUS == 1 else "ERROR: timeout "
                LOG.write_text(LOG.read_text().replace("PASS ", NEW))
                ROW.update(exit_code=STATUS, passed=False, log_sha256=run_evidence.digest(LOG))
            (RUN / "report.json").write_text(json.dumps(REPORT))
            (RUN / "manifest.json").write_text(json.dumps(
                {"exit_code": 1, "elapsed_ns": 1, "artifacts": run_evidence.outputs(RUN)}))
            INDEX = archive.describe(RUN, run_evidence.digest(RUN / "manifest.json"), Path(TEMP) / "source")
            SELF.assertEqual(INDEX["cases"][:2], ["fail", "incomplete"])
            run_evidence.write(BUNDLE / "index.json", INDEX)
            DIGEST = run_evidence.digest(BUNDLE / "index.json")
            with archive.verified(BUNDLE, DIGEST) as (CHECKED, ROOT):
                GRAPH = exchange.exchange(BUNDLE, ROOT, CHECKED, DIGEST, ARGS.created)
                DATA = serialize(GRAPH, ARGS.model)
                SELF.assertEqual(exchange.compare(DATA, DATA, CHECKED), 2)
                SELF.assertEqual(DATA.count(b"EvaluationResultType/fail>"), 1)
                SELF.assertEqual(DATA.count(b"EvaluationResultType/inconclusive>"), 1)
                with SELF.assertRaisesRegex(ValueError, "differs"):
                    exchange.compare(DATA, SELF.data, CHECKED)

    def test_missing_or_duplicate_obligation(SELF):
        PATH = "docs/spec/requirements/core/prediction.md"
        for TEXT in ("", SELF.texts[PATH] + "\n**ID:** `E-PRED`\n"):
            TEXTS = dict(SELF.texts)
            TEXTS[PATH] = TEXT
            with SELF.assertRaisesRegex(ValueError, "canonical ID"):
                exchange.requirements(None, SELF.root, TEXTS)


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("archive", type=Path)
    PARSER.add_argument("digest")
    PARSER.add_argument("model", type=Path)
    PARSER.add_argument("created")
    ARGS = PARSER.parse_args()
    unittest.main(argv=[sys.argv[0]], verbosity=2)

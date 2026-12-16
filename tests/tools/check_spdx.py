#!/usr/bin/env python3
"""Opt-in checks against a real sealed run. Never modify the retained files."""

import argparse
from pathlib import Path
import sys
import unittest

from rdflib import Graph, Literal, RDF

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import export_spdx as pilot
from export_spdx import CORE, SAFETY


class ExchangeTests(unittest.TestCase):
    @classmethod
    def setUpClass(CLS):
        CLS.RUN = pilot.evidence.directory(ARGS.run)
        CLS.REPORT = pilot.read_json(CLS.RUN / "report.json")
        CLS.GRAPH = pilot.exchange(CLS.RUN, ARGS.digest, ARGS.created)
        CLS.DATA = pilot.serialize(CLS.GRAPH, ARGS.model)

    def test_round_trip_and_artifacts(SELF):
        G = Graph().parse(data=SELF.DATA, format="nt")
        SELF.assertEqual(set(G), set(SELF.GRAPH))
        SELF.assertNotIn(str(SELF.RUN).encode(), SELF.DATA)
        SELF.assertEqual(len(set(G.subjects(RDF.type, pilot.FILE))), 14)
        for NODE in G.subjects(RDF.type, pilot.FILE):
            PREFIX, NAME = str(G.value(NODE, CORE.name)).split("/", 1)
            BASE = {"run": SELF.RUN, "source": pilot.ROOT}[PREFIX]
            CHECK = G.value(NODE, CORE.verifiedUsing, any=False)
            SELF.assertEqual(str(G.value(CHECK, CORE.hashValue)), pilot.evidence.digest(BASE / NAME))

    def test_scope_and_direction(SELF):
        G = SELF.GRAPH
        REQS = {str(G.value(N, CORE.name)): N for N in G.subjects(RDF.type, CORE.Requirement)}
        SELF.assertEqual(set(REQS), {"SW-CORE", "E-PRED"})
        PRED = REQS["E-PRED"]
        ORIGINAL = pilot.ROOT / "docs/spec/requirements/core/prediction.md"
        SELF.assertEqual(str(G.value(PRED, CORE.requirementStatement)), ORIGINAL.read_text())
        EDGES = {str(G.value(E, CORE.relationshipType)).split("/")[-1]: E
                 for E in G.subjects(RDF.type, CORE.Relationship)}
        SELF.assertEqual(G.value(EDGES["tracedToDetail"], CORE["from"]), REQS["SW-CORE"])
        SELF.assertEqual(G.value(EDGES["tracedToDetail"], CORE.to, any=False), PRED)
        SELF.assertEqual(G.value(EDGES["implementedBy"], CORE["from"]), PRED)
        HEADER = G.value(EDGES["implementedBy"], CORE.to, any=False)
        SELF.assertEqual(str(G.value(HEADER, CORE.name)), "source/include/formal_eskf/eskf/prediction.hpp")
        DEFINITION, = G.subjects(RDF.type, SAFETY.RequirementVerification)
        SELF.assertEqual(G.value(EDGES["verifiedBy"], CORE["from"]), PRED)
        SELF.assertEqual(G.value(EDGES["verifiedBy"], CORE.to, any=False), DEFINITION)
        RESULT, = G.subjects(RDF.type, SAFETY.EvaluationResult)
        SELF.assertEqual(str(G.value(RESULT, CORE.name)), "TC-E-PRED-time-domain formal_eskf.prediction.eigen INS.binary64")
        SELF.assertEqual(G.value(RESULT, SAFETY.evaluationBasedOn), DEFINITION)
        SELF.assertEqual(G.value(RESULT, SAFETY.evaluation), SAFETY["EvaluationResultType/pass"])
        EDGE, = G.subjects(RDF.type, SAFETY.EvidenceRelationship)
        SELF.assertEqual(G.value(EDGE, CORE["from"]), RESULT)
        SELF.assertEqual(G.value(EDGE, CORE.relationshipType), CORE["RelationshipType/hasEvidence"])
        LOG, = [str(G.value(N, CORE.name)) for N in G.objects(EDGE, CORE.to)
                if str(G.value(N, CORE.name)).endswith(".log")]
        LOG_TEXT = (SELF.RUN / LOG.removeprefix("run/")).read_text()
        SELF.assertIn("PASS TC-E-PRED-time-domain INS.binary64", LOG_TEXT)

    def test_independent_profile_graphs(SELF):
        SEEN = set()
        for PROFILE in ("INS.binary32", "INS.binary64", "AHRS.binary32", "AHRS.binary64"):
            GRAPH = pilot.exchange(SELF.RUN, ARGS.digest, ARGS.created, PROFILE)
            G = Graph().parse(data=pilot.serialize(GRAPH, ARGS.model), format="nt")
            RESULT, = G.subjects(RDF.type, SAFETY.EvaluationResult)
            SELF.assertNotIn(RESULT, SEEN)
            SEEN.add(RESULT)
            SELF.assertEqual(str(G.value(RESULT, CORE.name)), f"{pilot.CASE} {pilot.TARGET} {PROFILE}")
            EDGE, = G.subjects(RDF.type, SAFETY.EvidenceRelationship)
            NAMES = {str(G.value(N, CORE.name)) for N in G.objects(EDGE, CORE.to)}
            SELF.assertTrue({"run/tools.json", "run/ctest.json", "run/native.json"} <= NAMES)
            LOG, = [N for N in NAMES if N.endswith(".log")]
            TEXT = (SELF.RUN / LOG.removeprefix("run/")).read_text()
            SELF.assertIn(f"PASS {pilot.CASE} {PROFILE}", TEXT.splitlines())
        with SELF.assertRaisesRegex(ValueError, "unsupported prediction profile"):
            pilot.select_case(SELF.REPORT, pilot.OPTIONS, "", "INS.binary16")

    def test_missing_duplicated_failed_and_wrong_profile(SELF):
        ROW, = [R for R in SELF.REPORT["results"] if (R["id"], R["target"], R["profile"])
                == (pilot.CASE, pilot.TARGET, pilot.DEFAULT_PROFILE)]
        for ROWS in ([], [ROW, ROW], [dict(ROW, profile="AHRS.binary64")],
                     [dict(ROW, target="formal_eskf.prediction.px4_matrix")],
                     [dict(ROW, exit_code=124)], [dict(ROW, passed=False)]):
            with SELF.subTest(rows=ROWS), SELF.assertRaisesRegex(ValueError, "one successful"):
                pilot.select_case(dict(SELF.REPORT, results=ROWS), pilot.OPTIONS, "")
        with SELF.assertRaisesRegex(ValueError, "wrong prediction configuration"):
            pilot.select_case(SELF.REPORT, dict(pilot.OPTIONS, ESKF_QUAT_APPROX=True), "")

    def test_malformed_graph_and_stale_inputs(SELF):
        BROKEN = Graph() + SELF.GRAPH
        RESULT, = BROKEN.subjects(RDF.type, SAFETY.EvaluationResult)
        BROKEN.set((RESULT, SAFETY.evaluation, Literal("pass")))
        BROKEN.remove((RESULT, SAFETY.evaluationBasedOn, None))
        with SELF.assertRaisesRegex(ValueError, "evaluationBasedOn") as ERROR:
            pilot.serialize(BROKEN, ARGS.model)
        SELF.assertIn("EvaluationResultType/pass", str(ERROR.exception))
        with SELF.assertRaisesRegex(ValueError, "pinned"):
            pilot.serialize(SELF.GRAPH, SELF.RUN / "manifest.json")
        with SELF.assertRaisesRegex(ValueError, "digest"):
            pilot.exchange(SELF.RUN, "0" * 64, ARGS.created)


if __name__ == "__main__":
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("run")
    PARSER.add_argument("digest")
    PARSER.add_argument("model", type=Path)
    PARSER.add_argument("created")
    ARGS = PARSER.parse_args()
    unittest.main(argv=[sys.argv[0]], verbosity=2)

#!/usr/bin/env python3
"""Reconcile the RC1 exchange with a real retained snapshot, independent of the current tree."""

import argparse
from pathlib import Path
import sys
import unittest
from urllib.parse import unquote

from rdflib import Graph, RDF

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
        GRAPH = exchange.exchange(CLS.root, CLS.index, ARGS.digest, ARGS.created)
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

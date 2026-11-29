#!/usr/bin/env python3
"""Bounded algebra/validation tests; not tests of physical fault-tree adequacy."""

import copy
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

import check_fta as FTA


def leaf(KIND="undeveloped"):
    return {"kind": KIND, "label": "Fixture predicate", "predicate": "Explicit fixture truth",
            "owner": "Fixture", "limit": "No physical claim"}


def gate(OP, *CHILDREN):
    return {"kind": "gate", "label": "Fixture gate", "predicate": "Fixture output",
            "op": OP, "inputs": list(CHILDREN), "rationale": "Boolean fixture"}


def model(EVENTS, ROOT="TOP"):
    TREE = {KEY: "Fixture" for KEY in ("title", "context", "top_event", "interpretation",
                                     "negative_review", "limits")}
    TREE.update(id="FTA-C001", root=ROOT, requirements=["R-FIXTURE"], actions=["FTA-A01"],
                fmea_reconciliation=[{"id": "FMEA-C001", "nodes": [ROOT], "disposition": ""}])
    return {"format_version": 1, "status": "Draft", "events": EVENTS, "trees": [TREE]}


class FaultTreeChecks(unittest.TestCase):
    def test_shared_cause_is_one_occurrence(self):
        EVENTS = {"AA": leaf(), "BB": leaf(), "COMMON": leaf(),
                  "LEFT": gate("OR", "AA", "COMMON"),
                  "RIGHT": gate("OR", "BB", "COMMON"),
                  "TOP": gate("AND", "LEFT", "RIGHT")}
        RESULT = FTA.evaluate(EVENTS, "TOP")
        self.assertEqual(RESULT["minimal_sets"], [["COMMON"], ["AA", "BB"]])
        self.assertEqual(RESULT["assignments_checked"], 8)

    def test_absorption_removes_redundant_superset(self):
        EVENTS = {"AA": leaf(), "BB": leaf(), "BOTH": gate("AND", "AA", "BB"),
                  "TOP": gate("OR", "AA", "BOTH")}
        self.assertEqual(FTA.evaluate(EVENTS, "TOP")["minimal_sets"], [["AA"]])

    def test_enabling_condition_is_not_assumed_true(self):
        EVENTS = {"FAULT": leaf(), "USE": leaf("condition"), "TOP": gate("AND", "FAULT", "USE")}
        self.assertEqual(FTA.evaluate(EVENTS, "TOP")["minimal_sets"], [["FAULT", "USE"]])
        self.assertFalse(FTA.boolean_value(EVENTS, "TOP", {"FAULT"}))

    def test_distributive_expansion_and_unique_ids(self):
        EVENTS = {ID: leaf() for ID in ("AA", "BB", "CC", "DD")}
        EVENTS.update(LEFT=gate("OR", "AA", "BB"), RIGHT=gate("OR", "CC", "DD"),
                      TOP=gate("AND", "LEFT", "RIGHT"))
        self.assertEqual(FTA.evaluate(EVENTS, "TOP")["minimal_sets"],
                         [["AA", "CC"], ["AA", "DD"], ["BB", "CC"], ["BB", "DD"]])

    def test_exhaustive_oracle_detects_missing_set(self):
        EVENTS = {"AA": leaf(), "BB": leaf(), "TOP": gate("OR", "AA", "BB")}
        with patch.object(FTA, "minimal_sets", return_value=[frozenset(["AA"])]):
            with self.assertRaisesRegex(ValueError, "mismatch"):
                FTA.evaluate(EVENTS, "TOP")

    def test_minimality_check_detects_redundant_term(self):
        EVENTS = {"AA": leaf(), "BB": leaf(), "TOP": gate("OR", "AA", "BB")}
        with patch.object(FTA, "minimal_sets", return_value=[frozenset(["AA", "BB"])]):
            with self.assertRaisesRegex(ValueError, "nonminimal"):
                FTA.evaluate(EVENTS, "TOP")

    def test_invalid_graphs_are_rejected(self):
        GOOD = model({"AA": leaf(), "BB": leaf(), "TOP": gate("AND", "AA", "BB")})
        FTA.validate(GOOD)
        for KIND in ("cycle", "unknown", "unsupported", "duplicate", "orphan"):
            BAD = copy.deepcopy(GOOD)
            if KIND == "cycle":
                BAD["events"]["TOP"]["inputs"] = ["TOP", "BB"]
            elif KIND == "unknown":
                BAD["events"]["TOP"]["inputs"] = ["AA", "MISSING"]
            elif KIND == "unsupported":
                BAD["events"]["TOP"]["op"] = "XOR"
            elif KIND == "duplicate":
                BAD["events"]["TOP"]["inputs"] = ["AA", "AA"]
            else:
                BAD["events"]["UNUSED"] = leaf()
            with self.subTest(KIND=KIND), self.assertRaises(ValueError):
                FTA.validate(BAD)

    def test_limits_fail_instead_of_truncating(self):
        EVENTS = {"AA": leaf(), "BB": leaf(), "TOP": gate("OR", "AA", "BB")}
        with patch.object(FTA, "MAX_LEAVES", 1):
            with self.assertRaisesRegex(ValueError, "limit"):
                FTA.evaluate(EVENTS, "TOP")
        with patch.object(FTA, "MAX_TERMS", 1):
            with self.assertRaisesRegex(ValueError, "limit"):
                FTA.evaluate(EVENTS, "TOP")

    def test_duplicate_json_key_is_not_silently_replaced(self):
        with tempfile.TemporaryDirectory() as DIRECTORY:
            PATH = Path(DIRECTORY) / "duplicate.json"
            PATH.write_text('{"AA": 1, "AA": 2}')
            with self.assertRaisesRegex(ValueError, "duplicate"):
                FTA.load_model(PATH)


if __name__ == "__main__":
    unittest.main()

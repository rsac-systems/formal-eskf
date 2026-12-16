#!/usr/bin/env python3
"""Offline checks of the function baseline, independent of solver execution."""

import json
import sys
from itertools import product
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import review_functions as review


class ReviewTests(unittest.TestCase):
    def setUp(self):
        self.ids = {"E-PRED", "E-STEP"}
        self.ast = {"translation_units": [{"id": "a"}, {"id": "b"}], "functions": []}
        self.bindings = {}
        for name, profile in (("predict#int", "a"), ("predict#double", "b")):
            key = review.ast.digest(name.encode())[:20]
            self.bindings[key] = dict(name="predict", header="eskf/foo", role="direct",
                                      requirements=["E-PRED", "E-STEP"])
            decl = dict(file="include/formal_eskf/eskf/foo.hpp", line=1, definition=True,
                        translation_units=[profile])
            self.ast["functions"].append(dict(id=name, name="predict", signatures=[name], declarations=[decl]))

    def test_overloads_retain_profiles_and_multiple_obligations(self):
        functions, reverse = review.join(self.ast, self.bindings, self.ids)
        self.assertEqual([row["profiles"] for row in functions.values()], [["a"], ["b"]])
        for keys in reverse.values():
            self.assertEqual(keys, list(self.bindings))

    def test_new_removed_and_moved_declarations(self):
        first = next(iter(self.bindings))
        with self.assertRaisesRegex(ValueError, "unbound"):
            review.join(self.ast, {}, self.ids)
        with self.assertRaisesRegex(ValueError, "missing identities"):
            review.join(self.ast, {**self.bindings, "obsolete": {}}, self.ids)
        self.bindings[first]["header"] = "wrong"
        with self.assertRaisesRegex(ValueError, "moved"):
            review.join(self.ast, self.bindings, self.ids)

    def test_baseline_consistency(self):
        mapped, outside = review.catalog()
        self.assertFalse(mapped & outside)
        self.assertTrue(review.read_bindings(review.BASELINE, mapped | outside))

    def test_unknown_requirements_repeated_keys_and_implicit_exclusion(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "mapping"
            row = "eskf/foo\tpredict\t123\tdirect\tE-PRED\n"
            for content in (row + row, row.replace("E-PRED", "BAD"), row.replace("direct", "excluded")):
                path.write_text("\t".join(review.COLUMNS) + "\n" + content)
                with self.assertRaises(ValueError):
                    review.read_bindings(path, self.ids)

    def test_layer_accounting(self):
        references = {r["id"]: r["references"] for r in json.loads(review.TRACE.read_text())["requirements"]}
        expected = {(key, layer) for key, layers in references.items()
                    for layer in ("spec", "cpp", "lean", "esbmc") if not layers[layer]}
        rows = review.layer_gaps(references)
        self.assertEqual({(row["requirement"], row["layer"]) for row in rows}, expected)

    def test_layer_disposition_expires_when_evidence_is_bound(self):
        layers = {key: [{"file": key}] for key in ("spec", "cpp", "lean", "esbmc")}
        references = {"E-PRED": layers}
        header = "requirement\tlayer\tapplicability\tobligation\n"
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "layers.tsv"
            path.write_text(header)
            self.assertEqual(review.layer_gaps(references, path), [])
            layers["esbmc"] = []
            with self.assertRaisesRegex(ValueError, "missing layer"):
                review.layer_gaps(references, path)
            path.write_text(header + "E-PRED\tesbmc\trequired\tCheck the failure frame\n")
            self.assertEqual(len(review.layer_gaps(references, path)), 1)
            layers["esbmc"] = [{"file": "now_bound"}]
            with self.assertRaisesRegex(ValueError, "invalid or duplicate layer"):
                review.layer_gaps(references, path)

    def test_profile_floor(self):
        keys = ("ESKF_QUAT_APPROX", "ESKF_RESET_APPROX", "ESKF_MAG_TILT", "ESKF_CODEGEN")
        def profile(source, bits, **extra):
            macros = dict(zip(keys, bits), **extra)
            args = ["c++", "-DFORMAL_ESKF_TEST_PX4_MATRIX", *(f"-D{k}={v}" for k, v in macros.items())]
            return dict(file=source, compiler="c++ 11", arguments=args, macros=macros)

        units = {bits: profile("tests/core/test_sequence.cpp", bits)
                 for bits in product("01", repeat=4)}
        for flag in "01":
            units[flag] = profile("tests/runtime/session/session.cpp", "0011", ESKF_ZUPT=flag)
        review.check_profiles(units)
        for omitted in units:
            with self.assertRaisesRegex(ValueError, "combinations"):
                review.check_profiles({k: v for k, v in units.items() if k != omitted})

        for key, change in [(next(iter(units)), dict(compiler="c++ 12")),
                            ("0", dict(file="tests/runtime/session/other.cpp")),
                            ("0", dict(arguments=["c++", "-DFORMAL_ESKF_TEST_CMSIS_DSP"])),
                            ("1", dict(arguments=units["1"]["arguments"] + ["-ffast-math"])),
                            ("1", profile(units["1"]["file"], "1011", ESKF_ZUPT="1"))]:
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "combinations"):
                review.check_profiles({**units, key: dict(units[key], **change)})

    def test_rejects_ambiguous_dispositions(self):
        with self.assertRaisesRegex(ValueError, "duplicate function report field"):
            json.loads('{"reviews":[{"result":"GAP","result":"PASS"}]}', object_pairs_hook=review.unique_fields)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "layers.tsv"
            path.write_text("requirement\tlayer\tapplicability\tobligation\tobligation\n")
            with self.assertRaisesRegex(ValueError, "columns"):
                review.layer_gaps({}, path)

    def test_coverage_and_dispositions(self):
        layers = {layer: [{"file": layer}] for layer in ("spec", "cpp", "lean", "esbmc")}
        item = dict(file="header", requirements=["E-PRED"], profiles=["p"])
        queue = dict(fingerprint="v", open_layers=[], functions={"a": item, "b": item}, evidence={**layers, "header": "hash"},
                     references={"E-PRED": layers})
        row = dict(functions=["a", "b"], result="PASS", requirements=["E-PRED"], profiles=["p"],
                   reason="Observed status and unchanged state", evidence=list(queue["evidence"]))

        def validate(*rows, fingerprint="v"):
            return review.validate_report(queue, dict(fingerprint=fingerprint, reviews=list(rows)))

        self.assertEqual(validate(row), 0)
        for decision in ("pending", "required"):
            queue["open_layers"] = [dict(requirement="R-REPLAY-BIAS", layer="lean", applicability=decision)]
            self.assertEqual(validate(row), 2)
            self.assertEqual(validate(dict(row, result="MISMATCH")), 1)
        queue["open_layers"] = []
        for result, code in [("MISMATCH", 1), ("GAP", 2), ("NUMERICAL", 2)]:
            self.assertEqual(validate(dict(row, result=result)), code)
        with self.assertRaisesRegex(ValueError, "stale"):
            validate(row, fingerprint="old")
        for change in (dict(functions=["a"]), dict(functions=["a", "a"]), dict(functions=["a", "unknown"]),
                       dict(profiles=["q"]), dict(requirements=[]), dict(reason=" "), dict(result="SKIP"),
                       dict(evidence=list(layers)), dict(evidence=["header"]), dict(evidence=["wrong"])):
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate(dict(row, **change))
        layers["lean"] = []
        for result in ("PASS", "NUMERICAL"):
            with self.assertRaisesRegex(ValueError, "mapped layer"):
                validate(dict(row, result=result))
        self.assertEqual(validate(dict(row, result="GAP", evidence=["header"])), 2)
        self.assertEqual(validate(dict(row, result="MISMATCH", functions=["a"]),
                                  dict(row, result="GAP", functions=["b"])), 1)


if __name__ == "__main__":
    unittest.main()

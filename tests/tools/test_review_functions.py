#!/usr/bin/env python3
"""Offline checks of the function baseline, independent of solver execution."""

import sys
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


if __name__ == "__main__":
    unittest.main()

"""Check physical benchmark split manifests without opening any recording or truth file."""

import argparse
import hashlib
import json
import math
import re
from fractions import Fraction
from pathlib import Path

from score import require

SPLITS = {"calibration", "development", "regression", "validation"}
CAPABILITIES = {"tilt", "heading", "horizontal_position", "vertical_position",
                "horizontal_velocity", "vertical_velocity"}
RECORD_EVIDENCE = {"rights", "profile", "calibration", "timing", "frames", "diversity"}
CLAIM_EVIDENCE = {"independence", "mask", "uncertainty", "criteria"}


def peak_decision(ERROR, UNCERTAINTY, LIMIT, *, INCLUSIVE):
    """Compare a nonnegative peak and a uniform absolute bound in the same units."""
    require(type(INCLUSIVE) is bool, "Specify the comparison boundary")
    for V in (ERROR, UNCERTAINTY, LIMIT):
        if V is not None:
            require(type(V) in (float, int) and math.isfinite(V) and V >= 0, "Invalid peak or bound")
    if None in (ERROR, UNCERTAINTY, LIMIT):
        return "inconclusive"
    # Avoid rounding a straddling interval onto the accepted endpoint.
    E, U, L = map(Fraction, (ERROR, UNCERTAINTY, LIMIT))
    LOW, HIGH = max(0, E - U), E + U
    if HIGH < L or (INCLUSIVE and HIGH == L):
        return "pass"
    if LOW > L or (not INCLUSIVE and LOW == L):
        return "fail"
    return "inconclusive"


def unique_fields(PAIRS):
    RESULT = {}
    for K, V in PAIRS:
        require(K not in RESULT, f"Duplicate field: {K}")
        RESULT[K] = V
    return RESULT


def sha256(VALUE):
    require(isinstance(VALUE, str) and re.fullmatch("[a-f0-9]{64}", VALUE), "Expected lowercase SHA-256")
    return VALUE


def lineage(HASHES):
    require(isinstance(HASHES, list) and HASHES, "Missing signal lineage")
    RESULT = {sha256(H) for H in HASHES}
    require(len(RESULT) == len(HASHES), "Repeated signal fingerprint")
    return RESULT


def missing(RECORD, FIELDS):
    require(isinstance(RECORD, dict) and set(RECORD) == FIELDS, "Invalid evidence fields")
    for PIN in RECORD.values():
        if PIN is not None:
            sha256(PIN)
    return sorted(K for K in FIELDS if RECORD[K] is None)


def inspect_manifest(RECORDS):
    """Allocate whole experiments and their derivatives. Hash agreement cannot establish independence."""
    require(isinstance(RECORDS, list) and RECORDS, "Expected a nonempty recording inventory")
    PARTITIONS = {}
    GAPS = {}
    for R in RECORDS:
        require(isinstance(R, dict) and set(R) == {"id", "revision", "family", "split", "inputs", "claims",
                                                   "evidence", "exposed"}, "Invalid recording fields")
        for KEY in ("id", "revision", "family"):
            V = R[KEY]
            require(isinstance(V, str) and V and V.strip() == V, f"Invalid {KEY}")
        ID, SPLIT = R["id"], R["split"]
        require(ID not in GAPS, f"Duplicate recording: {ID}")
        require(isinstance(SPLIT, str) and SPLIT in SPLITS, "Unknown partition")
        require(type(R["exposed"]) is bool, "Missing exposure declaration")
        require(SPLIT != "validation" or not R["exposed"], f"Exposed validation recording: {ID}")
        require(isinstance(R["inputs"], dict) and R["inputs"], "Missing estimator inputs")
        INPUTS = set()
        for NAME, HASHES in R["inputs"].items():
            require(isinstance(NAME, str) and NAME.strip(), "Missing signal name")
            INPUTS.update(lineage(HASHES))

        CLAIMS = R["claims"]
        require(isinstance(CLAIMS, dict) and CLAIMS and CLAIMS.keys() <= CAPABILITIES, "Invalid capabilities")
        COMMON = missing(R["evidence"], RECORD_EVIDENCE)
        GAPS[ID] = {}
        ALL = INPUTS.copy()
        for NAME, CLAIM in CLAIMS.items():
            require(isinstance(CLAIM, dict) and set(CLAIM) == {"reference", "evidence"}, "Invalid claim")
            OPEN = COMMON + missing(CLAIM["evidence"], CLAIM_EVIDENCE)
            if CLAIM["reference"] is None:
                OPEN.append("reference")
            else:
                REFERENCE = lineage(CLAIM["reference"])
                ALL.update(REFERENCE)
                if REFERENCE & INPUTS:
                    OPEN.append("shared input/reference lineage")
            if OPEN:
                GAPS[ID][NAME] = OPEN

        # Shared raw channels, derived products and sibling vehicles cannot cross splits.
        for KEY in ["family:" + R["family"], *sorted(ALL)]:
            OWNER = PARTITIONS.setdefault(KEY, SPLIT)
            require(OWNER == SPLIT, f"Recording family or signal crosses splits: {ID}")
    return GAPS


def inventory(DATA, PIN=None):
    DIGEST = hashlib.sha256(DATA).hexdigest()
    if PIN is not None:
        require(DIGEST == sha256(PIN), "Manifest differs from the frozen digest")
    RECORDS = json.loads(DATA, object_pairs_hook=unique_fields)
    GAPS = inspect_manifest(RECORDS)
    return {"sha256": DIGEST, "pinned": PIN is not None, "gaps_by_recording": GAPS}


def main():
    PARSER = argparse.ArgumentParser(description=__doc__)
    PARSER.add_argument("manifest", type=Path)
    PARSER.add_argument("--sha256", help="digest retained outside the candidate checkout")
    ARGS = PARSER.parse_args()
    try:
        RESULT = inventory(ARGS.manifest.read_bytes(), ARGS.sha256)
    except (ValueError, OSError) as ERROR:
        PARSER.exit(1, f"Invalid inventory: {ERROR}\n")
    print(json.dumps(RESULT, sort_keys=True, indent=2))
    if not RESULT["pinned"] or any(RESULT["gaps_by_recording"].values()):
        return 2
    print("Pinned metadata complete. Evidence content and independence require separate review.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

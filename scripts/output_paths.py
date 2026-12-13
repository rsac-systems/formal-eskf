"""Validate all destinations before a local tool publishes its first artifact."""

import json


def check_outputs(ROOT, TARGETS, AREA="esbmc", *, MANIFEST=None):
    """Allow dedicated output trees or external scratch space, without following links."""
    ROOT = ROOT.resolve()
    EXISTING = False
    for TARGET in TARGETS:
        PATH = TARGET.absolute()
        if PATH.is_symlink() or any(PARENT.is_symlink() for PARENT in PATH.parents):
            raise ValueError(f"verification output must not use symlinks or hardlinks: {TARGET}")
        if PATH.exists() and (not PATH.is_file() or PATH.stat().st_nlink != 1):
            raise ValueError(f"verification output must not use symlinks or hardlinks or non-files: {TARGET}")
        PATH = PATH.resolve()
        if PATH.is_relative_to(ROOT) and ROOT / "output" / AREA not in PATH.parents:
            raise ValueError(f"output must not replace production or proof sources: {TARGET}")
        EXISTING |= PATH.exists()
    if not EXISTING:
        return
    if MANIFEST is not None and MANIFEST.is_file():
        RECORD = json.loads(MANIFEST.read_text())
        if isinstance(RECORD, dict) and RECORD.get("generator_sha256") and RECORD.get("source_sha256"):
            return
    raise ValueError("output already exists without a verification manifest, choose a fresh destination")

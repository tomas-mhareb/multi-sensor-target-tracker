"""The test plan is checked like code: a requirement without a test, a test ID used
but never defined, or a reference to a test that does not exist fails here.

Without this, docs/test-plan.md would drift the way hand-copied test counts did: each
line true when written, quietly false a few commits later.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
PLAN = (ROOT / "docs" / "test-plan.md").read_text()
REQUIREMENTS = (ROOT / "docs" / "requirements.md").read_text()

TEST_ID = re.compile(r"TEST-[A-Z0-9]+-\d{3}")
REQUIREMENT_ID = re.compile(r"\*\*((?:SYS|CON)-\d{3})\*\*")


def _section(text: str, heading: str) -> str:
    start = text.index(heading)
    end = text.find("\n## ", start + len(heading))
    return text[start : end if end != -1 else len(text)]


CATALOGUE = _section(PLAN, "## 3. Test catalogue")
MATRIX = _section(PLAN, "## 4. Traceability")
DEFINED = {
    match.group(1)
    for match in re.finditer(r"^\| (TEST-[A-Z0-9]+-\d{3}) \|", CATALOGUE, re.MULTILINE)
}
TRACED = {
    match.group(1): set(TEST_ID.findall(match.group(2)))
    for match in re.finditer(r"^\| ((?:SYS|CON)-\d{3}) \|[^|]*\|([^|]*)\|", MATRIX, re.MULTILINE)
}
REFERENCES = sorted(
    set(re.findall(r"`((?:python/tests|tests/unit|scripts|\.github)/[^`\s]+)`", CATALOGUE))
)


def test_every_requirement_is_traced_to_at_least_one_test():
    required = set(REQUIREMENT_ID.findall(REQUIREMENTS))
    assert len(required) >= 20, "the requirement IDs were not found; has the format changed?"
    missing = sorted(required - {r for r, tests in TRACED.items() if tests})
    assert not missing, f"requirements with no test ID: {missing}"


def test_the_plan_traces_no_requirement_that_does_not_exist():
    unknown = sorted(set(TRACED) - set(REQUIREMENT_ID.findall(REQUIREMENTS)))
    assert not unknown, f"traced but not in requirements.md: {unknown}"


def test_every_traced_test_id_is_defined_and_every_defined_id_is_unique():
    used = set().union(*TRACED.values())
    assert not sorted(used - DEFINED), "used in the matrix but not in the catalogue"
    rows = re.findall(r"^\| (TEST-[A-Z0-9]+-\d{3}) \|", CATALOGUE, re.MULTILINE)
    assert len(rows) == len(set(rows)), "a test ID is defined twice"


@pytest.mark.parametrize("reference", REFERENCES)
def test_every_named_test_exists(reference):
    path, _, name = reference.partition("::")
    if " " in path:  # e.g. ".github/workflows/ci.yml (sanitizer ...)"
        path = path.split(" ")[0]
    assert (ROOT / path).is_file(), f"{path} does not exist"
    if name:
        source = (ROOT / path).read_text()
        assert re.search(rf"^def {re.escape(name)}\(", source, re.MULTILINE), (
            f"{path} has no test named {name}"
        )


def test_the_checker_found_the_references_it_should():
    """Guard against a regex that silently matches nothing and so passes everything."""
    assert len(DEFINED) >= 25
    assert len(REFERENCES) >= 40
    assert any("::" in reference for reference in REFERENCES)

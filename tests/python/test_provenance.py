import copy

import pytest

from legowalkers_sim.bridge import write_json
from legowalkers_sim.errors import AdapterError
from legowalkers_sim.provenance import CampaignCarry, ImportedFounder, classify_parents, parse_upgrade, read_upgrade


@pytest.fixture
def metadata(tmp_path):
    return {"schemaVersion": 1, "sourceArchive": str(tmp_path / "previous"),
            "parents": [{"seed": "neighborhood-1", "sourceBirth": 2, "sourceDesign": "a" * 64}]}


def test_legacy_upgrade_defaults_preserve_original_source_and_measurement_semantics(tmp_path, metadata):
    assert read_upgrade(tmp_path) is None
    write_json(tmp_path / "upgrade.json", metadata)
    provenance = read_upgrade(tmp_path)
    parent, = provenance.parents
    assert parent.source.archive == provenance.source_archive == tmp_path / "previous"
    assert parent.source.birth == 2 and parent.source_design == parent.target_design == "a" * 64
    assert parent.historical_measurement and parent.founder is parent.portable_seed is None
    source, = classify_parents(provenance, [{"id": "v0001", "archive": str(tmp_path / "previous")}])
    assert isinstance(source, CampaignCarry) and source.version == "v0001"


def test_import_and_subsequent_carry_are_distinct_even_with_preserved_portable_provenance(tmp_path, metadata):
    row, = metadata["parents"]
    row.update(sourceArchive=str(tmp_path / "external"), historicalMeasurement=False,
               founder=[str(tmp_path / "external"), 2],
               portableSeed={"id": "jansen-four", "label": "Four-leg Jansen", "node": "c" * 32})
    imported, = classify_parents(parse_upgrade(metadata),
                                [{"id": "v0001", "archive": str(tmp_path / "previous")}])
    assert isinstance(imported, ImportedFounder) and imported.seed.identifier == "jansen-four"
    assert imported.parent.source == imported.parent.founder
    assert not imported.parent.historical_measurement
    row.update(sourceArchive=str(tmp_path / "registered/../previous"), sourceBirth=3, targetDesign="b" * 64)
    carried, = classify_parents(parse_upgrade(metadata),
                               [{"id": "v0002", "archive": str(tmp_path / "previous")}])
    assert isinstance(carried, CampaignCarry) and carried.version == "v0002"
    assert carried.parent.source.birth == 3 and carried.parent.target_design == "b" * 64
    assert carried.parent.founder == imported.parent.founder


def test_foreign_archive_does_not_become_a_portable_founder_without_explicit_provenance(metadata):
    with pytest.raises(AdapterError, match="carry-forward source is not registered"):
        classify_parents(parse_upgrade(metadata), [])


@pytest.mark.parametrize(("field", "value"), [
    ("sourceBirth", True), ("sourceBirth", 0), ("sourceDesign", "not-a-genotype"),
    ("targetDesign", None), ("sourceArchive", 42), ("historicalMeasurement", "false"),
    ("founder", ["archive", False]),
    ("portableSeed", {"id": "example", "label": "Example", "node": "../wrong"}),
])
def test_invalid_parent_metadata_is_rejected_at_the_owner_boundary(metadata, field, value):
    metadata["parents"][0][field] = value
    with pytest.raises(AdapterError, match="Invalid upgrade provenance"):
        parse_upgrade(metadata)


@pytest.mark.parametrize("change", [{"schemaVersion": 2}, {"schemaVersion": True}, {"parents": {}}])
def test_unsupported_upgrade_dto_is_not_treated_as_an_empty_history(metadata, change):
    metadata.update(change)
    with pytest.raises(AdapterError, match="Invalid upgrade provenance"):
        parse_upgrade(metadata)


@pytest.mark.parametrize(("source_design", "target_design"), [("a" * 64, "b" * 64), ("b" * 64, "a" * 64)])
def test_ambiguous_designs_and_version_registration_are_rejected(metadata, source_design, target_design):
    other = copy.deepcopy(metadata["parents"][0])
    other.update(seed="neighborhood-2", sourceBirth=3, sourceDesign=source_design, targetDesign=target_design)
    metadata["parents"].append(other)
    with pytest.raises(AdapterError, match="duplicate seed, source design or target design"):
        parse_upgrade(metadata)
    metadata["parents"].pop()
    versions = [{"id": identifier, "archive": metadata["sourceArchive"]} for identifier in ("v0001", "v0002")]
    with pytest.raises(AdapterError, match="ambiguously registered"):
        classify_parents(parse_upgrade(metadata), versions)
    versions[1] = {"id": "v0001", "archive": metadata["sourceArchive"] + "-other"}
    with pytest.raises(AdapterError, match="ambiguously registered"):
        classify_parents(parse_upgrade(metadata), versions)


def test_corrupt_json_reports_provenance_error_instead_of_missing_history(tmp_path):
    (tmp_path / "upgrade.json").write_text("{")
    with pytest.raises(AdapterError, match="Cannot read upgrade provenance"):
        read_upgrade(tmp_path)

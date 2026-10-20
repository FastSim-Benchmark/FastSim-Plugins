"""Bounded directory discovery preserves logical asset identity."""
import json

import pytest

from fastsim_plugin_mission.evaluation.asset_catalog import AssetCatalog


class ListingStore:
    def __init__(self, keys):
        self.keys = keys
        self.prefixes = []

    def get_paginator(self, operation):
        assert operation == "list_objects_v2"
        return self

    def paginate(self, *, Bucket, Prefix):
        assert Bucket == "bucket"
        self.prefixes.append(Prefix)
        yield {"Contents": [dict(Key=key, Size=1) for key in self.keys if key.startswith(Prefix)]}


def catalog(tmp_path, store, **extra):
    return AssetCatalog(dict(root_uri="s3://bucket/store/", cache_directory=str(tmp_path / "cache"), **extra),
                        source_uri="s3://bucket/store/run.yaml", base=tmp_path, client=store)


def test_prefixes_are_ordered_deduplicated_and_paths_remain_library_relative(tmp_path):
    store = ListingStore(["store/robots/G2/unit.urdf", "store/tasks/one.yaml", "store/results/many.fsr"])
    assets = catalog(tmp_path, store, listing_prefixes=["tasks/", "robots/G2", "robots/G2//", "tasks"])
    assert store.prefixes == ["store/tasks/", "store/robots/G2/"]
    assert [row["path"] for row in assets.records] == ["tasks/one.yaml", "robots/G2/unit.urdf"]
    assert assets.find("robots/G2/unit.urdf")["uri"] == "s3://bucket/store/robots/G2/unit.urdf"
    with pytest.raises(FileNotFoundError):
        assets.find("unit.urdf")
    assert json.loads(assets.inventory.read_text())["listing_prefixes"] == ["tasks/", "robots/G2/"]


def test_content_addressed_logical_path_is_unchanged_by_listing_prefix(tmp_path):
    key = "store/.objects/release/" + "a" * 64 + "/robots/unit.urdf"
    assets = catalog(tmp_path, ListingStore([key]), listing_prefixes=[".objects/release/"])
    assert assets.find("robots/unit.urdf")["sha256"] == "a" * 64


def test_overlapping_prefixes_deduplicate_uris_under_one_global_object_limit(tmp_path):
    store = ListingStore(["store/a/root.bin", "store/a/sub/child.bin"])
    assets = catalog(tmp_path, store, listing_prefixes=["a/", "a/sub/"], max_objects=2)
    assert len(assets.records) == 2
    assert store.prefixes == ["store/a/", "store/a/sub/"]
    store = ListingStore(["store/a/one.bin", "store/b/two.bin"])
    with pytest.raises(ValueError, match="across configured roots and prefixes"):
        catalog(tmp_path, store, listing_prefixes=["a/", "b/"], max_objects=1)


def test_prefix_inventory_identity_prevents_offline_cache_scope_confusion(tmp_path):
    store = ListingStore(["store/a/one.bin", "store/b/two.bin"])
    first = catalog(tmp_path, store, listing_prefixes=["a/"])
    equivalent = catalog(tmp_path, store, listing_prefixes=["a", "a/"], offline=True)
    assert first.inventory == equivalent.inventory
    with pytest.raises(ValueError, match="previously verified"):
        catalog(tmp_path, store, listing_prefixes=["b/"], offline=True)
    second = catalog(tmp_path, store, listing_prefixes=["b/"])
    whole = catalog(tmp_path, store)
    assert len({first.inventory, second.inventory, whole.inventory}) == 3
    assert store.prefixes[-1] == "store/" and len(whole.records) == 2


@pytest.mark.parametrize("prefixes", [[], None, "assets/", [""], ["../escape/"], ["a/../../escape/"],
                                     ["/absolute/"], ["s3://other/private/"], ["a\\escape/"], ["./assets/"],
                                     ["assets/?query=1"], ["assets/#fragment"], [1]])
def test_unsafe_or_ambiguous_listing_prefixes_are_rejected_before_network(tmp_path, prefixes):
    store = ListingStore([])
    with pytest.raises(ValueError):
        catalog(tmp_path, store, listing_prefixes=prefixes)
    assert store.prefixes == []


def test_store_cannot_return_unrequested_directory_objects(tmp_path):
    store = ListingStore([])
    store.paginate = lambda **kwargs: [{"Contents": [dict(Key="store/private/secret.bin", Size=1)]}]
    with pytest.raises(ValueError, match="outside its configured prefix"):
        catalog(tmp_path, store, listing_prefixes=["assets/"])

"""Offline source-freezing and native schema compatibility checks."""
from contextlib import redirect_stderr
from datetime import datetime, timezone
import importlib.util
import io
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("four_task_batch_generator", ROOT / "generate_batch.py")
generator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(generator)


class FakeS3:
    def __init__(self, objects):
        self.objects = objects
        self.get_calls = []

    def get_paginator(self, name):
        assert name == "list_objects_v2"
        return self

    def paginate(self, *, Bucket, Prefix):
        rows = []
        for uri, raw in self.objects.items():
            bucket, key = generator.s3_key(uri)
            if bucket == Bucket and key.startswith(Prefix):
                rows.append(dict(Key=key, Size=len(raw), ETag='"'+generator.digest(raw)+'"',
                                 LastModified=datetime(2026, 1, 1, tzinfo=timezone.utc)))
        yield {"Contents": list(reversed(rows))}

    def head_object(self, *, Bucket, Key):
        raw = self.objects[f"s3://{Bucket}/{Key}"]
        return dict(ContentLength=len(raw), ETag='"'+generator.digest(raw)+'"',
                    LastModified=datetime(2026, 1, 1, tzinfo=timezone.utc))

    def get_object(self, *, Bucket, Key, IfMatch):
        uri = f"s3://{Bucket}/{Key}"
        raw = self.objects[uri]
        assert IfMatch == '"'+generator.digest(raw)+'"'
        self.get_calls.append(uri)
        return dict(Body=io.BytesIO(raw), ETag=IfMatch)


class GeneratorTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.rpl = self.root / "rpl"
        self.installed = self.rpl / generator.EXAMPLES_FROM_RPL
        shutil.copytree(ROOT / "models", self.installed / "models")
        self.checkpoint = self.root / "checkpoint"
        self.checkpoint.mkdir()
        self.urdf = self.root / "model.urdf"
        self.urdf.write_text("inference-resource-placeholder")
        self.ik = self.root / "ik"
        self.ik.mkdir()
        self.objects = {
            f"s3://example/source/layout_{i:03d}/appearance_00.yaml":
            (f"schema: fastsim/2\nname: source-{i}\nscenario:\n  scene: {{}}\n").encode()
            for i in range(6)
        }
        self.client = FakeS3(self.objects)

    def tearDown(self):
        self.temporary.cleanup()

    def args(self, *extra):
        return generator.parser().parse_args([
            "--task", "cosmetics", "--source-prefix", "s3://example/source/", "--count", "3",
            "--repository-root", str(self.rpl), "--model-python", sys.executable,
            "--sdk-python", sys.executable, "--checkpoint-cache", str(self.checkpoint),
            "--urdf", str(self.urdf), "--ik-config-directory", str(self.ik),
            "--data-service", "https://cloud.invalid", "--asset-library", "benchmark-assets",
            "--bundle-directory", str(self.root / "bundle"),
            "--output-directory", str(self.root / "results" / "run001"), *extra])

    def test_prefix_is_frozen_before_get_and_original_bytes_retained(self):
        args = self.args()
        original_get = self.client.get_object

        def get(**kwargs):
            self.assertTrue((args.bundle_directory / "selection.json").is_file())
            return original_get(**kwargs)

        with patch.object(self.client, "get_object", side_effect=get):
            path = generator.generate(args, client=self.client)
        frozen = json.loads((path.parent / "selection.json").read_text())
        manifest = json.loads((path.parent / "sources.json").read_text())
        self.assertEqual(frozen["population_count"], 6)
        self.assertEqual(frozen["count"], 3)
        self.assertFalse(frozen["source_selection_uses_scores_or_parse_results"])
        self.assertEqual(len(set(self.client.get_calls)), 3)
        for row in manifest["files"]:
            self.assertEqual((path.parent / row["local"]).read_bytes(), self.objects[row["uri"]])
            self.assertEqual(row["sha256"], generator.digest(self.objects[row["uri"]]))

    def test_generated_batch_declares_current_grasp_scoring_without_changing_model_entry(self):
        model, selection = generator.model_selection("cosmetics", self.rpl)
        entry_before = (self.rpl / selection["uri"]).read_bytes()
        batch = yaml.safe_load(generator.generate(self.args(), client=self.client).read_bytes())
        self.assertEqual(batch["scoring"]["decomposition"], "semantic_tasks")
        self.assertEqual(batch["scoring"]["grasp_overrides"], {
            "position_tolerance_m": 0.05,
            "rotation_tolerance_rad": 0.5235987755982988,
            "stability_duration_s": 0.75,
        })
        self.assertEqual((self.rpl / selection["uri"]).read_bytes(), entry_before)
        self.assertEqual(batch["rpl_inference"], selection)
        self.assertNotIn("ik_position_tolerance_m", batch["rpl_runtime"])

    def test_sampling_is_sorted_seeded_without_replacement(self):
        rows = generator.inventory(self.client, "s3://example/source/")
        first = generator.select(rows, 5, 20261023, "cosmetics", explicit_list=False)
        second = generator.select(rows, 5, 20261023, "cosmetics", explicit_list=False)
        self.assertEqual(first, second)
        self.assertEqual(len({r["uri"] for r in first}), 5)
        self.assertEqual([r["uri"] for r in rows], sorted(self.objects))

    def test_venv_python_symlinks_are_preserved_for_model_and_sdk(self):
        args = self.args()
        for field in ("model_python", "sdk_python"):
            interpreter = self.root / field / "bin/python"
            interpreter.parent.mkdir(parents=True)
            interpreter.symlink_to(Path(sys.executable).resolve())
            self.assertTrue(interpreter.is_symlink())
            setattr(args, field, interpreter)
        batch = yaml.safe_load(generator.generate(args, client=self.client).read_bytes())
        for field in ("model_python", "sdk_python"):
            expected = str(getattr(args, field).absolute())
            self.assertEqual(batch["rpl_runtime"][field], expected)
            self.assertNotEqual(batch["rpl_runtime"][field], str(getattr(args, field).resolve()))

    def test_native_project_and_worker_oss_library_mode_loads_original_schema(self):
        from fastsim_plugin_mission.evaluation.batch_config import load_config

        args = self.args()
        project = self.root / ".fastsim/project.yaml"
        project.parent.mkdir()
        raw = b"schema: fastsim-project/1\ninstalled_packages: true\n"
        project.write_bytes(raw)
        library = self.root / "worker-oss-mount"
        library.mkdir()
        args.data_service, args.project, args.asset_library = None, project, str(library)
        path = generator.generate(args, client=self.client)
        batch = yaml.safe_load(path.read_bytes())
        self.assertNotIn("data_service", batch)
        self.assertEqual(batch["project"], str(project.resolve()))
        self.assertEqual(batch["asset_library"], str(library.resolve()))
        self.assertEqual(project.read_bytes(), raw)
        with patch("fastsim_plugin_mission.evaluation.rpl_runtime.prepare_rpl_runtime"):
            loaded = load_config(path)
        self.assertEqual(loaded["project"], str(project.resolve()))
        self.assertEqual(loaded["asset_library"], str(library.resolve()))

    def test_native_binding_modes_are_mutually_exclusive(self):
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.args("--project", str(self.root / "project.yaml"))

    def test_project_mode_rejects_missing_worker_oss_root_before_get(self):
        args = self.args()
        project = self.root / "project.yaml"
        project.write_text("schema: fastsim-project/1\n")
        args.data_service, args.project = None, project
        args.asset_library = str(self.root / "not-mounted")
        with self.assertRaisesRegex(ValueError, "OSS asset mount/cache root is unavailable"):
            generator.generate(args, client=self.client)
        self.assertEqual(self.client.get_calls, [])
        self.assertFalse(args.bundle_directory.exists())

    def test_explicit_list_checks_published_sha_and_retains_order(self):
        values = list(self.objects)[:3]
        source = self.root / "inputs.json"
        source.write_text(json.dumps([dict(uri=x, sha256=generator.digest(self.objects[x])) for x in values]))
        args = self.args()
        args.source_prefix, args.source_list = None, source
        path = generator.generate(args, client=self.client)
        manifest = json.loads((path.parent / "sources.json").read_text())
        self.assertEqual([r["uri"] for r in manifest["files"]], values)

    def test_source_sha_failure_never_writes_batch_or_replaces_selection(self):
        source = self.root / "bad.json"
        source.write_text(json.dumps([dict(uri=next(iter(self.objects)), sha256="0" * 64)]))
        args = self.args()
        args.source_prefix, args.source_list, args.count = None, source, 1
        with self.assertRaisesRegex(ValueError, "SHA256 mismatch"):
            generator.generate(args, client=self.client)
        selection = args.bundle_directory / "selection.json"
        before = selection.read_bytes()
        self.assertFalse((args.bundle_directory / "batch.yaml").exists())
        with self.assertRaisesRegex(ValueError, "never overwritten"):
            generator.generate(args, client=self.client)
        self.assertEqual(selection.read_bytes(), before)

    def test_existing_successful_bundle_is_immutable(self):
        args = self.args()
        path = generator.generate(args, client=self.client)
        before = {str(p.relative_to(path.parent)): p.read_bytes() for p in path.parent.rglob("*") if p.is_file()}
        with self.assertRaisesRegex(ValueError, "never overwritten"):
            generator.generate(args, client=self.client)
        after = {str(p.relative_to(path.parent)): p.read_bytes() for p in path.parent.rglob("*") if p.is_file()}
        self.assertEqual(before, after)

    def test_model_references_are_rpl_relative_and_strictly_hashed(self):
        model, selection = generator.model_selection("cosmetics", self.rpl)
        self.assertFalse(Path(selection["uri"]).is_absolute())
        self.assertEqual((self.rpl / selection["uri"]).read_bytes(),
                         (ROOT / model["entry"]).read_bytes())
        content = self.installed / "models/cosmetics-025000.content.json"
        content.write_text(content.read_text() + " ")
        with self.assertRaisesRegex(ValueError, "artifact SHA256 mismatch"):
            generator.model_selection("cosmetics", self.rpl)

    def test_original_mission_schema_loads_generated_batch_without_starting_runtime(self):
        from fastsim_plugin_mission.evaluation.batch_config import load_config, resolve_artifact

        args = self.args()
        path = generator.generate(args, client=self.client)
        with patch("fastsim_plugin_mission.evaluation.rpl_runtime.prepare_rpl_runtime") as prepare:
            cfg = load_config(path)
        prepare.assert_called_once()
        self.assertEqual(cfg["schema"], "fastsim-evaluation-batch/1")
        self.assertEqual(cfg["task_family"], "cosmetics")
        self.assertEqual(len(cfg["episodes"]), 3)
        self.assertEqual(cfg["data_service"], "https://cloud.invalid")
        self.assertNotIn("project", cfg)
        self.assertNotIn("model_deployment", cfg)
        self.assertEqual(cfg["rpl_inference"]["instruction"], "Organize the cosmetics.")
        reference = yaml.safe_load((self.rpl / cfg["rpl_inference"]["uri"]).read_bytes())["model_artifacts"]
        artifact, audit = resolve_artifact(reference, self.rpl, self.root / "unused-cache")
        self.assertEqual(artifact, (self.rpl / reference["uri"]).resolve())
        self.assertEqual(audit["sha256"], reference["sha256"])
        self.assertFalse((self.root / "results" / "run001").exists())

    def test_all_model_examples_pass_official_rpl_schema(self):
        from robot_policy_lab.infer_config import validate

        index = json.loads((ROOT / "models/index.json").read_text())
        for task, model in index["models"].items():
            entry = yaml.safe_load((ROOT / model["entry"]).read_bytes())
            validate({k: v for k, v in entry.items() if k != "model_artifacts"})
            self.assertEqual(entry["policy"]["checkpoint"], model["checkpoint_uri"], task)

    def test_approved_source_metadata_does_not_enable_implicit_source_selection(self):
        index = json.loads((ROOT / "models/index.json").read_text())
        self.assertEqual(index["models"]["move_box"]["source_yaml_prefix"],
                         "s3://jdcloud-embody-data/assets/benchmark-assets/data/run_configs/production/"
                         "qiaoning-station-native/20261001/move_box/")
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            generator.parser().parse_args(["--task", "move_box"])
        with self.assertRaises(ValueError):
            generator.service_url("https://name:secret@cloud.invalid")


if __name__ == "__main__":
    unittest.main()

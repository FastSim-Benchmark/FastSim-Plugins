"""Offline integrity, safe paths and interrupted model-cache download checks."""
from contextlib import redirect_stderr
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("four_task_model_preparer", ROOT / "prepare_model.py")
prepare = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(prepare)


class BrokenBody(io.BytesIO):
    def read(self, size=-1):
        if self.tell():
            raise OSError("simulated transfer interruption")
        return super().read(size)


class FakeS3:
    def __init__(self, files):
        self.files, self.gets, self.break_once = files, [], None

    def get_object(self, *, Bucket, Key, Range=None):
        self.gets.append(dict(bucket=Bucket, key=Key, range=Range))
        raw = self.files[Key]
        offset = int(Range[6:-1]) if Range else 0
        body_type = io.BytesIO
        if self.break_once == Key:
            body_type, self.break_once = BrokenBody, None
        response = dict(Body=body_type(raw[offset:]), ContentLength=len(raw) - offset)
        if Range:
            response["ContentRange"] = f"bytes {offset}-{len(raw) - 1}/{len(raw)}"
        return response


class ModelPreparationTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.examples = self.root / "examples"
        (self.examples / "models").mkdir(parents=True)
        self.cache = self.root / "cache"
        self.args = prepare.parser().parse_args([
            "--task", "fixture", "--checkpoint-cache", str(self.cache),
            "--receipt", str(self.root / "audit/receipt.json")])
        self.files = {"model.safetensors": b"0123456789abcdef", "train_config.json": b"{}",
                      "training_step.json": b'{"step":1}', "inference.yaml": b"execution: {}\n"}
        self.prefix = "fixed/050000/"
        self.uri = "s3://example/" + self.prefix
        self.patch_here = patch.object(prepare, "HERE", self.examples)
        self.patch_here.start()
        self.official()

    def tearDown(self):
        self.patch_here.stop()
        self.temporary.cleanup()

    def write_bundle(self, model, content=None):
        entry = dict(schema="rpl-infer/1", policy=dict(checkpoint=self.uri))
        if content is not None:
            raw = json.dumps(content).encode()
            (self.examples / "models/content.json").write_bytes(raw)
            entry["model_artifacts"] = dict(
                uri=str(prepare.EXAMPLES_FROM_RPL / "models/content.json"), sha256=prepare.digest(raw))
        raw = yaml.safe_dump(entry).encode()
        (self.examples / "models/model.yaml").write_bytes(raw)
        model.update(entry="models/model.yaml", entry_sha256=prepare.digest(raw),
                     checkpoint_uri=self.uri, instruction="Verified fixture instruction.",
                     instruction_evidence=dict(uri="s3://example/prompt.json", sha256="1" * 64))
        (self.examples / "models/index.json").write_text(json.dumps(
            dict(schema="fastsim-four-task-model-examples/1", models=dict(fixture=model))))

    def official(self, rows=None):
        rows = rows if rows is not None else [dict(path=k, size=len(v), sha256=prepare.digest(v))
                                               for k, v in self.files.items()]
        manifest = json.dumps(dict(model="pi05", files=rows)).encode()
        self.write_bundle(dict(checkpoint_authority="official_export_manifest",
                               export_manifest_sha256=prepare.digest(manifest),
                               inference_sha256=prepare.digest(self.files["inference.yaml"])))
        self.client = FakeS3({self.prefix + k: v for k, v in self.files.items()})
        self.client.files[self.prefix + "export-manifest.json"] = manifest

    def raw(self):
        content = dict(schema="fastsim-rpl-model-content/1", authority="deployment_content_receipt",
                       checkpoint_uri=self.uri, instruction="Verified fixture instruction.",
                       files=[dict(path=k, size=len(v), sha256=prepare.digest(v))
                              for k, v in self.files.items() if k != "inference.yaml"])
        self.write_bundle(dict(checkpoint_authority="deployment_content_receipt"), content)
        self.client = FakeS3({self.prefix + k: v for k, v in self.files.items()})

    def test_official_manifest_is_pinned_before_only_declared_files(self):
        result = prepare.prepare(self.args, client=self.client)
        self.assertEqual(self.client.gets[0]["key"], self.prefix + "export-manifest.json")
        self.assertEqual(len(self.client.gets), 5)
        self.assertEqual(result["file_count"], 5)
        self.assertFalse(result["export_manifest_created"])
        self.assertTrue(result["official_export_manifest_downloaded"])
        for relative, raw in self.files.items():
            self.assertEqual((self.cache / relative).read_bytes(), raw)

    def test_raw_uses_three_original_files_and_creates_no_export(self):
        self.raw()
        result = prepare.prepare(self.args, client=self.client)
        self.assertEqual(result["file_count"], 3)
        self.assertEqual({r["path"] for r in result["files"]},
                         {"model.safetensors", "train_config.json", "training_step.json"})
        self.assertFalse((self.cache / "export-manifest.json").exists())
        self.assertFalse(result["official_export_manifest_published"])
        self.assertEqual(len(self.client.gets), 3)

    def test_tampered_official_manifest_never_downloads_payload(self):
        self.client.files[self.prefix + "export-manifest.json"] += b" "
        with self.assertRaisesRegex(prepare.ValidationError, "SHA256 mismatch"):
            prepare.prepare(self.args, client=self.client)
        self.assertEqual(len(self.client.gets), 1)
        self.assertFalse((self.cache / "export-manifest.json").exists())

    def test_tampered_raw_receipt_is_rejected_before_any_download(self):
        self.raw()
        target = self.examples / "models/content.json"
        target.write_bytes(target.read_bytes() + b" ")
        with self.assertRaisesRegex(prepare.ValidationError, "content receipt SHA256 mismatch"):
            prepare.prepare(self.args, client=self.client)
        self.assertEqual(self.client.gets, [])

    def test_path_traversal_rejected_before_any_payload(self):
        for path in ("../outside", "/absolute", "nested/../outside", "a\\b", "a//b", "a/./b", "s3://bad"):
            with self.subTest(path=path):
                self.official([dict(path=path, size=1, sha256="1" * 64)])
                with self.assertRaisesRegex(prepare.ValidationError, "safe relative"):
                    prepare.prepare(self.args, client=self.client)
                self.assertLessEqual(len(self.client.gets), 1)
        self.assertFalse((self.root / "outside").exists())

    def test_identical_duplicate_files_are_rejected_before_payload(self):
        rows = [dict(path=k, size=len(v), sha256=prepare.digest(v)) for k, v in self.files.items()]
        self.official(rows + [dict(rows[0])])
        with self.assertRaisesRegex(prepare.ValidationError, "Duplicate file declarations"):
            prepare.prepare(self.args, client=self.client)
        self.assertEqual(len(self.client.gets), 1)

    def test_conflicting_duplicate_rejected_before_payload(self):
        self.official([dict(path="a", size=1, sha256="1" * 64),
                       dict(path="a", size=1, sha256="2" * 64)])
        with self.assertRaisesRegex(prepare.ValidationError, "Duplicate file declarations"):
            prepare.prepare(self.args, client=self.client)
        self.assertEqual(len(self.client.gets), 1)

    def test_training_recovery_payload_is_never_downloaded(self):
        self.official([dict(path="optimizer.pt", size=1, sha256="1" * 64)])
        with self.assertRaisesRegex(prepare.ValidationError, "training recovery"):
            prepare.prepare(self.args, client=self.client)
        self.assertEqual(len(self.client.gets), 1)

    def test_all_cached_files_are_hashed_before_reuse(self):
        prepare.prepare(self.args, client=self.client)
        self.client.gets.clear()
        result = prepare.prepare(self.args, client=self.client)
        self.assertEqual(self.client.gets, [])
        self.assertTrue(all(r["status"] == "verified_cache" for r in result["files"]))
        target = self.cache / "model.safetensors"
        target.write_bytes(b"x" * len(self.files["model.safetensors"]))
        prepare.prepare(self.args, client=self.client)
        self.assertEqual([g["key"] for g in self.client.gets], [self.prefix + target.name])
        self.assertEqual(target.read_bytes(), self.files[target.name])

    def test_interrupted_download_resumes_and_atomically_publishes_after_sha(self):
        self.client.break_once = self.prefix + "model.safetensors"
        with patch.object(prepare, "CHUNK_BYTES", 4):
            with self.assertRaises(OSError):
                prepare.prepare(self.args, client=self.client)
            self.assertFalse((self.cache / "model.safetensors").exists())
            part = self.cache / ".model.safetensors.download.part"
            self.assertEqual(part.read_bytes(), self.files["model.safetensors"][:4])
            result = prepare.prepare(self.args, client=self.client)
        self.assertFalse(part.exists())
        row = next(r for r in result["files"] if r["path"] == "model.safetensors")
        self.assertEqual(row["resumed_bytes"], 4)
        self.assertTrue(any(g["range"] == "bytes=4-" for g in self.client.gets))

    def test_corrupt_partial_is_never_published_and_next_run_restarts(self):
        self.cache.mkdir()
        part = self.cache / ".model.safetensors.download.part"
        part.write_bytes(b"BAD!")
        with self.assertRaisesRegex(prepare.ValidationError, "SHA256 mismatch"):
            prepare.prepare(self.args, client=self.client)
        self.assertFalse(part.exists())
        self.assertFalse((self.cache / "model.safetensors").exists())
        prepare.prepare(self.args, client=self.client)
        self.assertEqual((self.cache / "model.safetensors").read_bytes(), self.files["model.safetensors"])

    def test_symlink_destination_rejected_before_payload(self):
        self.cache.mkdir()
        outside = self.root / "outside"
        outside.write_bytes(b"unchanged")
        (self.cache / "model.safetensors").symlink_to(outside)
        with self.assertRaisesRegex(prepare.ValidationError, "symlink"):
            prepare.prepare(self.args, client=self.client)
        self.assertEqual(outside.read_bytes(), b"unchanged")
        self.assertEqual(len(self.client.gets), 1)

    def test_verify_only_hashes_all_files_without_network_and_detects_tamper(self):
        prepare.prepare(self.args, client=self.client)
        self.args.verify_only = True
        before = {p.name: p.read_bytes() for p in self.cache.iterdir() if p.is_file()}
        self.client.gets.clear()
        with patch.object(prepare, "make_client", side_effect=AssertionError("no network client")):
            result = prepare.prepare(self.args)
        self.assertTrue(result["verify_only"])
        self.assertFalse(result["network_requests_permitted"])
        self.assertEqual(before, {p.name: p.read_bytes() for p in self.cache.iterdir() if p.is_file()})
        (self.cache / "model.safetensors").write_bytes(b"bad")
        with self.assertRaisesRegex(prepare.ValidationError, "invalid cached"):
            prepare.prepare(self.args, client=self.client)
        self.assertEqual(self.client.gets, [])

    def test_transport_exception_details_are_never_printed(self):
        output = io.StringIO()
        argv = ["prepare_model", "--task", "fixture", "--checkpoint-cache", str(self.cache),
                "--receipt", str(self.root / "receipt.json")]
        with patch.object(sys, "argv", argv), patch.object(prepare, "make_client", side_effect=RuntimeError("secret-token")), redirect_stderr(output):
            self.assertEqual(prepare.main(), 1)
        self.assertIn("RuntimeError", output.getvalue())
        self.assertNotIn("secret-token", output.getvalue())


class PublishedCosmetics025000Test(unittest.TestCase):
    def test_default_preserves_executed_model_file_identity_and_published_inference(self):
        model, entry, receipt = prepare.load_model("cosmetics")
        self.assertTrue(model["checkpoint_uri"].endswith("checkpoints/025000/"))
        self.assertEqual(receipt["step"], 25000)
        self.assertEqual(receipt["instruction"], "Organize the cosmetics.")
        files = {row["path"]: row for row in prepare.file_specs(receipt)}
        self.assertEqual(set(files), {"model.safetensors", "train_config.json", "training_step.json"})
        self.assertEqual(files["model.safetensors"]["sha256"],
                         "d7ac2a93fc4e7c1c0f94e22c9c5724d77fb89f3be0b5edd59fc323bc978bc757")
        self.assertEqual(files["train_config.json"]["sha256"],
                         "9784127030aebb654162b5e04de0ca695a4105dd66e85787189626d326d76f5e")
        self.assertEqual(entry["defaults"]["inference_config"],
                         "s3://jdcloud-embody-data/users/qiaoning/models/cosmetics/pi05/"
                         "v002-hybrid24/20261022-socket4-16gpu/inference-measured-reference-candidate.yaml")
        self.assertEqual(entry["defaults"]["inference_config_sha256"],
                         "377440deb8a935cbec28e13c38a5b84d9fa2ffdaf9265be48e4e451b0aabdf68")
        # The measured-reference publisher config owns hold_left=true and all
        # action semantics; a deployment override must not silently change them.
        self.assertNotIn("execution", entry)
        self.assertEqual(entry["defaults"]["normalization_dataset_repo_id"], "local/hybrid")
        self.assertEqual(receipt["provenance"]["source_execution_receipt_sha256"],
                         "f367c777189693c2172a1d15158b392c29995be2e524242ce750f27dafedff25")
        self.assertNotIn("local", receipt["instruction_evidence"])
        self.assertNotIn("path", receipt["provenance"]["author_semantics"])


if __name__ == "__main__":
    unittest.main()

"""Read-only OSS access using worker credentials, with bounded, verified transfers."""
from __future__ import annotations

import configparser
import contextlib
import hashlib
import os
import re
import tempfile
from pathlib import Path
from urllib.parse import urlsplit


class OSSAccessError(RuntimeError):
    """A sanitized object-store error; credentials are never part of the message."""


def pinned_digest(uri, expected=None):
    if expected is not None and (not isinstance(expected, str) or not re.fullmatch(r"[a-f0-9]{64}", expected)):
        raise ValueError("Expected a lowercase 64-character SHA256")
    match = re.search(r"/\.objects/[^/]+/([a-f0-9]{64})/", str(uri))
    if match and expected is not None and expected != match[1]:
        raise ValueError("Explicit SHA256 conflicts with the content-addressed URI")
    return match[1] if match else expected


def split_uri(uri):
    parsed = urlsplit(uri)
    if parsed.scheme != "s3" or not parsed.netloc or parsed.query or parsed.fragment:
        raise ValueError("Expected an s3://bucket/path URI without query or fragment")
    return parsed.netloc, parsed.path.lstrip("/")


def make_client(settings=None):
    import boto3
    from botocore.config import Config

    settings = settings or {}
    allowed = {"endpoint_url", "region_name", "profile", "credentials_file", "trust_env_proxy"}
    if set(settings) - allowed:
        raise ValueError("Unknown OSS connection settings: " + ", ".join(sorted(set(settings) - allowed)))
    # Default AWS provider chain supports environment, mounted profiles and cloud
    # workload roles. A legacy s3cmd profile is an explicit optional input only.
    session = boto3.Session(profile_name=settings.get("profile"))
    kwargs = {}
    if settings.get("credentials_file"):
        if settings.get("profile"):
            raise ValueError("Choose profile or credentials_file, not both")
        document = configparser.ConfigParser(interpolation=None)
        if not document.read(Path(settings["credentials_file"]).expanduser()):
            raise ValueError("OSS credentials_file is unavailable")
        for source, target in (("access_key", "aws_access_key_id"), ("secret_key", "aws_secret_access_key")):
            value = document.get("default", source, fallback="").strip(" `\t\r\n")
            if not value or any(c.isspace() for c in value):
                raise ValueError("Invalid credential field in OSS credentials_file: " + source)
            kwargs[target] = value
        token = document.get("default", "access_token", fallback="").strip()
        if token:
            kwargs["aws_session_token"] = token
    return session.client(
        "s3", endpoint_url=settings.get("endpoint_url"), region_name=settings.get("region_name", "cn-north-1"),
        config=Config(signature_version="s3v4", s3={"addressing_style": "path"},
                      proxies=None if settings.get("trust_env_proxy", False) else {},
                      retries={"max_attempts": 3}, connect_timeout=20, read_timeout=120), **kwargs,
    )


def access_error(error, operation, uri):
    response = getattr(error, "response", {})
    code = response.get("Error", {}).get("Code", type(error).__name__)
    status = response.get("ResponseMetadata", {}).get("HTTPStatusCode")
    hint = ""
    if str(code) in {"AccessDenied", "403", "InvalidAccessKeyId", "SignatureDoesNotMatch"} or status == 403:
        hint = "; check endpoint, worker credentials and GetObject/ListBucket permissions"
    return OSSAccessError(f"OSS {operation} failed for {uri}: {code}{hint}")


def list_objects(client, uri, *, max_objects=2000000):
    bucket, prefix = split_uri(uri)
    count = 0
    try:
        for page in client.get_paginator("list_objects_v2").paginate(Bucket=bucket, Prefix=prefix):
            for item in page.get("Contents", []):
                if item["Key"].endswith("/"):
                    continue
                count += 1
                if count > max_objects:
                    raise ValueError("Asset listing limit exceeded; use a narrower prefix or a release manifest")
                yield dict(uri="s3://" + bucket + "/" + item["Key"], bytes=item["Size"], etag=item.get("ETag"))
    except OSSAccessError:
        raise
    except Exception as error:
        if getattr(error, "response", None):
            raise access_error(error, "list", uri) from None
        raise


def download(client, uri, destination, *, expected_sha256=None, expected_bytes=None, etag=None):
    """Replace a cache entry only after a complete size/hash-checked download."""
    bucket, key = split_uri(uri)
    expected_sha256 = pinned_digest(uri, expected_sha256)
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    args = dict(Bucket=bucket, Key=key)
    if etag:
        args["IfMatch"] = etag
    try:
        response = client.get_object(**args)
    except Exception as error:
        raise access_error(error, "read", uri) from None
    fd, temporary = tempfile.mkstemp(prefix=".oss-", suffix=".part", dir=destination.parent)
    digest = hashlib.sha256()
    count = 0
    try:
        with os.fdopen(fd, "wb") as output, contextlib.closing(response["Body"]) as body:
            while chunk := body.read(1024 * 1024):
                output.write(chunk)
                digest.update(chunk)
                count += len(chunk)
            output.flush()
            os.fsync(output.fileno())
        expected_size = expected_bytes if expected_bytes is not None else response.get("ContentLength")
        if expected_size is not None and count != expected_size:
            raise ValueError("OSS asset size mismatch: " + uri)
        actual = digest.hexdigest()
        if expected_sha256 is not None and actual != expected_sha256:
            raise ValueError("OSS asset SHA256 mismatch: " + uri)
        os.replace(temporary, destination)
        return dict(uri=uri, sha256=actual, bytes=count, etag=response.get("ETag"))
    finally:
        with contextlib.suppress(FileNotFoundError):
            Path(temporary).unlink()

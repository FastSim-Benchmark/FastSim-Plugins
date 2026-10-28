# Bounded FSR index capacity release

Coordinated release: fastsim-recording-format 0.3.7, fastsim-plugin-record 0.3.26, fastsim-plugin-replay 0.2.30.

Format readers default to a bounded 1 GiB index budget. Writers retain the 256 MiB default. Explicit caller limits remain authoritative, and all other frame, payload, integrity and CRC limits remain unchanged. Record adds the public limits.max_index_bytes option (default 268435456, maximum 1073741824), passing it consistently through writer and merge/readback paths. Replay changes only release identity and its exact Format dependency. Both plugins pin Format[images]==0.3.7.

These plugin hotfixes deliberately preserve the actually deployed official main-3777ff47 runtime behavior (Record0.3.22, Replay0.2.26), including camera visibility behavior; they do not incorporate separate later Record0.3.23 or Replay0.2.28 feature lines. Install the coordinated three-package set through normal dependency resolution. No Mission, cuRobo, Genesis or camera/metric behavior is changed. Existing recordings are not migrated.

Validation: 233 Format, 272 Record and 155 Replay CPU tests (660 total). A generated 1,242,000-record/300-timestamp-second FSR with a 318,649,937-byte index passes full payload verification under the reader policy and an explicitly configured Record writer. Default writer and explicit 256 MiB reader rejection remain tested. Unmodified Mission0.1.47 reader smoke passes, but its synthetic fixture has zero evaluation events and is not a scored model run. Real 300-second Native full-camera/138-pose recovery remains a separate runtime admission and verification step.

Memory/capacity: a large synthetic scan observed about1.65 GiB peak RSS. Extrapolating the particular failed fruit recording predicts about752 MiB index at300 seconds, not a universal bound. Unsupported larger indexes still fail explicitly; do not drop fields/rates/quality to bypass limits.

Distribution: official GitHub Release wheel and sdist with SHA256SUMS and release receipt. No PyPI upload.

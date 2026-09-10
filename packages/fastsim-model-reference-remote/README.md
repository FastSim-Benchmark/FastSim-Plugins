# FastSim deterministic remote-model reference

Release `0.1.9` is an installable conformance fixture for Model Host `0.2.9`, not a
learned model. It publishes one semantic joint adapter, one bounded TCP transport,
and an independently launched deterministic service. The service receives only
versioned inference envelopes and returns 40-frame action payloads. It does not
depend on FastSim Core and cannot create or submit a control chunk.

Start the independent service with:

```bash
fastsim-reference-model-service --host 127.0.0.1 --port 9000
```

The reference adapter, component schema, and service share one exact seven-axis
output contract. The adapter projects seven configured arm indices from a canonical
DROID joint observation. The service interpolates from those observed joints to a
deterministic target and returns semantic action data; the Model Host performs all
FastSim target resolution and control admission.

`--delay-first-s` is available only for reset/cancellation conformance tests. The
service also uses an intentionally independent, deterministic peer monotonic clock,
proving that a Host cannot compare a remote timestamp with its own deadline clock.
Closing the service closes every accepted connection, waits for each handler, and
delivers EOF to connected clients before returning.

Release 0.1.9 selects Model Host 0.2.9, which waits for required observations
before each inference. Adapter, transport, and service behavior are unchanged;
all earlier catalog manifests remain available with their original digests.

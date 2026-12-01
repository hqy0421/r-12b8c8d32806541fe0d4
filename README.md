# PhaseCompass

PhaseCompass is a PTP-style clock discipline laboratory for a closed loopback network. It pairs two-way packet timestamps, elects a primary time source, estimates offset, path delay and frequency error, then exposes a monotonic corrected clock with an explicit error bound. Binary captures retain enough identity and decision evidence to reproduce source changes and estimator results.

The product has six production responsibilities under `src/`: `wire`, `elect`, `correlate`, `servo`, `clock` and `trace`. `lab` connects them for deterministic scenarios. The UDP binary uses the same wire codec on a real non-privileged loopback socket.

## Build and test

```bash
cargo test --all-targets
cargo build --release --locked
```

The author verification runs these commands in the pinned remote Linux Docker environment. The repository has no third-party Rust dependencies.

## Deterministic scenarios

```bash
cargo run --bin phasecompass-lab -- baseline --trace /tmp/baseline.pccap
cargo run --bin phasecompass-lab -- delay-step --trace /tmp/delay-step.pccap
cargo run --bin phasecompass-lab -- source-failover --trace /tmp/failover.pccap
cargo run --bin phasecompass-lab -- sequence-wrap
cargo run --bin phasecompass-lab -- inspect /tmp/failover.pccap
cargo run --bin phasecompass-lab -- replay /tmp/failover.pccap
```

`delay-step` injects a single path-delay spike and keeps the raw sample while the servo rejects it. `source-failover` lets the primary expire, advances the election epoch and reacquires using a backup with a different phase and rate. `sequence-wrap` covers overlapping 16-bit sequence values without using the sequence alone as identity.

## Restart recovery from holdover

A service that restarts while in holdover must not lose the last anchor or the offline (last-good) start. The recovery module adds a versioned, CRC-protected checkpoint file (default suffix `.pcstate`, written atomically via temp file plus rename). Each checkpoint binds:

- the **last estimate revision** (with revision equality checked against the anchor evidence),
- the **original clock domain** (`Realtime`, `Monotonic` or `Simulated`) and the last anchor pair (raw reading + calibrated value),
- the **calibration values** (corrected anchor output and estimate offset/path delay),
- the calibrated **frequency** (`frequency_ppb`),
- the **error moment and bound** (`sample_time_ns` / `error_bound_ns`) plus the offline start `last_good_ns`,
- monotonic-clock continuity evidence (`epoch_generation` + monotonic nanos at save time), and
- a `CaptureRef` pointing at the exact original capture record (path, trace version, record offset and sequence).

On restart, `RecoverySnapshot::recover` checks the continuity evidence:

- **Same boot generation and consistent monotonic readings** (a process restart inside one boot): the downtime gap is real. The anchor is extended with the persisted frequency and the error bound grows by holdover drift over the unobserved interval; the clock stays in `Holdover` with the same revision lineage.
- **Boot generation changed (system boot), monotonic reading rewound, or evidence missing**: the monotonic domain has broken. Recovery downgrades to `FreeRun`, widens the error bound by the configured break floor/penalty and re-bases at the current raw instant using the last calibration only as a static prior. It never extrapolates the old timeline across the break or fabricates continuous time.

A restored servo binding is a holdover placeholder with a re-acquisition barrier: samples from the old source (including late packets from the pre-restart era) are rejected as `StaleEpoch` until the new process's election re-binds a source. The backup must qualify through fresh announces and a new election; once it produces enough samples the servo reaches `Locked` and the clock takes over smoothly while reads stay monotonic. Every post-recovery `ClockEvidence` carries `RecoveryProvenance` (origin revision/source/epoch plus the original `CaptureRef` and continuity verdict), and the recovery decision is appended to the capture as a `Recovery` record (trace event kind 7), so both the recovery record and later queries point back at the original capture.

The deterministic end-to-end scenario exercises the whole sequence (lock primary → time out into holdover → checkpoint → simulated restart → continuity recovery → late old-source rejection → backup qualification and takeover):

```bash
cargo run --bin phasecompass-lab -- restart-holdover --trace /tmp/restart.pccap --state /tmp/restart.pcstate
cargo run --bin phasecompass-lab -- restart-holdover --trace /tmp/restart-break.pccap --state /tmp/restart-break.pcstate --break-domain
cargo run --bin phasecompass-lab -- inspect-state /tmp/restart.pcstate
cargo run --bin phasecompass-lab -- replay /tmp/restart.pccap | grep Recovery
```

Library users can inject real evidence from the Linux kernel via `phasecompass::recovery::system_monotonic_evidence()` (boot id hash + `/proc/uptime`) or supply their own `MonotonicEvidence`.

## v1 stock capture and migration

The v1 format stores fixed-source timestamp samples. It intentionally has no election, decision or clock-evidence records. Generate a native v1 stock file and migrate it without changing the four raw timestamps:

```bash
cargo run --bin phasecompass-lab -- make-v1 fixtures/v1-primary.pccap
cargo run --bin phasecompass-lab -- migrate-v1 fixtures/v1-primary.pccap /tmp/v2.pccap 0102030405060708 1
cargo run --bin phasecompass-lab -- replay /tmp/v2.pccap
```

The migration assigns the supplied source and election epoch. It does not infer those values from packet arrival order.

## Real loopback UDP

In one process, bind a non-privileged master port:

```bash
cargo run --bin phasecompass-udp -- master 127.0.0.1:43190
```

Then send a probe from another process:

```bash
cargo run --bin phasecompass-udp -- probe 127.0.0.1:43190
```

The exchange prints decoded request and response frames. It does not set the host clock, open a raw socket or contact an external service.

## Trace recovery

Each capture has a versioned file header and length-delimited CRC-protected records. `inspect` reports the last valid record boundary. The library recovery API truncates only a partial tail and never silently skips a checksum failure in a complete record.


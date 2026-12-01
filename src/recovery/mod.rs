//! Durable, restart-safe recovery state for holdover.
//!
//! A [`RecoverySnapshot`] is the checkpoint written when the service has a
//! trustworthy last estimate. It binds together everything a restart needs:
//!
//! * the last estimate revision and the full calibrated [`Estimate`]
//!   (offset, path delay, **frequency**, error bound and the **error moment**
//!   `sample_time_ns`),
//! * the **original clock domain** and the last anchor pair (raw reading and
//!   calibrated value) as a [`ClockEvidence`],
//! * the offline/holdover start (`last_good_ns`),
//! * monotonic-clock continuity evidence captured at save time, and
//! * a [`CaptureRef`] pointing back at the original capture record.
//!
//! On restart [`RecoverySnapshot::recover`] verifies monotonic continuity.
//! Same boot generation plus consistent readings gives a real downtime gap:
//! the anchor is extended with the calibrated frequency and the error bound
//! grows by holdover drift over the unobserved interval. A boot generation
//! change, a rewound monotonic clock or missing evidence is a domain break:
//! recovery downgrades the clock to [`LockState::FreeRun`] and widens the
//! error bound, re-basing at the current raw instant instead of fabricating
//! continuous time across the break.
//!
//! The checkpoint file uses a magic header plus a length-delimited,
//! CRC-protected body and is published atomically via temp file + rename.

use crate::clock::{ClockEvidence, DisciplinedClock};
use crate::error::{Error, Result};
use crate::servo::{AdjustmentKind, Estimate};
use crate::types::{
    CaptureRef, Continuity, ContinuityBreak, ClockDomain, LockState, MonotonicEvidence,
    RecoveryProvenance, SourceId, Timestamp,
};
use crate::wire::crc32;
use std::fs::{File, OpenOptions};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

const RECOVERY_MAGIC: [u8; 8] = *b"PCSTATE1";
const RECOVERY_FORMAT_VERSION: u16 = 1;
const RECOVERY_HEADER_LEN: usize = 16;
const MAX_BODY_LEN: usize = 4 * 1024 * 1024;

/// Tunables for recovery error growth and domain-break downgrade.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RecoveryConfig {
    /// Error growth (ppb) applied per nanosecond of continuity-evidenced
    /// downtime, matching the servo holdover drift rate.
    pub holdover_drift_ppb: u64,
    /// Fixed uncertainty added when monotonic continuity is broken.
    pub break_penalty_ns: u64,
    /// Minimum error bound installed after a continuity break.
    pub break_error_floor_ns: u64,
}

impl Default for RecoveryConfig {
    fn default() -> Self {
        Self {
            holdover_drift_ppb: 50_000,
            break_penalty_ns: 1_000_000_000,
            break_error_floor_ns: 1_000_000_000,
        }
    }
}

/// A durable recovery checkpoint. All identity and calibration fields are
/// bound to [`RecoverySnapshot::evidence`] / [`RecoverySnapshot::estimate`]
/// revision equality.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecoverySnapshot {
    pub schema_version: u16,
    /// Monotonic evidence at the moment the checkpoint was written.
    pub saved_monotonic: MonotonicEvidence,
    /// Last anchor evidence: original domain, raw anchor time, calibrated
    /// value, error bound, revision/source/epoch/state binding.
    pub evidence: ClockEvidence,
    /// Last estimate (carries frequency and the error moment).
    pub estimate: Estimate,
    /// Offline/holdover start: the last good measurement time in the anchor
    /// domain (the servo's `last_good_time_ns`).
    pub last_good_ns: i64,
    /// Reference to the original capture record this checkpoint was built
    /// from.
    pub capture: CaptureRef,
}

impl RecoverySnapshot {
    /// Build a snapshot after verifying the revision binding between the
    /// anchor evidence and the estimate.
    pub fn from_parts(
        evidence: ClockEvidence,
        estimate: Estimate,
        last_good_ns: i64,
        saved_monotonic: MonotonicEvidence,
        capture: CaptureRef,
    ) -> Result<Self> {
        if evidence.estimate_revision != estimate.revision {
            return Err(Error::InvalidData(format!(
                "recovery binding mismatch: evidence revision {} != estimate revision {}",
                evidence.estimate_revision, estimate.revision
            )));
        }
        Ok(Self {
            schema_version: RECOVERY_FORMAT_VERSION,
            saved_monotonic,
            evidence,
            estimate,
            last_good_ns,
            capture,
        })
    }

    /// Evaluate monotonic continuity between the saved base and the evidence
    /// observed after restart. Pure and deterministic: callers inject the
    /// evidence (the lab uses simulated monotonic readings; services can use
    /// [`system_monotonic_evidence`]).
    pub fn continuity_for(&self, current: MonotonicEvidence) -> Continuity {
        if !self.saved_monotonic.available() || !current.available() {
            return Continuity::Broken { reason: ContinuityBreak::EvidenceMissing };
        }
        if current.epoch_generation != self.saved_monotonic.epoch_generation {
            return Continuity::Broken { reason: ContinuityBreak::BootGenerationChanged };
        }
        if current.monotonic_ns < self.saved_monotonic.monotonic_ns {
            return Continuity::Broken { reason: ContinuityBreak::MonotonicRewound };
        }
        Continuity::Continuous {
            downtime_ns: (current.monotonic_ns - self.saved_monotonic.monotonic_ns) as u64,
        }
    }

    /// Restore the checkpoint into a fresh clock and return the recovery
    /// record plus the first post-recovery evidence.
    ///
    /// `now` is the current raw reading in the checkpoint's original clock
    /// domain. The clock must have been constructed for that same domain.
    pub fn recover(
        &self,
        clock: &mut DisciplinedClock,
        now: Timestamp,
        current_monotonic: MonotonicEvidence,
        config: &RecoveryConfig,
    ) -> Result<RecoveryOutcome> {
        if now.domain != self.evidence.raw.domain {
            return Err(Error::DomainMismatch);
        }
        if self.evidence.estimate_revision != self.estimate.revision {
            return Err(Error::InvalidData("recovery snapshot revision binding mismatch".into()));
        }
        let continuity = self.continuity_for(current_monotonic);

        let mut recovered = self.estimate;
        let (corrected_now, bound, restored_state, detail) = match continuity {
            Continuity::Continuous { downtime_ns } => {
                // The anchor domain advanced across the restart gap; extend
                // the calibrated anchor with the persisted frequency, exactly
                // like a live read would.
                let domain_gap = now.nanos.saturating_sub(self.evidence.raw.nanos);
                let corrected = DisciplinedClock::advance_corrected(
                    self.evidence.corrected_ns,
                    domain_gap,
                    recovered.frequency_ppb,
                );
                // Grow uncertainty over the unobserved interval. The
                // monotonic gap is the continuity-evidenced downtime; the
                // domain gap covers the disciplined clock's own timeline.
                let unobserved_ns = downtime_ns.max(domain_gap.max(0) as u64);
                let drift = ((unobserved_ns as u128 * config.holdover_drift_ppb as u128)
                    / 1_000_000_000) as u64;
                let bound = self.estimate.error_bound_ns.saturating_add(drift);
                recovered.state = LockState::Holdover;
                recovered.adjustment = AdjustmentKind::None;
                recovered.error_bound_ns = bound;
                recovered.sample_time_ns = now.nanos;
                (
                    corrected,
                    bound,
                    LockState::Holdover,
                    "monotonic continuity verified; anchor extended across downtime with calibrated frequency".to_string(),
                )
            }
            Continuity::Broken { reason } => {
                // Domain break (e.g. system reboot): never extrapolate the old
                // timeline across the gap. Downgrade to FreeRun, widen the
                // bound and re-base at the current raw instant, retaining the
                // last calibration offset only as a conservative prior.
                let bound = self
                    .estimate
                    .error_bound_ns
                    .max(config.break_error_floor_ns)
                    .saturating_add(config.break_penalty_ns);
                recovered.state = LockState::FreeRun;
                recovered.adjustment = AdjustmentKind::None;
                recovered.error_bound_ns = bound;
                let corrected = now.nanos.saturating_sub(recovered.offset_ns);
                (
                    corrected,
                    bound,
                    LockState::FreeRun,
                    format!("monotonic continuity broken ({reason:?}); downgraded to FreeRun and error bound widened; no continuous time fabricated"),
                )
            }
        };

        let provenance = RecoveryProvenance {
            origin_revision: self.estimate.revision,
            origin_source: self.estimate.source,
            origin_epoch: self.estimate.election_epoch,
            capture: self.capture.clone(),
            continuity,
        };
        // Install via the clock's revision-bound restore path. The basis
        // evidence already carries the reconstructed calibrated value at
        // `now`, so the restore gap term is zero.
        let basis = ClockEvidence {
            raw: now,
            corrected_ns: corrected_now,
            error_bound_ns: bound,
            estimate_revision: recovered.revision,
            source: recovered.source,
            election_epoch: recovered.election_epoch,
            state: restored_state,
            provenance: Some(provenance),
        };
        clock.restore(basis.clone(), now, recovered)?;
        let evidence = clock.read(now)?;

        let record = RecoveryRecord {
            at_ns: now.nanos,
            continuity,
            downtime_ns: match continuity {
                Continuity::Continuous { downtime_ns } => downtime_ns,
                Continuity::Broken { .. } => 0,
            },
            restored_state,
            error_bound_ns: evidence.error_bound_ns,
            origin_revision: self.estimate.revision,
            origin_source: self.estimate.source,
            origin_epoch: self.estimate.election_epoch,
            capture: self.capture.clone(),
            detail,
        };
        Ok(RecoveryOutcome { record, estimate: recovered, evidence, continuity })
    }

    /// Human-readable one-line summary for `inspect-state`.
    pub fn render_summary(&self) -> String {
        format!(
            "recovery_state version={} revision={} domain={:?} source={} epoch={} state={:?} \
             anchor_raw_ns={} calibrated_ns={} frequency_ppb={} error_at_ns={} last_good_ns={} \
             error_bound_ns={} saved_boot={} saved_monotonic_ns={} capture=v{}@offset{}#{} path={}",
            self.schema_version,
            self.estimate.revision,
            self.evidence.raw.domain,
            self.estimate.source,
            self.estimate.election_epoch,
            self.estimate.state,
            self.evidence.raw.nanos,
            self.evidence.corrected_ns,
            self.estimate.frequency_ppb,
            self.estimate.sample_time_ns,
            self.last_good_ns,
            self.estimate.error_bound_ns,
            self.saved_monotonic.epoch_generation,
            self.saved_monotonic.monotonic_ns,
            self.capture.trace_version,
            self.capture.record_offset,
            self.capture.record_sequence,
            self.capture.trace_path.as_deref().unwrap_or("<none>"),
        )
    }

    pub fn encode_body(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(256);
        out.extend_from_slice(&self.saved_monotonic.epoch_generation.to_be_bytes());
        out.extend_from_slice(&self.saved_monotonic.monotonic_ns.to_be_bytes());
        out.push(self.evidence.raw.domain as u8);
        out.extend_from_slice(&self.evidence.raw.nanos.to_be_bytes());
        out.extend_from_slice(&self.evidence.corrected_ns.to_be_bytes());
        out.extend_from_slice(&self.evidence.error_bound_ns.to_be_bytes());
        out.extend_from_slice(&self.evidence.estimate_revision.to_be_bytes());
        out.extend_from_slice(&self.evidence.source.0);
        out.extend_from_slice(&self.evidence.election_epoch.to_be_bytes());
        out.push(self.evidence.state.as_u8());
        let e = &self.estimate;
        out.extend_from_slice(&e.revision.to_be_bytes());
        out.extend_from_slice(&e.source.0);
        out.extend_from_slice(&e.election_epoch.to_be_bytes());
        out.extend_from_slice(&e.offset_ns.to_be_bytes());
        out.extend_from_slice(&e.mean_path_delay_ns.to_be_bytes());
        out.extend_from_slice(&e.frequency_ppb.to_be_bytes());
        out.extend_from_slice(&e.error_bound_ns.to_be_bytes());
        out.push(e.state.as_u8());
        out.push(match e.adjustment {
            AdjustmentKind::None => 0,
            AdjustmentKind::Step => 1,
            AdjustmentKind::Slew => 2,
        });
        out.extend_from_slice(&e.sample_time_ns.to_be_bytes());
        out.extend_from_slice(&self.last_good_ns.to_be_bytes());
        out.extend_from_slice(&self.capture.trace_version.to_be_bytes());
        out.extend_from_slice(&self.capture.record_offset.to_be_bytes());
        out.extend_from_slice(&self.capture.record_sequence.to_be_bytes());
        put_opt_string(&mut out, self.capture.trace_path.as_deref());
        out
    }

    pub fn decode_body(input: &[u8]) -> Result<Self> {
        let mut cursor = Decoder::new(input);
        let saved_monotonic = MonotonicEvidence::new(cursor.u64()?, cursor.i64()?);
        let domain = ClockDomain::from_u8(cursor.u8()?)
            .ok_or_else(|| Error::InvalidData("recovery snapshot domain".into()))?;
        let evidence = ClockEvidence {
            raw: Timestamp::new(domain, cursor.i64()?),
            corrected_ns: cursor.i64()?,
            error_bound_ns: cursor.u64()?,
            estimate_revision: cursor.u64()?,
            source: SourceId(cursor.array::<8>()?),
            election_epoch: cursor.u64()?,
            state: LockState::from_u8(cursor.u8()?)
                .ok_or_else(|| Error::InvalidData("recovery evidence state".into()))?,
            provenance: None,
        };
        let estimate = Estimate {
            revision: cursor.u64()?,
            source: SourceId(cursor.array::<8>()?),
            election_epoch: cursor.u64()?,
            offset_ns: cursor.i64()?,
            mean_path_delay_ns: cursor.i64()?,
            frequency_ppb: cursor.i64()?,
            error_bound_ns: cursor.u64()?,
            state: LockState::from_u8(cursor.u8()?)
                .ok_or_else(|| Error::InvalidData("recovery estimate state".into()))?,
            adjustment: match cursor.u8()? {
                0 => AdjustmentKind::None,
                1 => AdjustmentKind::Step,
                2 => AdjustmentKind::Slew,
                other => return Err(Error::InvalidData(format!("recovery adjustment {other}"))),
            },
            sample_time_ns: cursor.i64()?,
        };
        let last_good_ns = cursor.i64()?;
        let capture = CaptureRef {
            trace_version: cursor.u16()?,
            record_offset: cursor.u64()?,
            record_sequence: cursor.u64()?,
            trace_path: cursor.opt_string()?,
        };
        if cursor.remaining() != 0 {
            return Err(Error::InvalidData("trailing bytes in recovery snapshot".into()));
        }
        if evidence.estimate_revision != estimate.revision {
            return Err(Error::InvalidData("recovery snapshot revision binding mismatch".into()));
        }
        Ok(Self { schema_version: RECOVERY_FORMAT_VERSION, saved_monotonic, evidence, estimate, last_good_ns, capture })
    }
}

/// The recovery decision record, also stored as a `TraceEvent::Recovery` in
/// the capture so the recovery itself is part of the evidence trail.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecoveryRecord {
    /// Recovery instant in the original anchor domain.
    pub at_ns: i64,
    /// Continuity verdict that governed restoration.
    pub continuity: Continuity,
    /// Evidenced downtime when continuous (zero otherwise).
    pub downtime_ns: u64,
    /// Lock state installed after recovery.
    pub restored_state: LockState,
    /// Error bound of the first recovered reading.
    pub error_bound_ns: u64,
    /// Revision of the estimate being restored.
    pub origin_revision: u64,
    pub origin_source: SourceId,
    pub origin_epoch: u64,
    /// Back-reference to the original capture.
    pub capture: CaptureRef,
    /// Human-readable decision rationale.
    pub detail: String,
}

impl RecoveryRecord {
    pub fn encode_body(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(192);
        out.push(self.continuity.kind());
        let (_, reason, gap) = self.continuity.encode();
        out.push(reason);
        out.extend_from_slice(&gap.to_be_bytes());
        out.extend_from_slice(&self.at_ns.to_be_bytes());
        out.extend_from_slice(&self.error_bound_ns.to_be_bytes());
        out.extend_from_slice(&self.origin_revision.to_be_bytes());
        out.extend_from_slice(&self.origin_source.0);
        out.extend_from_slice(&self.origin_epoch.to_be_bytes());
        out.push(self.restored_state.as_u8());
        out.extend_from_slice(&self.capture.trace_version.to_be_bytes());
        out.extend_from_slice(&self.capture.record_offset.to_be_bytes());
        out.extend_from_slice(&self.capture.record_sequence.to_be_bytes());
        put_opt_string(&mut out, self.capture.trace_path.as_deref());
        put_string(&mut out, &self.detail);
        out
    }

    pub fn decode_body(input: &[u8]) -> Result<Self> {
        let mut cursor = Decoder::new(input);
        let kind = cursor.u8()?;
        let reason = cursor.u8()?;
        let gap = cursor.u64()?;
        let continuity = Continuity::decode(kind, reason, gap)
            .ok_or_else(|| Error::InvalidData("recovery continuity encoding".into()))?;
        let at_ns = cursor.i64()?;
        let error_bound_ns = cursor.u64()?;
        let origin_revision = cursor.u64()?;
        let origin_source = SourceId(cursor.array::<8>()?);
        let origin_epoch = cursor.u64()?;
        let restored_state = LockState::from_u8(cursor.u8()?)
            .ok_or_else(|| Error::InvalidData("recovery restored state".into()))?;
        let capture = CaptureRef {
            trace_version: cursor.u16()?,
            record_offset: cursor.u64()?,
            record_sequence: cursor.u64()?,
            trace_path: cursor.opt_string()?,
        };
        let detail = cursor.string()?;
        if cursor.remaining() != 0 {
            return Err(Error::InvalidData("trailing bytes in recovery record".into()));
        }
        Ok(Self {
            at_ns,
            continuity,
            downtime_ns: match continuity {
                Continuity::Continuous { downtime_ns } => downtime_ns,
                Continuity::Broken { .. } => 0,
            },
            restored_state,
            error_bound_ns,
            origin_revision,
            origin_source,
            origin_epoch,
            capture,
            detail,
        })
    }
}

/// Result of applying a snapshot to a clock.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecoveryOutcome {
    pub record: RecoveryRecord,
    /// The estimate actually installed (widened/downgraded as needed).
    pub estimate: Estimate,
    /// First clock reading after recovery, carrying provenance.
    pub evidence: ClockEvidence,
    pub continuity: Continuity,
}

/// Atomic, CRC-protected store for [`RecoverySnapshot`] files.
pub struct RecoveryStore;

impl RecoveryStore {
    /// Write the snapshot to `path` via a temp file plus atomic rename.
    pub fn save(path: impl AsRef<Path>, snapshot: &RecoverySnapshot) -> Result<()> {
        let path = path.as_ref();
        let body = snapshot.encode_body();
        let mut bytes = Vec::with_capacity(RECOVERY_HEADER_LEN + 4 + body.len() + 4);
        bytes.extend_from_slice(&RECOVERY_MAGIC);
        bytes.extend_from_slice(&RECOVERY_FORMAT_VERSION.to_be_bytes());
        bytes.extend_from_slice(&0u16.to_be_bytes()); // flags
        bytes.extend_from_slice(&0u32.to_be_bytes()); // reserved
        bytes.extend_from_slice(&(body.len() as u32).to_be_bytes());
        bytes.extend_from_slice(&body);
        bytes.extend_from_slice(&crc32(&body).to_be_bytes());

        let tmp = recovery_temp_path(path);
        let mut file = OpenOptions::new().create(true).truncate(true).write(true).open(&tmp)?;
        file.write_all(&bytes)?;
        file.sync_all()?;
        drop(file);
        std::fs::rename(&tmp, path)?;
        Ok(())
    }

    /// Read and validate a snapshot file (magic, version, length, CRC).
    pub fn load(path: impl AsRef<Path>) -> Result<RecoverySnapshot> {
        let path = path.as_ref();
        let mut file = File::open(path)?;
        let mut bytes = Vec::new();
        file.read_to_end(&mut bytes)?;
        if bytes.len() < RECOVERY_HEADER_LEN + 8 {
            return Err(Error::InvalidData("recovery state file is too short".into()));
        }
        if bytes[0..8] != RECOVERY_MAGIC {
            return Err(Error::InvalidData("bad recovery state magic".into()));
        }
        let version = u16::from_be_bytes(bytes[8..10].try_into().unwrap());
        if version != RECOVERY_FORMAT_VERSION {
            return Err(Error::UnsupportedVersion(version));
        }
        let length = u32::from_be_bytes(bytes[16..20].try_into().unwrap()) as usize;
        if length > MAX_BODY_LEN {
            return Err(Error::InvalidData("recovery state payload too large".into()));
        }
        let body_start = RECOVERY_HEADER_LEN + 4;
        let body_end = body_start + length;
        let crc_end = body_end + 4;
        if bytes.len() != crc_end {
            return Err(Error::InvalidData("recovery state length mismatch".into()));
        }
        let body = &bytes[body_start..body_end];
        let stored_crc = u32::from_be_bytes(bytes[body_end..crc_end].try_into().unwrap());
        let actual_crc = crc32(body);
        if stored_crc != actual_crc {
            return Err(Error::Checksum { expected: stored_crc, actual: actual_crc });
        }
        RecoverySnapshot::decode_body(body)
    }

    /// Remove the temp file left by a failed save, if present.
    pub fn cleanup_temp(path: impl AsRef<Path>) {
        let _ = std::fs::remove_file(recovery_temp_path(path.as_ref()));
    }
}

fn recovery_temp_path(path: &Path) -> PathBuf {
    let file_name = path.file_name().map(|name| name.to_os_string()).unwrap_or_else(|| "recovery-state".into());
    let mut tmp = path.to_path_buf();
    tmp.set_file_name(format!(".{}.tmp", file_name.to_string_lossy()));
    tmp
}

/// Collect real monotonic continuity evidence on Linux from the kernel boot
/// id and `/proc/uptime`. The boot id hashed into `epoch_generation` changes
/// exactly across a system boot; the uptime reading is the monotonic base.
#[cfg(target_os = "linux")]
pub fn system_monotonic_evidence() -> std::io::Result<MonotonicEvidence> {
    let boot_id = std::fs::read_to_string("/proc/sys/kernel/random/boot_id")?;
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325; // FNV-1a 64 offset basis
    for byte in boot_id.trim().as_bytes() {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    let uptime = std::fs::read_to_string("/proc/uptime")?;
    let seconds: f64 = uptime
        .split_whitespace()
        .next()
        .and_then(|value| value.parse().ok())
        .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidData, "bad /proc/uptime"))?;
    let monotonic_ns = (seconds.max(0.0) * 1_000_000_000.0) as i64;
    Ok(MonotonicEvidence::new(hash, monotonic_ns))
}

/// Non-Linux fallback: no kernel monotonic evidence provider is wired.
#[cfg(not(target_os = "linux"))]
pub fn system_monotonic_evidence() -> std::io::Result<MonotonicEvidence> {
    Err(std::io::Error::new(
        std::io::ErrorKind::Unsupported,
        "system monotonic evidence is only available on Linux",
    ))
}

fn put_string(out: &mut Vec<u8>, value: &str) {
    let bytes = value.as_bytes();
    let len = bytes.len().min(u16::MAX as usize) as u16;
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(&bytes[..len as usize]);
}

fn put_opt_string(out: &mut Vec<u8>, value: Option<&str>) {
    match value {
        Some(text) => {
            out.push(1);
            put_string(out, text);
        }
        None => out.push(0),
    }
}

struct Decoder<'a> {
    input: &'a [u8],
    position: usize,
}

impl<'a> Decoder<'a> {
    fn new(input: &'a [u8]) -> Self {
        Self { input, position: 0 }
    }

    fn remaining(&self) -> usize {
        self.input.len() - self.position
    }

    fn take(&mut self, length: usize) -> Result<&'a [u8]> {
        let end = self
            .position
            .checked_add(length)
            .ok_or_else(|| Error::InvalidData("recovery cursor overflow".into()))?;
        if end > self.input.len() {
            return Err(Error::InvalidData("short recovery payload".into()));
        }
        let slice = &self.input[self.position..end];
        self.position = end;
        Ok(slice)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N]> {
        Ok(self.take(N)?.try_into().unwrap())
    }

    fn u8(&mut self) -> Result<u8> {
        Ok(self.array::<1>()?[0])
    }

    fn u16(&mut self) -> Result<u16> {
        Ok(u16::from_be_bytes(self.array::<2>()?))
    }

    fn u64(&mut self) -> Result<u64> {
        Ok(u64::from_be_bytes(self.array::<8>()?))
    }

    fn i64(&mut self) -> Result<i64> {
        Ok(i64::from_be_bytes(self.array::<8>()?))
    }

    fn string(&mut self) -> Result<String> {
        let length = self.u16()? as usize;
        let bytes = self.take(length)?;
        String::from_utf8(bytes.to_vec()).map_err(|_| Error::InvalidData("recovery string is not utf-8".into()))
    }

    fn opt_string(&mut self) -> Result<Option<String>> {
        match self.u8()? {
            0 => Ok(None),
            1 => self.string().map(Some),
            other => Err(Error::InvalidData(format!("recovery optional string tag {other}"))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::clock::ClockConfig;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn temp_path(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!(
            "phasecompass-recovery-{name}-{}-{}.pcstate",
            std::process::id(),
            SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos()
        ))
    }

    fn snapshot() -> RecoverySnapshot {
        let domain = ClockDomain::Simulated;
        let estimate = Estimate {
            revision: 8,
            source: SourceId::from_u64(0x1001),
            election_epoch: 1,
            offset_ns: 20_000,
            mean_path_delay_ns: 100_000,
            frequency_ppb: 1_200,
            error_bound_ns: 260_000,
            state: LockState::Holdover,
            adjustment: AdjustmentKind::None,
            sample_time_ns: 9_000_000_000,
        };
        let evidence = ClockEvidence {
            raw: Timestamp::new(domain, 9_000_000_000),
            corrected_ns: 14_000_000_000 - 5_000_000_000 + 6_000,
            error_bound_ns: 260_000,
            estimate_revision: 8,
            source: estimate.source,
            election_epoch: 1,
            state: LockState::Holdover,
            provenance: None,
        };
        let capture = CaptureRef::new(Some("/tmp/original.pccap".into()), 2, 1234, 42);
        RecoverySnapshot::from_parts(evidence, estimate, 6_000_180_000, MonotonicEvidence::new(7, 100_000_000_000), capture)
            .unwrap()
    }

    #[test]
    fn snapshot_and_record_codec_round_trip() {
        let snapshot = snapshot();
        let decoded = RecoverySnapshot::decode_body(&snapshot.encode_body()).unwrap();
        assert_eq!(decoded, snapshot);

        let outcome = snapshot
            .recover(
                &mut DisciplinedClock::new(ClockDomain::Simulated, ClockConfig::default()),
                Timestamp::new(ClockDomain::Simulated, 14_000_000_000),
                MonotonicEvidence::new(7, 105_000_000_000),
                &RecoveryConfig::default(),
            )
            .unwrap();
        let record = outcome.record.clone();
        let decoded_record = RecoveryRecord::decode_body(&record.encode_body()).unwrap();
        assert_eq!(decoded_record, record);
    }

    #[test]
    fn store_save_load_round_trip_and_crc_rejects_corruption() {
        let path = temp_path("store");
        let snapshot = snapshot();
        RecoveryStore::save(&path, &snapshot).unwrap();
        let loaded = RecoveryStore::load(&path).unwrap();
        assert_eq!(loaded, snapshot);
        let mut bytes = std::fs::read(&path).unwrap();
        let last = bytes.len() - 5;
        bytes[last] ^= 0xff;
        std::fs::write(&path, bytes).unwrap();
        assert!(matches!(RecoveryStore::load(&path), Err(Error::Checksum { .. })));
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn continuous_restart_extends_anchor_and_grows_error() {
        let snapshot = snapshot();
        let mut clock = DisciplinedClock::new(ClockDomain::Simulated, ClockConfig::default());
        let now = Timestamp::new(ClockDomain::Simulated, 14_000_000_000);
        let outcome = snapshot
            .recover(&mut clock, now, MonotonicEvidence::new(7, 105_000_000_000), &RecoveryConfig::default())
            .unwrap();
        assert_eq!(outcome.continuity, Continuity::Continuous { downtime_ns: 5_000_000_000 });
        assert_eq!(outcome.evidence.state, LockState::Holdover);
        assert_eq!(outcome.evidence.estimate_revision, 8);
        assert_eq!(outcome.evidence.error_bound_ns, 260_000 + 250_000);
        let expected_corrected = DisciplinedClock::advance_corrected(
            snapshot.evidence.corrected_ns,
            5_000_000_000,
            1_200,
        );
        assert_eq!(outcome.evidence.corrected_ns, expected_corrected);
        let provenance = outcome.evidence.provenance.clone().unwrap();
        assert_eq!(provenance.origin_revision, 8);
        assert_eq!(provenance.capture.record_offset, 1234);
        assert_eq!(provenance.capture.trace_path.as_deref(), Some("/tmp/original.pccap"));
        // Subsequent queries stay monotonic and keep the lineage.
        let later = clock.read(Timestamp::new(ClockDomain::Simulated, 14_000_001_000)).unwrap();
        assert!(later.corrected_ns >= outcome.evidence.corrected_ns);
        assert_eq!(later.provenance, outcome.evidence.provenance);
    }

    #[test]
    fn boot_generation_break_downgrades_and_widens_without_fabrication() {
        let snapshot = snapshot();
        let mut clock = DisciplinedClock::new(ClockDomain::Simulated, ClockConfig::default());
        let now = Timestamp::new(ClockDomain::Simulated, 14_000_000_000);
        let outcome = snapshot
            .recover(&mut clock, now, MonotonicEvidence::new(8, 1_000_000_000), &RecoveryConfig::default())
            .unwrap();
        assert_eq!(outcome.continuity, Continuity::Broken { reason: ContinuityBreak::BootGenerationChanged });
        assert_eq!(outcome.evidence.state, LockState::FreeRun);
        assert_eq!(outcome.evidence.error_bound_ns, 2_000_000_000);
        // Re-based at the current instant with the old offset as a static prior.
        assert_eq!(outcome.evidence.corrected_ns, 14_000_000_000 - 20_000);
        // It must not equal the continuous frequency-extrapolated timeline.
        let continuous = DisciplinedClock::advance_corrected(snapshot.evidence.corrected_ns, 5_000_000_000, 1_200);
        assert_ne!(outcome.evidence.corrected_ns, continuous);
        assert!(matches!(
            outcome.evidence.provenance.unwrap().continuity,
            Continuity::Broken { reason: ContinuityBreak::BootGenerationChanged }
        ));
    }

    #[test]
    fn missing_or_rewound_evidence_is_a_break() {
        let snapshot = snapshot();
        let mut clock = DisciplinedClock::new(ClockDomain::Simulated, ClockConfig::default());
        let now = Timestamp::new(ClockDomain::Simulated, 14_000_000_000);
        let missing = snapshot
            .recover(&mut clock, now, MonotonicEvidence::UNAVAILABLE, &RecoveryConfig::default())
            .unwrap();
        assert!(matches!(missing.continuity, Continuity::Broken { reason: ContinuityBreak::EvidenceMissing }));

        let mut clock = DisciplinedClock::new(ClockDomain::Simulated, ClockConfig::default());
        let rewound = snapshot
            .recover(&mut clock, now, MonotonicEvidence::new(7, 50_000_000_000), &RecoveryConfig::default())
            .unwrap();
        assert!(matches!(rewound.continuity, Continuity::Broken { reason: ContinuityBreak::MonotonicRewound }));
        assert_eq!(rewound.evidence.state, LockState::FreeRun);
    }

    #[test]
    fn domain_and_revision_mismatches_are_rejected() {
        let snapshot = snapshot();
        let mut clock = DisciplinedClock::new(ClockDomain::Simulated, ClockConfig::default());
        let wrong_domain = Timestamp::new(ClockDomain::Monotonic, 14_000_000_000);
        assert!(matches!(
            snapshot.recover(&mut clock, wrong_domain, MonotonicEvidence::new(7, 105_000_000_000), &RecoveryConfig::default()),
            Err(Error::DomainMismatch)
        ));
        let mut bad = snapshot.clone();
        bad.evidence.estimate_revision = 99;
        assert!(RecoverySnapshot::from_parts(
            bad.evidence.clone(),
            bad.estimate,
            bad.last_good_ns,
            bad.saved_monotonic,
            bad.capture,
        )
        .is_err());
    }
}

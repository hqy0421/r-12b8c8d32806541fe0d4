use std::fmt::{Display, Formatter};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash, Default)]
pub struct SourceId(pub [u8; 8]);

impl SourceId {
    pub const ZERO: Self = Self([0; 8]);

    pub const fn from_u64(value: u64) -> Self {
        Self(value.to_be_bytes())
    }

    pub const fn as_u64(self) -> u64 {
        u64::from_be_bytes(self.0)
    }
}

impl Display for SourceId {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        for (index, byte) in self.0.iter().enumerate() {
            if index == 4 {
                f.write_str(":")?;
            }
            write!(f, "{byte:02x}")?;
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash)]
#[repr(u8)]
pub enum ClockDomain {
    Realtime = 1,
    Monotonic = 2,
    Simulated = 3,
}

impl ClockDomain {
    pub fn from_u8(value: u8) -> Option<Self> {
        match value {
            1 => Some(Self::Realtime),
            2 => Some(Self::Monotonic),
            3 => Some(Self::Simulated),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash)]
pub struct Timestamp {
    pub domain: ClockDomain,
    pub nanos: i64,
}

impl Timestamp {
    pub const fn new(domain: ClockDomain, nanos: i64) -> Self {
        Self { domain, nanos }
    }

    pub fn checked_delta(self, earlier: Self) -> Option<i64> {
        (self.domain == earlier.domain).then(|| self.nanos.saturating_sub(earlier.nanos))
    }

    pub fn saturating_add(self, delta: i64) -> Self {
        Self { domain: self.domain, nanos: self.nanos.saturating_add(delta) }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct ExchangeKey {
    pub source: SourceId,
    pub domain: u8,
    pub sequence: u16,
    pub epoch: u64,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LockState {
    FreeRun,
    Acquiring,
    Locked,
    Holdover,
}

impl LockState {
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::FreeRun => 0,
            Self::Acquiring => 1,
            Self::Locked => 2,
            Self::Holdover => 3,
        }
    }

    pub const fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::FreeRun),
            1 => Some(Self::Acquiring),
            2 => Some(Self::Locked),
            3 => Some(Self::Holdover),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SampleDisposition {
    Accepted,
    DelayOutlier,
    NegativeDelay,
    StaleEpoch,
    DomainMismatch,
    Duplicate,
}

impl SampleDisposition {
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::Accepted => 0,
            Self::DelayOutlier => 1,
            Self::NegativeDelay => 2,
            Self::StaleEpoch => 3,
            Self::DomainMismatch => 4,
            Self::Duplicate => 5,
        }
    }

    pub const fn from_u8(value: u8) -> Option<Self> {
        match value {
            0 => Some(Self::Accepted),
            1 => Some(Self::DelayOutlier),
            2 => Some(Self::NegativeDelay),
            3 => Some(Self::StaleEpoch),
            4 => Some(Self::DomainMismatch),
            5 => Some(Self::Duplicate),
            _ => None,
        }
    }
}

/// Coordinates that locate the original capture record a recovery was built
/// from. The path is informational; `record_offset`/`record_sequence` name the
/// exact last evidence record inside the versioned capture.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CaptureRef {
    /// Capture file path as supplied when the capture was written, if known.
    pub trace_path: Option<String>,
    /// Trace format version (currently 1 or 2), stored as a plain code so the
    /// foundational types do not depend on the trace module.
    pub trace_version: u16,
    /// Byte offset of the referenced record header in the capture file.
    pub record_offset: u64,
    /// Contiguous trace sequence of the referenced record.
    pub record_sequence: u64,
}

impl CaptureRef {
    pub fn new(trace_path: Option<String>, trace_version: u16, record_offset: u64, record_sequence: u64) -> Self {
        Self { trace_path, trace_version, record_offset, record_sequence }
    }
}

/// Evidence about the monotonic time base spanning a process restart.
///
/// `epoch_generation` identifies the monotonic clock epoch (on Linux the
/// kernel boot id hashed to a u64). A process restart inside the same boot
/// keeps the monotonic base running, so two readings from the same generation
/// yield a real downtime gap. A system reboot changes the generation and
/// invalidates cross-restart time arithmetic. `epoch_generation == 0` means
/// the evidence source is unavailable.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct MonotonicEvidence {
    pub epoch_generation: u64,
    pub monotonic_ns: i64,
}

impl MonotonicEvidence {
    pub const UNAVAILABLE: Self = Self { epoch_generation: 0, monotonic_ns: 0 };

    pub const fn new(epoch_generation: u64, monotonic_ns: i64) -> Self {
        Self { epoch_generation, monotonic_ns }
    }

    pub const fn available(self) -> bool { self.epoch_generation != 0 }
}

/// Why monotonic continuity could not be established across a restart.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ContinuityBreak {
    /// The monotonic epoch generation changed (system boot / clock domain
    /// reset); the saved and current monotonic readings are not comparable.
    BootGenerationChanged,
    /// The current monotonic reading precedes the saved one.
    MonotonicRewound,
    /// Continuity evidence was missing on either side.
    EvidenceMissing,
}

impl ContinuityBreak {
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::BootGenerationChanged => 1,
            Self::MonotonicRewound => 2,
            Self::EvidenceMissing => 3,
        }
    }

    pub const fn from_u8(value: u8) -> Option<Self> {
        match value {
            1 => Some(Self::BootGenerationChanged),
            2 => Some(Self::MonotonicRewound),
            3 => Some(Self::EvidenceMissing),
            _ => None,
        }
    }
}

/// Verdict of the monotonic-continuity check performed at recovery.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Continuity {
    /// Same monotonic epoch and consistent readings; the downtime gap is real
    /// and may be used to extend holdover extrapolation and error growth.
    Continuous { downtime_ns: u64 },
    /// Continuity cannot be proven. Time must not be extrapolated across the
    /// break as if the clock had run continuously.
    Broken { reason: ContinuityBreak },
}

impl Continuity {
    pub const KIND_CONTINUOUS: u8 = 0;
    pub const KIND_BROKEN: u8 = 1;

    pub const fn kind(self) -> u8 {
        match self {
            Self::Continuous { .. } => Self::KIND_CONTINUOUS,
            Self::Broken { .. } => Self::KIND_BROKEN,
        }
    }

    /// Encodes as `(kind, break_reason_code, downtime_ns)`; the reason code is
    /// zero for the continuous variant.
    pub const fn encode(self) -> (u8, u8, u64) {
        match self {
            Self::Continuous { downtime_ns } => (Self::KIND_CONTINUOUS, 0, downtime_ns),
            Self::Broken { reason } => (Self::KIND_BROKEN, reason.as_u8(), 0),
        }
    }

    pub fn decode(kind: u8, reason: u8, downtime_ns: u64) -> Option<Self> {
        match kind {
            Self::KIND_CONTINUOUS => Some(Self::Continuous { downtime_ns }),
            Self::KIND_BROKEN => Some(Self::Broken { reason: ContinuityBreak::from_u8(reason)? }),
            _ => None,
        }
    }

    pub const fn is_continuous(self) -> bool { matches!(self, Self::Continuous { .. }) }
}

/// Provenance attached to a clock reading produced after a restart recovery.
/// It lets every post-recovery query point back at the pre-restart estimate
/// revision and the original capture record, and records the continuity
/// verdict that governed how the anchor was restored.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RecoveryProvenance {
    /// Last estimate revision captured before the restart.
    pub origin_revision: u64,
    /// Source that owned the recovered anchor.
    pub origin_source: SourceId,
    /// Election epoch of the recovered anchor.
    pub origin_epoch: u64,
    /// Coordinates of the original capture record.
    pub capture: CaptureRef,
    /// Continuity verdict used by the recovery decision.
    pub continuity: Continuity,
}

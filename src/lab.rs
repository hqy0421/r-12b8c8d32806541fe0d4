use crate::clock::{ClockConfig, ClockEvidence, DisciplinedClock};
use crate::correlate::{Correlator, CorrelatorConfig, TimestampSample};
use crate::elect::{ElectionConfig, ElectionDecision, Elector, SourceDataset};
use crate::error::{Error, Result};
use crate::recovery::{RecoveryConfig, RecoveryOutcome, RecoveryRecord, RecoverySnapshot, RecoveryStore};
use crate::servo::{Servo, ServoConfig, ServoDecision};
use crate::trace::{TraceEvent, TraceVersion, TraceWriter};
use crate::types::{
    CaptureRef, ClockDomain, ExchangeKey, MonotonicEvidence, SampleDisposition, SourceId, Timestamp,
};
use crate::wire::{ClockQuality, Header, Message};
use std::path::Path;

#[derive(Clone, Copy, Debug)]
pub struct SimulatedSource {
    pub id: SourceId,
    pub priority: u8,
    pub phase_offset_ns: i64,
    pub frequency_ppb: i64,
    pub forward_delay_ns: i64,
    pub reverse_delay_ns: i64,
}

impl SimulatedSource {
    pub fn master_time(&self, local_ns: i64) -> i64 {
        let drift = ((local_ns as i128 * self.frequency_ppb as i128) / 1_000_000_000) as i64;
        local_ns.saturating_sub(self.phase_offset_ns).saturating_add(drift)
    }

    pub fn dataset(&self) -> SourceDataset {
        SourceDataset { identity: self.id, quality: ClockQuality { priority1: self.priority, class: 6, accuracy: 0x21, variance: 100,
            priority2: self.priority, steps_removed: 0 }, time_source: 0x20 }
    }
}

#[derive(Clone, Debug)]
pub struct ScenarioReport {
    pub name: String,
    pub elections: Vec<ElectionDecision>,
    pub samples: Vec<TimestampSample>,
    pub servo_decisions: Vec<ServoDecision>,
    pub clock_reads: Vec<ClockEvidence>,
    pub recovery_records: Vec<RecoveryRecord>,
    pub stale_injections: Vec<SampleDisposition>,
    pub trace_records: usize,
    pub notes: Vec<String>,
}

impl ScenarioReport {
    fn new(name: impl Into<String>) -> Self {
        Self { name: name.into(), elections: Vec::new(), samples: Vec::new(), servo_decisions: Vec::new(),
            clock_reads: Vec::new(), recovery_records: Vec::new(), stale_injections: Vec::new(),
            trace_records: 0, notes: Vec::new() }
    }

    pub fn render(&self) -> String {
        let mut output = format!("scenario={} elections={} samples={} decisions={} reads={} recoveries={} trace_records={}\n",
            self.name, self.elections.len(), self.samples.len(), self.servo_decisions.len(), self.clock_reads.len(),
            self.recovery_records.len(), self.trace_records);
        for election in &self.elections {
            output.push_str(&format!("election epoch={} previous={:?} selected={:?} reason={:?} at={}\n",
                election.epoch, election.previous, election.selected, election.reason, election.at_ns));
        }
        for recovery in &self.recovery_records {
            output.push_str(&format!(
                "recovery revision={} source={} epoch={} state={:?} continuity={:?} downtime_ns={} error_ns={} capture@offset{}#{}\n",
                recovery.origin_revision, recovery.origin_source, recovery.origin_epoch, recovery.restored_state,
                recovery.continuity, recovery.downtime_ns, recovery.error_bound_ns,
                recovery.capture.record_offset, recovery.capture.record_sequence));
            output.push_str(&format!("recovery detail={}\n", recovery.detail));
        }
        if let Some(sample) = self.samples.last() {
            output.push_str(&format!("last_sample source={} seq={} offset_ns={} delay_ns={}\n",
                sample.key.source, sample.key.sequence, sample.offset_ns, sample.mean_path_delay_ns));
        }
        if let Some(read) = self.clock_reads.last() {
            output.push_str(&format!("clock corrected_ns={} error_ns={} revision={} state={:?} provenance={}\n",
                read.corrected_ns, read.error_bound_ns, read.estimate_revision, read.state,
                read.provenance.as_ref().map(|p| format!("yes(origin_rev={},capture_offset={})", p.origin_revision, p.capture.record_offset))
                    .unwrap_or_else(|| "no".into())));
        }
        for disposition in &self.stale_injections {
            output.push_str(&format!("stale_injection disposition={disposition:?}\n"));
        }
        for note in &self.notes { output.push_str(&format!("note={note}\n")); }
        output
    }
}

pub struct Laboratory {
    domain_number: u8,
    domain: ClockDomain,
    elector: Elector,
    correlator: Correlator,
    servo: Servo,
    clock: DisciplinedClock,
    trace: Option<TraceWriter>,
}

impl Laboratory {
    /// Create a laboratory with a fresh, truncated capture (normal first start).
    pub fn new(trace_path: Option<&Path>) -> Result<Self> {
        Self::open(trace_path, false)
    }

    /// Create a laboratory. When `append_trace` is set and `trace_path` exists,
    /// the capture is opened for appended records as a restarted process would.
    pub fn open(trace_path: Option<&Path>, append_trace: bool) -> Result<Self> {
        let trace = match trace_path {
            Some(path) if append_trace => Some(TraceWriter::open_append(path)?),
            Some(path) => Some(TraceWriter::create(path, TraceVersion::V2)?),
            None => None,
        };
        Ok(Self {
            domain_number: 7,
            domain: ClockDomain::Simulated,
            elector: Elector::new(ElectionConfig { qualify_announces: 2, timeout_multiplier: 3, switch_holdoff_ns: 0 }),
            correlator: Correlator::new(CorrelatorConfig::default()),
            servo: Servo::new(ServoConfig::default()),
            clock: DisciplinedClock::new(ClockDomain::Simulated, ClockConfig::default()),
            trace,
        })
    }

    pub fn trace_path(&self) -> Option<&Path> {
        self.trace.as_ref().map(TraceWriter::path)
    }

    /// Coordinates of the last capture record, used to bind a recovery
    /// checkpoint back to the original evidence.
    pub fn capture_ref(&self) -> Option<CaptureRef> {
        let trace = self.trace.as_ref()?;
        let (record_offset, record_sequence) = trace.last_record_coordinates()?;
        Some(CaptureRef::new(
            Some(trace.path().display().to_string()),
            trace.version().code(),
            record_offset,
            record_sequence,
        ))
    }

    fn append(&mut self, event: TraceEvent, report: &mut ScenarioReport) -> Result<()> {
        if let Some(trace) = &mut self.trace { trace.append(&event)?; report.trace_records += 1; }
        Ok(())
    }

    /// Read the clock at `now_ns`, record the evidence in the report and
    /// append it to the capture.
    pub fn read_clock(&mut self, now_ns: i64, report: &mut ScenarioReport) -> Result<ClockEvidence> {
        let evidence = self.clock.read(Timestamp::new(self.domain, now_ns))?;
        report.clock_reads.push(evidence.clone());
        self.append(TraceEvent::Clock(evidence.clone()), report)?;
        Ok(evidence)
    }

    /// Feed a complete timestamp sample from an external source through the
    /// correlation/election binding and servo. A sample rejected by the
    /// active epoch/source binding is recorded as a disposition and never
    /// reaches the servo or the clock.
    pub fn inject_sample(&mut self, sample: TimestampSample, report: &mut ScenarioReport) -> Result<SampleDisposition> {
        let result = self.correlator.ingest_sample(sample);
        let disposition = result.disposition;
        report.stale_injections.push(disposition);
        if let Some(sample) = result.sample {
            report.samples.push(sample);
            self.append(TraceEvent::Sample(sample), report)?;
            let decision = self.servo.ingest(sample);
            report.servo_decisions.push(decision);
            self.append(TraceEvent::Servo { decision }, report)?;
            if let Some(estimate) = decision.estimate {
                self.clock.publish(estimate, Timestamp::new(self.domain, sample.completed_at_ns))?;
                self.append(TraceEvent::Estimate(estimate), report)?;
                let evidence = self.clock.read(Timestamp::new(self.domain, sample.completed_at_ns + 1_000_000))?;
                report.clock_reads.push(evidence.clone());
                self.append(TraceEvent::Clock(evidence), report)?;
            }
        }
        Ok(disposition)
    }

    /// Build and atomically persist the recovery checkpoint for the current
    /// last estimate and anchor evidence.
    pub fn save_recovery_checkpoint(
        &self,
        state_path: &Path,
        evidence: &ClockEvidence,
        saved_monotonic: MonotonicEvidence,
    ) -> Result<RecoverySnapshot> {
        let estimate = self.servo.latest().ok_or(Error::NoEstimate)?;
        let last_good_ns = self.servo.last_good_time_ns().unwrap_or(evidence.raw.nanos);
        let capture = self.capture_ref().ok_or_else(|| {
            Error::InvalidData("recovery checkpoint requires a trace capture to reference".into())
        })?;
        let snapshot = RecoverySnapshot::from_parts(evidence.clone(), estimate, last_good_ns, saved_monotonic, capture)?;
        RecoveryStore::save(state_path, &snapshot)?;
        Ok(snapshot)
    }

    /// Simulate a restart: load the checkpoint, verify continuity and restore
    /// both the clock anchor and the servo revision/binding into this fresh
    /// laboratory.
    pub fn recover_from_checkpoint(
        &mut self,
        state_path: &Path,
        now: Timestamp,
        current_monotonic: MonotonicEvidence,
        config: &RecoveryConfig,
    ) -> Result<(RecoverySnapshot, RecoveryOutcome)> {
        let snapshot = RecoveryStore::load(state_path)?;
        let outcome = snapshot.recover(&mut self.clock, now, current_monotonic, config)?;
        self.servo.restore_recovery(outcome.estimate, snapshot.last_good_ns);
        Ok((snapshot, outcome))
    }

    /// Record a recovery decision in both the report and the capture trail.
    pub fn record_recovery(&mut self, record: RecoveryRecord, report: &mut ScenarioReport) -> Result<()> {
        report.recovery_records.push(record.clone());
        self.append(TraceEvent::Recovery(record), report)
    }

    pub fn announce(&mut self, source: SimulatedSource, sequence: u16, now_ns: i64, report: &mut ScenarioReport) -> Result<()> {
        if let Some(decision) = self.elector.observe_announce(source.dataset(), sequence, 250_000_000, now_ns) {
            self.apply_election(decision, report)?;
        }
        Ok(())
    }

    pub fn tick(&mut self, now_ns: i64, report: &mut ScenarioReport) -> Result<()> {
        if let Some(decision) = self.elector.tick(now_ns) { self.apply_election(decision, report)?; }
        if let Some(estimate) = self.servo.tick(now_ns, 1_000_000_000) {
            self.clock.publish(estimate, Timestamp::new(self.domain, now_ns))?;
            self.append(TraceEvent::Estimate(estimate), report)?;
        }
        Ok(())
    }

    fn apply_election(&mut self, decision: ElectionDecision, report: &mut ScenarioReport) -> Result<()> {
        self.correlator.set_active_source(decision.selected, decision.epoch, decision.at_ns);
        self.servo.select_source(decision.selected, decision.epoch, decision.at_ns);
        report.elections.push(decision);
        self.append(TraceEvent::Election(decision), report)
    }

    pub fn exchange(&mut self, source: SimulatedSource, sequence: u16, local_start_ns: i64, report: &mut ScenarioReport) -> Result<()> {
        let (active, epoch) = self.elector.require_active()?;
        if active != source.id { return Err(Error::InvalidData("exchange source is not elected".into())); }
        let t1 = source.master_time(local_start_ns);
        let t2 = local_start_ns.saturating_add(source.forward_delay_ns);
        let t3 = t2.saturating_add(100_000);
        let t4 = source.master_time(t3).saturating_add(source.reverse_delay_ns);
        let header = |correction| Header { domain: self.domain_number, sequence, source: source.id, flags: Header::TWO_STEP, correction_nanos: correction };
        let messages = [
            (Message::Sync { header: header(0), origin: None }, Timestamp::new(self.domain, t2)),
            (Message::FollowUp { header: header(0), precise_origin: Timestamp::new(self.domain, t1) }, Timestamp::new(self.domain, t2)),
            (Message::DelayReq { header: header(0), sent_at: Timestamp::new(self.domain, t3) }, Timestamp::new(self.domain, t3)),
            (Message::DelayResp { header: header(0), request_received_at: Timestamp::new(self.domain, t4), requester: SourceId::from_u64(0xfeed) }, Timestamp::new(self.domain, t3)),
        ];
        for (message, local_timestamp) in messages {
            let result = self.correlator.ingest(&message, local_timestamp, t3)?;
            if let Some(sample) = result.sample {
                if sample.key.epoch != epoch { return Err(Error::StaleEpoch { expected: epoch, actual: sample.key.epoch }); }
                report.samples.push(sample);
                self.append(TraceEvent::Sample(sample), report)?;
                let decision = self.servo.ingest(sample);
                report.servo_decisions.push(decision);
                self.append(TraceEvent::Servo { decision }, report)?;
                if let Some(estimate) = decision.estimate {
                    self.clock.publish(estimate, Timestamp::new(self.domain, t3))?;
                    self.append(TraceEvent::Estimate(estimate), report)?;
                    let evidence = self.clock.read(Timestamp::new(self.domain, t3.saturating_add(1_000_000)))?;
                    report.clock_reads.push(evidence.clone());
                    self.append(TraceEvent::Clock(evidence), report)?;
                }
            }
        }
        Ok(())
    }

    pub fn finish(mut self) -> Result<()> {
        if let Some(trace) = &mut self.trace { trace.flush_durable()?; }
        Ok(())
    }
}

pub fn run_scenario(name: &str, trace_path: Option<&Path>) -> Result<ScenarioReport> {
    if name == "restart-holdover" {
        return run_restart_holdover(trace_path, None, false);
    }
    let primary = SimulatedSource { id: SourceId::from_u64(0x1001), priority: 10, phase_offset_ns: 40_000,
        frequency_ppb: 1_200, forward_delay_ns: 80_000, reverse_delay_ns: 120_000 };
    let backup = SimulatedSource { id: SourceId::from_u64(0x2002), priority: 20, phase_offset_ns: -90_000,
        frequency_ppb: -800, forward_delay_ns: 100_000, reverse_delay_ns: 100_000 };
    let mut lab = Laboratory::new(trace_path)?;
    let mut report = ScenarioReport::new(name);
    for sequence in 1..=2 { lab.announce(primary, sequence, sequence as i64 * 10_000_000, &mut report)?; }
    for sequence in 1..=2 { lab.announce(backup, sequence, 30_000_000 + sequence as i64 * 10_000_000, &mut report)?; }
    match name {
        "baseline" => {
            for sequence in 1..=12 { lab.exchange(primary, sequence, 1_000_000_000 * sequence as i64, &mut report)?; }
        }
        "delay-step" => {
            for sequence in 1..=6 { lab.exchange(primary, sequence, 1_000_000_000 * sequence as i64, &mut report)?; }
            let changed = SimulatedSource { forward_delay_ns: 2_500_000, ..primary };
            lab.exchange(changed, 7, 7_000_000_000, &mut report)?;
            for sequence in 8..=12 { lab.exchange(primary, sequence, 1_000_000_000 * sequence as i64, &mut report)?; }
            report.notes.push("one path-delay spike is retained in trace and rejected by the servo".into());
        }
        "source-failover" => {
            for sequence in 1..=6 { lab.exchange(primary, sequence, 1_000_000_000 * sequence as i64, &mut report)?; }
            for sequence in 3..=5 { lab.announce(backup, sequence, 6_500_000_000 + sequence as i64, &mut report)?; }
            lab.tick(7_000_000_000, &mut report)?;
            for sequence in 20..=27 { lab.exchange(backup, sequence, 8_000_000_000 + sequence as i64 * 1_000_000_000, &mut report)?; }
            report.notes.push("old-source exchanges are orphaned at the election epoch boundary".into());
        }
        "sequence-wrap" => {
            for (index, sequence) in [65534u16, 65535, 0, 1, 2, 3, 4].into_iter().enumerate() {
                lab.exchange(primary, sequence, 1_000_000_000 * (index as i64 + 1), &mut report)?;
            }
        }
        other => return Err(Error::InvalidData(format!("unknown scenario {other}"))),
    }
    lab.finish()?;
    Ok(report)
}

/// End-to-end restart-in-holdover scenario.
///
/// Phase 1 runs the primary to Locked, lets it time out into Holdover and
/// persists a recovery checkpoint bound to the last estimate revision, the
/// simulated domain, the calibrated anchor, frequency, error moment and the
/// original capture coordinates. Phase 2 constructs a fresh laboratory (the
/// in-process equivalent of a service restart), opens the capture append-only,
/// verifies monotonic continuity, restores the anchor, rejects a late old-source
/// sample, lets the backup qualify through a fresh election and takes over
/// smoothly. When `break_domain` is set the restart evidence carries a new boot
/// generation, exercising the downgrade/widen-error path.
pub fn run_restart_holdover(
    trace_path: Option<&Path>,
    state_path: Option<&Path>,
    break_domain: bool,
) -> Result<ScenarioReport> {
    let default_trace = std::env::temp_dir().join("phasecompass-restart-holdover.pccap");
    let default_state = std::env::temp_dir().join("phasecompass-restart-holdover.pcstate");
    let trace_path: &Path = trace_path.unwrap_or(&default_trace);
    let state_path: &Path = state_path.unwrap_or(&default_state);

    let primary = SimulatedSource { id: SourceId::from_u64(0x1001), priority: 10, phase_offset_ns: 40_000,
        frequency_ppb: 1_200, forward_delay_ns: 80_000, reverse_delay_ns: 120_000 };
    let backup = SimulatedSource { id: SourceId::from_u64(0x2002), priority: 20, phase_offset_ns: -90_000,
        frequency_ppb: -800, forward_delay_ns: 100_000, reverse_delay_ns: 100_000 };

    let scenario_name = if break_domain { "restart-holdover-domain-break" } else { "restart-holdover" };
    let mut report = ScenarioReport::new(scenario_name);
    let boot_generation = 0x5151_0001u64;
    let saved_monotonic = MonotonicEvidence::new(boot_generation, 100_000_000_000);

    // ---- Phase 1: lock, lose the primary, enter holdover, persist state ----
    {
        let mut lab = Laboratory::new(Some(trace_path))?;
        for sequence in 1..=2 {
            lab.announce(primary, sequence, sequence as i64 * 10_000_000, &mut report)?;
        }
        for sequence in 1..=6 {
            lab.exchange(primary, sequence, 1_000_000_000 * sequence as i64, &mut report)?;
        }
        lab.tick(7_000_000_000, &mut report)?;
        lab.tick(9_000_000_000, &mut report)?;
        let save_evidence = lab.read_clock(9_000_000_000, &mut report)?;
        let snapshot = lab.save_recovery_checkpoint(state_path, &save_evidence, saved_monotonic)?;
        report.notes.push(format!(
            "checkpoint written: revision={} state={:?} domain={:?} frequency_ppb={} error_at_ns={} capture@offset{}#{}",
            snapshot.estimate.revision, snapshot.estimate.state, snapshot.evidence.raw.domain,
            snapshot.estimate.frequency_ppb, snapshot.estimate.sample_time_ns,
            snapshot.capture.record_offset, snapshot.capture.record_sequence
        ));
        lab.finish()?;
    }

    // ---- Phase 2: restart with continuity evidence and recover ----------
    let restart_now = Timestamp::new(ClockDomain::Simulated, 14_000_000_000);
    let restart_monotonic = if break_domain {
        // System reboot: new boot generation, monotonic base reset.
        MonotonicEvidence::new(boot_generation.wrapping_add(1), 1_000_000_000)
    } else {
        // Same boot, process restarted 5 s after the checkpoint.
        MonotonicEvidence::new(boot_generation, 105_000_000_000)
    };

    let mut lab = Laboratory::open(Some(trace_path), true)?;
    let (_snapshot, outcome) =
        lab.recover_from_checkpoint(state_path, restart_now, restart_monotonic, &RecoveryConfig::default())?;
    let recovery_evidence = outcome.evidence.clone();
    lab.record_recovery(outcome.record.clone(), &mut report)?;
    report.clock_reads.push(recovery_evidence.clone());
    lab.append(TraceEvent::Clock(recovery_evidence), &mut report)?;
    report.notes.push(format!(
        "recovered: continuity={:?} installed_state={:?} error_ns={}",
        outcome.continuity, outcome.record.restored_state, outcome.record.error_bound_ns
    ));

    // A late exchange from the old primary (timestamps from the pre-restart
    // era) must be rejected by the fresh election binding and must not restore
    // Locked.
    let late_old_source = TimestampSample {
        key: ExchangeKey { source: primary.id, domain: 7, sequence: 900, epoch: 1 },
        timestamp_domain: ClockDomain::Simulated,
        t1_master_send: 6_400_000_000,
        t2_local_receive: 6_400_100_000,
        t3_local_send: 6_400_200_000,
        t4_master_receive: 6_400_300_000,
        sync_correction_ns: 0,
        delay_correction_ns: 0,
        offset_ns: 20_000,
        mean_path_delay_ns: 100_000,
        completed_at_ns: 6_500_000_000,
    };
    let disposition = lab.inject_sample(late_old_source, &mut report)?;
    report.notes.push(format!(
        "late old-source sample disposition={disposition:?}; recovery state alone never grants Locked"
    ));
    if disposition != SampleDisposition::StaleEpoch {
        return Err(Error::InvalidData(format!(
            "late old-source sample must be StaleEpoch after restart, got {disposition:?}"
        )));
    }

    // The backup qualifies through fresh announces in the new process and is
    // elected with the new election epoch; the restored servo barrier clears.
    for sequence in 3..=4 {
        lab.announce(backup, sequence, 15_000_000_000 + sequence as i64 * 10_000_000, &mut report)?;
    }
    // Smooth takeover: enough backup exchanges to reach Locked.
    for index in 0..6u16 {
        lab.exchange(backup, 30 + index, 16_000_000_000 + index as i64 * 1_000_000_000, &mut report)?;
    }
    report.notes.push(
        "backup qualified after restart and took over smoothly; post-recovery queries retain the original capture provenance".into(),
    );
    lab.finish()?;
    Ok(report)
}

pub fn write_v1_sample(path: &Path) -> Result<usize> {
    let source = SourceId::from_u64(0x0102_0304_0506_0708);
    let mut writer = TraceWriter::create(path, TraceVersion::V1)?;
    for sequence in 1..=8u16 {
        let start = sequence as i64 * 1_000_000_000;
        let sample = TimestampSample::calculate(
            ExchangeKey { source, domain: 7, sequence, epoch: 1 },
            Timestamp::new(ClockDomain::Simulated, start), Timestamp::new(ClockDomain::Simulated, start + 120_000),
            Timestamp::new(ClockDomain::Simulated, start + 220_000), Timestamp::new(ClockDomain::Simulated, start + 300_000),
            0, 0, start + 220_000,
        )?;
        writer.append(&TraceEvent::Sample(sample))?;
    }
    writer.flush_durable()?;
    Ok(8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn baseline_reaches_locked_clock() {
        let report = run_scenario("baseline", None).unwrap();
        assert_eq!(report.samples.len(), 12);
        assert_eq!(report.clock_reads.last().unwrap().state, crate::types::LockState::Locked);
        assert!(report.clock_reads.windows(2).all(|pair| pair[1].corrected_ns >= pair[0].corrected_ns));
    }

    #[test]
    fn failover_changes_epoch_and_source() {
        let report = run_scenario("source-failover", None).unwrap();
        assert!(report.elections.len() >= 2);
        assert_ne!(report.elections.first().unwrap().selected, report.elections.last().unwrap().selected);
    }
}

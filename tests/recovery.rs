//! End-to-end contract tests for restart recovery in holdover.
//!
//! These drive the deterministic `restart-holdover` scenario twice (same-boot
//! continuity and boot-generation break), then inspect the durable state file
//! and the capture trail to verify every requirement of the recovery design.

use phasecompass::lab::run_restart_holdover;
use phasecompass::recovery::{RecoveryRecord, RecoveryStore};
use phasecompass::trace::{TraceEvent, TraceReader, TraceVersion, TraceWriter};
use phasecompass::types::{Continuity, LockState, SampleDisposition};
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

fn temp_paths(name: &str) -> (PathBuf, PathBuf) {
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos();
    let dir = std::env::temp_dir();
    (
        dir.join(format!("phasecompass-recovery-{name}-{}-{nanos}.pccap", std::process::id())),
        dir.join(format!("phasecompass-recovery-{name}-{}-{nanos}.pcstate", std::process::id())),
    )
}

fn cleanup(paths: &[&PathBuf]) {
    for path in paths {
        let _ = std::fs::remove_file(path);
    }
}

fn read_events(trace: &PathBuf) -> Vec<TraceEvent> {
    TraceReader::open(trace).unwrap().read_all().unwrap().into_iter().map(|record| record.event).collect()
}

#[test]
fn continuous_restart_recovers_holdover_and_backup_takes_over() {
    let (trace, state) = temp_paths("continuous");
    let report = run_restart_holdover(Some(&trace), Some(&state), false).unwrap();

    // The durable checkpoint binds revision/domain/calibration/frequency/time.
    let snapshot = RecoveryStore::load(&state).unwrap();
    assert_eq!(snapshot.estimate.revision, 8);
    assert_eq!(snapshot.evidence.estimate_revision, 8);
    assert_eq!(snapshot.evidence.raw.domain, phasecompass::ClockDomain::Simulated);
    assert_eq!(snapshot.estimate.frequency_ppb, -1_200);
    assert_eq!(snapshot.estimate.sample_time_ns, 9_000_000_000);
    assert_eq!(snapshot.last_good_ns, 6_000_180_000);
    assert!(snapshot.capture.record_offset > 0);
    assert_eq!(snapshot.capture.trace_version, TraceVersion::V2.code());
    assert!(snapshot.capture.trace_path.as_deref().unwrap().ends_with(".pccap"));

    // Exactly one recovery record, continuous verdict with the 5 s gap.
    assert_eq!(report.recovery_records.len(), 1);
    let recovery = &report.recovery_records[0];
    assert_eq!(recovery.continuity, Continuity::Continuous { downtime_ns: 5_000_000_000 });
    assert_eq!(recovery.restored_state, LockState::Holdover);
    assert_eq!(recovery.origin_revision, snapshot.estimate.revision);
    assert_eq!(recovery.capture.record_offset, snapshot.capture.record_offset);
    assert_eq!(recovery.capture.record_sequence, snapshot.capture.record_sequence);

    // The late old-source injection is rejected by the fresh election binding.
    assert_eq!(report.stale_injections, vec![SampleDisposition::StaleEpoch]);

    // The first post-restart query is the recovered holdover evidence with
    // error grown by drift over the downtime and provenance to the capture.
    let recovered_read = report
        .clock_reads
        .iter()
        .find(|read| read.provenance.is_some())
        .expect("recovery evidence must carry provenance");
    assert_eq!(recovered_read.estimate_revision, 8);
    assert_eq!(recovered_read.state, LockState::Holdover);
    assert_eq!(
        recovered_read.error_bound_ns,
        snapshot.estimate.error_bound_ns + 250_000 // 5 s * 50_000 ppb
    );
    let provenance = recovered_read.provenance.as_ref().unwrap();
    assert_eq!(provenance.origin_revision, 8);
    assert_eq!(provenance.capture.record_offset, snapshot.capture.record_offset);
    assert_eq!(provenance.continuity, Continuity::Continuous { downtime_ns: 5_000_000_000 });

    // The backup qualifies in the new process and reaches Locked; every later
    // query still points back at the original capture and revision lineage.
    let final_read = report.clock_reads.last().unwrap();
    assert_eq!(final_read.state, LockState::Locked);
    assert_eq!(final_read.source, phasecompass::SourceId::from_u64(0x2002));
    assert!(final_read.estimate_revision > 8);
    let final_provenance = final_read.provenance.as_ref().expect("lineage survives takeover");
    assert_eq!(final_provenance.origin_revision, 8);
    assert_eq!(final_provenance.origin_source, phasecompass::SourceId::from_u64(0x1001));
    assert_eq!(final_provenance.capture.record_offset, snapshot.capture.record_offset);

    // The capture trail itself contains the Recovery record and a Clock event
    // whose provenance references the pre-restart capture record.
    let events = read_events(&trace);
    assert!(events.iter().any(|event| matches!(event, TraceEvent::Recovery(_))));
    let recovery_event = events
        .iter()
        .find_map(|event| match event {
            TraceEvent::Recovery(record) => Some(record.clone()),
            _ => None,
        })
        .unwrap();
    assert_eq!(recovery_event, report.recovery_records[0]);
    let provenance_clock = events.iter().find_map(|event| match event {
        TraceEvent::Clock(evidence) if evidence.provenance.is_some() => Some(evidence.clone()),
        _ => None,
    });
    let clock_with_lineage = provenance_clock.expect("decoded clock event with provenance");
    assert_eq!(
        clock_with_lineage.provenance.unwrap().capture.record_offset,
        snapshot.capture.record_offset
    );
    // All clock reads in the report are monotonic.
    assert!(report.clock_reads.windows(2).all(|pair| pair[1].corrected_ns >= pair[0].corrected_ns));

    cleanup(&[&trace, &state]);
}

#[test]
fn boot_generation_break_downgrades_and_widens_error() {
    let (trace, state) = temp_paths("break");
    let report = run_restart_holdover(Some(&trace), Some(&state), true).unwrap();
    let snapshot = RecoveryStore::load(&state).unwrap();

    let recovery = &report.recovery_records[0];
    assert_eq!(
        recovery.continuity,
        Continuity::Broken { reason: phasecompass::types::ContinuityBreak::BootGenerationChanged }
    );
    assert_eq!(recovery.restored_state, LockState::FreeRun);
    assert_eq!(recovery.error_bound_ns, 2_000_000_000); // 1 s floor + 1 s penalty

    let recovered_read = report.clock_reads.iter().find(|read| read.provenance.is_some()).unwrap();
    assert_eq!(recovered_read.state, LockState::FreeRun);
    assert_eq!(recovered_read.error_bound_ns, 2_000_000_000);
    // Re-based at the current raw instant with the old offset as a prior; the
    // old timeline is not extrapolated across the reboot gap.
    assert_eq!(recovered_read.corrected_ns, 14_000_000_000 - snapshot.estimate.offset_ns);

    // Backup takeover still completes and the degraded verdict stays in the
    // provenance of subsequent queries.
    let final_read = report.clock_reads.last().unwrap();
    assert_eq!(final_read.state, LockState::Locked);
    assert_eq!(final_read.source, phasecompass::SourceId::from_u64(0x2002));
    assert!(matches!(
        final_read.provenance.as_ref().unwrap().continuity,
        Continuity::Broken { reason: phasecompass::types::ContinuityBreak::BootGenerationChanged }
    ));
    assert_eq!(report.stale_injections, vec![SampleDisposition::StaleEpoch]);

    cleanup(&[&trace, &state]);
}

#[test]
fn recovery_record_round_trips_through_trace_codec() {
    let (trace, _state) = temp_paths("codec");
    let record = RecoveryRecord {
        at_ns: 42,
        continuity: Continuity::Continuous { downtime_ns: 7 },
        downtime_ns: 7,
        restored_state: LockState::Holdover,
        error_bound_ns: 99,
        origin_revision: 5,
        origin_source: phasecompass::SourceId::from_u64(0x0102_0304_0506_0708),
        origin_epoch: 3,
        capture: phasecompass::types::CaptureRef::new(Some("/tmp/cap.pccap".into()), 2, 55, 9),
        detail: "round trip".into(),
    };
    let mut writer = TraceWriter::create(&trace, TraceVersion::V2).unwrap();
    writer.append(&TraceEvent::Recovery(record.clone())).unwrap();
    writer.flush_durable().unwrap();
    let events = read_events(&trace);
    assert_eq!(events.len(), 1);
    match &events[0] {
        TraceEvent::Recovery(decoded) => assert_eq!(*decoded, record),
        other => panic!("expected Recovery event, got {other:?}"),
    }
    cleanup(&[&trace]);
}

#[test]
fn recovery_state_load_rejects_unknown_or_missing_file() {
    let (trace, state) = temp_paths("missing");
    assert!(RecoveryStore::load(&state).is_err());
    // A valid trace path is not a valid recovery state file.
    let mut writer = TraceWriter::create(&trace, TraceVersion::V2).unwrap();
    writer.flush_durable().unwrap();
    assert!(RecoveryStore::load(&trace).is_err());
    cleanup(&[&trace, &state]);
}

use phasecompass::lab::{run_restart_holdover, run_scenario, write_v1_sample};
use phasecompass::recovery::RecoveryStore;
use phasecompass::trace::{inspect, migrate_v1_to_v2, TraceReader};
use phasecompass::SourceId;
use std::path::PathBuf;

fn usage() {
    eprintln!("usage:\n  phasecompass-lab <baseline|delay-step|source-failover|sequence-wrap|restart-holdover> [--trace FILE] [--state FILE] [--break-domain]\n  phasecompass-lab make-v1 FILE\n  phasecompass-lab inspect FILE\n  phasecompass-lab inspect-state FILE\n  phasecompass-lab replay FILE\n  phasecompass-lab migrate-v1 INPUT OUTPUT SOURCE_HEX EPOCH");
}

fn main() {
    if let Err(error) = run() { eprintln!("phasecompass-lab: {error}"); std::process::exit(1); }
}

fn run() -> phasecompass::Result<()> {
    let mut args = std::env::args().skip(1);
    let Some(command) = args.next() else { usage(); std::process::exit(2) };
    match command.as_str() {
        "baseline" | "delay-step" | "source-failover" | "sequence-wrap" | "restart-holdover" => {
            let mut trace = None;
            let mut state = None;
            let mut break_domain = false;
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--trace" => trace = args.next().map(PathBuf::from),
                    "--state" => state = args.next().map(PathBuf::from),
                    "--break-domain" => break_domain = true,
                    _ => { usage(); std::process::exit(2); }
                }
            }
            let report = if command == "restart-holdover" {
                run_restart_holdover(trace.as_deref(), state.as_deref(), break_domain)?
            } else {
                run_scenario(&command, trace.as_deref())?
            };
            print!("{}", report.render());
        }
        "make-v1" => {
            let path = PathBuf::from(args.next().unwrap_or_else(|| { usage(); std::process::exit(2) }));
            println!("wrote {} v1 records to {}", write_v1_sample(&path)?, path.display());
        }
        "inspect" => {
            let path = PathBuf::from(args.next().unwrap_or_else(|| { usage(); std::process::exit(2) }));
            let report = inspect(&path)?;
            println!("valid_records={} valid_bytes={} truncated_at={:?} checksum_error_at={:?}", report.valid_records, report.valid_bytes, report.truncated_at, report.checksum_error_at);
        }
        "inspect-state" => {
            let path = PathBuf::from(args.next().unwrap_or_else(|| { usage(); std::process::exit(2) }));
            let snapshot = RecoveryStore::load(&path)?;
            println!("{}", snapshot.render_summary());
        }
        "replay" => {
            let path = PathBuf::from(args.next().unwrap_or_else(|| { usage(); std::process::exit(2) }));
            let reader = TraceReader::open(&path)?;
            let version = reader.version();
            let records = reader.read_all()?;
            println!("version={version:?} records={}", records.len());
            for record in records { println!("offset={} event={:?}", record.offset, record.event); }
        }
        "migrate-v1" => {
            let input = PathBuf::from(args.next().unwrap_or_else(|| { usage(); std::process::exit(2) }));
            let output = PathBuf::from(args.next().unwrap_or_else(|| { usage(); std::process::exit(2) }));
            let source_text = args.next().unwrap_or_else(|| { usage(); std::process::exit(2) });
            let source = u64::from_str_radix(source_text.trim_start_matches("0x"), 16)
                .map_err(|_| phasecompass::Error::InvalidData("invalid source hex".into()))?;
            let epoch: u64 = args.next().unwrap_or_else(|| { usage(); std::process::exit(2) }).parse()
                .map_err(|_| phasecompass::Error::InvalidData("invalid epoch".into()))?;
            println!("migrated {} records", migrate_v1_to_v2(input, output, SourceId::from_u64(source), epoch)?);
        }
        _ => { usage(); std::process::exit(2); }
    }
    Ok(())
}

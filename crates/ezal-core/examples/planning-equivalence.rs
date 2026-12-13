//! Generate real orbital inputs and native results for the actual WASM tests.
#[path = "../tests/common/mod.rs"]
mod common;
use ezal_core::tracking::offload::*;
use ezal_core::tracking::*;
use std::{fs, path::PathBuf};

fn main() {
    let destination = PathBuf::from(std::env::args().nth(1).expect("corpus directory"));
    fs::create_dir_all(&destination).unwrap();
    for case in [
        "nominal",
        "scenarios",
        "partial",
        "recovery-work-limit",
        "unsupported",
        "invalid",
        "source-error",
    ] {
        let (inputs, original) = common::planning::portable(case);
        let mut bytes = [0; INPUT_CAPACITY];
        let len = original.encode(&mut bytes).unwrap();
        fs::write(destination.join(format!("{case}.input")), &bytes[..len]).unwrap();
        let decoded = PlanningInput::decode(&bytes[..len]).unwrap();
        assert_eq!(decoded.start, original.start);
        assert_eq!(decoded.config, original.config);
        assert_eq!(decoded.window, original.window);
        let job = original.job;
        let outcome = match decoded.planner() {
            Err(error) => format!("{{\"status\":3,\"error\":\"{error:?}\"}}"),
            Ok(mut planner) => {
                let mut local = Planner::new(
                    PlanningTrack::new(inputs),
                    original.window,
                    original.calibration,
                    original.start,
                    original.config,
                )
                .unwrap();
                while !planner.is_finished() {
                    let _ = planner.step();
                }
                while !local.is_finished() {
                    let _ = local.step();
                }
                let report = planner.take_report();
                assert_eq!(
                    report,
                    local.take_report(),
                    "lazy versus exported knots: {case}"
                );
                match report {
                    Err(error) => format!("{{\"status\":3,\"error\":\"{error:?}\"}}"),
                    Ok(report) => {
                        match report.plan {
                            Some(plan) => {
                                assert_ne!(
                                    case, "recovery-work-limit",
                                    "unaffordable recovery is unsupported"
                                );
                                if case == "partial" {
                                    assert!(!plan.reception().is_complete());
                                }
                                let u = UploadedPlan::new(job, &plan);
                                let mut check = PlanningInput::decode(&bytes[..len])
                                    .unwrap()
                                    .planner()
                                    .unwrap();
                                while check.progress().phase == "geometry" {
                                    check.step().unwrap();
                                }
                                assert!(check.queue_browser_plan(u), "browser result: {case}");
                                while !check.is_finished() {
                                    assert_eq!(check.progress().phase, "browser_route");
                                    check.step().unwrap();
                                }
                                let checked = check.take_report().unwrap();
                                assert_eq!(
                                    checked.plan.as_ref(),
                                    Some(&plan),
                                    "browser import: {case}"
                                );
                                let mut payload = String::new();
                                u.write_hex(&mut payload).unwrap();
                                format!("{{\"status\":1,\"job\":\"{}\",\"work_steps\":{},\"plan\":\"{}\"}}", u.job, report.work_steps, payload)
                            }
                            None => format!(
                        "{{\"status\":2,\"error\":\"No supported route found\",\"work_steps\":{}}}",
                        report.work_steps
                    ),
                        }
                    }
                }
            }
        };
        fs::write(destination.join(format!("{case}.json")), &outcome).unwrap();
        println!("{case}: {len} bytes · {outcome}");
    }
}

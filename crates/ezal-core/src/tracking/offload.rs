//! Portable planner snapshots and feasibility results. Device-issued inputs
//! and route geometry remain authoritative when importing a browser plan.

use super::{
    Planner, PlanningConfig, PlanningError, PlanningWindow, PreparedTrack, ReceptionCoverage,
    ReceptionGap, ReceptionWindow, RestingStart, TrackingPlan,
};
use crate::position::PositionCalibration;
use crate::wire::{Reader, Wire, Writer};

/// Wire schema. Change whenever snapshot encoding or planner semantics change.
pub const VERSION: u32 = 3;
/// Bounded portable input; only one is held by the device.
pub const INPUT_CAPACITY: usize = 4096;

/// Immutable device-issued inputs, with exact floating-point bit patterns and
/// complete relay, duty and motion history. Browsers cannot replace these values
/// on the device. Uploads carry a route selection and its evaluated coverage.
#[derive(Clone, Debug)]
pub struct PlanningInput {
    /// Boot-local ticket identity.
    pub job: u64,
    /// Same minute knots and observer geometry as the lazy device track.
    pub track: PreparedTrack,
    /// Captured execution window, including rehearsal mapping.
    pub window: PlanningWindow,
    /// Installed measured travel and feedback mapping.
    pub calibration: PositionCalibration,
    /// Output owner's complete serviced resting snapshot.
    pub start: RestingStart,
    /// Exact motor, timing and measurement scenarios.
    pub config: PlanningConfig,
}
wire_struct!(PlanningInput {
    job,
    track,
    window,
    calibration,
    start,
    config
});
impl PlanningInput {
    /// Serialize without allocation, rejecting an undersized destination.
    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        let mut writer = Writer { data: out, at: 0 };
        VERSION.encode(&mut writer)?;
        Wire::encode(self, &mut writer)?;
        Some(writer.at)
    }
    /// Decode only this schema, bounded collections and the complete payload.
    pub fn decode(data: &[u8]) -> Option<Self> {
        let mut reader = Reader(data);
        if u32::decode(&mut reader)? != VERSION {
            return None;
        }
        let value = <Self as Wire>::decode(&mut reader)?;
        reader.0.is_empty().then_some(value)
    }
    /// Run the identical route search used by firmware.
    pub fn planner(self) -> Result<Planner<PreparedTrack>, PlanningError> {
        Planner::new(
            self.track,
            self.window,
            self.calibration,
            self.start,
            self.config,
        )
    }
}

/// Maximum binary size of a supported browser result, including partial coverage.
pub const UPLOAD_CAPACITY: usize = 119;

/// Simulation result for a route reconstructed from the device's own geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UploadedPlan {
    /// Device-issued job identity carried in the upload envelope.
    pub job: u64,
    /// Index in the finite route set.
    pub candidate: u8,
    pub(super) reception: ReceptionCoverage,
    pub(super) preparation_ms: u64,
    pub(super) preparation_lead_ms: u64,
    pub(super) prepare_at_ms: u64,
    pub(super) prepare_from_ms: u64,
    pub(super) sampled_peak_deg: f32,
    pub(super) bounded_peak_deg: f32,
    pub(super) energized_ms: [u64; 2],
    pub(super) reversals: u64,
    pub(super) transitions: u64,
}
impl UploadedPlan {
    /// Package a supported result produced by the browser planner.
    pub fn new(job: u64, plan: &TrackingPlan) -> Self {
        let a = &plan.assessment;
        let candidate = (0..super::CANDIDATES)
            .find(|&i| super::route::choice(i) == plan.route.choice())
            .expect("planner candidate");
        Self {
            job,
            candidate: candidate as u8,
            reception: plan.reception(),
            preparation_ms: a.preparation_ms,
            preparation_lead_ms: a.preparation_lead_ms,
            prepare_at_ms: a.prepare_at_ms,
            prepare_from_ms: a.prepare_from_ms,
            sampled_peak_deg: a.sampled_peak_deg,
            bounded_peak_deg: a.bounded_peak_deg,
            energized_ms: a.energized_ms,
            reversals: a.reversals,
            transitions: a.transitions,
        }
    }

    /// Write the result in the same bit-exact encoding as the input snapshot.
    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        let mut w = Writer { data: out, at: 0 };
        VERSION.encode(&mut w)?;
        self.candidate.encode(&mut w)?;
        self.preparation_ms.encode(&mut w)?;
        self.preparation_lead_ms.encode(&mut w)?;
        self.prepare_at_ms.encode(&mut w)?;
        self.prepare_from_ms.encode(&mut w)?;
        self.sampled_peak_deg.encode(&mut w)?;
        self.bounded_peak_deg.encode(&mut w)?;
        self.energized_ms.encode(&mut w)?;
        self.reversals.encode(&mut w)?;
        self.transitions.encode(&mut w)?;
        self.reception.gap().encode(&mut w)?;
        Some(w.at)
    }

    /// Decode a versioned result bound to the enclosing request's job.
    pub(crate) fn decode(job: u64, data: &[u8]) -> Option<Self> {
        let mut r = Reader(data);
        if u32::decode(&mut r)? != VERSION {
            return None;
        }
        let candidate = u8::decode(&mut r)?;
        if usize::from(candidate) >= super::CANDIDATES {
            return None;
        }
        let plan = Self {
            job,
            candidate,
            preparation_ms: u64::decode(&mut r)?,
            preparation_lead_ms: u64::decode(&mut r)?,
            prepare_at_ms: u64::decode(&mut r)?,
            prepare_from_ms: u64::decode(&mut r)?,
            sampled_peak_deg: f32::decode(&mut r)?,
            bounded_peak_deg: f32::decode(&mut r)?,
            energized_ms: <[u64; 2]>::decode(&mut r)?,
            reversals: u64::decode(&mut r)?,
            transitions: u64::decode(&mut r)?,
            reception: Option::<ReceptionGap>::decode(&mut r)?
                .map_or(ReceptionCoverage::Complete, ReceptionCoverage::Partial),
        };
        r.0.is_empty().then_some(plan)
    }

    /// Write a hexadecimal upload payload for the dashboard's text envelope.
    pub fn write_hex(&self, out: &mut impl core::fmt::Write) -> core::fmt::Result {
        let mut bytes = [0; UPLOAD_CAPACITY];
        let len = self.encode(&mut bytes).ok_or(core::fmt::Error)?;
        for byte in &bytes[..len] {
            write!(out, "{byte:02x}")?;
        }
        Ok(())
    }
}

wire_struct!(ReceptionWindow { start_ms, end_ms });
wire_struct!(ReceptionGap {
    missed,
    late_acquisition,
    recovery_at_ms,
    deadline_ms,
    earliest_join_at_ms,
    latest_join_at_ms
});

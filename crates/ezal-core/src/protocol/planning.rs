//! Leased offload intent. All input authority remains on the device.
use super::decimal;
use crate::coordination::CoordinationState;
use crate::session::CommandFreshness;
use crate::tracking::offload::{UploadedPlan, UPLOAD_CAPACITY};

/// Maximum snapshot payload in one binary WebSocket message.
pub const PLANNING_CHUNK_SIZE: usize = 192;
/// Little-endian job (u64), offset (u16), total snapshot size (u16).
pub const PLANNING_CHUNK_HEADER_SIZE: usize = 12;

/// Maximum text envelope with three full-width u64 identities and a plan.
pub const PLANNING_UPLOAD_TEXT_CAPACITY: usize =
    "plan::::put:".len() + 3 * 20 + 2 * UPLOAD_CAPACITY;

/// `plan:proof:lease:job:get` or `plan:proof:lease:job:put:hex-result`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(missing_docs)]
pub struct PlanningIntent {
    pub proof: u64,
    pub lease: u64,
    pub job: u64,
    pub upload: Option<UploadedPlan>,
}
impl PlanningIntent {
    pub(super) fn parse(message: &str) -> Option<Self> {
        let mut fields = message.split(':');
        let proof = decimal(fields.next()?)?;
        let lease = decimal(fields.next()?)?;
        let job = decimal(fields.next()?)?;
        let upload = match fields.next()? {
            "get" => None,
            "put" => {
                let payload = fields.next()?.as_bytes();
                let mut bytes = [0; UPLOAD_CAPACITY];
                let len = payload.len() / 2;
                if payload.len() % 2 != 0 || len > bytes.len() {
                    return None;
                }
                for (out, &[high, low]) in bytes.iter_mut().zip(payload.as_chunks::<2>().0) {
                    *out = (hex(high)? << 4) | hex(low)?;
                }
                Some(UploadedPlan::decode(job, &bytes[..len])?)
            }
            _ => return None,
        };
        (fields.next().is_none() && lease > 0 && job > 0).then_some(Self {
            proof,
            lease,
            job,
            upload,
        })
    }
}
fn hex(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte - b'0'),
        b'a'..=b'f' => Some(byte - b'a' + 10),
        _ => None,
    }
}

impl CoordinationState {
    /// Admit only a fresh observation from the current controller connection.
    /// Queue the result for the current planning worker without changing the run.
    pub fn request_planning(
        &mut self,
        client: u32,
        intent: PlanningIntent,
        freshness: &CommandFreshness,
        now: u64,
    ) -> bool {
        if !freshness.proves_fresh(intent.proof, now)
            || !self
                .operator(client, now)
                .is_some_and(|g| g.token.generation() == intent.lease)
            || !self.network().ready(now)
            || self.tracking().planning_ticket().map(|t| t.serial()) != Some(intent.job)
        {
            return false;
        }
        if let Some(upload) = intent.upload {
            self.upload_plan(upload)
        } else {
            self.planning_status().is_some_and(|s| s.offload_ready)
        }
    }
}

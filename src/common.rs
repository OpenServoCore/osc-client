//! Typed views over the common register blocks - the
//! only registers a model-agnostic client may name. One READ per view;
//! layout comes from `osc_servo_abi::table`, whose pin test holds it to
//! the numbers the protocol documents. Identity sits at the same place on every
//! firmware version; every other view stands behind
//! [`Client::check_layout`].

use osc_protocol::wire::Id;
use osc_servo_abi::table;

use crate::client::Client;
use crate::error::Error;
use crate::pipe::Pipe;

use table::field::config::common as cfg;
use table::field::identity::common as ident;
use table::field::telemetry::common as tel;

/// The identity front, `model_number` to `hardware_revision`.
const IDENTITY_LEN: u16 =
    ident::HARDWARE_REVISION.addr() + ident::HARDWARE_REVISION.width() - ident::MODEL_NUMBER.addr();
/// The health front, `fault_flags` to `framing_drop_count`.
const HEALTH_LEN: u16 =
    tel::FRAMING_DROP_COUNT.addr() + tel::FRAMING_DROP_COUNT.width() - tel::FAULT_FLAGS.addr();
/// The two transport counters.
const COUNTERS_LEN: u16 =
    tel::FRAMING_DROP_COUNT.addr() + tel::FRAMING_DROP_COUNT.width() - tel::CRC_FAIL_COUNT.addr();

/// CONFIG-COMMON identity front (RO).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Identity {
    pub model: u16,
    pub fw: u16,
    pub hw: u8,
    pub capabilities: u32,
}

/// TELEMETRY-COMMON front: alarm, unsaved, applied trim, transport counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Health {
    /// The protocol sec 4.3 alarm register - nonzero is what sets ALERT.
    pub fault_flags: u8,
    /// A persisted byte (CONFIG, CALIB, PROFILE, the position table)
    /// changed since boot or the last SAVE (protocol sec 8.4).
    pub unsaved: bool,
    pub trim_steps: i8,
    pub crc_fail_count: u32,
    pub framing_drop_count: u32,
}

impl<P: Pipe> Client<P> {
    pub async fn identity(&mut self, id: Id) -> Result<Identity, Error> {
        let b = self
            .read(id, ident::MODEL_NUMBER.addr(), IDENTITY_LEN)
            .await?;
        if b.len() < IDENTITY_LEN as usize {
            return Err(Error::UnexpectedReply("the whole identity block"));
        }
        let fw = u16::from_le_bytes([b[2], b[3]]);
        self.note_version(id, fw);
        Ok(Identity {
            model: u16::from_le_bytes([b[0], b[1]]),
            fw,
            capabilities: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            hw: b[8],
        })
    }

    pub async fn health(&mut self, id: Id) -> Result<Health, Error> {
        self.check_layout(id).await?;
        let b = self.read(id, tel::FAULT_FLAGS.addr(), HEALTH_LEN).await?;
        if b.len() < HEALTH_LEN as usize {
            return Err(Error::UnexpectedReply("the whole health block"));
        }
        Ok(Health {
            fault_flags: b[0],
            unsaved: b[1] & table::telemetry::StatusFlags::UNSAVED.bits() != 0,
            trim_steps: b[2] as i8,
            crc_fail_count: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            framing_drop_count: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
        })
    }

    /// Zero both transport counters - contiguous by the table layout, so a
    /// single 8-byte write clears them atomically.
    pub async fn clear_counters(&mut self, id: Id) -> Result<(), Error> {
        self.check_layout(id).await?;
        self.write(
            id,
            tel::CRC_FAIL_COUNT.addr(),
            &[0u8; COUNTERS_LEN as usize],
        )
        .await
    }

    /// Make `us` the bus's RESPONSE_DEADLINE: the engine mirror, then each of
    /// `ids`, written only where it differs, since any config write marks the
    /// servo dirty. Returns the servos rewritten, with the
    /// value each held.
    pub async fn sync_response_deadline(
        &mut self,
        ids: &[Id],
        us: u16,
    ) -> Result<Vec<(Id, u16)>, Error> {
        for &id in ids {
            self.check_layout(id).await?;
        }
        self.set_response_deadline(us).await?;
        let mut rewritten = Vec::new();
        for &id in ids {
            let b = self
                .read(
                    id,
                    cfg::RESPONSE_DEADLINE_US.addr(),
                    cfg::RESPONSE_DEADLINE_US.width(),
                )
                .await?;
            let [lo, hi, ..] = b[..] else {
                return Err(Error::UnexpectedReply("a 2-byte response deadline"));
            };
            let held = u16::from_le_bytes([lo, hi]);
            if held != us {
                self.write(id, cfg::RESPONSE_DEADLINE_US.addr(), &us.to_le_bytes())
                    .await?;
                rewritten.push((id, held));
            }
        }
        Ok(rewritten)
    }
}

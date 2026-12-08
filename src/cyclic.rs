//! The hot loop as a mechanism: configure a [`Cycle`] once,
//! then [`Client::step`] forever - GWRITE(HOLD) per group, one COMMIT so the
//! fleet applies in the same instant, then the telemetry GREAD. The chain is
//! the implicit ack: a rejected write surfaces as ALERT on that servo's
//! status. Pacing is the caller's; there is no timer here.

use osc_protocol::wire::Id;

use crate::client::{Chain, Client};
use crate::error::{Error, Invalid};
use crate::pipe::Pipe;

/// One uniform GWRITE group: `count` bytes at `addr` for each listed target.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Group {
    /// The first address written.
    pub addr: u16,
    /// The bytes written to each servo, 1 to 255.
    pub count: u16,
    /// The servos, in the order of their payload slots.
    pub ids: Vec<Id>,
}

/// The read half of a step: a span of the table, or a profile slot
/// (protocol sec 4.2) when the registers to read are not next to each other.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Telemetry {
    /// A group read of `count` bytes at `addr` from each of `ids`.
    Span {
        /// The servos, in list order.
        ids: Vec<Id>,
        /// The first address read.
        addr: u16,
        /// The bytes read from each servo.
        count: u16,
    },
    /// A group read of the profile slot `slot` from each of `ids`.
    Profile {
        /// The servos, in list order.
        ids: Vec<Id>,
        /// The profile slot each servo was set up with.
        slot: u8,
    },
}

/// One step of a control loop, set up once: held group writes, one COMMIT,
/// then a telemetry group read. [`Client::step`] runs it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cycle {
    groups: Vec<Group>,
    telemetry: Telemetry,
}

impl Cycle {
    /// A cycle that writes `groups` in this order and then reads
    /// `telemetry`.
    pub fn new(groups: Vec<Group>, telemetry: Telemetry) -> Self {
        Self { groups, telemetry }
    }

    /// The number of payload slots of one step. The slots run group by
    /// group, and `payloads[k]` feeds the k-th (group, id) pair in the order the
    /// groups list them, and it is that group's `count` bytes wide.
    pub fn payload_slots(&self) -> usize {
        self.groups.iter().map(|g| g.ids.len()).sum()
    }
}

impl<P: Pipe> Client<P> {
    /// Runs one step of `cycle` with `payloads` (see
    /// [`Cycle::payload_slots`]) and returns the telemetry chain. A wrong
    /// slot count or slice width is [`Invalid::Mismatch`], and nothing is
    /// sent. Any other error stops the step where it occurs. The held writes
    /// of the groups already sent stay staged on the servos, and the next
    /// COMMIT applies them. A later group the client refuses is such an
    /// error: a `count` of 0 or past 255, no ids, or more data than a frame
    /// holds.
    pub async fn step(&mut self, cycle: &Cycle, payloads: &[&[u8]]) -> Result<Chain, Error> {
        let widths = cycle
            .groups
            .iter()
            .flat_map(|g| g.ids.iter().map(|_| g.count as usize));
        if payloads.len() != cycle.payload_slots()
            || widths.zip(payloads).any(|(w, d)| d.len() != w)
        {
            return Err(Invalid::Mismatch.into());
        }
        let mut next = payloads;
        for g in &cycle.groups {
            let (batch, rest) = next.split_at(g.ids.len());
            next = rest;
            let pairs: Vec<(Id, &[u8])> =
                g.ids.iter().copied().zip(batch.iter().copied()).collect();
            self.gwrite_hold(g.addr, g.count, &pairs).await?;
        }
        self.commit().await?;
        match &cycle.telemetry {
            Telemetry::Span { ids, addr, count } => self.gread(ids, *addr, *count).await,
            Telemetry::Profile { ids, slot } => self.gread_profile(ids, *slot).await,
        }
    }
}

#[cfg(test)]
mod tests {
    use futures_lite::future::block_on;

    use super::*;
    use crate::scripted::Scripted;

    #[test]
    fn a_bad_slice_in_a_later_group_sends_nothing() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let group = |id| Group {
            addr: 0x100,
            count: 4,
            ids: vec![Id::new(id)],
        };
        let cycle = Cycle::new(
            vec![group(1), group(2)],
            Telemetry::Span {
                ids: vec![Id::new(1), Id::new(2)],
                addr: 0x100,
                count: 4,
            },
        );
        let (good, bad) = ([0u8; 4], [0u8; 5]);
        assert_eq!(
            block_on(c.step(&cycle, &[&good, &bad])),
            Err(Error::Invalid(Invalid::Mismatch))
        );
        assert_eq!(c.pipe_mut().sent.len(), 1, "only GET_INFO went out");
    }
}

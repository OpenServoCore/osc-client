//! The hot loop as a mechanism: configure a [`Cycle`] once,
//! then [`Client::step`] forever - GWRITE(HOLD) per group, one COMMIT so the
//! fleet applies in the same instant, then the telemetry GREAD. A group write
//! gets no reply. A servo that refuses its part of one stages nothing, and
//! no status reports the refusal. The ALERT flag of its status in the
//! telemetry chain shows device alarms only (protocol sec 4.3). A read of the
//! written registers shows whether a write took effect. The caller paces the
//! steps. The module has no timer.

use osc_protocol::wire::Id;

use crate::client::{Chain, Client, gread_payload, gread_profile_payload, gwrite_payload};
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
/// then a telemetry group read. [`Client::step`] runs it. Every group and the
/// telemetry read passed the client's own checks when the cycle was built.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Cycle {
    groups: Vec<Group>,
    telemetry: Telemetry,
}

impl Cycle {
    /// A cycle that writes `groups` in this order and then reads
    /// `telemetry`. Each group is checked as [`Client::gwrite_hold`] checks
    /// it, and the telemetry read as [`Client::gread`] or
    /// [`Client::gread_profile`] checks it.
    ///
    /// # Errors
    ///
    /// The [`Invalid`] the client answers for the first group or telemetry
    /// read it refuses: [`Invalid::OutOfRange`] for a group `count` of 0 or
    /// past 255, [`Invalid::Empty`] for no ids, [`Invalid::TooLong`] for more
    /// than a frame holds.
    pub fn new(groups: Vec<Group>, telemetry: Telemetry) -> Result<Self, Invalid> {
        for g in &groups {
            let zeros = vec![0u8; usize::from(g.count)];
            let pairs: Vec<(Id, &[u8])> = g.ids.iter().map(|&id| (id, &zeros[..])).collect();
            gwrite_payload(g.addr, g.count, &pairs)?;
        }
        match &telemetry {
            Telemetry::Span { ids, addr, count } => gread_payload(ids, *addr, *count)?,
            Telemetry::Profile { ids, slot } => gread_profile_payload(ids, *slot)?,
        };
        Ok(Self { groups, telemetry })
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
    /// sent. [`Cycle::new`] has refused every other input the client
    /// refuses, except a record longer than the adapter's INFO
    /// `max_request`, which is [`Invalid::TooLong`] when that record is due.
    /// Any error after the first send stops the step where it occurs. The
    /// held writes of the groups already sent stay staged on the servos, and
    /// the next COMMIT applies them.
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
    use osc_adapter_protocol::envelope::HEADER;
    use osc_adapter_protocol::kind;
    use osc_protocol::wire::{Inst, MAX_PAYLOAD, Opcode};

    use super::*;
    use crate::scripted::Scripted;

    fn group(count: u16, servos: usize) -> Group {
        Group {
            addr: 0x100,
            count,
            ids: vec![Id::new(1); servos],
        }
    }

    fn span(servos: usize) -> Telemetry {
        Telemetry::Span {
            ids: vec![Id::new(1); servos],
            addr: 0x100,
            count: 4,
        }
    }

    fn profile(servos: usize) -> Telemetry {
        Telemetry::Profile {
            ids: vec![Id::new(1); servos],
            slot: 0,
        }
    }

    #[test]
    fn a_bad_slice_in_a_later_group_sends_nothing() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let cycle = Cycle::new(vec![group(4, 1), group(4, 1)], span(2)).unwrap();
        let (good, bad) = ([0u8; 4], [0u8; 5]);
        assert_eq!(
            block_on(c.step(&cycle, &[&good, &bad])),
            Err(Error::Invalid(Invalid::Mismatch))
        );
        assert_eq!(c.pipe_mut().sent.len(), 1, "only GET_INFO went out");
    }

    #[test]
    fn a_valid_cycle_of_two_groups_steps() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let cycle = Cycle::new(vec![group(4, 1), group(2, 2)], profile(2)).unwrap();
        let chain = block_on(c.step(&cycle, &[&[1; 4], &[2; 2], &[3; 2]])).unwrap();
        assert_eq!(chain.timeout_slot, None);
        let sent = &c.pipe_mut().sent[1..];
        assert!(sent.iter().all(|r| r[2] == kind::OSC_EXCHANGE));
        let insts: Vec<u8> = sent.iter().map(|r| r[HEADER + 1]).collect();
        let hold = Inst::instruction(Opcode::Gwrite, Inst::FLAG_HOLD).as_byte();
        assert_eq!(
            insts,
            [
                hold,
                hold,
                Inst::instruction(Opcode::Commit, 0).as_byte(),
                Inst::instruction(Opcode::Gread, Inst::FLAG_PROFILE).as_byte(),
            ]
        );
    }

    #[test]
    fn a_group_count_of_zero_or_past_255_is_out_of_range() {
        for count in [0, 256] {
            assert_eq!(
                Cycle::new(vec![group(4, 1), group(count, 1)], span(1)),
                Err(Invalid::OutOfRange),
                "count {count}"
            );
        }
    }

    #[test]
    fn a_group_with_no_ids_is_empty() {
        assert_eq!(
            Cycle::new(vec![group(4, 1), group(4, 0)], span(1)),
            Err(Invalid::Empty)
        );
    }

    #[test]
    fn a_group_past_a_frame_is_too_long() {
        // The head is addr(2) count(1), and each entry id(1) data(count).
        let fits = (usize::from(MAX_PAYLOAD) - 3) / 5;
        assert!(Cycle::new(vec![group(4, fits)], span(1)).is_ok());
        assert_eq!(
            Cycle::new(vec![group(4, 1), group(4, fits + 1)], span(1)),
            Err(Invalid::TooLong)
        );
        assert_eq!(
            Cycle::new(vec![group(255, 1)], span(1)),
            Err(Invalid::TooLong),
            "one servo at the widest count"
        );
    }

    #[test]
    fn a_telemetry_read_with_no_ids_is_empty() {
        for telemetry in [span(0), profile(0)] {
            assert_eq!(
                Cycle::new(vec![group(4, 1)], telemetry.clone()),
                Err(Invalid::Empty),
                "{telemetry:?}"
            );
        }
    }

    #[test]
    fn a_telemetry_read_past_a_frame_is_too_long() {
        // A span read's head is addr(2) count(2), a profile read's slot(1).
        let max = usize::from(MAX_PAYLOAD);
        for (fits, read) in [
            (max - 4, span as fn(usize) -> Telemetry),
            (max - 1, profile),
        ] {
            assert!(Cycle::new(vec![group(4, 1)], read(fits)).is_ok());
            assert_eq!(
                Cycle::new(vec![group(4, 1)], read(fits + 1)),
                Err(Invalid::TooLong),
                "{:?}",
                read(0)
            );
        }
    }
}

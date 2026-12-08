//! MGMT choreographies: client policy over engine evidence (the walk and
//! its verdicts are here - the engine only ships
//! WireEvidence). Register-touching halves (set_baud, cal_verify) name only
//! the common block; SAVE has no client-side guard by design (the
//! servo self-gates and answers `access`).

use osc_protocol::build;
use osc_protocol::frame::{EnumReq, RebootReq as Reboot};
use osc_protocol::wire::{Id, Inst, Opcode, ResultCode, UID_LEN};
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table;

use crate::client::{Client, Reply};
use crate::error::Error;
use crate::pipe::Pipe;

/// A servo's 16-byte unique ID (protocol sec 8.2), least significant byte
/// first, as ENUM returns it. It prints as hex, most significant byte first.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Uid(pub [u8; UID_LEN]);

/// Hex, most significant byte first.
impl std::fmt::Display for Uid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        for b in self.0.iter().rev() {
            write!(f, "{b:02x}")?;
        }
        Ok(())
    }
}

impl std::fmt::Debug for Uid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        std::fmt::Display::fmt(self, f)
    }
}

/// LSB-first bit order, protocol sec 8.2: bit k of the UID stream is
/// `uid[k/8] >> (k%8) & 1` - the order the UART shifts onto the wire.
fn bit(uid: &[u8; UID_LEN], k: u8) -> bool {
    uid[k as usize / 8] >> (k % 8) & 1 != 0
}

fn matches_prefix(uid: &[u8; UID_LEN], prefix: &[u8; UID_LEN], len: u8) -> bool {
    (0..len).all(|k| bit(uid, k) == bit(prefix, k))
}

/// The pause after a probe that drew superimposed replies. The wire-AND
/// junk dies at the next probe's break (protocol sec 3.4), so this is
/// margin, not correctness: a servo without the break stamp parks on the
/// junk until its starve horizon, which the engine's one-horizon pace races
/// (fleet-measured: probes fired straight through it get framing-dropped).
/// The horizon at the slowest rate is 64 byte-times at 0.5M = 1.28 ms; the
/// extra margin is fleet-measured (2 ms still lost occasional subtrees
/// mid-walk).
const PROBE_SETTLE: std::time::Duration = std::time::Duration::from_millis(5);

async fn settle<P: Pipe>(c: &mut Client<P>) {
    c.pause(PROBE_SETTLE).await;
}

fn with_bit(prefix: &[u8; UID_LEN], k: u8, v: bool) -> [u8; UID_LEN] {
    let mut p = *prefix;
    if v {
        p[k as usize / 8] |= 1 << (k % 8);
    }
    p
}

/// One servo a discovery found: its UID and the id it answered from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Found {
    /// The servo's UID.
    pub uid: Uid,
    /// The id the servo answered from.
    pub id: Id,
}

enum Verdict {
    /// One clean status carrying a full UID; unconfirmed until its children
    /// agree (superimposed twins can read back as one clean frame).
    Candidate(Found),
    /// Garble, trailing energy, or multiple statuses: descend.
    Collision,
    /// Quiet subtree.
    Empty,
}

async fn probe<P: Pipe>(
    c: &mut Client<P>,
    len: u8,
    prefix: &[u8; UID_LEN],
) -> Result<Verdict, Error> {
    let mut p = [0u8; 2 + UID_LEN];
    let n = build::mgmt_enum(&mut p, len, prefix).expect("prefix_len bounded by the walk");
    let inst = Inst::instruction(Opcode::Mgmt, 0);
    let reply = c.exchange(Id::BROADCAST, inst, &p[..n]).await?;
    let clean = reply.garble == 0 && !reply.trailing;
    let verdict = match (reply.statuses.as_slice(), clean) {
        ([], true) => Verdict::Empty,
        ([s], true) if s.result == Some(ResultCode::Ok) && s.payload.len() == UID_LEN => {
            let uid: [u8; UID_LEN] = s.payload[..].try_into().unwrap();
            // A reply that does not extend the probe's own prefix is
            // superposition garbage wearing a clean CRC, not a matcher.
            if matches_prefix(&uid, prefix, len) {
                Verdict::Candidate(Found {
                    uid: Uid(uid),
                    id: s.id,
                })
            } else {
                Verdict::Collision
            }
        }
        _ => Verdict::Collision,
    };
    if matches!(verdict, Verdict::Collision) {
        settle(c).await;
    }
    Ok(verdict)
}

/// Empty is the dangerous verdict (a parked fleet reads as silence): a
/// subtree prunes only after repeated settled re-probes stay quiet.
async fn probe_settled<P: Pipe>(
    c: &mut Client<P>,
    len: u8,
    prefix: &[u8; UID_LEN],
) -> Result<Verdict, Error> {
    const EMPTY_RETRIES: usize = 2;
    let mut verdict = probe(c, len, prefix).await?;
    for _ in 0..EMPTY_RETRIES {
        if !matches!(verdict, Verdict::Empty) {
            return Ok(verdict);
        }
        settle(c).await;
        verdict = probe(c, len, prefix).await?;
    }
    Ok(verdict)
}

/// One servo's clock trim over a [`Client::cal_verify`] run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CalTrace {
    /// The servo.
    pub id: Id,
    /// The trim total the servo applied, in trim steps. `trims[k]` is the
    /// total after train k + 1.
    pub trims: Vec<i8>,
}

impl CalTrace {
    /// Whether the trim converged, which is when the totals after the last
    /// two trains agree (protocol sec 8.3).
    pub fn converged(&self) -> bool {
        matches!(self.trims.as_slice(), [.., a, b] if a == b)
    }
}

impl<P: Pipe> Client<P> {
    /// Finds every servo on the bus by its UID with the ENUM prefix walk of
    /// protocol sec 8.2, sorted by UID. A walk costs O(bits x N) probes, plus
    /// two probes per servo to confirm it. The client walks until two walks
    /// in a row agree, at most 5 times, and returns the last walk. A walk can
    /// miss a servo but never adds one, so a short list is possible, and a
    /// caller that expects more servos runs it again. It forgets every
    /// version the client noted ([`Self::forget_versions`]).
    pub async fn discover(&mut self) -> Result<Vec<Found>, Error> {
        // Roster-stability contract: two consecutive walks must agree. A walk
        // can only UNDERCOUNT (a parked fleet reads as silence; phantoms die at
        // the confirm probes), and the mute occasionally swallows subtrees
        // mid-walk (fleet-measured ~1 walk in 6) - agreement across walks is
        // what makes the roster trustworthy. The cap bounds a hostile bus; the
        // last walk returns regardless, and a caller who suspects more nodes
        // re-runs.
        const WALKS_CAP: usize = 5;
        self.forget_versions();
        let mut prev = walk(self).await?;
        for _ in 1..WALKS_CAP {
            self.pause(4 * PROBE_SETTLE).await;
            let next = walk(self).await?;
            if next == prev {
                return Ok(next);
            }
            prev = next;
        }
        Ok(prev)
    }

    /// Whether anything answers an ENUM probe with an empty prefix at the
    /// current rate. Garble counts as an answer, because it means servos are
    /// present. Silence is probed twice more before it counts.
    pub async fn bus_present(&mut self) -> Result<bool, Error> {
        Ok(!matches!(
            probe_settled(self, 0, &[0u8; UID_LEN]).await?,
            Verdict::Empty
        ))
    }

    /// Finds the bus rate with [`Self::bus_present`]. It tries 1000000
    /// bit/s, the protocol's default, first, then the other rates from the
    /// lowest up.
    /// The adapter stays at the rate found, or at the last rate tried when
    /// nothing answered.
    pub async fn find_bus_baud(&mut self) -> Result<Option<BaudRate>, Error> {
        const ORDER: [BaudRate; 4] = [
            BaudRate::B1000000,
            BaudRate::B500000,
            BaudRate::B2000000,
            BaudRate::B3000000,
        ];
        for rate in ORDER {
            self.bus_baud(rate).await?;
            if self.bus_present().await? {
                return Ok(Some(rate));
            }
        }
        Ok(None)
    }

    /// Broadcasts ASSIGN (protocol sec 8.2). The servo with `uid` takes
    /// `new_id` and answers from it. The new id lasts until the servo
    /// reboots, unless a SAVE stores it.
    pub async fn assign(&mut self, uid: &Uid, new_id: Id) -> Result<(), Error> {
        let mut p = [0u8; 2 + UID_LEN + 1];
        let n = build::mgmt_assign(&mut p, &uid.0, new_id).expect("assign payload fits");
        let inst = Inst::instruction(Opcode::Mgmt, 0);
        let reply = self.exchange(Id::BROADCAST, inst, &p[..n]).await?;
        expect_ok_from(&reply, new_id)
    }

    /// Broadcasts `trains` CAL trains (protocol sec 8.3) of `gaps + 1` bare
    /// breaks `gap_us` apart, and reads nothing back. A new servo needs at
    /// least two trains to converge. [`Self::cal_verify`] reads each servo's
    /// trim after every train.
    pub async fn cal(&mut self, trains: u8, gap_us: u16, gaps: u8) -> Result<(), Error> {
        let inst = Inst::instruction(Opcode::Mgmt, 0);
        for _ in 0..trains {
            let mut p = [0u8; 8];
            let n = build::mgmt_cal(&mut p, gap_us, gaps).expect("cal payload fits");
            self.exchange(Id::BROADCAST, inst, &p[..n]).await?;
        }
        Ok(())
    }

    /// Stores the servo's table (MGMT SAVE, protocol sec 8.4). With torque
    /// on the servo refuses it as [`Error::Servo`]`(Access)`. The client
    /// checks nothing first.
    pub async fn save(&mut self, id: Id) -> Result<(), Error> {
        mgmt_op(self, id, build::mgmt_save).await
    }

    /// Restarts the servo into its app (MGMT REBOOT, protocol sec 8.5). It
    /// comes back with its stored settings, so changes not stored by SAVE
    /// are lost.
    pub async fn reboot(&mut self, id: Id) -> Result<(), Error> {
        reboot_into(self, id, Reboot::App).await
    }

    /// Restarts the servo into its bootloader, which then runs at `baud`
    /// (MGMT REBOOT, protocol sec 8.6).
    pub async fn reboot_bootloader(&mut self, id: Id, baud: BaudRate) -> Result<(), Error> {
        reboot_into(self, id, Reboot::Bootloader(baud)).await
    }

    /// Returns the servo to its defaults (MGMT FACTORY, protocol sec 8.5).
    /// It erases everything SAVE stored and reboots, so the servo comes back
    /// on its default id and rate. With torque on the servo refuses it as
    /// [`Error::Servo`]`(Access)`.
    pub async fn factory(&mut self, id: Id) -> Result<(), Error> {
        mgmt_op(self, id, build::mgmt_factory).await
    }

    /// Sends the rescue pulse ([`Self::rescue`]), then PINGs each of `ids` at
    /// the rescue rate and reports whether it answered.
    pub async fn rescue_sweep(&mut self, ids: &[Id]) -> Result<Vec<(Id, bool)>, Error> {
        self.rescue().await?;
        ping_sweep(self, ids).await
    }

    /// Moves the servos `ids` and the bus to `rate`, servos first. It checks
    /// every servo's layout first ([`Self::check_layout`], which can send a
    /// PING). Each servo answers the write of `baud_rate_idx` at the old rate
    /// and moves after its reply. The adapter then moves, and a PING to each
    /// servo at the new rate reports whether it answered. A write that times
    /// out is not an error. The servo may have moved with its reply lost,
    /// and the PING decides. The servos keep the rate until they reboot,
    /// unless a SAVE stores it.
    pub async fn set_baud(&mut self, ids: &[Id], rate: BaudRate) -> Result<Vec<(Id, bool)>, Error> {
        // The rate register is a protocol block's: every target must be of
        // this host's layout before any is written.
        for &id in ids {
            self.check_layout(id).await?;
        }
        for &id in ids {
            match self
                .write(
                    id,
                    table::addr::config::common::BAUD_RATE_IDX,
                    &[rate.as_idx()],
                )
                .await
            {
                Ok(()) => {}
                // Indeterminate: the servo may have applied with the ack lost
                // (silicon-observed), and a retry at the old rate can only
                // garble an applied switch - the reunion sweep is the verdict.
                Err(Error::Timeout { .. }) => {}
                Err(e) => return Err(e),
            }
        }
        self.bus_baud(rate).await?;
        // Pacing: the write burst was cross-rate garble to every servo
        // that already applied - one settle of quiet lets parked resolvers
        // starve out before the sweep asks for proof of life.
        settle(self).await;
        ping_sweep(self, ids).await
    }

    /// Broadcasts `trains` CAL trains one at a time, as [`Self::cal`] does,
    /// and reads `trim_steps` from each of `ids` after every train. It checks
    /// every servo's layout first ([`Self::check_layout`], which can send a
    /// PING).
    pub async fn cal_verify(
        &mut self,
        ids: &[Id],
        trains: u8,
        gap_us: u16,
        gaps: u8,
    ) -> Result<Vec<CalTrace>, Error> {
        for &id in ids {
            self.check_layout(id).await?;
        }
        let mut traces: Vec<CalTrace> = ids
            .iter()
            .map(|&id| CalTrace {
                id,
                trims: Vec::with_capacity(trains as usize),
            })
            .collect();
        for _ in 0..trains {
            self.cal(1, gap_us, gaps).await?;
            for trace in &mut traces {
                let b = self
                    .read(trace.id, table::addr::telemetry::common::TRIM_STEPS, 1)
                    .await?;
                trace.trims.push(*b.first().unwrap_or(&0) as i8);
            }
        }
        Ok(traces)
    }
}

async fn walk<P: Pipe>(c: &mut Client<P>) -> Result<Vec<Found>, Error> {
    const FULL: u8 = EnumReq::MAX_PREFIX_BITS;
    const FULL_DEPTH_RETRIES: usize = 3;
    let mut found: Vec<Found> = Vec::new();
    let mut stack = vec![(0u8, [0u8; UID_LEN])];
    while let Some((len, prefix)) = stack.pop() {
        match probe_settled(c, len, &prefix).await? {
            Verdict::Empty => {}
            Verdict::Candidate(node) if len == FULL => found.push(node),
            Verdict::Candidate(node) => {
                // Confirm: the uid's own child must re-elect it and the
                // sibling must be empty; anything else means the clean frame
                // was superimposed twins - descend normally.
                let b = bit(&node.uid.0, len);
                let own = probe_settled(c, len + 1, &with_bit(&prefix, len, b)).await?;
                let sib = probe_settled(c, len + 1, &with_bit(&prefix, len, !b)).await?;
                match (own, sib) {
                    (Verdict::Candidate(n2), Verdict::Empty) if n2.uid == node.uid => {
                        found.push(n2)
                    }
                    _ => {
                        stack.push((len + 1, with_bit(&prefix, len, false)));
                        stack.push((len + 1, with_bit(&prefix, len, true)));
                    }
                }
            }
            Verdict::Collision if len == FULL => {
                // Identical UIDs are impossible; this is garble luck. Slot
                // draws re-roll per probe, so retry before giving up.
                let mut resolved = false;
                for _ in 0..FULL_DEPTH_RETRIES {
                    if let Verdict::Candidate(node) = probe(c, len, &prefix).await? {
                        found.push(node);
                        resolved = true;
                        break;
                    }
                }
                if !resolved {
                    // Skip the leaf; the caller sees a shorter roster and
                    // re-runs discovery rather than trusting a garbled UID.
                }
            }
            Verdict::Collision => {
                stack.push((len + 1, with_bit(&prefix, len, false)));
                stack.push((len + 1, with_bit(&prefix, len, true)));
            }
        }
    }
    found.sort_by_key(|f| f.uid);
    Ok(found)
}

async fn reboot_into<P: Pipe>(
    c: &mut Client<P>,
    id: Id,
    reboot: Reboot<BaudRate>,
) -> Result<(), Error> {
    let mut p = [0u8; 3];
    let n = build::mgmt_reboot(&mut p, reboot).expect("reboot payload fits");
    let inst = Inst::instruction(Opcode::Mgmt, 0);
    let reply = c.exchange(id, inst, &p[..n]).await?;
    expect_ok_from(&reply, id)
}

/// A MGMT sub-op with no args: `build` is its payload builder.
async fn mgmt_op<P: Pipe>(
    c: &mut Client<P>,
    id: Id,
    build: fn(&mut [u8]) -> Result<usize, build::Error>,
) -> Result<(), Error> {
    let mut p = [0u8; 2];
    let n = build(&mut p).expect("bare mgmt payload fits");
    let inst = Inst::instruction(Opcode::Mgmt, 0);
    let reply = c.exchange(id, inst, &p[..n]).await?;
    expect_ok_from(&reply, id)
}

async fn ping_sweep<P: Pipe>(c: &mut Client<P>, ids: &[Id]) -> Result<Vec<(Id, bool)>, Error> {
    let mut roster = Vec::with_capacity(ids.len());
    for &id in ids {
        let alive = match c.ping(id).await {
            Ok(_) => true,
            Err(Error::Timeout { .. }) => false,
            Err(e) => return Err(e),
        };
        roster.push((id, alive));
    }
    Ok(roster)
}

fn expect_ok_from(reply: &Reply, id: Id) -> Result<(), Error> {
    use osc_adapter_protocol::code::Outcome;
    if let Outcome::Timeout { slot } = reply.outcome {
        return Err(Error::Timeout { slot });
    }
    match reply.statuses.as_slice() {
        [s] if s.id == id => match s.result {
            Some(ResultCode::Ok) => Ok(()),
            Some(code) => Err(Error::Servo(code)),
            None => Err(Error::UnexpectedReply("a result code the protocol defines")),
        },
        _ => Err(Error::UnexpectedReply("one status from the addressed id")),
    }
}

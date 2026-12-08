//! The wire instrument: raw sends and edge capture with hardware
//! timestamps, the adapter's instrument requests (adapter-protocol sec 9).
//! Frames that break the protocol on purpose are sent only from here.
//! OSC_EXCHANGE stays valid by construction, and these requests skip the
//! adapter's shape checks on purpose, because malformed frames are the
//! point of an instrument. Wire requests are bus requests. One sent while
//! an exchange is outstanding answers `Rejected(Busy)`, and the other way
//! round.
//!
//! Capture runs from the adapter's boot, and the caller paces the drains.
//! A caller drains at least every few ms of wire activity, or the overflow
//! flag goes up and stays up until [`Client::reset_capture`]. The client
//! places the edges on one 32-bit timeline. The time between the edges of
//! one stretch of wire activity stays exact however late the drain comes. A
//! quiet stretch longer than one wrap of the adapter's 16-bit edge tick
//! (about 3.6 ms at 18 MHz) keeps its length only when a drain during it
//! came back empty. Otherwise it shows shorter by whole wraps. A caller
//! that needs those gaps keeps draining while the wire is quiet.

use osc_adapter_protocol::envelope::HEADER;
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::result::{Edges, Released};

use crate::client::Client;
use crate::error::{Error, Invalid, LinkError};
use crate::pipe::Pipe;

/// Line level after a captured edge: `Low` is a falling edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    /// The line went low.
    Low,
    /// The line went high.
    High,
}

/// One captured wire edge, in adapter ticks ([`Client::ticks`] converts a
/// span).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WireEdge {
    /// The adapter tick of the edge.
    pub tick: u32,
    /// The line level after the edge.
    pub level: Level,
}

/// One edge drain, in time order across both polarities.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EdgeDrain {
    /// The edges, oldest first.
    pub edges: Vec<WireEdge>,
    /// A capture buffer lapped before it was drained, since the last reset,
    /// so the ticks before this drain cannot be trusted. It stays set until
    /// [`Client::reset_capture`].
    pub overflow: bool,
    /// The 32-bit adapter tick at the drain.
    pub now: u32,
}

impl<P: Pipe> Client<P> {
    /// Sends one law break and then `bytes` as they are, with no check of
    /// their shape, and returns the adapter tick at which it released the
    /// wire. An empty `bytes` is [`Invalid::Empty`] and is not sent. The
    /// UART never reports the end of a bare break, so the adapter would hang
    /// on it.
    pub async fn wire_send(&mut self, bytes: &[u8]) -> Result<u32, Error> {
        if bytes.is_empty() {
            return Err(Invalid::Empty.into());
        }
        self.await_release(&Request::WireSend { bytes }).await
    }

    /// Sends `frames` back to back, each after a break, with less than a
    /// character time between them, and returns the release tick. Each frame
    /// is 1 to 255 bytes, and the train fits
    /// [`Client::wire_burst_stream_max`]. The client checks that much,
    /// because the length prefix cannot carry more and a request too long is
    /// a framing breach. The adapter checks the rest.
    pub async fn wire_burst(&mut self, frames: &[&[u8]]) -> Result<u32, Error> {
        let mut stream = Vec::new();
        for f in frames {
            if f.is_empty() {
                return Err(Invalid::Empty.into());
            }
            if f.len() > 255 {
                return Err(Invalid::TooLong.into());
            }
            stream.push(f.len() as u8);
            stream.extend_from_slice(f);
        }
        if stream.len() > self.wire_burst_stream_max() {
            return Err(Invalid::TooLong.into());
        }
        self.await_release(&Request::WireBurst { frames: &stream })
            .await
    }

    /// The longest WIRE_BURST frame train this adapter takes: its largest
    /// request (INFO `max_request`) less the record header
    /// (adapter-protocol sec 9.1).
    pub fn wire_burst_stream_max(&self) -> usize {
        (self.info().max_request as usize).saturating_sub(HEADER)
    }

    /// Holds the wire low for `us` microseconds, any width, and returns the
    /// release tick. A pulse of 250 us or more can switch a servo to the
    /// rescue rate, and one of 800 us or more switches every servo (protocol
    /// sec 8.1).
    pub async fn wire_pulse_low(&mut self, us: u16) -> Result<u32, Error> {
        self.await_release(&Request::WirePulse { us }).await
    }

    /// Sends `announce` as one frame after a break, then `breaks` bare law
    /// breaks `gap_us` apart by the adapter's crystal, and returns the
    /// release tick. The gap does not have to match what `announce` says. A
    /// CAL announce that names another gap gives the servos a known clock
    /// error to measure. A CAL through [`Client::cal`] always spaces its
    /// train as it announces (protocol sec 8.3).
    pub async fn wire_train(
        &mut self,
        announce: &[u8],
        gap_us: u16,
        breaks: u8,
    ) -> Result<u32, Error> {
        self.await_release(&Request::WireTrain {
            gap_us,
            breaks,
            announce,
        })
        .await
    }

    /// Sets the adapter's bus rate to any `bps`, osc rate or not, to test
    /// the servos against a host clock that is off. [`Client::bus_baud`] sets
    /// an osc rate.
    pub async fn wire_baud(&mut self, bps: u32) -> Result<(), Error> {
        self.request_empty(&Request::WireBaud { bps }).await
    }

    /// Drains the captured edges, up to the adapter's limit per polarity.
    /// A caller drains until the result is empty to clear a backlog.
    pub async fn drain_edges(&mut self) -> Result<EdgeDrain, Error> {
        let result = self
            .request_done(&Request::EdgeDrain { max: u8::MAX })
            .await?;
        decode_drain(&mut self.anchor, &result).ok_or(Error::Link(LinkError::Malformed))
    }

    /// Drops the edges not yet drained and clears the overflow flag.
    pub async fn reset_capture(&mut self) -> Result<(), Error> {
        self.request_empty(&Request::CaptureReset).await?;
        self.anchor = EdgeAnchor::default();
        Ok(())
    }

    /// Makes the adapter's firmware panic (adapter-protocol sec 9.3).
    /// Nothing answers the request. The adapter resets and leaves USB, and
    /// the session ends. A new connection reads the panic's crash fields in
    /// INFO.
    pub async fn panic_adapter(&mut self) -> Result<(), Error> {
        let mut out = Vec::new();
        self.encode(&mut out, &Request::AdapterPanic)?;
        Ok(self.pipe.send(&out).await?)
    }

    /// A wire op's DONE: the tick the adapter released the wire.
    async fn await_release(&mut self, req: &Request<'_>) -> Result<u32, Error> {
        let result = self.request_done(req).await?;
        let r = Released::parse(&result).map_err(|_| LinkError::Malformed)?;
        Ok(r.tick)
    }
}

/// Decodes EDGE_DRAIN results that the caller requested in its own
/// transfers, onto one timeline as [`Client::drain_edges`] does. A new
/// decoder starts as after a capture reset, so the caller makes one per
/// CAPTURE_RESET it sends.
#[derive(Default)]
pub struct EdgeDecoder(EdgeAnchor);

impl EdgeDecoder {
    /// Returns the drain, or `None` when `result` is not an EDGE_DRAIN
    /// result.
    pub fn decode(&mut self, result: &[u8]) -> Option<EdgeDrain> {
        decode_drain(&mut self.0, result)
    }
}

fn decode_drain(anchor: &mut EdgeAnchor, result: &[u8]) -> Option<EdgeDrain> {
    let e = Edges::parse(result).ok()?;
    let falls: Vec<u16> = e.falls.iter().collect();
    let rises: Vec<u16> = e.rises.iter().collect();
    Some(EdgeDrain {
        edges: unwrap_drain(anchor, e.now, &falls, &rises),
        overflow: e.overflow,
        now: e.now,
    })
}

/// The single unwrap chain over the merged edge stream, cleared by
/// [`Client::reset_capture`]. One wire has one timeline: separate per-ring
/// anchors can land the two polarities on different wrap pages whenever a
/// stalled gap straddles a page boundary between a fall and its rise (a
/// split timeline decodes every character as zero), so both rings feed
/// one chain. `tick` is the composed anchor; `lead` is the polarity the
/// wire produces next - Low after a reset, because the bus idles high.
/// `carry` holds falls whose partner rises were still undrained at the
/// batch end, deferred until those rises arrive.
pub(crate) struct EdgeAnchor {
    tick: Option<u32>,
    lead: Level,
    carry: Vec<u16>,
}

impl Default for EdgeAnchor {
    fn default() -> Self {
        Self {
            tick: None,
            lead: Level::Low,
            carry: Vec::new(),
        }
    }
}

/// How far behind a drain's `now` the anchor floor sits, capture ticks. An
/// edge can land in the ring after the drain's snapshot yet before its
/// `now` latch, so it arrives one batch later with a tick slightly before
/// that `now` - the floor must clear the whole snapshot-to-latch window.
/// ~230 us at 18 MHz, orders above the server's us-scale dispatch and
/// well under the 3.6 ms wrap.
const ANCHOR_GUARD: u32 = 4096;

/// Compose one drain's 16-bit ticks into the 32-bit timeline. The two
/// rings merge by ALTERNATION - edges on a physical wire strictly
/// alternate polarity, and `lead` carries the phase across batches - then
/// every tick places at the first u32 at or after its predecessor on the
/// single anchor chain (each ring is chronological, and the merge makes
/// the pair chronological). Correct for arbitrarily late drains: a batch
/// delayed past a u16 wrap keeps its exact relative timeline instead of
/// aliasing by whole wraps, and it cannot split across polarities because
/// there is only one chain. Absolute placement needs the anchor within a
/// wrap of the next edge: ONLY an empty drain lifts it (to
/// `now - ANCHOR_GUARD`) - empty proves the rings held nothing older,
/// while a clamped non-empty drain may still hide backlog a floor must
/// not overtake. Live polling drains empty through quiet stretches, so
/// real gaps stay exact; only a wire gap over a wrap with no empty drain
/// inside it compresses, coherently. Tears (the server snapshots rises
/// before falls, so edges landing between the snapshots ship as surplus
/// trailing falls with their partner rises a batch behind) DEFER: those
/// falls cannot be ordered against rises not yet drained, and the
/// forward-only chain turns any order inversion into a whole-wrap fling.
fn unwrap_drain(anchor: &mut EdgeAnchor, now: u32, falls: &[u16], rises: &[u16]) -> Vec<WireEdge> {
    let falls: Vec<u16> = anchor
        .carry
        .drain(..)
        .chain(falls.iter().copied())
        .collect();
    let (mut fi, mut ri) = (0, 0);
    let mut out = Vec::with_capacity(falls.len() + rises.len());
    let mut a = anchor.tick;
    while fi < falls.len() || ri < rises.len() {
        let level = match (anchor.lead, fi < falls.len(), ri < rises.len()) {
            (Level::Low, true, _) => Level::Low,
            // A rise is due but the rises ring ran dry: the falls left
            // over sit AFTER that undrained rise on the wire. Defer them
            // to merge with the rises of the next drain.
            (Level::High, _, false) => break,
            // Rises available at Low lead: a fall went missing (capture
            // loss); emit the rise so the stream re-syncs.
            _ => Level::High,
        };
        let t = match level {
            Level::Low => {
                fi += 1;
                falls[fi - 1]
            }
            Level::High => {
                ri += 1;
                rises[ri - 1]
            }
        };
        // Placed against the edge before, not against the drain's `now`:
        // that would alias any batch older than a u16 wrap (~3.6 ms at
        // 18 MHz) by whole wraps, so a host stall of a few ms would scramble
        // the decode of frames sent with no gap between them.
        let tick = match a {
            // First edge after a reset seeds at or before `now`.
            None => now.wrapping_sub((now as u16).wrapping_sub(t) as u32),
            Some(prev) => prev.wrapping_add(t.wrapping_sub(prev as u16) as u32),
        };
        a = Some(tick);
        out.push(WireEdge { tick, level });
        anchor.lead = match level {
            Level::Low => Level::High,
            Level::High => Level::Low,
        };
    }
    anchor.carry.extend_from_slice(&falls[fi..]);
    // A pending carry blocks the floor too: the deferred fall is an edge
    // older than `now` still in flight.
    if out.is_empty() && anchor.carry.is_empty() {
        let floor = now.wrapping_sub(ANCHOR_GUARD);
        if a.is_none_or(|prev| floor.wrapping_sub(prev) < u32::MAX / 2) {
            a = Some(floor);
        }
    }
    anchor.tick = a;
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const WRAP: u32 = 0x1_0000;

    fn ticks(edges: &[WireEdge]) -> Vec<u32> {
        edges.iter().map(|e| e.tick).collect()
    }

    #[test]
    fn seed_anchors_at_or_before_now() {
        // The head fall one wrap below now's page seeds the chain; its
        // rise chains forward onto the next page.
        let mut a = EdgeAnchor::default();
        let e = unwrap_drain(&mut a, 0x0001_0010, &[0xFFF0], &[0x000C]);
        assert_eq!(e[0].tick, 0x0000_FFF0);
        assert_eq!(e[0].level, Level::Low);
        assert_eq!(e[1].tick, 0x0001_000C);
        assert_eq!(e[1].level, Level::High);
    }

    #[test]
    fn merge_alternates_across_polarities() {
        let mut a = EdgeAnchor::default();
        let e = unwrap_drain(&mut a, 1000, &[100, 300], &[200, 400]);
        assert_eq!(ticks(&e), [100, 200, 300, 400]);
        assert_eq!(e[1].level, Level::High);
        assert_eq!(e[2].level, Level::Low);
    }

    #[test]
    fn seed_survives_now_page_boundary() {
        // now just past a wrap; an edge captured just before it.
        let mut a = EdgeAnchor::default();
        let e = unwrap_drain(&mut a, 0x0002_0003, &[0xFFFE], &[]);
        assert_eq!(e[0].tick, 0x0001_FFFE);
    }

    #[test]
    fn pair_straddling_a_page_boundary_stays_paired() {
        // The break fall sits at the top of a page, its rise just past
        // it. Per-ring unwrapping seeded each polarity independently and
        // could land them a whole wrap apart (a split timeline decodes
        // every char as zero); the single chain makes the split
        // impossible by construction.
        let mut a = EdgeAnchor::default();
        let e = unwrap_drain(&mut a, 0x0002_0004, &[0xFFF8], &[0x0008]);
        assert_eq!(e[0].tick, 0x0001_FFF8);
        assert_eq!(e[0].level, Level::Low);
        assert_eq!(e[1].tick, 0x0002_0008);
        assert_eq!(e[1].level, Level::High);
    }

    #[test]
    fn stalled_batch_keeps_its_true_timeline() {
        // The wrap-alias regression: a batch drained 3+ wraps after
        // capture (host stall). Unwrapped against `now` these edges would
        // land +3 wraps late and sort after later traffic; the chain
        // places them where they happened.
        let mut a = EdgeAnchor {
            tick: Some(1_000),
            lead: Level::Low,
            carry: Vec::new(),
        };
        let now = 1_000 + 3 * WRAP + 200;
        let e = unwrap_drain(&mut a, now, &[2_000, 30_000], &[2_500, 30_500]);
        assert_eq!(ticks(&e), [2_000, 2_500, 30_000, 30_500]);
    }

    #[test]
    fn batch_spanning_wrap_pages_chains_through() {
        // Chronological capture across a u16 page: low bits fold, the
        // chain keeps climbing.
        let mut a = EdgeAnchor {
            tick: Some(0x0000_F000),
            lead: Level::Low,
            carry: Vec::new(),
        };
        let e = unwrap_drain(&mut a, 0x0001_2000, &[0xF800, 0x0100], &[0xFC00, 0x0900]);
        assert_eq!(
            ticks(&e),
            [0x0000_F800, 0x0000_FC00, 0x0001_0100, 0x0001_0900]
        );
    }

    #[test]
    fn empty_drains_carry_the_anchor_across_quiet() {
        // A long quiet stretch (SAVE flash stall) spanned by live polls:
        // the empty drains lift the anchor, so the edge on the far side
        // places at its true absolute tick instead of chaining off the
        // pre-quiet batch and compressing the gap by whole wraps.
        let mut a = EdgeAnchor::default();
        assert_eq!(ticks(&unwrap_drain(&mut a, 1_500, &[1_000], &[])), [1_000]);
        for quiet_now in [WRAP, 2 * WRAP, 3 * WRAP] {
            assert!(unwrap_drain(&mut a, quiet_now, &[], &[]).is_empty());
        }
        let far = 3 * WRAP + 5_000;
        let e = unwrap_drain(&mut a, far + 100, &[], &[far as u16]);
        assert_eq!(ticks(&e), [far]);
        assert_eq!(e[0].level, Level::High, "the quiet span was a low hold");
    }

    #[test]
    fn backlogged_batches_chain_without_the_floor() {
        // A drain clamped at the per-drain cap leaves older edges in the
        // rings while `now` keeps moving. The floor must not rise over
        // that backlog: the next batch has to chain off the last drained
        // edge, not alias up by whole wraps (the 3M hot-loop reply-tail
        // regression - its ~110 falls span two clamped drains).
        let mut a = EdgeAnchor::default();
        let b1 = unwrap_drain(&mut a, 40_000, &[10_000, 12_000], &[11_000, 13_000]);
        assert_eq!(ticks(&b1), [10_000, 11_000, 12_000, 13_000]);
        let b2 = unwrap_drain(&mut a, 40_500, &[14_000, 20_000], &[15_000, 21_000]);
        assert_eq!(ticks(&b2), [14_000, 15_000, 20_000, 21_000]);
    }

    #[test]
    fn anchor_never_advances_past_in_flight_edges() {
        // An edge captured just after a drain's ring snapshot but before
        // its `now` latch arrives one batch late with a tick slightly
        // before that `now`; the guard keeps the floor below it.
        let mut a = EdgeAnchor::default();
        assert!(unwrap_drain(&mut a, 50_000, &[], &[]).is_empty());
        let late = (50_000 - ANCHOR_GUARD / 2) as u16;
        let e = unwrap_drain(&mut a, 50_100, &[late], &[]);
        assert_eq!(ticks(&e), [late as u32]);
    }

    #[test]
    fn torn_pair_resyncs_across_batches() {
        // The server snapshots the two rings at slightly different
        // instants, so a pair can tear: the fall ships this batch, its
        // rise the next. The lead phase carries over and the rise chains
        // onto the same timeline.
        let mut a = EdgeAnchor::default();
        let b1 = unwrap_drain(&mut a, 1_200, &[1_000, 1_100], &[1_050]);
        assert_eq!(ticks(&b1), [1_000, 1_050, 1_100]);
        assert_eq!(b1[2].level, Level::Low, "dangling fall ends the batch");
        let b2 = unwrap_drain(&mut a, 1_400, &[], &[1_150]);
        assert_eq!(ticks(&b2), [1_150]);
        assert_eq!(b2[0].level, Level::High, "the torn rise pairs back up");
    }

    #[test]
    fn double_tear_defers_the_unpaired_fall() {
        // A rise AND the next fall both land between the server's two
        // ring snapshots: the batch ends fall-fall with the rise a batch
        // behind. Consuming that second fall in place orders it ahead of
        // the missing rise and the chain flings the late rise a whole
        // wrap forward (the debug-suite reply-tail regression); it must
        // wait and merge with the next batch's rises.
        let mut a = EdgeAnchor::default();
        let b1 = unwrap_drain(&mut a, 1_200, &[1_000, 1_040, 1_080], &[1_020]);
        assert_eq!(ticks(&b1), [1_000, 1_020, 1_040]);
        let b2 = unwrap_drain(&mut a, 1_400, &[], &[1_060, 1_100]);
        assert_eq!(ticks(&b2), [1_060, 1_080, 1_100]);
        assert_eq!(b2[0].level, Level::High);
        assert_eq!(b2[1].level, Level::Low, "the deferred fall slots back in");
        assert_eq!(b2[2].level, Level::High);
    }

    #[test]
    fn pending_carry_blocks_the_empty_drain_floor() {
        // A deferred fall is an edge older than `now` still in flight;
        // quiet drains while it waits must not lift the anchor over it.
        let mut a = EdgeAnchor::default();
        let b1 = unwrap_drain(&mut a, 1_200, &[1_000, 1_040, 1_080], &[1_020]);
        assert_eq!(ticks(&b1), [1_000, 1_020, 1_040]);
        assert!(unwrap_drain(&mut a, 3 * WRAP, &[], &[]).is_empty());
        let b3 = unwrap_drain(&mut a, 3 * WRAP + 200, &[], &[1_060, 1_100]);
        assert_eq!(
            ticks(&b3),
            [1_060, 1_080, 1_100],
            "true timeline, not floor-relative"
        );
    }

    #[test]
    fn a_decoder_chains_raw_drain_results_onto_one_timeline() {
        let raw = |now: u32, falls: &[u16], rises: &[u16]| {
            let mut r = vec![0];
            r.extend_from_slice(&now.to_le_bytes());
            r.extend_from_slice(&[falls.len() as u8, rises.len() as u8]);
            for t in falls.iter().chain(rises) {
                r.extend_from_slice(&t.to_le_bytes());
            }
            r
        };
        let mut d = EdgeDecoder::default();
        let a = d.decode(&raw(0x0001_0010, &[0xFFF0], &[])).expect("parses");
        assert_eq!(ticks(&a.edges), [0x0000_FFF0]);
        assert_eq!(a.now, 0x0001_0010);
        let b = d.decode(&raw(0x0001_0100, &[], &[0x000C])).expect("parses");
        assert_eq!(ticks(&b.edges), [0x0001_000C], "the rise chains forward");
        assert!(d.decode(&[0, 1, 2]).is_none(), "a short result");
    }
}

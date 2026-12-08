use std::time::Duration;

use osc_client::adapter_protocol::request::Request;
use osc_client::blocking::Client;
use osc_client::fake::FakePipe;
use osc_client::session::{Record, Session};
use osc_client::{BaudRate, Id, Inst, Opcode, Outcome, ResultCode, StreamReply};
use osc_integration::sim::{Source, expect_tel_payload, status};
use osc_protocol::tel::{Chunk, Chunks};
use osc_servo_abi::table::control::addr::tel::{TEL_CHUNK0_ADDR, TEL_COUNT};
use osc_servo_abi::table::telemetry::addr::estimates::VBUS_COUNTS;
use osc_servo_abi::table::telemetry::addr::tick::DUTY_TICKS as TICK;

// One write arms a burst: the chunks sit right ahead of the count.
const _: () = assert!(TEL_COUNT == TEL_CHUNK0_ADDR + 8);

/// Duty, trough, held current and differential.
const IDENT: Chunks = Chunks::one(TICK, 8);
const BURST_WINDOW: Duration = Duration::from_millis(50);

/// TEL runs at 3M only.
fn tel_fleet() -> Client<FakePipe> {
    Client::connect(FakePipe::new(BaudRate::B3000000, &[5])).expect("connect")
}

fn write_chunks(c: &mut Client<FakePipe>, chunks: Chunks) {
    c.write(Id::new(5), TEL_CHUNK0_ADDR, &chunks.to_le_bytes())
        .expect("chunks");
}

/// Arm the burst: a stream-tagged unicast WRITE to tel_count.
fn arm_tel(c: &mut Client<FakePipe>, count: u16) -> StreamReply {
    let mut p = [0u8; 8];
    let n = osc_protocol::build::write(&mut p, TEL_COUNT, &count.to_le_bytes()).expect("payload");
    let inst = Inst::instruction(Opcode::Write, 0);
    c.exchange_stream(Id::new(5), inst, &p[..n], BURST_WINDOW)
        .expect("stream exchange")
}

#[test]
fn tel_stream_collects_ack_frames_and_last() {
    let mut c = tel_fleet();
    write_chunks(&mut c, IDENT);
    let reply = arm_tel(&mut c, 40);
    assert_eq!(reply.outcome, Outcome::Complete);
    let ack = reply.ack.expect("acked WRITE arm");
    assert_eq!(ack.result, Some(ResultCode::Ok));
    assert_eq!(reply.frames.len(), 3, "40 samples = 16 + 16 + 8");
    for (i, f) in reply.frames.iter().enumerate() {
        assert_eq!(f.result, Some(ResultCode::Stream));
        assert_eq!(
            f.payload,
            expect_tel_payload(IDENT, 40, i),
            "frame {i} payload"
        );
    }
    assert_eq!(reply.statuses, 4, "ack + three frames");
    assert_eq!(reply.garble, 0);
    assert!(!reply.trailing);

    // The line frees after LAST: an ordinary read still answers, the
    // chunks as written and the count back at 0.
    let got = c
        .read(Id::new(5), TEL_CHUNK0_ADDR, 10)
        .expect("read after burst");
    assert_eq!(got[..8], IDENT.to_le_bytes());
    assert_eq!(got[8..], [0, 0], "the servo zeroes tel_count after LAST");
}

/// One `stream_write` of the chunks and the count arms the burst and
/// returns its frames.
#[test]
fn a_burst_armed_by_stream_write_returns_its_frames() {
    let mut c = tel_fleet();
    let mut arm = IDENT.to_le_bytes().to_vec();
    arm.extend(40u16.to_le_bytes());
    let reply = c
        .stream_write(Id::new(5), TEL_CHUNK0_ADDR, &arm, BURST_WINDOW)
        .expect("stream write");
    assert_eq!(reply.outcome, Outcome::Complete);
    assert_eq!(reply.ack.expect("acked").result, Some(ResultCode::Ok));
    assert_eq!(reply.frames.len(), 3, "40 samples = 16 + 16 + 8");
    for (i, f) in reply.frames.iter().enumerate() {
        assert_eq!(f.result, Some(ResultCode::Stream));
        assert_eq!(f.payload, expect_tel_payload(IDENT, 40, i), "frame {i}");
    }
}

/// Below 3M an arm acks and never streams: the stream-tagged exchange
/// completes on the ack alone.
#[test]
fn tel_arm_below_three_megabaud_streams_nothing() {
    let mut c = Client::connect(FakePipe::new(BaudRate::B2000000, &[5])).expect("connect");
    write_chunks(&mut c, IDENT);
    let reply = arm_tel(&mut c, 40);
    assert_eq!(reply.ack.expect("acked").result, Some(ResultCode::Ok));
    assert!(reply.frames.is_empty());
    let got = c.read(Id::new(5), TEL_COUNT, 2).expect("read");
    assert_eq!(got, [0, 0]);
}

#[test]
fn reopen_mid_burst_cancels_it_and_the_next_frame_waits_for_quiet() {
    let mut c = tel_fleet();
    write_chunks(&mut c, IDENT);
    let mut pipe = c.into_pipe();

    // A host arms a burst and vanishes before reading a record.
    let mut p = [0u8; 8];
    let n = osc_protocol::build::write(&mut p, TEL_COUNT, &40u16.to_le_bytes()).expect("payload");
    let arm = Request::OscStream {
        window_us: BURST_WINDOW.as_micros() as u32,
        id: 5,
        inst: Inst::instruction(Opcode::Write, 0).as_byte(),
        payload: &p[..n],
    };
    let mut out = Vec::new();
    Session::new().encode(&mut out, &arm).expect("arm");
    pipe.sim_mut().adapter_send(&out);
    pipe.reopen();

    // The next session starts clean: INFO first, and its bus request is
    // accepted at once, the cancelled burst no longer owning the bus.
    let mut s = Session::new();
    let mut out = Vec::new();
    let info = s.encode(&mut out, &Request::GetInfo).expect("GET_INFO");
    let ping = s
        .encode(
            &mut out,
            &Request::OscExchange {
                id: 5,
                inst: Inst::instruction(Opcode::Ping, 0).as_byte(),
                payload: &[],
            },
        )
        .expect("ping");
    pipe.sim_mut().adapter_send(&out);
    let frames = pipe.sim_mut().run();

    // The servo still streams what the arm asked for; the ping waits out
    // the burst plus a starve horizon of silence instead of colliding.
    let burst: Vec<_> = frames
        .iter()
        .filter(|f| matches!(f.from, Source::Servo(_)))
        .filter(|f| status(f).0.result() == Some(ResultCode::Stream))
        .collect();
    assert_eq!(burst.len(), 3, "40 samples = 16 + 16 + 8");
    assert!(frames.iter().all(|f| !f.collided));
    let ping_at = frames
        .iter()
        .filter(|f| matches!(f.from, Source::Host))
        .map(|f| f.at)
        .max()
        .expect("the ping went out");
    assert!(ping_at > burst.last().unwrap().end, "ping after the burst");

    s.on_bytes(&pipe.sim_mut().adapter_recv());
    assert!(matches!(
        s.next_record(),
        Ok(Some(Record::Done { seq, kind, .. })) if (seq, kind) == (info.seq, info.kind)
    ));
    assert!(matches!(
        s.next_record(),
        Ok(Some(Record::Frame { seq, .. })) if seq == ping.seq
    ));
    let Ok(Some(Record::Done { seq, kind, result })) = s.next_record() else {
        panic!("the ping's DONE");
    };
    assert_eq!((seq, kind), (ping.seq, ping.kind));
    assert_eq!(
        osc_client::adapter_protocol::result::Exchange::parse(&result).map(|x| x.outcome),
        Ok(Outcome::Complete)
    );
    assert_eq!(s.next_record(), Ok(None), "no burst frame leaked");
}

#[test]
fn tel_stream_hold_commit_broadcast_carrier() {
    let mut c = tel_fleet();
    let mut arm = IDENT.to_le_bytes().to_vec();
    arm.extend_from_slice(&24u16.to_le_bytes());
    c.write_hold(Id::new(5), TEL_CHUNK0_ADDR, &arm)
        .expect("hold the arm");
    let inst = Inst::instruction(Opcode::Commit, 0);
    let reply = c
        .exchange_stream(Id::BROADCAST, inst, &[], BURST_WINDOW)
        .expect("commit stream");
    assert_eq!(reply.outcome, Outcome::Complete);
    assert!(reply.ack.is_none(), "broadcast COMMIT owes no ack");
    assert_eq!(reply.frames.len(), 2, "24 samples = 16 + 8");
    for (i, f) in reply.frames.iter().enumerate() {
        assert_eq!(
            f.payload,
            expect_tel_payload(IDENT, 24, i),
            "frame {i} payload"
        );
    }
    assert_eq!(reply.statuses, 2);
}

/// INST ALERT is the first row's fault.
#[test]
fn tel_stream_alert_is_the_first_rows_fault() {
    let mut c = tel_fleet();
    c.pipe_mut().sim_mut().set_tel_fault_ticks(0, 20, 36);
    write_chunks(&mut c, IDENT);
    let reply = arm_tel(&mut c, 48);
    assert_eq!(reply.outcome, Outcome::Complete);
    assert!(!reply.ack.expect("ack").alert);
    let alerts: Vec<bool> = reply.frames.iter().map(|f| f.alert).collect();
    assert_eq!(alerts, [false, false, true], "ALERT where row 0 faulted");
}

#[test]
fn tel_stream_drops_a_corrupt_frame_as_garble() {
    // Probe run: the sim is deterministic, so frame 1's wire span in a
    // clean run holds for the injected rerun.
    let garble_at_us = {
        let mut c = tel_fleet();
        write_chunks(&mut c, IDENT);
        c.pipe_mut().take_frames();
        let reply = arm_tel(&mut c, 48);
        assert_eq!(reply.frames.len(), 3);
        let tpu = c.info().ticks_per_us as u64;
        let frames = c.pipe_mut().take_frames();
        let f1 = frames
            .iter()
            .filter(|f| {
                matches!(f.from, Source::Servo(_))
                    && status(f).0.result() == Some(ResultCode::Stream)
            })
            .nth(1)
            .expect("frame 1 recorded");
        (f1.at + f1.end) / 2 / tpu
    };

    let mut c = tel_fleet();
    write_chunks(&mut c, IDENT);
    c.pipe_mut().sim_mut().inject_garble_at(garble_at_us, 0xA5);
    let reply = arm_tel(&mut c, 48);
    assert_eq!(
        reply.outcome,
        Outcome::Complete,
        "LAST still closes the burst"
    );
    assert!(reply.garble > 0, "the corrupt frame is evidence");
    let seqs: Vec<u8> = reply.frames.iter().map(|f| f.payload[0]).collect();
    assert_eq!(
        seqs,
        [0, 2],
        "corrupt frame dropped; the seq gap exposes it"
    );
    assert_eq!(reply.statuses, 3, "ack + two clean frames");
    assert_eq!(reply.frames[1].payload, expect_tel_payload(IDENT, 48, 2));
}

/// Burst frame `seq`'s wire span in a clean probe run, in ticks, its ring
/// bytes and the tick rate: the sim is deterministic, so the span holds for
/// an injected rerun.
fn tel_frame_span(chunks: Chunks, count: u16, seq: usize) -> (u64, u64, u64, u64) {
    let mut c = tel_fleet();
    write_chunks(&mut c, chunks);
    c.pipe_mut().take_frames();
    assert_eq!(arm_tel(&mut c, count).outcome, Outcome::Complete);
    let tpu = c.info().ticks_per_us as u64;
    let f = c
        .pipe_mut()
        .take_frames()
        .into_iter()
        .filter(|f| {
            matches!(f.from, Source::Servo(_)) && status(f).0.result() == Some(ResultCode::Stream)
        })
        .nth(seq)
        .expect("frame recorded");
    (f.at, f.end, f.bytes.len() as u64, tpu)
}

/// Rows of every width a burst streams, one chunk and two.
fn row_widths() -> [Chunks; 8] {
    let vbus = VBUS_COUNTS;
    [
        Chunks::one(TICK, 2),
        Chunks::one(TICK, 4),
        Chunks::one(TICK, 6),
        IDENT,
        Chunks::one(TICK, 10),
        Chunks::one(TICK + 4, 12),
        Chunks::two(Chunk::new(TICK, 6), Chunk::new(TICK + 26, 2)),
        Chunks::two(Chunk::new(TICK + 6, 2), Chunk::new(vbus, 2)),
    ]
}

/// A LEN that outruns the burst must never park the walk over the clean
/// frames behind it: garble in a header corrupts LEN itself, garble in the
/// body turns a data zero into a hunt anchor whose next bytes read as a
/// header. LAST lands at every row width, burst length and garble
/// position across the second-to-last frame: each byte, and sixteenths
/// between.
#[test]
fn tel_stream_garble_never_swallows_the_next_frame() {
    for chunks in row_widths() {
        for count in [40u16, 48] {
            let (at, end, bytes, tpu) = tel_frame_span(chunks, count, 1);
            let byte = (end - at) / bytes;
            let each = (0..=bytes + 1).map(|b| (at + b * byte, format!("byte {b}")));
            let frac = (0..=16).map(|k| (at + (end - at) * k / 16, format!("{k}/16")));
            for (garble_at, pos) in each.chain(frac) {
                let w = chunks.row_bytes();
                let case = format!("{w} B count {count} garble at {pos} of frame 1");
                let mut c = tel_fleet();
                write_chunks(&mut c, chunks);
                c.pipe_mut()
                    .sim_mut()
                    .inject_garble_at(garble_at / tpu, 0xA5);
                let reply = arm_tel(&mut c, count);
                assert_eq!(reply.outcome, Outcome::Complete, "{case}");
                assert!(reply.garble > 0, "{case}");
                assert_eq!(
                    usize::from(reply.statuses),
                    reply.frames.len() + 1,
                    "{case}"
                );
                let seqs: Vec<u8> = reply.frames.iter().map(|f| f.payload[0]).collect();
                assert!(seqs == [0, 2] || seqs == [0, 1, 2], "{case}: seqs {seqs:?}");
                for f in &reply.frames {
                    let seq = usize::from(f.payload[0]);
                    let want = expect_tel_payload(chunks, u32::from(count), seq);
                    assert_eq!(f.payload, want, "{case}: frame {seq}");
                }
            }
        }
    }
}

/// A false length never holds the burst's terminal past LAST: the claim
/// dies at the next break mark, so LAST closes the burst within the mark's
/// service lag of its own wire end, never at the 50 ms window. Garble lands
/// at each byte of the second-to-last frame, every row width and length.
#[test]
fn tel_stream_garble_never_holds_last_to_the_window() {
    // LAST's own wire end, its last byte's stop sample, plus the bus
    // controller's mark lag at budget: the terminal surfaces on that
    // byte's event.
    let slack_us = osc_integration::sim::BUS_MARK_LAG_US + 1;
    for chunks in row_widths() {
        for count in [40u16, 48] {
            let (at, end, bytes, tpu) = tel_frame_span(chunks, count, 1);
            let byte = (end - at) / bytes;
            for b in 0..=bytes + 1 {
                let w = chunks.row_bytes();
                let case = format!("{w} B count {count} garble at byte {b} of frame 1");
                let mut c = tel_fleet();
                write_chunks(&mut c, chunks);
                c.pipe_mut().take_frames();
                c.pipe_mut()
                    .sim_mut()
                    .inject_garble_at((at + b * byte) / tpu, 0xA5);
                let reply = arm_tel(&mut c, count);
                assert_eq!(reply.outcome, Outcome::Complete, "{case}");
                let last_end = c
                    .pipe_mut()
                    .take_frames()
                    .into_iter()
                    .filter(|f| matches!(f.from, Source::Servo(_)))
                    .map(|f| f.end)
                    .max()
                    .expect("servo frames");
                let late = u64::from(reply.tick.wrapping_sub(last_end as u32));
                assert!(
                    late <= slack_us * tpu,
                    "{case}: terminal {} us after LAST",
                    late / tpu
                );
            }
        }
    }
}

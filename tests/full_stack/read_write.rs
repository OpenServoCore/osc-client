use std::time::Duration;

use osc_client::blocking::Client;
use osc_client::cyclic::{Cycle, Group, Telemetry};
use osc_client::fake::FakePipe;
use osc_client::{BaudRate, Error, ErrorCode, Id, Inst, Invalid, LinkError, Opcode, Outcome};
use osc_integration::sim::Source;
use osc_servo_abi::table;
use osc_servo_abi::table::control::addr::lifecycle::GOAL_VELOCITY;

use crate::support::{fleet, read_u16};

/// Slot 0 of the profile region.
const PROFILE_SLOT0: u16 = table::PROFILE_BASE_ADDR;

fn span_word(addr: u16, count: u8) -> u16 {
    table::profile::SpanWord::new(addr, count)
        .expect("span within the word's bits")
        .to_bits()
}

#[test]
fn ping_digests_model_and_fw() {
    let mut c = fleet(&[5]);
    let ping = c.ping(Id::new(5)).expect("ping");
    assert!(!ping.alert);
    // Model/fw come from the servo's identity block; nonzero model is the
    // seeded default.
    assert!(ping.model > 0);
}

#[test]
fn write_reads_back() {
    let mut c = fleet(&[5]);
    let val = 0x0B0B_0B0Bu32.to_le_bytes();
    c.write(Id::new(5), GOAL_VELOCITY, &val).expect("write");
    let got = c.read(Id::new(5), GOAL_VELOCITY, 4).expect("read");
    assert_eq!(got, val);
}

#[test]
fn noreply_write_applies_silently() {
    let mut c = fleet(&[5]);
    let val = 0x1122_3344u32.to_le_bytes();
    c.write_noreply(Id::new(5), GOAL_VELOCITY, &val)
        .expect("noreply write");
    let got = c.read(Id::new(5), GOAL_VELOCITY, 4).expect("read");
    assert_eq!(got, val);
}

#[test]
fn hold_then_commit_applies_atomically() {
    let mut c = fleet(&[5]);
    let val = 0x0505_0505u32.to_le_bytes();
    c.write_hold(Id::new(5), GOAL_VELOCITY, &val).expect("hold");
    let before = c.read(Id::new(5), GOAL_VELOCITY, 4).expect("read");
    assert_ne!(before, val, "held write must not apply before COMMIT");
    c.commit().expect("commit");
    let after = c.read(Id::new(5), GOAL_VELOCITY, 4).expect("read");
    assert_eq!(after, val);
}

#[test]
fn gread_chains_in_slot_order() {
    let mut c = fleet(&[1, 2, 3]);
    let ids = [Id::new(1), Id::new(2), Id::new(3)];
    let chain = c.gread(&ids, GOAL_VELOCITY, 4).expect("gread");
    assert_eq!(chain.timeout_slot, None);
    let order: Vec<(u8, u8)> = chain
        .statuses
        .iter()
        .map(|s| (s.slot, s.id.as_byte()))
        .collect();
    assert_eq!(order, vec![(0, 1), (1, 2), (2, 3)]);
}

#[test]
fn a_burst_cut_by_a_short_packet_anywhere_reads_the_same() {
    let mut c = fleet(&[1, 2, 3]);
    let ids = [Id::new(1), Id::new(2), Id::new(3)];
    let whole = c.gread(&ids, GOAL_VELOCITY, 4).expect("gread");
    // Three FRAMEs of 12 bytes and a DONE of 19: every cut from the first byte
    // to the DONE falls on a record boundary or inside a record.
    for at in 1..64 {
        c.pipe_mut().cut_next_read(at);
        let cut = c.gread(&ids, GOAL_VELOCITY, 4).expect("gread");
        assert_eq!(cut.statuses, whole.statuses, "cut at {at}");
        assert_eq!(cut.timeout_slot, None);
    }
}

#[test]
fn gwrite_fans_out_per_target_values() {
    let mut c = fleet(&[1, 2]);
    let a = 0x0000_00AAu32.to_le_bytes();
    let b = 0x0000_00BBu32.to_le_bytes();
    c.gwrite(
        GOAL_VELOCITY,
        4,
        &[(Id::new(1), &a[..]), (Id::new(2), &b[..])],
    )
    .expect("gwrite");
    assert_eq!(c.read(Id::new(1), GOAL_VELOCITY, 4).expect("read"), a);
    assert_eq!(c.read(Id::new(2), GOAL_VELOCITY, 4).expect("read"), b);
}

#[test]
fn absent_servo_times_out() {
    let mut c = fleet(&[5]);
    match c.ping(Id::new(9)) {
        Err(Error::Timeout { slot: 0 }) => {}
        other => panic!("expected timeout, got {other:?}"),
    }
}

fn host_frames(c: &mut Client<FakePipe>) -> usize {
    c.pipe_mut()
        .take_frames()
        .iter()
        .filter(|f| matches!(f.from, Source::Host))
        .count()
}

/// A READ or a WRITE lost once goes again and lands; the take counts it
/// and restarts.
#[test]
fn a_read_or_a_write_lost_once_is_sent_once_more() {
    let id = Id::new(5);
    let mut c = fleet(&[5]);
    c.set_resend(true);
    c.pipe_mut().take_frames();
    c.pipe_mut().lose_next(1);
    c.write(id, GOAL_VELOCITY, &[7, 0, 0, 0]).expect("write");
    assert_eq!(host_frames(&mut c), 2, "the write and its resend");
    assert_eq!(c.take_resent(), 1);
    c.pipe_mut().lose_next(1);
    assert_eq!(read_u16(&mut c, id, GOAL_VELOCITY), 7);
    assert_eq!(host_frames(&mut c), 2, "the read and its resend");
    assert_eq!(c.take_resent(), 1);
    assert_eq!(c.take_resent(), 0, "the take restarts the count");
}

/// Two losses in a row time out as one did before; with resend off, one
/// does.
#[test]
fn a_second_loss_in_a_row_or_resend_off_times_out() {
    let id = Id::new(5);
    let mut c = fleet(&[5]);
    c.set_resend(true);
    c.pipe_mut().lose_next(2);
    assert_eq!(
        c.read(id, GOAL_VELOCITY, 2),
        Err(Error::Timeout { slot: 0 })
    );
    assert_eq!(c.take_resent(), 1);
    c.set_resend(false);
    c.pipe_mut().take_frames();
    c.pipe_mut().lose_next(1);
    assert_eq!(
        c.write(id, GOAL_VELOCITY, &[1, 0, 0, 0]),
        Err(Error::Timeout { slot: 0 })
    );
    assert_eq!(host_frames(&mut c), 1);
    assert_eq!(c.take_resent(), 0);
}

/// What acts on each receipt or moves the servo after its reply goes on
/// the wire once, lost or not: SAVE, REBOOT, FACTORY, PING, a write over
/// `id` or `baud_rate_idx`, and the WRITE that carries a TEL burst.
#[test]
fn a_command_or_a_move_is_never_sent_again() {
    let id = Id::new(5);
    let mut c = fleet(&[5]);
    c.set_resend(true);
    let idx = BaudRate::B1000000.as_idx();
    type Once = fn(&mut Client<FakePipe>, Id, u8) -> Result<(), Error>;
    let once: [(&str, Once); 7] = [
        ("save", |c, id, _| c.save(id)),
        ("reboot", |c, id, _| c.reboot(id)),
        ("factory", |c, id, _| c.factory(id)),
        ("ping", |c, id, _| c.ping(id).map(|_| ())),
        ("baud_rate_idx", |c, id, idx| {
            c.write(id, table::addr::config::common::BAUD_RATE_IDX, &[idx])
        }),
        ("id and baud_rate_idx", |c, id, idx| {
            c.write(id, table::addr::config::common::ID, &[id.as_byte(), idx])
        }),
        ("the TEL carrier", |c, id, _| {
            let mut p = [0u8; 8];
            let n = osc_protocol::build::write(&mut p, GOAL_VELOCITY, &[0; 4]).expect("fits");
            let inst = Inst::instruction(Opcode::Write, 0);
            match c
                .exchange_stream(id, inst, &p[..n], Duration::from_millis(5))?
                .outcome
            {
                Outcome::Timeout { slot } => Err(Error::Timeout { slot }),
                _ => Ok(()),
            }
        }),
    ];
    for (what, send) in once {
        c.pipe_mut().take_frames();
        c.pipe_mut().lose_next(1);
        assert_eq!(
            send(&mut c, id, idx),
            Err(Error::Timeout { slot: 0 }),
            "{what}"
        );
        assert_eq!(host_frames(&mut c), 1, "{what}: one frame on the wire");
        assert_eq!(c.take_resent(), 0, "{what}");
    }
    c.ping(id)
        .expect("the servo still answers on its id and rate");
}

#[test]
fn invalid_id_rejects_before_the_wire() {
    let mut c = fleet(&[5]);
    match c.ping(Id::new(0)) {
        Err(Error::Link(LinkError::Rejected(ErrorCode::BadId))) => {}
        other => panic!("expected BadId rejection, got {other:?}"),
    }
}

#[test]
fn servo_result_codes_surface_as_errors() {
    let mut c = fleet(&[5]);
    // A read past the table answers `range` at the instruction layer.
    match c.read(Id::new(5), 0x3FF, 64) {
        Err(Error::Servo(osc_client::ResultCode::Range)) => {}
        other => panic!("expected Servo(Range), got {other:?}"),
    }
}

#[test]
fn cycle_step_commits_the_writes_the_chain_echoes() {
    let mut c = fleet(&[1, 2]);
    let ids = vec![Id::new(1), Id::new(2)];
    let cycle = Cycle::new(
        vec![Group {
            addr: GOAL_VELOCITY,
            count: 4,
            ids: ids.clone(),
        }],
        Telemetry::Span {
            ids: ids.clone(),
            addr: GOAL_VELOCITY,
            count: 4,
        },
    )
    .expect("cycle");
    let a = 0x0000_00AAu32.to_le_bytes();
    let b = 0x0000_00BBu32.to_le_bytes();
    let chain = c.step(&cycle, &[&a, &b]).expect("step");
    assert_eq!(chain.timeout_slot, None);
    let echoed: Vec<&[u8]> = chain.statuses.iter().map(|s| &s.payload[..]).collect();
    assert_eq!(echoed, vec![&a[..], &b[..]]);
}

#[test]
fn cycle_step_rejects_a_malformed_payload_batch() {
    let mut c = fleet(&[1]);
    let cycle = Cycle::new(
        vec![Group {
            addr: GOAL_VELOCITY,
            count: 4,
            ids: vec![Id::new(1)],
        }],
        Telemetry::Span {
            ids: vec![Id::new(1)],
            addr: GOAL_VELOCITY,
            count: 4,
        },
    )
    .expect("cycle");
    assert_eq!(
        c.step(&cycle, &[]),
        Err(Error::Invalid(Invalid::Mismatch)),
        "a missing slot"
    );
    assert_eq!(
        c.step(&cycle, &[&[0u8; 2][..]]),
        Err(Error::Invalid(Invalid::Mismatch)),
        "a narrow slice"
    );
}

#[test]
fn cycle_profile_telemetry_streams_the_slot() {
    let mut c = fleet(&[5]);
    let ids = vec![Id::new(5)];
    // Slot 0: the 4-byte goal echo plus the alarm/status pair - scattered
    // registers one slot byte fetches per step.
    let words = [
        span_word(GOAL_VELOCITY, 4),
        span_word(table::addr::telemetry::common::FAULT_FLAGS, 2),
    ];
    let mut spans = Vec::new();
    for w in words {
        spans.extend_from_slice(&w.to_le_bytes());
    }
    c.write(Id::new(5), PROFILE_SLOT0, &spans)
        .expect("configure slot");
    let cycle = Cycle::new(
        vec![Group {
            addr: GOAL_VELOCITY,
            count: 4,
            ids: ids.clone(),
        }],
        Telemetry::Profile { ids, slot: 0 },
    )
    .expect("cycle");
    let goal = 0x0000_0C0Cu32.to_le_bytes();
    let chain = c.step(&cycle, &[&goal]).expect("step");
    assert_eq!(chain.timeout_slot, None);
    let [status] = chain.statuses.as_slice() else {
        panic!("one status, got {}", chain.statuses.len());
    };
    assert_eq!(status.payload.len(), 6);
    assert_eq!(&status.payload[..4], &goal);
    // The single-target PROFILE read streams the same slot.
    let direct = c.read_profile(Id::new(5), 0).expect("read_profile");
    assert_eq!(direct, status.payload);
}

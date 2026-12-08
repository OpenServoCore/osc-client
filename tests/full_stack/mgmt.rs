use std::time::Duration;

use osc_client::blocking::Client;
use osc_client::descriptor::Descriptor;
use osc_client::fake::{FakePipe, TelSample, TelemetryTick, Therm, heat_tau_s, seed};
use osc_client::mgmt::{Found, Uid};
use osc_client::{BaudRate, Error, Id, Inst, Opcode};
use osc_integration::sim::Source;
use osc_protocol::wire::UID_LEN;
use osc_servo_abi::models::MODEL_OSC_SERVO;
use osc_servo_abi::table;
use osc_servo_abi::table::config::DEFAULT_RESPONSE_DEADLINE_US;
use osc_servo_abi::table::config::addr::limits::CURRENT_LIMIT_COUNTS;
use osc_servo_abi::table::config::addr::thermal::THERMAL_TAU_S;
use osc_servo_abi::table::control::addr::lifecycle::GOAL_VELOCITY;
use osc_servo_abi::table::identity::CapabilityFlags;
use osc_servo_abi::table::telemetry::FaultFlags;
use osc_servo_abi::table::telemetry::addr::estimates::{I_LIM_COUNTS, T_WINDING_CC};
use osc_servo_abi::table::telemetry::addr::estimates::{T_NTC_CC, THERM_FLAGS};
use osc_servo_core::estimator::thermal::{ThermFlags, UNSET_CC};

use crate::support::{DESCRIPTOR, fleet, read_u16};

#[test]
fn rescue_reunites_at_the_rescue_rate() {
    let mut c = fleet(&[5]);
    let roster = c.rescue_sweep(&[Id::new(5)]).expect("rescue sweep");
    assert_eq!(roster, vec![(Id::new(5), true)]);
    assert_eq!(c.info().bps, BaudRate::RESCUE.as_hz());
}

#[test]
fn cal_trains_complete_and_stay_wire_invisible() {
    let mut c = fleet(&[5]);
    c.cal(2, 400, 4).expect("cal");
    // protocol sec 8.3: the train is invisible to the link counters.
    let diag = c.pipe_mut().sim_mut().servo_diag(0);
    assert_eq!(diag.crc_fail_count, 0);
    assert_eq!(diag.framing_drop_count, 0);
    c.ping(Id::new(5)).expect("ping after cal");
}

#[test]
fn discover_walks_out_every_uid_with_its_id() {
    let mut c = fleet(&[1, 2, 3]);
    let mut want = Vec::new();
    for (i, seed) in [0x11u8, 0x2E, 0x93].into_iter().enumerate() {
        let mut uid = [0u8; UID_LEN];
        uid[0] = seed;
        uid[5] = 0xC0 | i as u8;
        c.pipe_mut().sim_mut().seed_servo_uid(i, uid);
        want.push(Found {
            uid: Uid(uid),
            id: Id::new(i as u8 + 1),
        });
    }
    want.sort_by_key(|f| f.uid);
    let found = c.discover().expect("discover");
    assert_eq!(found, want);
}

/// `osc-bus discover`'s sweep: a walk that found the fleet leaves nothing behind
/// that the next rate's baud switch or walk trips over.
#[test]
fn discover_sweeps_every_rate_past_the_one_that_answers() {
    let mut c = fleet(&[1]);
    let uid = [0x5Au8; UID_LEN];
    c.pipe_mut().sim_mut().seed_servo_uid(0, uid);
    let mut seen = Vec::new();
    for rate in [
        BaudRate::B500000,
        BaudRate::B1000000,
        BaudRate::B2000000,
        BaudRate::B3000000,
    ] {
        c.bus_baud(rate).expect("bus baud");
        seen.push((rate, c.discover().expect("discover")));
    }
    let found = Found {
        uid: Uid(uid),
        id: Id::new(1),
    };
    assert_eq!(
        seen,
        vec![
            (BaudRate::B500000, vec![]),
            (BaudRate::B1000000, vec![found]),
            (BaudRate::B2000000, vec![]),
            (BaudRate::B3000000, vec![]),
        ]
    );
}

#[test]
fn find_bus_baud_follows_the_fleet() {
    let mut c = fleet(&[1, 2]);
    assert_eq!(
        c.find_bus_baud().expect("probe at boot"),
        Some(BaudRate::B1000000)
    );
    let roster = c.set_baud(&[Id::new(1), Id::new(2)], BaudRate::B3000000);
    assert!(roster.expect("migrate").iter().all(|&(_, alive)| alive));
    assert_eq!(
        c.find_bus_baud().expect("probe after migration"),
        Some(BaudRate::B3000000)
    );
}

#[test]
fn assign_moves_the_matcher_to_its_new_id() {
    let mut c = fleet(&[1]);
    let uid = [0xA7u8; UID_LEN];
    c.pipe_mut().sim_mut().seed_servo_uid(0, uid);
    c.assign(&Uid(uid), Id::new(9)).expect("assign");
    c.ping(Id::new(9)).expect("ping at the new id");
    match c.ping(Id::new(1)) {
        Err(Error::Timeout { .. }) => {}
        other => panic!("old id must be vacant, got {other:?}"),
    }
}

/// The park mechanism itself is pinned in osc-integration's `cross_baud`
/// suite - the adapter-mode rig cannot hold a parked resolver across
/// commands (every exchange drains the sim queue = unbounded quiet), so
/// this level pins the paced choreography only.
#[test]
fn set_baud_migrates_servo_first_and_reunites() {
    let mut c = fleet(&[1, 2]);
    let ids = [Id::new(1), Id::new(2)];
    let roster = c.set_baud(&ids, BaudRate::B3000000).expect("set_baud");
    assert_eq!(roster, vec![(Id::new(1), true), (Id::new(2), true)]);
    let chain = c.gread(&ids, GOAL_VELOCITY, 4).expect("gread at 3M");
    assert_eq!(chain.timeout_slot, None);
    assert_eq!(chain.statuses.len(), 2);
}

#[test]
fn cal_verify_traces_every_train() {
    let mut c = fleet(&[5]);
    let traces = c.cal_verify(&[Id::new(5)], 3, 400, 4).expect("cal_verify");
    assert_eq!(traces.len(), 1);
    assert_eq!(traces[0].id, Id::new(5));
    assert_eq!(traces[0].trims.len(), 3);
    // Sim clocks don't drift, so the applied total never moves - the
    // convergence verdict is what silicon exercises.
    assert!(traces[0].converged());
}

#[test]
fn identity_decodes_the_config_front() {
    let mut c = fleet(&[5]);
    let fw = c.pipe_mut().sim_mut().servo_table_mut(0, |t| {
        t.identity.common.hardware_revision = 3;
        t.identity.common.capability_flags = CapabilityFlags::from_bits_retain(0x8000_0001);
        t.identity.common.firmware_version
    });
    let got = c.identity(Id::new(5)).expect("identity");
    // The model is the sim's registry identity, fw osc_servo_core's
    // FIRMWARE_VERSION.
    assert_eq!(
        (got.model, got.fw, got.hw, got.capabilities),
        (MODEL_OSC_SERVO, fw, 3, 0x8000_0001)
    );
}

#[test]
fn health_reads_the_telemetry_front_and_tracks_dirty() {
    let mut c = fleet(&[5]);
    c.pipe_mut().sim_mut().servo_table_mut(0, |t| {
        t.telemetry.common.fault_flags = FaultFlags::STALL;
        t.telemetry.common.trim_steps = -3;
        t.telemetry.common.crc_fail_count = 7;
        t.telemetry.common.framing_drop_count = 9;
    });
    // fault_flags nonzero sets ALERT on the reply; the digest must not
    // mistake that for an error.
    let got = c.health(Id::new(5)).expect("health");
    assert_eq!(
        (
            got.fault_flags,
            got.unsaved,
            got.trim_steps,
            got.crc_fail_count,
            got.framing_drop_count
        ),
        (0x04, false, -3, 7, 9)
    );
    c.write(
        Id::new(5),
        table::addr::config::common::RESPONSE_DEADLINE_US,
        &60u16.to_le_bytes(),
    )
    .expect("config write");
    assert!(c.health(Id::new(5)).expect("health").unsaved);
}

#[test]
fn clear_counters_zeroes_both_in_one_write() {
    let mut c = fleet(&[5]);
    c.pipe_mut().sim_mut().servo_table_mut(0, |t| {
        t.telemetry.common.crc_fail_count = 41;
        t.telemetry.common.framing_drop_count = 8;
    });
    c.clear_counters(Id::new(5)).expect("clear");
    let h = c.health(Id::new(5)).expect("health");
    assert_eq!((h.crc_fail_count, h.framing_drop_count), (0, 0));
}

fn sim_now_us(c: &mut Client<FakePipe>) -> u64 {
    c.pipe_mut().sim_mut().now_us()
}

#[test]
fn deadline_sync_writes_a_differing_servo_once() {
    let mut c = fleet(&[5]);
    c.pipe_mut()
        .sim_mut()
        .servo_table_mut(0, |t| t.config.common.response_deadline_us = 400);
    // the session knows the servo's layout already
    c.ping(Id::new(5)).expect("ping");
    let before = c.pipe_mut().sim_mut().dispatched(0);
    let rewritten = c
        .sync_response_deadline(&[Id::new(5)], DEFAULT_RESPONSE_DEADLINE_US)
        .expect("sync");
    assert_eq!(rewritten, vec![(Id::new(5), 400)]);
    assert_eq!(
        c.pipe_mut().sim_mut().dispatched(0) - before,
        2,
        "one READ, one WRITE"
    );
    assert_eq!(
        read_u16(
            &mut c,
            Id::new(5),
            table::addr::config::common::RESPONSE_DEADLINE_US
        ),
        DEFAULT_RESPONSE_DEADLINE_US
    );
    assert!(c.health(Id::new(5)).expect("health").unsaved);
}

#[test]
fn deadline_sync_leaves_a_matching_servo_clean() {
    let mut c = fleet(&[5]);
    // the session knows the servo's layout already
    c.ping(Id::new(5)).expect("ping");
    let before = c.pipe_mut().sim_mut().dispatched(0);
    let rewritten = c
        .sync_response_deadline(&[Id::new(5)], DEFAULT_RESPONSE_DEADLINE_US)
        .expect("sync");
    assert!(rewritten.is_empty());
    assert_eq!(
        c.pipe_mut().sim_mut().dispatched(0) - before,
        1,
        "the READ only"
    );
    assert!(!c.health(Id::new(5)).expect("health").unsaved);
}

#[test]
fn deadline_sync_sets_the_engine_mirror_with_no_servo_listed() {
    const STRETCHED_US: u16 = 5_000;
    let mut c = fleet(&[5]);
    let timeout_us = |c: &mut Client<FakePipe>| {
        let t0 = sim_now_us(c);
        assert!(matches!(c.ping(Id::new(9)), Err(Error::Timeout { .. })));
        sim_now_us(c) - t0
    };
    assert!(timeout_us(&mut c) < STRETCHED_US as u64);
    assert!(
        c.sync_response_deadline(&[], STRETCHED_US)
            .expect("sync")
            .is_empty()
    );
    assert!(timeout_us(&mut c) >= STRETCHED_US as u64);
}

/// Against a servo of another table layout (a 0.1 servo for this 0.2
/// host), every protocol block call returns the update error after one
/// PING, and a fleet baud move refuses the lot: the wire carries PINGs and
/// identity reads only, and every servo still answers at the old rate.
#[test]
fn a_servo_of_another_minor_gets_no_block_read() {
    use osc_servo_abi::version::pack_version;
    let (new, old) = (Id::new(6), Id::new(5));
    let mut c = fleet(&[5, 6]);
    let fw = pack_version(0, 1, 2);
    c.pipe_mut()
        .sim_mut()
        .servo_table_mut(0, |t| t.identity.common.firmware_version = fw);
    let d = Descriptor::parse(DESCRIPTOR).expect("descriptor");
    c.pipe_mut().take_frames();
    let other = |r: Result<(), Error>| matches!(r, Err(Error::Layout { fw: f }) if f == fw);
    assert!(other(c.health(old).map(drop)), "health");
    assert!(other(c.clear_counters(old)), "clear_counters");
    assert!(other(c.store_state(old, &d).map(drop)), "store_state");
    assert!(
        other(
            c.sync_response_deadline(&[old], DEFAULT_RESPONSE_DEADLINE_US)
                .map(drop)
        ),
        "sync_response_deadline"
    );
    assert!(
        other(c.set_baud(&[new, old], BaudRate::B3000000).map(drop)),
        "set_baud"
    );
    assert!(
        other(c.cal_verify(&[old], 2, 100, 4).map(drop)),
        "cal_verify"
    );
    assert_eq!(c.identity(old).expect("identity").fw, fw);
    let frames = c.pipe_mut().take_frames();
    let sent: Vec<(u8, Option<Opcode>, u16, u16)> = frames
        .iter()
        .filter(|f| matches!(f.from, Source::Host))
        .map(|f| {
            let b = &f.bytes;
            let u16_at = |i: usize| {
                b.get(i..i + 2)
                    .map_or(0, |w| u16::from_le_bytes([w[0], w[1]]))
            };
            (b[1], Inst::from_byte(b[3]).opcode(), u16_at(4), u16_at(6))
        })
        .collect();
    let pings = |id: Id| {
        sent.iter()
            .filter(|s| s.0 == id.as_byte() && s.1 == Some(Opcode::Ping))
            .count()
    };
    assert_eq!((pings(old), pings(new)), (1, 1), "one PING an id: {sent:?}");
    for (id, op, addr, count) in &sent {
        match op {
            Some(Opcode::Ping) => {}
            Some(Opcode::Read) => assert!(
                addr + count <= table::IDENTITY_BASE_ADDR + table::IDENTITY_REGION_SIZE,
                "id {id} read {addr:#05x}+{count}"
            ),
            other => panic!("id {id} was sent {other:?}"),
        }
    }
    // nothing moved: both still answer at 1M
    assert!(c.ping(new).is_ok());
    assert!(c.ping(old).is_ok());
    assert!(c.health(new).is_ok(), "a servo of this layout is served");
}

/// (t_winding_cc, therm_flags, i_lim_counts, current_limit_counts) over the wire.
fn therm(c: &mut Client<FakePipe>, id: Id) -> (i16, u8, u16, u16) {
    (
        read_u16(c, id, T_WINDING_CC) as i16,
        c.read(id, THERM_FLAGS, 1).expect("read flags")[0],
        read_u16(c, id, I_LIM_COUNTS),
        read_u16(c, id, CURRENT_LIMIT_COUNTS),
    )
}

/// No CALIB thermal block - a factory-fresh servo, or a calibrated one with
/// the estimate off - reads the firmware's sentinel and the UNSET flag,
/// and the ceiling is the configured limit.
#[test]
fn fake_winding_without_a_thermal_block_reads_unset() {
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[1, 2]);
    pipe.seed_board(0);
    pipe.seed_calibrated_with(1, Therm::Off);
    let mut c = Client::connect(pipe).expect("connect");
    for id in [Id::new(1), Id::new(2)] {
        let (t, flags, i_lim, limit) = therm(&mut c, id);
        assert_eq!(t, UNSET_CC);
        assert_eq!(flags, ThermFlags::UNSET.bits());
        assert_eq!(i_lim, limit);
    }
}

/// With the rise stamped, a held current heats the winding over the 28 C
/// NTC toward rise x i^2 on the heat's time constant (one of it here);
/// i_lim stays the configured limit.
#[test]
fn fake_winding_rises_on_the_heat_time_constant_toward_rise_x_i_squared() {
    const HOLD_COUNTS: i16 = 280;
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[1]);
    pipe.seed_calibrated(0);
    pipe.set_track(
        0,
        vec![TelSample {
            tick: TelemetryTick {
                i_tick_counts: HOLD_COUNTS,
                ..Default::default()
            },
            ..Default::default()
        }],
    );
    let mut c = Client::connect(pipe).expect("connect");
    let id = Id::new(1);
    let t_ntc = read_u16(&mut c, id, T_NTC_CC) as i16;
    assert!((2795..=2810).contains(&t_ntc), "t_ntc_cc {t_ntc}");
    let (t0, flags, i_lim, limit) = therm(&mut c, id);
    assert_eq!(flags, 0);
    assert!((t0 - t_ntc).abs() <= 1, "boots at the NTC: {t0}");
    assert_eq!(i_lim, limit);

    let tau_s = heat_tau_s(read_u16(&mut c, id, THERMAL_TAU_S));
    c.pause(Duration::from_secs_f64(tau_s));
    let steady = seed::TH_RISE_Q016 as f64 / 65536.0 * (HOLD_COUNTS as f64).powi(2);
    let want = t_ntc as f64 - steady * (-1f64).exp_m1();
    let (t1, _, i_lim, _) = therm(&mut c, id);
    assert!((t1 as f64 - want).abs() < 10.0, "t {t1} want {want:.0}");
    assert_eq!(i_lim, limit);
}

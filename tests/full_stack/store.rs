use osc_client::blocking::Client;
use osc_client::calib::GearClass;
use osc_client::descriptor::{Descriptor, Value, encode};
use osc_client::fake::{FakePipe, seed};
use osc_client::pos_lut::{self, INTERVALS, LutError, PosLut};
use osc_client::store_state::{self, CALIB_DEFAULTS, CONFIG_DEFAULTS, UNSAVED, fault};
use osc_client::{BaudRate, Error, Id};
use osc_integration::sim::Source;
use osc_servo_abi::table::calib::addr::current_sense::SHUNT_R_MOHM;
use osc_servo_abi::table::calib::addr::kinematics::{ANGLE_MAX_CDEG, GEAR_RATIO_CENTI};
use osc_servo_abi::table::calib::addr::pot::RAW_MAX;
use osc_servo_abi::table::config::addr::loop_position::{SPEED_CEILING_CPS, VELOCITY_LIMIT_CPS};
use osc_servo_abi::table::config::addr::pos_soft::POS_MAX_SOFT_COUNTS;
use osc_servo_abi::table::telemetry::{FaultCode, FaultFlags};

use crate::support::{DESCRIPTOR, fleet, read_u16};

/// The move speed the factory state comes back with: 0, the ceiling.
const FACTORY_VELOCITY_LIMIT_CPS: u16 = 0;
// One write lands the ceiling and the move speed behind it.
const _: () = assert!(VELOCITY_LIMIT_CPS == SPEED_CEILING_CPS + 2);
/// The soft limit a wiped store boots: 0, with the other at 0 off, so the
/// physical stops are the travel.
const DEFAULT_POS_MAX_SOFT_COUNTS: i32 = 0;

fn read_i32(c: &mut Client<FakePipe>, id: Id, addr: u16) -> i32 {
    let b = c.read(id, addr, 4).expect("read i32");
    i32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

/// protocol sec 8.4/8.5 end to end: every simulated servo carries its own
/// store, so SAVE is durable across the reboot that follows and FACTORY
/// really wipes - the GUI rescans straight after, so the wiped servo has to
/// answer on its board id.
#[test]
fn save_survives_reboot_and_factory_restores_defaults() {
    let mut c = fleet(&[1]);
    let id = Id::new(1);
    let val = 777u16.to_le_bytes();
    // the move speed's rule reads the ceiling: one write lands both, the
    // ceiling first
    let mut both = 1000u16.to_le_bytes().to_vec();
    both.extend_from_slice(&val);
    c.write(id, SPEED_CEILING_CPS, &both).expect("write");
    c.save(id).expect("save");
    c.reboot(id).expect("reboot");
    assert_eq!(
        c.read(id, VELOCITY_LIMIT_CPS, 2)
            .expect("read after reboot"),
        val,
        "the saved image is what booted"
    );

    c.factory(id).expect("factory");
    assert_eq!(
        c.read(id, VELOCITY_LIMIT_CPS, 2)
            .expect("read after factory"),
        FACTORY_VELOCITY_LIMIT_CPS.to_le_bytes(),
        "a wiped store boots board defaults"
    );
    let found = c.discover().expect("discover after factory");
    assert_eq!(found.len(), 1);
    assert_eq!(found[0].id, id);
}

/// The seeded fleet ships the way a servo leaves the calibration bench: the
/// dump is SAVEd, not just written into the live table. So it boots back
/// after a reboot and FACTORY wipes it exactly as hardware does - CALIB to
/// zero, the travel limits to the board's full span - while the board's own
/// facts (install re-stamps the sense chain, ESIG carries the UID) stand.
#[test]
fn factory_wipes_the_seeded_calibration_like_hardware() {
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[1]);
    pipe.seed_calibrated(0);
    let uid = pipe.sim_mut().servo_uid(0);
    let mut c = Client::connect(pipe).expect("connect");
    let id = Id::new(1);

    assert_eq!(read_u16(&mut c, id, RAW_MAX), seed::RAW_MAX);
    assert_eq!(
        read_u16(&mut c, id, ANGLE_MAX_CDEG),
        seed::ANGLE_MAX_CDEG as u16
    );
    assert_eq!(
        read_u16(&mut c, id, GEAR_RATIO_CENTI),
        seed::GEAR_RATIO_CENTI
    );
    let d = descriptor();
    assert_eq!(
        c.gear_class(id, &d).expect("gear class"),
        GearClass::Plastic
    );
    assert_eq!(
        read_i32(&mut c, id, POS_MAX_SOFT_COUNTS),
        seed::POS_MAX_SOFT_COUNTS
    );

    c.reboot(id).expect("reboot");
    assert_eq!(
        read_u16(&mut c, id, RAW_MAX),
        seed::RAW_MAX,
        "a SAVEd calibration is what boots"
    );

    c.factory(id).expect("factory");
    assert_eq!(read_u16(&mut c, id, RAW_MAX), 0, "CALIB is wiped");
    assert_eq!(read_u16(&mut c, id, ANGLE_MAX_CDEG), 0);
    assert_eq!(read_u16(&mut c, id, GEAR_RATIO_CENTI), 0);
    assert_eq!(
        c.gear_class(id, &d).expect("gear class"),
        GearClass::Unknown
    );
    assert_eq!(
        read_i32(&mut c, id, POS_MAX_SOFT_COUNTS),
        DEFAULT_POS_MAX_SOFT_COUNTS,
        "the soft limits fall back to off"
    );
    assert_eq!(
        read_u16(&mut c, id, SHUNT_R_MOHM),
        seed::SENSE.shunt_r_mohm,
        "the sense chain is board data, not table state"
    );
    assert_eq!(
        c.pipe_mut().sim_mut().servo_uid(0),
        uid,
        "the UID is silicon"
    );
}

// --- stored state, refused modes and the unsaved bit ---

/// A never-saved servo: both images on their defaults.
const FRESH: u8 = CONFIG_DEFAULTS | CALIB_DEFAULTS;
/// Current, Velocity and Position: what a servo with Ke, the cap and the
/// ceiling unset refuses.
const CLOSED: u8 = 0b1110;

fn descriptor() -> Descriptor {
    Descriptor::parse(DESCRIPTOR).expect("descriptor parses")
}

fn write_field(c: &mut Client<FakePipe>, id: Id, d: &Descriptor, name: &str, v: Value) {
    let f = d
        .field(name)
        .unwrap_or_else(|| panic!("{name} in descriptor"));
    let bytes = encode(f, &v).unwrap_or_else(|e| panic!("{name}: {e}"));
    c.write(id, f.addr, &bytes)
        .unwrap_or_else(|e| panic!("{name}: {e}"));
}

fn unsaved(c: &mut Client<FakePipe>, id: Id) -> bool {
    c.health(id).expect("health").unsaved
}

/// The checked-in descriptor carries no stamp: no recipe block, no
/// `plant_stamp` register.
#[test]
fn the_descriptor_carries_no_plant_stamp() {
    let v: serde_json::Value = serde_json::from_str(DESCRIPTOR).expect("json");
    assert!(v.get("stamp").is_none());
    assert!(descriptor().field("plant_stamp").is_none());
}

#[test]
fn seeded_servo_boots_identified_and_saved() {
    let d = descriptor();
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[1]);
    pipe.seed_calibrated(0);
    let mut c = Client::connect(pipe).expect("connect");
    let id = Id::new(1);

    let s = c.store_state(id, &d).expect("store state");
    assert_eq!((s.status, s.refused, s.fault_code), (0, 0, fault::NONE));
    assert!(s.messages().is_empty());
    assert_eq!(
        (s.settings(), s.refused_said()),
        ("loaded".into(), "none".into())
    );
    assert!(!unsaved(&mut c, id));

    c.reboot(id).expect("reboot");
    assert_eq!(c.store_state(id, &d).expect("store state").status, 0);

    c.factory(id).expect("factory");
    let s = c.store_state(id, &d).expect("store state");
    assert_eq!(s.status, FRESH, "a wiped store boots factory-fresh");
    assert_eq!(s.settings(), "defaults: CONFIG, CALIB");
    assert_eq!(s.refused, CLOSED);
    assert_eq!(s.refused_modes, ["Current", "Velocity", "Position"]);
}

/// A descriptor edited after `parse` (its fields are public) answers an
/// error, never a panic: a field below the span read, a field past the
/// address space.
#[test]
fn store_state_answers_an_error_for_a_hand_built_descriptor() {
    let mut c = fleet(&[1]);
    let mut below = descriptor();
    for f in &mut below.fields {
        if f.name == "refused_modes" {
            f.addr = 0;
        }
    }
    let r = c.store_state(Id::new(1), &below);
    assert!(matches!(r, Err(Error::Descriptor(_))), "{r:?}");
    let mut past = descriptor();
    for f in &mut past.fields {
        if f.name == "fault_code" {
            f.addr = u16::MAX;
        }
    }
    let r = c.store_state(Id::new(1), &past);
    assert!(matches!(r, Err(Error::Descriptor(_))), "{r:?}");
    assert!(c.store_state(Id::new(1), &descriptor()).is_ok());
}

/// Board data alone leaves the servo factory-fresh: the GUI's virgin
/// variant.
#[test]
fn board_seed_alone_is_factory_fresh() {
    let d = descriptor();
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[1]);
    pipe.seed_board(0);
    let mut c = Client::connect(pipe).expect("connect");
    let s = c.store_state(Id::new(1), &d).expect("store state");
    assert_eq!((s.status, s.refused), (FRESH, CLOSED));
    assert_eq!(s.messages(), [store_state::REFUSED, store_state::DEFAULTS]);
    assert_eq!(
        read_u16(&mut c, Id::new(1), SHUNT_R_MOHM),
        seed::SENSE.shunt_r_mohm
    );
}

/// The commit sequence on a factory-fresh servo, as `osc-ident save` runs
/// it: the refused modes clear as the set lands, volatile; the set reads
/// unsaved and the store bits stand until SAVE, which clears all three; an
/// edit afterwards reads unsaved again and sets no store bit.
#[test]
fn virgin_servo_commit_sequence_reads_unsaved_until_save() {
    let d = descriptor();
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[1]);
    pipe.seed_board(0);
    let mut c = Client::connect(pipe).expect("connect");
    let id = Id::new(1);

    let s = c.store_state(id, &d).expect("store state");
    assert_eq!((s.status, s.refused), (FRESH, CLOSED));
    assert!(!unsaved(&mut c, id), "a boot reads saved");

    // cal: stops, travel, polarity, angles, gear
    for (name, v) in [
        ("pos_min_phys_counts", Value::Int(5)),
        ("pos_max_phys_counts", Value::Int(4095)),
        ("raw_min", Value::Uint(5)),
        ("raw_max", Value::Uint(4095)),
        ("drive_polarity", Value::Bool(true)),
        ("angle_min_cdeg", Value::Int(0)),
        ("angle_max_cdeg", Value::Int(20200)),
        ("gear_ratio_centi", Value::Uint(25464)),
    ] {
        write_field(&mut c, id, &d, name, v);
    }
    // the soft limits in one write: the virgin servo's 0 / 0 (off) refuses
    // either side alone
    let soft = d.field("pos_min_soft_counts").expect("soft");
    c.write(
        id,
        soft.addr,
        &[228i32.to_le_bytes(), 3872i32.to_le_bytes()].concat(),
    )
    .expect("soft limits");
    // ident write: the identified set
    for (name, v) in [
        ("r_q12", seed::R_Q12),
        ("recip_ke_q610", seed::RECIP_KE_Q610),
        ("b_i_q313", seed::B_I_Q313),
        ("fric_fc_counts", seed::FRIC_FC_COUNTS),
        ("fric_fv_q016", seed::FRIC_FV_Q016),
        ("ke_vpc_q412", seed::KE_VPC_Q412),
        ("v_kp_q88", 543),
        ("p_kp_q88", 40212),
    ] {
        write_field(&mut c, id, &d, name, Value::Uint(v as u64));
    }
    let s = c.store_state(id, &d).expect("store state");
    assert_eq!(s.status, UNSAVED | FRESH, "writes set no store bit");
    assert_eq!(
        s.refused_modes,
        ["Current", "Velocity", "Position"],
        "no limits yet"
    );
    for (name, v) in [("current_limit_counts", 568), ("speed_ceiling_cps", 4000)] {
        write_field(&mut c, id, &d, name, Value::Uint(v));
    }
    let s = c.store_state(id, &d).expect("store state");
    assert_eq!(s.refused, 0, "a usable set, volatile and unsaved");
    assert_eq!(
        s.messages(),
        [store_state::DEFAULTS, store_state::NOT_SAVED]
    );

    c.save(id).expect("save");
    let s = c.store_state(id, &d).expect("store state");
    assert_eq!(s.status, 0, "SAVE clears the store bits and unsaved");
    assert!(!unsaved(&mut c, id));
    c.reboot(id).expect("reboot");
    assert_eq!(c.store_state(id, &d).expect("store state").status, 0);

    // a gain edit: unsaved, no store bit
    write_field(&mut c, id, &d, "v_kp_q88", Value::Uint(600));
    assert_eq!(c.store_state(id, &d).expect("store state").status, UNSAVED);

    // the belt's refusal of an enable, as the fault ISR publishes it (the
    // fake adapter runs no kernel): the operator line is the refusal's
    c.pipe_mut().sim_mut().servo_table_mut(0, |t| {
        t.telemetry.common.fault_flags = FaultFlags::CONFIG;
        t.telemetry.state.fault_code = FaultCode::Config;
    });
    let s = c.store_state(id, &d).expect("store state");
    assert_eq!(fault::name(s.fault_code), Some("config"));
    assert_eq!(s.messages()[0], store_state::REFUSED);
    assert_eq!(
        c.health(id).expect("health").fault_flags,
        FaultFlags::CONFIG.bits()
    );
}

// --- position table ---

/// The mg90-a table. It is fitted from a bench capture and built against
/// stops 209/3849.
const MG90_A_IMAGE: &str = include_str!("../../testdata/lut/pos-lut-mg90-a-grid.json");

fn mg90_a() -> [i16; INTERVALS] {
    let img: serde_json::Value = serde_json::from_str(MG90_A_IMAGE).expect("image parses");
    let points: Vec<i16> = img["points"]
        .as_array()
        .expect("points")
        .iter()
        .map(|v| v.as_i64().expect("point") as i16)
        .collect();
    points.try_into().expect("256 points")
}

/// A saved servo with the mg90-a stops in place of the seeded SG90's.
fn mg90_servo() -> (Descriptor, Client<FakePipe>, Id) {
    let d = descriptor();
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[1]);
    pipe.seed_calibrated(0);
    let mut c = Client::connect(pipe).expect("connect");
    let id = Id::new(1);
    write_field(&mut c, id, &d, "raw_min", Value::Uint(209));
    write_field(&mut c, id, &d, "raw_max", Value::Uint(3849));
    c.save(id).expect("save");
    assert_eq!(c.store_state(id, &d).expect("store state").status, 0);
    (d, c, id)
}

fn servo_lut(c: &mut Client<FakePipe>) -> (u8, [i16; INTERVALS]) {
    let state = c
        .pipe_mut()
        .sim_mut()
        .servo_table(0, |t| t.control.pos_lut.pos_lut_state);
    let points = c.pipe_mut().sim_mut().servo_pos_lut(0, |k| {
        let mut out = [0i16; INTERVALS];
        out.copy_from_slice(&k[..INTERVALS]);
        out
    });
    (state, points)
}

/// The per-servo switch: the table goes LIVE and reads back point for point,
/// and the servo reads unsaved until SAVE persists it.
#[test]
fn lut_write_goes_live_and_reads_unsaved() {
    let (d, mut c, id) = mg90_servo();
    let points = mg90_a();
    assert_eq!(
        c.pos_lut(id, &d).expect("read"),
        PosLut {
            state: pos_lut::state::IDENTITY,
            points: [0; INTERVALS],
        }
    );

    c.write_pos_lut(id, &d, &points).expect("write");
    let lut = c.pos_lut(id, &d).expect("read");
    assert_eq!(lut.state, pos_lut::state::LIVE);
    assert_eq!(lut.points, points);
    assert_eq!(servo_lut(&mut c), (pos_lut::state::LIVE, points));
    assert_eq!(
        c.pos_lut_state(id, &d).expect("state"),
        pos_lut::state::LIVE
    );
    assert!(unsaved(&mut c, id), "the table is not saved yet");
    assert_eq!(c.store_state(id, &d).expect("store state").status, UNSAVED);
    c.save(id).expect("save");
    assert!(!unsaved(&mut c, id));

    // an all-zero table lands IDENTITY
    c.clear_pos_lut(id, &d).expect("clear");
    let lut = c.pos_lut(id, &d).expect("read");
    assert_eq!(
        (lut.state, lut.points),
        (pos_lut::state::IDENTITY, [0; INTERVALS])
    );
    assert!(unsaved(&mut c, id));
}

#[test]
fn lut_write_reports_the_servos_rejects_and_refuses_under_torque() {
    let (d, mut c, id) = mg90_servo();
    let good = mg90_a();

    // a nonzero point inside the low inset of stop 209
    let mut ends = good;
    ends[14] = 1;
    assert_eq!(
        c.write_pos_lut(id, &d, &ends),
        Err(Error::Lut(LutError::RejectEnds))
    );
    assert_eq!(
        c.pos_lut_state(id, &d).expect("state"),
        pos_lut::state::REJECT_ENDS
    );
    let mut shape = good;
    shape[100] = shape[99] - 16;
    assert_eq!(
        c.write_pos_lut(id, &d, &shape),
        Err(Error::Lut(LutError::RejectShape))
    );
    assert_eq!(
        c.pos_lut_state(id, &d).expect("state"),
        pos_lut::state::REJECT_SHAPE
    );
    // the rejected array is still there, and readable
    assert_eq!(c.pos_lut(id, &d).expect("read").points, shape);

    c.write_pos_lut(id, &d, &good).expect("write");
    assert_eq!(
        c.pos_lut_state(id, &d).expect("state"),
        pos_lut::state::LIVE
    );

    // torque on: refused host-side after the one torque read, the live
    // table stands
    write_field(&mut c, id, &d, "torque_enable", Value::Bool(true));
    c.pipe_mut().take_frames();
    assert_eq!(
        c.write_pos_lut(id, &d, &ends),
        Err(Error::Lut(LutError::TorqueOn))
    );
    let frames = c.pipe_mut().take_frames();
    assert_eq!(
        frames
            .iter()
            .filter(|f| matches!(f.from, Source::Host))
            .count(),
        1,
        "one instruction on the wire"
    );
    assert_eq!(servo_lut(&mut c), (pos_lut::state::LIVE, good));
    assert_eq!(c.clear_pos_lut(id, &d), Err(Error::Lut(LutError::TorqueOn)));
    write_field(&mut c, id, &d, "torque_enable", Value::Bool(false));
    c.clear_pos_lut(id, &d).expect("clear");
    assert_eq!(
        servo_lut(&mut c),
        (pos_lut::state::IDENTITY, [0; INTERVALS])
    );
}

/// Cal moving the stops under a LIVE table: the servo validates a table
/// only at COMMIT and at boot, so the host re-COMMITs the array in RAM and
/// the state says whether it still fits the new stops.
#[test]
fn lut_recommit_judges_the_live_table_against_the_new_stops() {
    let (d, mut c, id) = mg90_servo();
    let points = mg90_a();
    c.write_pos_lut(id, &d, &points).expect("write");

    // the stops move inside the insets: the table still fits
    write_field(&mut c, id, &d, "raw_min", Value::Uint(232));
    assert_eq!(c.recommit_pos_lut(id, &d), Ok(pos_lut::state::LIVE));
    assert_eq!(servo_lut(&mut c), (pos_lut::state::LIVE, points));

    // a stop into the corrected span: a nonzero point lands in the low
    // inset, the kernel runs the identity, and the array stays for a
    // rebuild to overwrite
    write_field(&mut c, id, &d, "raw_min", Value::Uint(600));
    assert_eq!(c.recommit_pos_lut(id, &d), Ok(pos_lut::state::REJECT_ENDS));
    assert_eq!(servo_lut(&mut c).0, pos_lut::state::REJECT_ENDS);
    assert_eq!(c.pos_lut(id, &d).expect("read").points, points);

    // torque on: refused before the wire, the state stands
    write_field(&mut c, id, &d, "torque_enable", Value::Bool(true));
    assert_eq!(
        c.recommit_pos_lut(id, &d),
        Err(Error::Lut(LutError::TorqueOn))
    );
    assert_eq!(servo_lut(&mut c).0, pos_lut::state::REJECT_ENDS);
}

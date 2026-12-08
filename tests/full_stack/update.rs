use std::time::Duration;

use osc_client::adapter_protocol::envelope::HEADER;
use osc_client::adapter_protocol::kind;
use osc_client::blocking::Client;
use osc_client::boot::{BootUid, Chosen, Device, Fate, Image, Phase, Progress, Report, TbStatus};
use osc_client::fake::FakePipe;
use osc_client::mgmt::{Found, Uid};
use osc_client::pipe::{Pipe, PipeError};
use osc_client::{BaudRate, BusMode, Error, Id};

use crate::support::{BOARD, fleet, image};

/// Servo `i`'s tinyboot id: its ESIG, the osc UID's first 12 bytes.
fn chip_uid(c: &mut Client<FakePipe>, i: usize) -> BootUid {
    BootUid(c.pipe_mut().sim_mut().servo_uid(i)[..12].to_vec())
}

fn dev(uid: &BootUid, id: Option<u8>, fate: Fate) -> Device {
    Device::new(uid.clone(), id.map(Id::new), fate)
}

fn fws(c: &mut Client<FakePipe>, ids: &[u8]) -> Vec<u16> {
    ids.iter()
        .map(|&id| c.ping(Id::new(id)).expect("ping").fw)
        .collect()
}

/// The host sent no tinyboot byte after the first bootloader handed off to
/// its app: no app heard one.
fn assert_no_tinyboot_after_handoff(c: &mut Client<FakePipe>) {
    let (handoff, tinyboot) = c.pipe_mut().sim_mut().tinyboot_handoff();
    let (handoff, tinyboot) = (handoff.expect("a hand-off"), tinyboot.expect("tinyboot"));
    assert!(
        tinyboot <= handoff,
        "tinyboot until {tinyboot}, hand-off at {handoff}"
    );
}

fn update(c: &mut Client<FakePipe>, img: &Image, chosen: Chosen) -> Report {
    c.boot_update(img, &chosen, BaudRate::B500000, |_| {})
        .expect("update")
}

#[test]
fn update_installs_the_chosen_and_returns_the_fleet() {
    let mut c = fleet(&[1, 2, 3]);
    let old = fws(&mut c, &[3])[0];
    let v = tinyboot_protocol::pack_version(1, 2, 3);
    let (a, b) = (chip_uid(&mut c, 0), chip_uid(&mut c, 1));
    let (mut phases, mut done) = (Vec::new(), Vec::new());
    let report = c
        .boot_update(
            &image(1002, BOARD, v),
            &Chosen::Ids(vec![Id::new(1), Id::new(2)]),
            BaudRate::B500000,
            |p| match p {
                Progress::Phase(p) => phases.push(p),
                Progress::Bytes {
                    uid,
                    written,
                    total,
                } if written == total => done.push((uid.clone(), total)),
                _ => {}
            },
        )
        .expect("update");
    assert_eq!(
        report.devices,
        [
            dev(&a, Some(1), Fate::Confirmed),
            dev(&b, Some(2), Fate::Confirmed),
        ]
    );
    use Phase::*;
    assert_eq!(phases, [Enter, Walk, Install, Reset, Confirm]);
    assert_eq!(done, [(a, 1002), (b, 1002)]);
    assert_no_tinyboot_after_handoff(&mut c);
    assert_eq!(c.info().bps, 1_000_000);
    assert_eq!(fws(&mut c, &[1, 2, 3]), [v, v, old]);
}

/// A bootloader off the roster belongs to the step commands: the session
/// reports it and leaves it waiting.
#[test]
fn update_leaves_a_bootloader_off_the_roster_waiting() {
    let mut c = fleet(&[1, 2, 3]);
    c.pipe_mut().sim_mut().start_in_bootloader(2);
    let v = tinyboot_protocol::pack_version(1, 2, 3);
    let uids: Vec<BootUid> = (0..3).map(|i| chip_uid(&mut c, i)).collect();
    let report = update(&mut c, &image(1002, BOARD, v), Chosen::All);
    assert_eq!(
        report.devices,
        [
            dev(&uids[2], None, Fate::Waiting),
            dev(&uids[0], Some(1), Fate::Confirmed),
            dev(&uids[1], Some(2), Fate::Confirmed),
        ]
    );
    assert!(c.pipe_mut().sim_mut().in_bootloader(2));
    assert_eq!(fws(&mut c, &[1, 2]), [v, v]);
}

#[test]
fn update_installs_only_the_chosen_ids() {
    let mut c = fleet(&[1, 2, 3]);
    let old = fws(&mut c, &[2])[0];
    let v = tinyboot_protocol::pack_version(1, 2, 3);
    let uids: Vec<BootUid> = (0..3).map(|i| chip_uid(&mut c, i)).collect();
    let report = update(
        &mut c,
        &image(1002, BOARD, v),
        Chosen::Ids(vec![Id::new(1), Id::new(3)]),
    );
    assert_eq!(
        report.devices,
        [
            dev(&uids[0], Some(1), Fate::Confirmed),
            dev(&uids[2], Some(3), Fate::Confirmed),
        ]
    );
    assert_no_tinyboot_after_handoff(&mut c);
    assert_eq!(fws(&mut c, &[1, 2, 3]), [v, old, v]);
}

/// `apps` finds each app at its own rate and puts the bus rate back; a
/// servo off the bus rate is out of `enter`'s reach, and `apps` still
/// shows it.
#[test]
fn apps_finds_each_app_at_its_own_rate() {
    let mut c = fleet(&[1, 2]);
    let roster = c.set_baud(&[Id::new(2)], BaudRate::B3000000);
    assert!(roster.expect("migrate").iter().all(|&(_, alive)| alive));
    c.bus_baud(BaudRate::B1000000).expect("bus baud");
    let found = |c: &mut Client<FakePipe>, i: usize| Found {
        uid: Uid(c.pipe_mut().sim_mut().servo_uid(i)),
        id: Id::new(i as u8 + 1),
    };
    let odd = (BaudRate::B3000000, found(&mut c, 1));
    let both = vec![(BaudRate::B1000000, found(&mut c, 0)), odd];
    assert_eq!(c.boot_apps().expect("apps"), both);
    assert_eq!(c.info().bps, 1_000_000, "the sweep puts the rate back");

    c.boot_enter(BaudRate::B500000).expect("enter");
    assert!(c.pipe_mut().sim_mut().in_bootloader(0));
    assert_eq!(c.boot_apps().expect("apps"), [odd]);
}

/// The step commands' path for a fresh board: enter, list, install the
/// one with no app by its tinyboot id, reset.
#[test]
fn boot_steps_by_hand_install_a_bootloader_only_board() {
    let mut c = fleet(&[1, 2]);
    let old = fws(&mut c, &[1])[0];
    let (servo, board) = (chip_uid(&mut c, 0), chip_uid(&mut c, 1));
    let board_uid = Uid(c.pipe_mut().sim_mut().servo_uid(1));
    c.pipe_mut().sim_mut().start_in_bootloader(1);

    let roster = c.boot_enter(BaudRate::B500000).expect("enter");
    assert_eq!(
        roster.iter().map(|f| f.id).collect::<Vec<_>>(),
        [Id::new(1)]
    );

    c.set_bus(BusMode::Tinyboot, 500_000).expect("to tinyboot");
    let listed = c.boot_list().expect("list");
    let mut want = [servo.clone(), board.clone()];
    want.sort();
    assert_eq!(
        listed.iter().map(|d| &d.uid).collect::<Vec<_>>(),
        [&want[0], &want[1]]
    );
    let info = |uid: &BootUid| listed.iter().find(|d| d.uid == *uid).expect("listed").info;
    assert_eq!(info(&board).app_version, 0xFFFF, "no app");

    let v = tinyboot_protocol::pack_version(1, 2, 3);
    c.boot_install(&board, &image(1002, BOARD, v), |_, _| {})
        .expect("install");
    c.boot_reset_all().expect("reset");
    c.set_bus(BusMode::Osc, 1_000_000).expect("to osc");
    c.pause(Duration::from_millis(200));

    let found = c.discover().expect("discover");
    let id_of = |uid: &Uid| found.iter().find(|f| &f.uid == uid).expect("back").id;
    assert_eq!(c.ping(id_of(&board_uid)).expect("ping").fw, v);
    assert_eq!(fws(&mut c, &[1]), [old]);
    assert!((0..2).all(|i| !c.pipe_mut().sim_mut().in_bootloader(i)));
}

#[test]
fn update_records_a_failed_install_and_goes_on() {
    let mut c = fleet(&[1, 2, 3]);
    let uids: Vec<BootUid> = (0..3).map(|i| chip_uid(&mut c, i)).collect();
    let sim = c.pipe_mut().sim_mut();
    sim.fail_next_boot(1, tinyboot_protocol::Cmd::Write, TbStatus::WriteError);
    let v = tinyboot_protocol::pack_version(1, 2, 3);
    let report = update(&mut c, &image(1002, BOARD, v), Chosen::All);
    assert_eq!(
        report.devices,
        [
            dev(
                &uids[1],
                Some(2),
                Fate::Failed(Error::Boot(TbStatus::WriteError))
            ),
            dev(&uids[0], Some(1), Fate::Confirmed),
            dev(&uids[2], Some(3), Fate::Confirmed),
        ]
    );
    assert_eq!(fws(&mut c, &[1, 3]), [v, v]);
    let sim = c.pipe_mut().sim_mut();
    sim.power_cycle(1);
    assert!(sim.in_bootloader(1), "waits mid-update");
}

#[test]
fn update_reports_a_chosen_id_nobody_has() {
    let mut c = fleet(&[1, 2]);
    let old = fws(&mut c, &[1, 2]);
    let report = update(
        &mut c,
        &image(1002, BOARD, 7),
        Chosen::Ids(vec![Id::new(7)]),
    );
    assert_eq!(
        report.devices,
        [dev(&BootUid(Vec::new()), Some(7), Fate::NotFound)]
    );
    assert!((0..2).all(|i| !c.pipe_mut().sim_mut().in_bootloader(i)));
    assert_eq!(fws(&mut c, &[1, 2]), old);
}

/// The adapter goes away once the first tinyboot ERASE is out: every send
/// after it fails.
struct Severed {
    pipe: FakePipe,
    erased: bool,
}

fn gone() -> PipeError {
    PipeError::Io("the adapter is gone".into())
}

impl Pipe for Severed {
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        if self.erased {
            return Err(gone());
        }
        // A TB_EXCHANGE body opens with expect(1) and window_us(4), then cmd.
        self.erased = bytes[2] == kind::TB_EXCHANGE
            && bytes[HEADER + 5] == tinyboot_protocol::Cmd::Erase as u8;
        self.pipe.send(bytes).await
    }

    async fn recv(&mut self) -> Result<Vec<u8>, PipeError> {
        self.pipe.recv().await
    }

    async fn pause(&mut self, d: Duration) {
        self.pipe.pause(d).await
    }
}

#[test]
fn an_update_that_loses_the_adapter_after_an_erase_returns_the_report_so_far() {
    let pipe = Severed {
        pipe: FakePipe::new(BaudRate::B1000000, &[1, 2, 3]),
        erased: false,
    };
    let mut c = Client::connect(pipe).expect("connect");
    let sim = c.pipe_mut().pipe.sim_mut();
    sim.start_in_bootloader(2);
    let uids: Vec<BootUid> = (0..3)
        .map(|i| BootUid(sim.servo_uid(i)[..12].to_vec()))
        .collect();
    let v = tinyboot_protocol::pack_version(1, 2, 3);
    let e = c
        .boot_update(
            &image(1002, BOARD, v),
            &Chosen::Ids(vec![Id::new(1), Id::new(7)]),
            BaudRate::B500000,
            |_| {},
        )
        .expect_err("the adapter is gone");
    let lost = Error::Pipe(gone());
    assert_eq!(e.error, lost);
    assert_eq!(
        e.report.devices,
        [
            dev(&BootUid(Vec::new()), Some(7), Fate::NotFound),
            dev(&uids[2], None, Fate::Waiting),
            dev(&uids[0], Some(1), Fate::Failed(lost)),
        ]
    );
    let sim = c.pipe_mut().pipe.sim_mut();
    assert!(
        (0..3).all(|i| sim.in_bootloader(i)),
        "no reset went out: every bootloader still waits"
    );
}

use std::time::Duration;

use osc_client::blocking::Client;
use osc_client::boot::{
    BootInfo, BootUid, InstallError, ResetFlags, Selected, TbStatus, WriteFlags,
};
use osc_client::fake::FakePipe;
use osc_client::pipe::{Pipe, PipeError};
use osc_client::{BaudRate, BusMode, Error, Id};
use osc_protocol::wire::UID_LEN;

use crate::support::{BOARD, boot_image, fleet, image};

#[test]
fn boot_info_with_no_device_times_out() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 500_000).expect("to tinyboot");
    assert_eq!(c.boot_info().unwrap_err(), Error::Timeout { slot: 0 });
}

#[test]
fn boot_select_with_no_device_finds_none() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 500_000).expect("to tinyboot");
    assert_eq!(
        c.boot_select(0, &[], 0).expect("select"),
        Selected {
            ids: vec![],
            garble: 0,
        }
    );
}

/// The fake adapter, counting the records the client sends.
struct Counted {
    pipe: FakePipe,
    sends: usize,
}

impl Pipe for Counted {
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        self.sends += 1;
        self.pipe.send(bytes).await
    }

    async fn recv(&mut self) -> Result<Vec<u8>, PipeError> {
        self.pipe.recv().await
    }

    async fn pause(&mut self, d: Duration) {
        self.pipe.pause(d).await
    }
}

/// Servos `uids` wait in their bootloaders, the bus in tinyboot at 0.5 M.
fn boot_fleet(uids: &[[u8; UID_LEN]]) -> Client<Counted> {
    let ids: Vec<u8> = (1..=uids.len() as u8).collect();
    let pipe = FakePipe::new(BaudRate::B1000000, &ids);
    let mut c = Client::connect(Counted { pipe, sends: 0 }).expect("connect");
    let sim = c.pipe_mut().pipe.sim_mut();
    for (i, &uid) in uids.iter().enumerate() {
        sim.seed_servo_uid(i, uid);
        sim.start_in_bootloader(i);
    }
    c.set_bus(BusMode::Tinyboot, 500_000).expect("to tinyboot");
    c
}

#[test]
fn firmware_update_round_trip() {
    let id = Id::new(1);
    let mut c = fleet(&[1]);
    c.reboot_bootloader(id, BaudRate::B500000)
        .expect("to bootloader");
    c.set_bus(BusMode::Tinyboot, 500_000).expect("to tinyboot");
    let esig = c.pipe_mut().sim_mut().servo_uid(0)[..12].to_vec();
    assert_eq!(
        c.boot_select(0, &esig, 96).expect("select"),
        Selected {
            ids: vec![BootUid(esig)],
            garble: 0,
        }
    );
    let mut info = BootInfo::default();
    info.capacity = 58_112;
    info.erase_size = 256;
    info.boot_version = tinyboot_protocol::pack_version(0, 1, 0);
    info.app_version = 0xFFFF;
    info.boot_baud = tinyboot_protocol::BaudRate::B500000 as u8;
    info.compat = tinyboot_protocol::compat_key("osc-dev-v006");
    info.max_payload = 240;
    assert_eq!(c.boot_info().expect("info"), info);

    let v = tinyboot_protocol::pack_version(1, 2, 3);
    let img = boot_image(298, "osc-dev-v006", v);
    c.boot_erase(0, 512).expect("erase");
    c.boot_write(0, &img[..240], WriteFlags::empty())
        .expect("write");
    c.boot_write(240, &img[240..], WriteFlags::FLUSH)
        .expect("flush");
    let crc = tinyboot_protocol::crc::crc16(tinyboot_protocol::crc::CRC_INIT, &img);
    assert_eq!(c.boot_verify(298).expect("verify"), crc);
    c.boot_reset(ResetFlags::empty(), None).expect("to app");

    c.set_bus(BusMode::Osc, 1_000_000).expect("to osc");
    assert_eq!(c.ping(id).expect("ping").fw, v);
}

/// Slots 4 and 14 for seed 0 (`crc16(esig) & 15`): the replies stand ten
/// units of 96 bit-times apart, clean.
#[test]
fn boot_select_hears_two_devices_in_their_slots() {
    let (a, b) = ([1; UID_LEN], [3; UID_LEN]);
    let mut c = boot_fleet(&[a, b]);
    assert_eq!(
        c.boot_select(0, &[], 0).expect("select"),
        Selected {
            ids: vec![BootUid(a[..12].to_vec()), BootUid(b[..12].to_vec())],
            garble: 0,
        }
    );
}

/// Both draw slot 0 for seed 0: one span of colliding energy.
#[test]
fn boot_select_same_slot_garbles() {
    let mut c = boot_fleet(&[[5; UID_LEN], [8; UID_LEN]]);
    let sel = c.boot_select(0, &[], 0).expect("select");
    assert!(sel.ids.is_empty() && sel.garble > 0, "{sel:?}");
}

#[test]
fn boot_refuses_a_foreign_image_and_a_reset_mid_update() {
    let uid = [0x42; UID_LEN];
    let mut c = boot_fleet(&[uid]);
    c.boot_select(0, &uid[..12], 96).expect("select");
    let img = boot_image(26, "another-board", 1);
    c.boot_erase(0, 256).expect("erase");
    c.boot_write(0, &img, WriteFlags::FLUSH).expect("write");
    assert_eq!(
        c.boot_verify(26).unwrap_err(),
        Error::Boot(TbStatus::Incompatible)
    );
    assert_eq!(
        c.boot_reset(ResetFlags::empty(), None).unwrap_err(),
        Error::Boot(TbStatus::Unsupported)
    );
}

/// The app version device `uid`'s Info reports.
fn app_version(c: &mut Client<Counted>, uid: &[u8]) -> u16 {
    let bits = (uid.len() * 8) as u8;
    c.boot_select(0, uid, bits).expect("select");
    c.boot_info().expect("info").app_version
}

/// Five writes over four pages: the target holds the image and boots it,
/// its neighbour still waits with an empty app.
#[test]
fn boot_install_writes_one_device_and_leaves_the_other() {
    let (a, b) = ([1; UID_LEN], [3; UID_LEN]);
    let mut c = boot_fleet(&[a, b]);
    let v = tinyboot_protocol::pack_version(1, 2, 3);
    let img = image(1002, BOARD, v);
    let mut seen = Vec::new();
    c.boot_install(&BootUid(a[..12].to_vec()), &img, |w, t| seen.push((w, t)))
        .expect("install");
    assert_eq!(seen, [240, 480, 720, 960, 1002].map(|w| (w, 1002)).to_vec());
    assert_eq!(app_version(&mut c, &b[..12]), 0xFFFF, "untouched");
    assert_eq!(app_version(&mut c, &a[..12]), v);

    c.boot_reset(ResetFlags::empty(), None).expect("to app");
    c.set_bus(BusMode::Osc, 1_000_000).expect("to osc");
    assert_eq!(c.ping(Id::new(1)).expect("ping").fw, v);
    assert!(c.pipe_mut().pipe.sim_mut().in_bootloader(1));
}

/// A foreign or oversized image is refused before the erase: the device
/// still holds its verified app, which an erase would have dropped.
#[test]
fn boot_install_refuses_a_foreign_or_oversized_image_unerased() {
    let uid = [0x42; UID_LEN];
    let mut c = boot_fleet(&[uid]);
    let v = tinyboot_protocol::pack_version(1, 0, 0);
    c.boot_install(
        &BootUid(uid[..12].to_vec()),
        &image(26, BOARD, v),
        |_, _| {},
    )
    .expect("install");

    let foreign = image(26, "another-board", 2);
    assert_eq!(
        c.boot_install(&BootUid(uid[..12].to_vec()), &foreign, |_, _| panic!(
            "written"
        )),
        Err(Error::Install(InstallError::Incompatible {
            image: tinyboot_protocol::compat_key("another-board"),
            device: tinyboot_protocol::compat_key(BOARD),
        }))
    );
    assert_eq!(app_version(&mut c, &uid[..12]), v);

    let huge = image(58_114, BOARD, 2);
    assert_eq!(
        c.boot_install(&BootUid(uid[..12].to_vec()), &huge, |_, _| panic!(
            "written"
        )),
        Err(Error::Install(InstallError::TooLarge {
            size: 58_114,
            capacity: 58_112,
        }))
    );
    assert_eq!(app_version(&mut c, &uid[..12]), v);
}

#[test]
fn boot_install_returns_the_device_status() {
    let uid = [0x42; UID_LEN];
    let mut c = boot_fleet(&[uid]);
    let img = image(1002, BOARD, 1);
    for cmd in [tinyboot_protocol::Cmd::Erase, tinyboot_protocol::Cmd::Write] {
        let sim = c.pipe_mut().pipe.sim_mut();
        sim.fail_next_boot(0, cmd, TbStatus::WriteError);
        assert_eq!(
            c.boot_install(&BootUid(uid[..12].to_vec()), &img, |_, _| {}),
            Err(Error::Boot(TbStatus::WriteError)),
            "{cmd:?}"
        );
    }
}

#[test]
fn boot_install_on_an_absent_id_finds_no_device() {
    let mut c = boot_fleet(&[[0x42; UID_LEN]]);
    assert_eq!(
        c.boot_install(&BootUid(vec![0x43; 12]), &image(26, BOARD, 1), |_, _| {}),
        Err(Error::Install(InstallError::NoDevice))
    );
}

#[test]
fn boot_discover_on_an_empty_bus_finds_nothing() {
    let mut c = boot_fleet(&[]);
    assert_eq!(c.boot_discover().expect("discover"), Vec::<BootUid>::new());
}

#[test]
fn boot_discover_finds_one_device() {
    let uid = [0x42; UID_LEN];
    let mut c = boot_fleet(&[uid]);
    assert_eq!(
        c.boot_discover().expect("discover"),
        vec![BootUid(uid[..12].to_vec())]
    );
}

/// The prefixes two or more ids share, the empty one included: the walk's
/// collisions.
fn shared_prefixes(ids: &[&[u8]]) -> usize {
    let bit = |id: &[u8], k: usize| id[k / 8] >> (k % 8) & 1;
    (0..=ids[0].len() * 8)
        .map(|len| {
            let mut keys: Vec<Vec<u8>> = ids
                .iter()
                .map(|id| (0..len).map(|k| bit(id, k)).collect())
                .collect();
            keys.sort();
            keys.chunk_by(|a, b| a == b)
                .filter(|run| run.len() > 1)
                .count()
        })
        .sum()
}

/// The ids that share all but their last bit with another: the walk finds
/// them by their whole length.
fn whole_length(ids: &[&[u8]]) -> usize {
    let bit = |id: &[u8], k: usize| id[k / 8] >> (k % 8) & 1;
    let common = |a: &[u8], b: &[u8]| {
        (0..a.len() * 8)
            .take_while(|&k| bit(a, k) == bit(b, k))
            .count()
    };
    ids.iter()
        .filter(|a| ids.iter().any(|b| common(a, b) + 1 == a.len() * 8))
        .count()
}

/// Seven devices: `a` and `b` share slot 0 for seed 0 and garble, `c` and
/// `d` answer clean in slots 4 and 14; `e` and `f` share 95 bits, `e` and
/// `g` 40. On a clean bus the walk is a full binary tree over the `S`
/// shared prefixes: each collides and splits, `N` leaves find an id, the
/// other `S + 1 - N` stay empty for two probes each, `3S + 2 - N`. Every
/// leaf but the `W` found by their whole length (`e` and `f`) costs three
/// confirm probes more: its own child answers, the other stays empty
/// twice.
#[test]
fn boot_discover_walks_a_fleet_in_the_fewest_probes() {
    let mut e = [0x42; UID_LEN];
    e[12..].fill(0);
    let (mut f, mut g) = (e, e);
    f[11] ^= 0x80;
    g[5] ^= 0x01;
    let uids = [
        [5; UID_LEN],
        [8; UID_LEN],
        [1; UID_LEN],
        [3; UID_LEN],
        e,
        f,
        g,
    ];
    let mut c = boot_fleet(&uids);
    let mut want: Vec<BootUid> = uids.iter().map(|u| BootUid(u[..12].to_vec())).collect();
    want.sort();

    let root = c.boot_select(0, &[], 0).expect("select");
    assert!(root.garble > 0, "{root:?}");
    assert!(
        root.ids.contains(&want[0]) && root.ids.contains(&want[1]),
        "{root:?}"
    );

    c.pipe_mut().sends = 0;
    assert_eq!(c.boot_discover().expect("discover"), want);
    let ids: Vec<&[u8]> = want.iter().map(BootUid::as_bytes).collect();
    let shared = shared_prefixes(&ids);
    let whole = whole_length(&ids);
    assert_eq!(whole, 2);
    assert_eq!(
        c.pipe_mut().sends,
        3 * shared + 2 + 2 * ids.len() - 3 * whole
    );
}

/// `v` and `w` share 18 bits, `x` the first 17. The probe of those 17 bits
/// draws all three, `v`'s reply overlapping another, so a `v` deaf after a
/// collision misses the next probe, of the 18 bits, and `w` answers it
/// alone. The confirm of that lone reply hears `v` under the other child.
#[test]
fn boot_discover_confirms_a_lone_reply_past_a_deaf_device() {
    let mut v = [0u8; UID_LEN];
    v[3..11].fill(0x5A);
    let (mut w, mut x) = (v, v);
    w[2] = 0b100;
    w[11] = 0x33;
    x[2] = 0b010;
    x[11] = 0x77;
    let mut want: Vec<BootUid> = [v, w, x]
        .iter()
        .map(|u| BootUid(u[..12].to_vec()))
        .collect();
    want.sort();

    let mut c = boot_fleet(&[v, w, x]);
    c.pipe_mut().pipe.sim_mut().boot_deaf_after_collision(0);
    assert_eq!(c.boot_discover().expect("discover"), want);
    let sim = c.pipe_mut().pipe.sim_mut();
    let mut heard = |i| -> Vec<u64> { sim.boot_log(i).iter().map(|t| t.request_end).collect() };
    let (heard_v, heard_w) = (heard(0), heard(1));
    assert!(heard_v.contains(&heard_w[17]), "v answers the 17-bit probe");
    assert!(!heard_v.contains(&heard_w[18]), "v misses the 18-bit probe");

    let mut c = boot_fleet(&[v, w, x]);
    assert_eq!(c.boot_discover().expect("discover"), want);
}

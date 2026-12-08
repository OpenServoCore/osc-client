//! The firmware update session: every roster servo waits in its bootloader
//! for the whole session (adapter-protocol sec 6), and one broadcast reset ends it, so
//! no servo that left its app hears a tinyboot byte after it.
//! [`Client::boot_update`] composes the steps a caller can also run one at a
//! time: [`Client::boot_enter`], [`Client::boot_list`],
//! [`Client::boot_install`], [`Client::boot_reset_all`],
//! [`Client::boot_confirm`].

use std::fmt;
use std::time::Duration;

use osc_adapter_protocol::code::BusMode;
use osc_protocol::wire::Id;
use osc_servo_abi::baud::BaudRate;

use super::{BootInfo, BootUid, CRC_NS_PER_BYTE, Image, MARGIN};
use crate::client::Client;
use crate::error::{Error, Invalid, LinkError};
use crate::mgmt::Found;
use crate::pipe::Pipe;

/// The length of a bootloader's id in bytes. The id is the chip's 96-bit
/// unique ID, which is also the first 12 bytes of the servo's UID.
pub const CHIP_UID: usize = osc_servo_abi::device::CHIP_UID_LEN;

/// How long [`Client::boot_confirm`] waits after a reset to the apps before
/// it looks for them, with a margin of 2. It covers the bootloader's CRC of
/// an app region of at most 58112 bytes, then the app's start-up waits of at
/// most 65 ms. A board with a larger app region or a slower start-up needs a
/// longer wait.
pub const APP_UP: Duration =
    Duration::from_micros(MARGIN * (APP_REGION * CRC_NS_PER_BYTE + BRINGUP_NS).div_ceil(1_000));
const APP_REGION: u64 = 58_112;
const BRINGUP_NS: u64 = 65_000_000;

/// A phase of [`Client::boot_update`], in the order they run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Phase {
    /// The roster walk and every roster servo to its bootloader
    /// ([`Client::boot_enter`]).
    Enter,
    /// The bootloader walk ([`Client::boot_discover`]).
    Walk,
    /// The install on each chosen servo ([`Client::boot_install`]).
    Install,
    /// Every bootloader back to its app at once.
    Reset,
    /// The roster walk again and each installed servo's version.
    Confirm,
}

/// What [`Client::boot_update`] reports as it runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Progress<'a> {
    /// A phase starts.
    Phase(Phase),
    /// After each acknowledged write of the install on `uid`, in image
    /// bytes.
    Bytes {
        /// The device being installed.
        uid: &'a BootUid,
        /// The image bytes written so far.
        written: u32,
        /// The image size.
        total: u32,
    },
}

/// Where a session left one device.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum Fate {
    /// Installed, and its app reports the image's version.
    Confirmed,
    /// Installed, its version not read back: the app reported another
    /// (`Some`), or it could not be matched to one id or the session stopped
    /// before its confirm (`None`).
    Unconfirmed(Option<u16>),
    /// The install stopped. Past the erase the device waits in its
    /// bootloader; before it, the old app runs again.
    Failed(Error),
    /// A chosen osc id not on the roster. Its `uid` is empty.
    NotFound,
    /// On the roster but not in the bootloader walk: still in its app, or
    /// silent.
    Missing,
    /// Reached its bootloader but is not on the roster after the session.
    NotBack,
    /// A bootloader off the roster, left as it was: [`Client::boot_update`] installs
    /// roster servos only.
    Waiting,
}

/// The roster servos a session installs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Chosen {
    /// Every servo on the roster.
    All,
    /// The servos with these ids. An id not on the roster is reported as
    /// [`Fate::NotFound`].
    Ids(Vec<Id>),
}

impl Chosen {
    fn has(&self, id: Id) -> bool {
        match self {
            Chosen::All => true,
            Chosen::Ids(ids) => ids.contains(&id),
        }
    }
}

/// One device's verdict in a [`Report`].
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Device {
    /// The bootloader's id.
    pub uid: BootUid,
    /// The osc id on the session's roster, `None` off the roster.
    pub id: Option<Id>,
    /// Where the session left the device.
    pub fate: Fate,
}

impl Device {
    /// One device's verdict, for a report built by hand.
    pub fn new(uid: BootUid, id: Option<Id>, fate: Fate) -> Self {
        Self { uid, id, fate }
    }
}

/// Every device the session did not return to its app unchanged.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct Report {
    /// The devices, in the order the session judged them.
    pub devices: Vec<Device>,
}

/// One waiting bootloader and its Info.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BootDevice {
    /// The bootloader's id.
    pub uid: BootUid,
    /// Its Info reply.
    pub info: BootInfo,
}

/// Every rate an app may answer at: the wire's rates and the rescue rate.
fn sweep_rates() -> Vec<BaudRate> {
    let mut rates = BaudRate::ALL.to_vec();
    if !rates.contains(&BaudRate::RESCUE) {
        rates.push(BaudRate::RESCUE);
    }
    rates
}

impl<P: Pipe> Client<P> {
    /// Finds every app on the wire and the rate it answered at. It sends an
    /// ENUM probe ([`Self::bus_present`]) at each osc rate and at the rescue
    /// rate, and runs a [`Self::discover`] where one answers. The bus is in osc mode,
    /// or the call is [`Invalid::BusMode`]. It ends at the rate it started
    /// at.
    pub async fn boot_apps(&mut self) -> Result<Vec<(BaudRate, Found)>, Error> {
        osc_mode(self)?;
        let start = self.info().bps;
        let mut out = Vec::new();
        let r = sweep(self, &mut out).await;
        let back = self.set_bus(BusMode::Osc, start).await;
        r.and(back).map(|()| out)
    }

    /// Walks the roster at the bus rate ([`Self::discover`]), sends each
    /// servo to its bootloader at `rate`, and returns the roster. A REBOOT
    /// that the servo refuses or does not answer is not an error. It leaves
    /// its servo in its app, which the bootloader walk then misses. The bus
    /// is in osc mode, or the call is [`Invalid::BusMode`].
    pub async fn boot_enter(&mut self, rate: BaudRate) -> Result<Vec<Found>, Error> {
        osc_mode(self)?;
        let roster = self.discover().await?;
        for f in &roster {
            reboot(self, f.id, rate).await?;
        }
        Ok(roster)
    }

    /// Walks the bootloaders ([`Self::boot_discover`]) and reads each
    /// device's Info, selected by its full id. The bus is in tinyboot mode.
    pub async fn boot_list(&mut self) -> Result<Vec<BootDevice>, Error> {
        let mut out = Vec::new();
        for uid in self.boot_discover().await? {
            super::select_one(self, &uid).await?;
            let info = self.boot_info().await?;
            out.push(BootDevice { uid, info });
        }
        Ok(out)
    }

    /// Judges the servos after a reset to the apps. It waits [`APP_UP`],
    /// walks the roster again at the bus rate, and judges each of `waiting`,
    /// the roster servos that reached their bootloader. One that is absent
    /// is [`Fate::NotBack`]. One whose bootloader id is in `installed` has
    /// its version checked against `version`. Any other is back unchanged
    /// and left out. The bus is in osc mode.
    pub async fn boot_confirm(
        &mut self,
        waiting: &[Found],
        installed: &[BootUid],
        version: u16,
    ) -> Result<Vec<Device>, Error> {
        self.pause(APP_UP).await;
        let after = self.discover().await?;
        let mut out = Vec::new();
        for f in waiting {
            let uid = chip_uid(f);
            let fate = match after.iter().find(|g| chip_uid(g) == uid) {
                None => Fate::NotBack,
                Some(g) if installed.contains(&uid) => {
                    version_fate(self, &after, g, version).await?
                }
                Some(_) => continue,
            };
            out.push(device(uid, Some(f.id), fate));
        }
        Ok(out)
    }

    /// Installs `image` on the `chosen` roster servos in one session, with
    /// every roster servo in its bootloader at `rate`, chosen or not.
    /// Bootloaders off the roster are reported and left alone. The bus is in
    /// osc mode, or the call is [`Invalid::BusMode`], and it ends at the rate
    /// it started at. A failure on one device is in the [`Report`]. An `Err`
    /// means the adapter session failed. The client then tries once to
    /// return the bus to osc mode, and the error carries the report up to the
    /// stop ([`UpdateError`] names the way to finish).
    pub async fn boot_update(
        &mut self,
        image: &Image,
        chosen: &Chosen,
        rate: BaudRate,
        mut progress: impl FnMut(Progress<'_>),
    ) -> Result<Report, UpdateError> {
        let mut judged = Judged::default();
        if let Err(error) = osc_mode(self) {
            return Err(judged.stopped(error));
        }
        let fleet = self.info().bps;
        match session(self, image, chosen, rate, fleet, &mut progress, &mut judged).await {
            Ok(()) => Ok(Report {
                devices: judged.devices,
            }),
            Err(error) => {
                let _ = self.set_bus(BusMode::Osc, fleet).await;
                Err(judged.stopped(error))
            }
        }
    }
}

async fn sweep<P: Pipe>(c: &mut Client<P>, out: &mut Vec<(BaudRate, Found)>) -> Result<(), Error> {
    for rate in sweep_rates() {
        c.bus_baud(rate).await?;
        if c.bus_present().await? {
            out.extend(c.discover().await?.into_iter().map(|f| (rate, f)));
        }
    }
    Ok(())
}

/// A [`Client::boot_update`] that the adapter session stopped: the report
/// of the devices judged up to the stop, and the error that stopped it.
///
/// A stop before the reset leaves every roster servo that took its REBOOT
/// waiting in its bootloader, and another update does not reach them: its
/// roster walk finds no app. The steps finish the job: `set_bus` to
/// tinyboot at the session's rate, [`Client::boot_list`] the waiting
/// bootloaders, [`Client::boot_install`] the image on each one the report
/// does not name as installed, then [`Client::boot_reset_all`] and
/// `set_bus` back to osc. When [`Client::boot_list`] finds no bootloader,
/// the reset went out and only [`Client::boot_confirm`] is left.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct UpdateError {
    /// The devices judged before the stop. The device whose install the
    /// stop cut short is [`Fate::Failed`] with the error; each device
    /// installed but not yet confirmed is [`Fate::Unconfirmed`]`(None)`.
    pub report: Report,
    /// The error that stopped the session.
    pub error: Error,
}

impl fmt::Display for UpdateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "the firmware update stopped with {} device(s) judged",
            self.report.devices.len()
        )
    }
}

impl std::error::Error for UpdateError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&self.error)
    }
}

/// A session's verdicts as they fall, and the devices installed and not
/// yet confirmed.
#[derive(Default)]
struct Judged {
    devices: Vec<Device>,
    installed: Vec<(BootUid, Id)>,
}

impl Judged {
    fn stopped(mut self, error: Error) -> UpdateError {
        let installed = self.installed.into_iter();
        self.devices
            .extend(installed.map(|(uid, id)| device(uid, Some(id), Fate::Unconfirmed(None))));
        UpdateError {
            report: Report {
                devices: self.devices,
            },
            error,
        }
    }
}

async fn session<P: Pipe>(
    c: &mut Client<P>,
    image: &Image,
    chosen: &Chosen,
    rate: BaudRate,
    fleet: u32,
    progress: &mut impl FnMut(Progress<'_>),
    judged: &mut Judged,
) -> Result<(), Error> {
    let Judged { devices, installed } = judged;
    progress(Progress::Phase(Phase::Enter));
    let waiting = c.boot_enter(rate).await?;
    if let Chosen::Ids(ids) = chosen {
        for (i, &id) in ids.iter().enumerate() {
            if !ids[..i].contains(&id) && !waiting.iter().any(|f| f.id == id) {
                devices.push(device(BootUid(Vec::new()), Some(id), Fate::NotFound));
            }
        }
    }

    c.set_bus(BusMode::Tinyboot, rate.as_hz()).await?;
    progress(Progress::Phase(Phase::Walk));
    let walk = c.boot_discover().await?;
    // Roster servos the walk missed or whose install failed: already judged.
    let mut done: Vec<BootUid> = Vec::new();
    for f in &waiting {
        let uid = chip_uid(f);
        if !walk.contains(&uid) {
            done.push(uid.clone());
            devices.push(device(uid, Some(f.id), Fate::Missing));
        }
    }
    for uid in &walk {
        if !waiting.iter().any(|f| chip_uid(f) == *uid) {
            devices.push(device(uid.clone(), None, Fate::Waiting));
        }
    }

    progress(Progress::Phase(Phase::Install));
    for f in &waiting {
        let uid = chip_uid(f);
        if !chosen.has(f.id) || done.contains(&uid) {
            continue;
        }
        let bytes = |written, total| {
            progress(Progress::Bytes {
                uid: &uid,
                written,
                total,
            })
        };
        match c.boot_install(&uid, image, bytes).await {
            Ok(()) => installed.push((uid, f.id)),
            Err(e) if per_device(&e) => {
                done.push(uid.clone());
                devices.push(device(uid, Some(f.id), Fate::Failed(e)));
            }
            Err(e) => {
                devices.push(device(uid, Some(f.id), Fate::Failed(e.clone())));
                return Err(e);
            }
        }
    }

    progress(Progress::Phase(Phase::Reset));
    c.boot_reset_all().await?;
    c.set_bus(BusMode::Osc, fleet).await?;

    progress(Progress::Phase(Phase::Confirm));
    let back: Vec<Found> = waiting
        .iter()
        .filter(|f| !done.contains(&chip_uid(f)))
        .copied()
        .collect();
    let uids: Vec<BootUid> = installed.iter().map(|(uid, _)| uid.clone()).collect();
    devices.extend(c.boot_confirm(&back, &uids, image.version()).await?);
    installed.clear();
    Ok(())
}

fn osc_mode<P: Pipe>(c: &Client<P>) -> Result<(), Error> {
    if c.info().mode != BusMode::Osc {
        return Err(Invalid::BusMode.into());
    }
    Ok(())
}

/// The bootloader's id of a roster servo.
fn chip_uid(f: &Found) -> BootUid {
    BootUid(f.uid.0[..CHIP_UID].to_vec())
}

fn device(uid: BootUid, id: Option<Id>, fate: Fate) -> Device {
    Device { uid, id, fate }
}

/// A verdict on one device, not a broken adapter session.
fn per_device(e: &Error) -> bool {
    !matches!(
        e,
        Error::Pipe(_) | Error::Link(LinkError::Desync(_) | LinkError::Rejected(_))
    )
}

/// A REBOOT whose ack is lost may still have taken effect. The bootloader
/// walk decides ([`Fate::Missing`]).
async fn reboot<P: Pipe>(c: &mut Client<P>, id: Id, rate: BaudRate) -> Result<(), Error> {
    match c.reboot_bootloader(id, rate).await {
        Err(e) if !per_device(&e) => Err(e),
        _ => Ok(()),
    }
}

/// The installed servo's version, read from the id its UID answered from
/// after the session, when no other UID shares that id.
async fn version_fate<P: Pipe>(
    c: &mut Client<P>,
    after: &[Found],
    f: &Found,
    version: u16,
) -> Result<Fate, Error> {
    if after.iter().filter(|g| g.id == f.id).count() > 1 {
        return Ok(Fate::Unconfirmed(None));
    }
    Ok(match c.identity(f.id).await {
        Ok(i) if i.fw == version => Fate::Confirmed,
        Ok(i) => Fate::Unconfirmed(Some(i.fw)),
        Err(e) if per_device(&e) => Fate::Unconfirmed(None),
        Err(e) => return Err(e),
    })
}

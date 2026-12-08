//! tinyboot commands over TB_EXCHANGE (adapter-protocol sec 8), typed both ways. The
//! bus must already be in tinyboot mode ([`Client::set_bus`]).
//! [`Client::boot_select`] addresses the fleet; every other command reaches
//! only the device the last select left selected.

use std::fmt;
use std::time::Duration;

use osc_adapter_protocol::code::{Expect, Outcome};
use osc_servo_abi::device;
use tinyboot_protocol::crc::{CRC_INIT, crc16};
use tinyboot_protocol::{COMPAT_UNSET, EraseData, InfoData, VerifyData};

pub use tinyboot_protocol::{
    BaudRate as TbBaudRate, Cmd, ResetFlags, Status as TbStatus, WriteFlags, unpack_version,
};

mod update;
pub use update::{
    APP_UP, BootDevice, CHIP_UID, Chosen, Device, Fate, Phase, Progress, Report, UpdateError,
};

use crate::client::{Client, TbFrame, TbReply};
use crate::error::{Error, Invalid, LinkError};
use crate::pipe::Pipe;

/// A bootloader's device id, as the device sends it (least significant
/// byte first). It prints as hex, most significant byte first, as
/// [`crate::mgmt::Uid`] does.
#[derive(Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BootUid(pub Vec<u8>);

impl BootUid {
    /// The id bytes, least significant first.
    pub fn as_bytes(&self) -> &[u8] {
        &self.0
    }
}

impl From<Vec<u8>> for BootUid {
    fn from(bytes: Vec<u8>) -> Self {
        Self(bytes)
    }
}

impl fmt::Display for BootUid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for b in self.0.iter().rev() {
            write!(f, "{b:02x}")?;
        }
        Ok(())
    }
}

impl fmt::Debug for BootUid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

/// The devices a [`Client::boot_select`] drew: each clean reply's id and
/// the garble the exchange heard. Any garble means more than one device
/// answered.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Selected {
    /// The id of each clean reply.
    pub ids: Vec<BootUid>,
    /// Received bytes that formed no clean reply.
    pub garble: u16,
}

/// A device's Info reply: [`InfoData`]'s fields, which is packed and
/// derives neither `Debug` nor `PartialEq`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct BootInfo {
    /// The app region's capacity in bytes.
    pub capacity: u32,
    /// The erase page size in bytes.
    pub erase_size: u16,
    /// The bootloader's version, packed 5.5.6 ([`unpack_version`]), `0xFFFF`
    /// for none.
    pub boot_version: u16,
    /// The app's version, packed as `boot_version`, `0xFFFF` for none.
    pub app_version: u16,
    /// 0 for the bootloader, 1 for the app.
    pub mode: u8,
    /// The stored [`TbBaudRate`] index, `0xFF` for the build default.
    pub boot_baud: u8,
    /// The bootloader's compatibility key. `tinyboot_protocol::COMPAT_UNSET`
    /// takes any image.
    pub compat: u32,
    /// Largest request payload the device accepts.
    pub max_payload: u16,
}

impl<P: Pipe> Client<P> {
    /// Selects every device whose id starts with the first `bits` bits of
    /// `prefix` (bit `k` is `prefix[k / 8] >> (k % 8) & 1`) and deselects the
    /// rest. Each selected device answers with its id after a slot drawn from
    /// `seed`. A `prefix` shorter than `bits` is [`Invalid::Mismatch`], and
    /// nothing is sent.
    pub async fn boot_select(
        &mut self,
        seed: u8,
        prefix: &[u8],
        bits: u8,
    ) -> Result<Selected, Error> {
        let Some(prefix) = prefix.get(..bits.div_ceil(8) as usize) else {
            return Err(Invalid::Mismatch.into());
        };
        let mut data = vec![seed, bits];
        data.extend_from_slice(prefix);
        let window = select_window(self.info().bps, prefix.len());
        let r = self
            .tb_exchange(collect(window), Cmd::Select as u8, 0, 0, &data)
            .await?;
        selected(r)
    }

    /// Finds every device's id, sorted bytewise as sent, with a depth-first
    /// walk of `select` prefixes that splits wherever more than one device
    /// answers. A lone reply short of its whole id is confirmed by both
    /// one-bit children (protocol sec 8.2). The device answers alone under
    /// its own, and nothing answers under the other, or else the prefix
    /// splits.
    /// On a clean bus it costs `3S + 2 + 2N - 3W` probes for `N` devices, `S`
    /// the prefixes two or more ids share, `W` the ids found by their whole
    /// length, which need no confirm. The walk leaves the selection to its
    /// last probe, so a caller selects by full id before any other command.
    pub async fn boot_discover(&mut self) -> Result<Vec<BootUid>, Error> {
        const FULL: u8 = (MAX_UID * 8) as u8;
        const FULL_DEPTH_RETRIES: usize = 3;
        let mut seed = 0;
        let mut found = Vec::new();
        let mut stack = vec![(0u8, [0u8; MAX_UID as usize])];
        while let Some((bits, prefix)) = stack.pop() {
            let mut p = probe(self, &mut seed, &prefix, bits).await?;
            if p == Probe::Empty {
                p = probe(self, &mut seed, &prefix, bits).await?;
            }
            if bits == FULL {
                // Ids are unique, so at most one device matches a full-depth
                // prefix: a collision here is noise. Retry, then skip the leaf.
                for _ in 0..FULL_DEPTH_RETRIES {
                    if p != Probe::Many {
                        break;
                    }
                    p = probe(self, &mut seed, &prefix, bits).await?;
                }
            }
            let mut one = prefix;
            if bits < FULL {
                one[bits as usize / 8] |= 1 << (bits % 8);
            }
            let split = match p {
                Probe::Empty => false,
                // A prefix as long as the id selects that device alone.
                Probe::One(id) if usize::from(bits) >= id.0.len().min(MAX_UID as usize) * 8 => {
                    found.push(id);
                    false
                }
                Probe::One(id) => {
                    let set = id.0[bits as usize / 8] >> (bits % 8) & 1 == 1;
                    let (own, other) = if set { (one, prefix) } else { (prefix, one) };
                    let mine = probe(self, &mut seed, &own, bits + 1).await?;
                    let mut rest = probe(self, &mut seed, &other, bits + 1).await?;
                    if rest == Probe::Empty {
                        rest = probe(self, &mut seed, &other, bits + 1).await?;
                    }
                    let alone = rest == Probe::Empty && matches!(&mine, Probe::One(m) if *m == id);
                    if alone {
                        found.push(id);
                    }
                    !alone
                }
                Probe::Many => bits < FULL,
            };
            if split {
                stack.push((bits + 1, one));
                stack.push((bits + 1, prefix));
            }
        }
        found.sort();
        Ok(found)
    }

    /// Reads the Info of the selected device.
    pub async fn boot_info(&mut self) -> Result<BootInfo, Error> {
        let window = info_window(self.info().bps);
        let f = one(self, window, Cmd::Info, 0, 0, &[]).await?;
        info_from(check(&f, Cmd::Info, 0)?)
    }

    /// Erases `byte_count` bytes from app offset `addr` on the selected
    /// device. Both are whole erase pages ([`BootInfo::erase_size`]). The
    /// first erase starts an update.
    pub async fn boot_erase(&mut self, addr: u32, byte_count: u16) -> Result<(), Error> {
        let window = erase_window(self.info().bps, byte_count);
        let f = one(self, window, Cmd::Erase, addr, 0, &byte_count.to_le_bytes()).await?;
        check(&f, Cmd::Erase, addr).map(drop)
    }

    /// Writes `data` at app offset `addr` on the selected device. A region's
    /// first write starts on a page, and each next one where the last ended.
    /// [`WriteFlags::FLUSH`] on a region's last write commits its partial
    /// page.
    pub async fn boot_write(
        &mut self,
        addr: u32,
        data: &[u8],
        flags: WriteFlags,
    ) -> Result<(), Error> {
        let window = write_window(self.info().bps, data.len(), flags);
        let f = one(self, window, Cmd::Write, addr, flags.bits(), data).await?;
        check(&f, Cmd::Write, addr).map(drop)
    }

    /// Returns the CRC-16 of the first `app_size` bytes of the selected
    /// device's app region. The device stores it with the size and moves to
    /// validating.
    pub async fn boot_verify(&mut self, app_size: u32) -> Result<u16, Error> {
        let window = verify_window(self.info().bps, app_size);
        let f = one(self, window, Cmd::Verify, app_size, 0, &[]).await?;
        crc_from(check(&f, Cmd::Verify, app_size)?)
    }

    /// Resets the selected device to the bootloader under
    /// [`ResetFlags::BOOTLOADER`], else to the app, which the device refuses
    /// in the middle of an update. `Some(baud)` is stored as the bootloader's
    /// rate first, and the reply still leaves at the current one.
    pub async fn boot_reset(
        &mut self,
        flags: ResetFlags,
        baud: Option<TbBaudRate>,
    ) -> Result<(), Error> {
        let (flags, addr) = match baud {
            Some(b) => (flags | ResetFlags::BAUD, b as u32),
            None => (flags - ResetFlags::BAUD, 0),
        };
        let window = reset_window(self.info().bps, flags);
        let f = one(self, window, Cmd::Reset, addr, flags.bits(), &[]).await?;
        check(&f, Cmd::Reset, addr).map(drop)
    }

    /// Selects every device, then resets them all to the app at once, so no
    /// app hears a tinyboot byte after its own reset. The replies collide,
    /// and none is read, so a refusal is not reported. A device in the middle
    /// of an update, or one with no app, refuses and keeps waiting
    /// (tinyboot-core 0.6.2).
    pub async fn boot_reset_all(&mut self) -> Result<(), Error> {
        let bps = self.info().bps;
        let (seed, bits) = (0, 0);
        let window = select_window(bps, 0);
        self.tb_exchange(collect(window), Cmd::Select as u8, 0, 0, &[seed, bits])
            .await?;
        let flags = ResetFlags::empty();
        let window = reset_window(bps, flags);
        self.tb_exchange(collect(window), Cmd::Reset as u8, 0, flags.bits(), &[])
            .await
            .map(drop)
    }

    /// Installs `image` on the waiting device whose full id is `uid`. It
    /// selects the device, refuses an image of another compatibility key or
    /// one too large before any erase, erases the pages the image covers,
    /// writes and verifies. A device whose key is unset takes any image. It sends no
    /// reset and does not retry ([`Self::boot_update`] does both).
    /// `progress(written, total)` runs after each acknowledged write, in
    /// image bytes. The selection is left on `uid`.
    pub async fn boot_install(
        &mut self,
        uid: &BootUid,
        image: &Image,
        mut progress: impl FnMut(u32, u32),
    ) -> Result<(), Error> {
        select_one(self, uid).await?;
        let info = self.boot_info().await?;
        if info.erase_size == 0 {
            return Err(Error::UnexpectedReply("an erase size above 0"));
        }
        if info.compat != COMPAT_UNSET && image.compat != info.compat {
            return Err(InstallError::Incompatible {
                image: image.compat,
                device: info.compat,
            }
            .into());
        }
        let bytes = image.bytes();
        let size = bytes.len() as u32;
        // Writes go out in whole words, the last padded with 0xFF.
        let padded = size.next_multiple_of(4);
        let erase_size = u32::from(info.erase_size);
        let erase_len = padded.next_multiple_of(erase_size);
        if erase_len > info.capacity {
            return Err(InstallError::TooLarge {
                size,
                capacity: info.capacity,
            }
            .into());
        }

        let span = u32::from(u16::MAX) / erase_size * erase_size;
        for addr in (0..erase_len).step_by(span as usize) {
            self.boot_erase(addr, (erase_len - addr).min(span) as u16)
                .await?;
        }

        let chunk = u32::from(info.max_payload.min(self.info().max_tb_payload)) & !3;
        if chunk == 0 {
            return Err(Error::UnexpectedReply(
                "a payload limit of at least one word",
            ));
        }
        let mut buf = Vec::with_capacity(chunk as usize);
        for addr in (0..padded).step_by(chunk as usize) {
            let end = (addr + chunk).min(padded);
            buf.clear();
            buf.extend_from_slice(&bytes[addr as usize..end.min(size) as usize]);
            buf.resize((end - addr) as usize, 0xFF);
            let flags = if end == padded {
                WriteFlags::FLUSH
            } else {
                WriteFlags::empty()
            };
            self.boot_write(addr, &buf, flags).await?;
            progress(end.min(size), size);
        }

        let want = crc16(CRC_INIT, bytes);
        let got = self.boot_verify(size).await?;
        if got != want {
            return Err(InstallError::CrcMismatch {
                image: want,
                device: got,
            }
            .into());
        }
        Ok(())
    }
}

#[derive(PartialEq)]
enum Probe {
    Empty,
    /// One clean reply and no garble: its CRC checked, the id as sent.
    One(BootUid),
    /// More than one reply, or any garble.
    Many,
}

/// A `select` on its own seed, so slot draws re-roll probe to probe.
async fn probe<P: Pipe>(
    c: &mut Client<P>,
    seed: &mut u8,
    prefix: &[u8],
    bits: u8,
) -> Result<Probe, Error> {
    let s = c.boot_select(*seed, prefix, bits).await?;
    *seed = seed.wrapping_add(1);
    Ok(match (s.ids.as_slice(), s.garble) {
        ([], 0) => Probe::Empty,
        ([id], 0) => Probe::One(id.clone()),
        _ => Probe::Many,
    })
}

// The Erase request is its `EraseData`: one u16, little-endian.
const _: () = assert!(size_of::<EraseData>() == 2);

/// A raw `.bin` app image. Its last six bytes are the tail tinyboot reads,
/// `[compat u32, version u16]` little-endian, starting word-aligned.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Image {
    bytes: Vec<u8>,
    compat: u32,
    version: u16,
}

const TAIL: usize = 6;

impl Image {
    /// Takes the bytes of a `.bin` file and reads the tail. Refuses an ELF
    /// file, and a length that cannot hold the tail at a word.
    pub fn parse(bytes: Vec<u8>) -> Result<Image, ImageError> {
        let n = bytes.len();
        if bytes.starts_with(b"\x7FELF") {
            return Err(ImageError::Elf);
        }
        if n < TAIL {
            return Err(ImageError::TooShort { len: n });
        }
        // The device reads its key at a word: a misaligned tail would pass
        // the host's compat check and be refused at Verify, after the erase.
        if n % 4 != 2 {
            return Err(ImageError::Misaligned { len: n });
        }
        let tail = &bytes[n - TAIL..];
        let compat = u32::from_le_bytes([tail[0], tail[1], tail[2], tail[3]]);
        let version = u16::from_le_bytes([tail[4], tail[5]]);
        Ok(Image {
            bytes,
            compat,
            version,
        })
    }

    /// The image bytes.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// The image's compatibility key, from its tail.
    pub fn compat(&self) -> u32 {
        self.compat
    }

    /// The image's version from its tail, packed 5.5.6 ([`unpack_version`]).
    pub fn version(&self) -> u16 {
        self.version
    }
}

/// Why [`Image::parse`] refused a file.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ImageError {
    /// An ELF file: the `.bin` objcopy makes from it is the image.
    Elf,
    /// Shorter than the 6-byte tail.
    TooShort {
        /// The file length.
        len: usize,
    },
    /// Not 2 bytes past a word, so no tinyboot tail.
    Misaligned {
        /// The file length.
        len: usize,
    },
}

impl fmt::Display for ImageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ImageError::Elf => write!(f, "an ELF file; pass the .bin"),
            ImageError::TooShort { len } => {
                write!(f, "{len} bytes cannot hold the {TAIL}-byte image tail")
            }
            ImageError::Misaligned { len } => {
                write!(f, "{len} bytes is not 2 past a word: no tinyboot tail")
            }
        }
    }
}

impl std::error::Error for ImageError {}

/// Why [`Client::boot_install`] stopped, short of a device status ([`Error::Boot`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum InstallError {
    /// No clean `select` reply carrying the id: nobody answered, or the
    /// reply was garbled.
    NoDevice,
    /// The image's compatibility key is not the device's. Nothing was
    /// erased.
    Incompatible {
        /// The image's key.
        image: u32,
        /// The device's key.
        device: u32,
    },
    /// The image does not fit the device's app region. Nothing was erased.
    TooLarge {
        /// The image size in bytes.
        size: u32,
        /// The app region's capacity in bytes.
        capacity: u32,
    },
    /// The device's CRC of what it stored is not the image's.
    CrcMismatch {
        /// The image's CRC.
        image: u16,
        /// The device's CRC.
        device: u16,
    },
}

impl fmt::Display for InstallError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            InstallError::NoDevice => write!(f, "no device answered its id"),
            InstallError::Incompatible { image, device } => write!(
                f,
                "image compat key {image:#010X} is not the device's {device:#010X}"
            ),
            InstallError::TooLarge { size, capacity } => write!(
                f,
                "image of {size} bytes does not fit the device's {capacity}"
            ),
            InstallError::CrcMismatch { image, device } => write!(
                f,
                "device CRC {device:#06X} is not the image's {image:#06X}"
            ),
        }
    }
}

impl std::error::Error for InstallError {}

impl From<InstallError> for Error {
    fn from(e: InstallError) -> Self {
        Error::Install(e)
    }
}

/// Select the device whose full id is `uid` and no other.
async fn select_one<P: Pipe>(c: &mut Client<P>, uid: &BootUid) -> Result<(), Error> {
    let uid = uid.as_bytes();
    if uid.is_empty() {
        return Err(Invalid::Empty.into());
    }
    if uid.len() as u64 > MAX_UID {
        return Err(Invalid::TooLong.into());
    }
    let s = c.boot_select(0, uid, (uid.len() * 8) as u8).await?;
    if s.garble != 0 || !matches!(s.ids.as_slice(), [one] if one.as_bytes() == uid) {
        return Err(InstallError::NoDevice.into());
    }
    Ok(())
}

async fn one<P: Pipe>(
    c: &mut Client<P>,
    window: Duration,
    cmd: Cmd,
    addr: u32,
    flags: u8,
    data: &[u8],
) -> Result<TbFrame, Error> {
    only(
        c.tb_exchange(
            Expect::One {
                window_us: window_us(window),
            },
            cmd as u8,
            addr,
            flags,
            data,
        )
        .await?,
    )
}

/// A reply window in whole microseconds, saturating.
fn window_us(window: Duration) -> u32 {
    u32::try_from(window.as_micros()).unwrap_or(u32::MAX)
}

fn collect(window: Duration) -> Expect {
    Expect::Collect {
        window_us: window_us(window),
    }
}

fn only(r: TbReply) -> Result<TbFrame, Error> {
    let outcome = r.outcome;
    if let Outcome::Timeout { slot } = outcome {
        return Err(Error::Timeout { slot });
    }
    if r.frames.is_empty() && r.laps > 0 {
        return Err(LinkError::Overrun.into());
    }
    r.frames
        .into_iter()
        .next()
        .ok_or(Error::UnexpectedReply("a tinyboot reply"))
}

fn selected(r: TbReply) -> Result<Selected, Error> {
    let ids = r
        .frames
        .iter()
        .map(|f| check(f, Cmd::Select, 0).map(|id| BootUid(id.to_vec())))
        .collect::<Result<_, _>>()?;
    Ok(Selected {
        ids,
        garble: r.garble,
    })
}

const BAD_ECHO: Error = Error::UnexpectedReply("a tinyboot reply echoing the command and address");
const SHORT_INFO: Error = Error::UnexpectedReply("a whole tinyboot Info");

/// A reply's data, once it echoes the request and answers `Ok`.
fn check(f: &TbFrame, cmd: Cmd, addr: u32) -> Result<&[u8], Error> {
    if f.cmd != cmd as u8 || f.addr != addr {
        return Err(BAD_ECHO);
    }
    match status(f.status) {
        Some(TbStatus::Ok) => Ok(&f.data),
        Some(s) => Err(Error::Boot(s)),
        None => Err(Error::UnexpectedReply(
            "a tinyboot status the protocol defines",
        )),
    }
}

/// A reply's status byte, `None` outside the protocol's codes.
pub fn status(b: u8) -> Option<TbStatus> {
    Some(match b {
        0x00 => TbStatus::Request,
        0x01 => TbStatus::Ok,
        0x02 => TbStatus::WriteError,
        0x03 => TbStatus::CrcMismatch,
        0x04 => TbStatus::AddrOutOfBounds,
        0x05 => TbStatus::Unsupported,
        0x06 => TbStatus::PayloadOverflow,
        0x07 => TbStatus::Incompatible,
        _ => return None,
    })
}

/// [`InfoData`] off the wire. A longer payload decodes, so a release that
/// appends fields still reads.
fn info_from(data: &[u8]) -> Result<BootInfo, Error> {
    let [
        c0,
        c1,
        c2,
        c3,
        e0,
        e1,
        b0,
        b1,
        a0,
        a1,
        mode,
        boot_baud,
        k0,
        k1,
        k2,
        k3,
        m0,
        m1,
        ..,
    ] = *data
    else {
        return Err(SHORT_INFO);
    };
    Ok(BootInfo {
        capacity: u32::from_le_bytes([c0, c1, c2, c3]),
        erase_size: u16::from_le_bytes([e0, e1]),
        boot_version: u16::from_le_bytes([b0, b1]),
        app_version: u16::from_le_bytes([a0, a1]),
        mode,
        boot_baud,
        compat: u32::from_le_bytes([k0, k1, k2, k3]),
        max_payload: u16::from_le_bytes([m0, m1]),
    })
}

/// [`VerifyData`] off the wire, read as [`info_from`] reads.
fn crc_from(data: &[u8]) -> Result<u16, Error> {
    match *data {
        [c0, c1, ..] => Ok(u16::from_le_bytes([c0, c1])),
        _ => Err(Error::UnexpectedReply("a 2-byte CRC")),
    }
}

// Reply windows: the reply's wire time at the bus rate plus MARGIN times
// the device's worst case from the request's last byte to the reply's
// first. The device model is the osc-dev-v006 boot build: 48 MHz HCLK,
// code fetched per the V006 fetch model (docs/v006-performance.md sec 1).
// Every received frame has its CRC checked, every reply has one computed
// before its first byte leaves.

const FRAME_BYTES: u64 = 12;
/// The device model is a fetch-model estimate on an untrimmed HSI, the
/// flash times datasheet maxima; a short window loses the reply, a long
/// one costs only time.
const MARGIN: u64 = 2;
/// tinyboot-protocol `crc16`, bitwise: 8 passes of a 4-word loop at 15
/// HCLK plus ~20 HCLK per byte, ~140 HCLK.
const CRC_NS_PER_BYTE: u64 = 3_000;
/// Write's copy into the page buffer: two taken branches per byte, ~30
/// HCLK.
const COPY_NS_PER_BYTE: u64 = 700;
/// V006 page erase and program maxima.
const ERASE_NS: u64 = device::PAGE_ERASE_MAX_US as u64 * 1_000;
const PROGRAM_NS: u64 = device::PAGE_PROGRAM_MAX_US as u64 * 1_000;
/// A boot META update is an erase and a program (tinyboot-ch32
/// `BootMetaStore::write`); Erase pays it from idle or validating, Verify
/// always, Reset to store a rate.
const META_NS: u64 = ERASE_NS + PROGRAM_NS;
/// V006 erase and write page.
const PAGE: u64 = 256;
/// tinyboot-core `MAX_UID_LEN`: bounds a Select reply.
const MAX_UID: u64 = 16;
/// Select slots run 0..=15 units of `wait_bytes` (tinyboot-ch32
/// hal/usart/usart_common.rs:37): 16 counts per unit, each BRR passes of a
/// one-word loop at 6 HCLK, so 96 bit-times, plus <= 12 HCLK of outer loop
/// per count, 4 us per unit.
const SLOT_MAX: u64 = 15;
const SLOT_BITS: u64 = 96;
const SLOT_PASS_NS: u64 = 4_000;

fn wire_ns(bytes: u64, bps: u32) -> u64 {
    (bytes * 10 * 1_000_000_000).div_ceil(bps.into())
}

fn crc_ns(bytes: u64) -> u64 {
    bytes * CRC_NS_PER_BYTE
}

/// The CRCs of a request carrying `req` data bytes and a reply carrying
/// `rep`, each over its 10-byte header too.
fn frames_ns(req: u64, rep: u64) -> u64 {
    crc_ns(10 + req) + crc_ns(10 + rep)
}

fn window(bps: u32, reply_data: u64, device_ns: u64) -> Duration {
    let ns = wire_ns(FRAME_BYTES + reply_data, bps) + MARGIN * device_ns;
    Duration::from_micros(ns.div_ceil(1_000))
}

fn select_window(bps: u32, prefix_bytes: usize) -> Duration {
    let slot = SLOT_MAX * ((SLOT_BITS * 1_000_000_000).div_ceil(bps.into()) + SLOT_PASS_NS);
    // The slot is drawn from a CRC over the id.
    let device = frames_ns(2 + prefix_bytes as u64, MAX_UID) + crc_ns(MAX_UID) + slot;
    window(bps, MAX_UID, device)
}

fn info_window(bps: u32) -> Duration {
    let rep = size_of::<InfoData>() as u64;
    window(bps, rep, frames_ns(0, rep))
}

fn erase_window(bps: u32, byte_count: u16) -> Duration {
    let pages = u64::from(byte_count).div_ceil(PAGE);
    window(bps, 0, frames_ns(2, 0) + META_NS + pages * ERASE_NS)
}

fn write_window(bps: u32, len: usize, flags: WriteFlags) -> Duration {
    let len = len as u64;
    // A write fills at most one page per PAGE bytes, plus the flush.
    let programs = len / PAGE + 1 + u64::from(flags.contains(WriteFlags::FLUSH));
    let device = frames_ns(len, 0) + len * COPY_NS_PER_BYTE + programs * PROGRAM_NS;
    window(bps, 0, device)
}

fn verify_window(bps: u32, app_size: u32) -> Duration {
    let rep = size_of::<VerifyData>() as u64;
    window(
        bps,
        rep,
        frames_ns(0, rep) + crc_ns(app_size.into()) + META_NS,
    )
}

fn reset_window(bps: u32, flags: ResetFlags) -> Duration {
    let meta = if flags.contains(ResetFlags::BAUD) {
        META_NS
    } else {
        0
    };
    window(bps, 0, frames_ns(0, 0) + meta)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tinyboot_protocol::frame::{DEFAULT_PAYLOAD, Frame};

    /// A reply as a device sends it, reduced to the FRAME's frame
    /// (adapter-protocol sec 8.2): sync, length and CRC stripped.
    fn device_reply(
        cmd: Cmd,
        status: TbStatus,
        addr: u32,
        fill: impl FnOnce(&mut Frame),
    ) -> TbFrame {
        let mut f = Frame::<DEFAULT_PAYLOAD>::default();
        f.cmd = cmd;
        f.status = status;
        f.set_addr(addr);
        fill(&mut f);
        let mut buf = [0u8; 128];
        let mut w: &mut [u8] = &mut buf;
        f.send(&mut w).expect("fits");
        let n = 128 - w.len();
        let mut body = buf[2..8].to_vec();
        body.extend_from_slice(&buf[10..n - 2]);
        TbFrame::parse(0, &body).expect("frame body")
    }

    fn raw(f: &mut Frame, data: &[u8]) {
        let mut raw = [0u8; DEFAULT_PAYLOAD];
        raw[..data.len()].copy_from_slice(data);
        f.data.raw = raw;
        f.len = data.len() as u16;
    }

    fn reply(frames: Vec<TbFrame>, outcome: Outcome, garble: u16) -> TbReply {
        TbReply {
            frames,
            outcome,
            tick: 0,
            garble,
            trailing: false,
            laps: 0,
        }
    }

    const INFO: InfoData = InfoData {
        capacity: 58_112,
        erase_size: 256,
        boot_version: 0x0A41,
        app_version: 0xFFFF,
        mode: 0,
        boot_baud: 0xFF,
        compat: 0x1234_5678,
        max_payload: 240,
    };

    #[test]
    fn info_decodes_the_device_struct() {
        let f = device_reply(Cmd::Info, TbStatus::Ok, 0, |f| {
            f.data.info = INFO;
            f.len = InfoData::SIZE;
        });
        assert_eq!(
            check(&f, Cmd::Info, 0).and_then(info_from),
            Ok(BootInfo {
                capacity: 58_112,
                erase_size: 256,
                boot_version: 0x0A41,
                app_version: 0xFFFF,
                mode: 0,
                boot_baud: 0xFF,
                compat: 0x1234_5678,
                max_payload: 240,
            })
        );
    }

    #[test]
    fn info_decodes_each_field_at_its_wire_offset() {
        let wire: Vec<u8> = (1..=InfoData::SIZE as u8).collect();
        assert_eq!(
            info_from(&wire),
            Ok(BootInfo {
                capacity: 0x0403_0201,
                erase_size: 0x0605,
                boot_version: 0x0807,
                app_version: 0x0A09,
                mode: 0x0B,
                boot_baud: 0x0C,
                compat: 0x100F_0E0D,
                max_payload: 0x1211,
            })
        );
        assert_eq!(crc_from(&[0xEF, 0xBE, 0x00]), Ok(0xBEEF));
    }

    #[test]
    fn info_short_payload_is_an_unexpected_reply() {
        let f = device_reply(Cmd::Info, TbStatus::Ok, 0, |f| {
            f.data.info = INFO;
            f.len = InfoData::SIZE - 1;
        });
        assert_eq!(check(&f, Cmd::Info, 0).and_then(info_from), Err(SHORT_INFO));
    }

    #[test]
    fn verify_decodes_the_crc() {
        let f = device_reply(Cmd::Verify, TbStatus::Ok, 4096, |f| {
            f.data.verify = VerifyData { crc: 0xBEEF };
            f.len = 2;
        });
        assert_eq!(check(&f, Cmd::Verify, 4096).and_then(crc_from), Ok(0xBEEF));
    }

    #[test]
    fn verify_short_payload_is_an_unexpected_reply() {
        let f = device_reply(Cmd::Verify, TbStatus::Ok, 4096, |f| raw(f, &[0xEF]));
        assert_eq!(
            check(&f, Cmd::Verify, 4096).and_then(crc_from),
            Err(Error::UnexpectedReply("a 2-byte CRC"))
        );
    }

    #[test]
    fn empty_replies_check_ok() {
        for (cmd, addr) in [(Cmd::Erase, 0x400), (Cmd::Write, 0x500), (Cmd::Reset, 13)] {
            let f = device_reply(cmd, TbStatus::Ok, addr, |_| {});
            assert_eq!(check(&f, cmd, addr), Ok(&[][..]), "{cmd:?}");
        }
    }

    #[test]
    fn non_ok_status_is_a_boot_error() {
        for s in [
            TbStatus::WriteError,
            TbStatus::CrcMismatch,
            TbStatus::AddrOutOfBounds,
            TbStatus::Unsupported,
            TbStatus::PayloadOverflow,
            TbStatus::Incompatible,
        ] {
            let f = device_reply(Cmd::Erase, s, 0x400, |_| {});
            assert_eq!(check(&f, Cmd::Erase, 0x400), Err(Error::Boot(s)));
        }
    }

    #[test]
    fn unknown_status_byte_is_an_unexpected_reply() {
        let mut f = device_reply(Cmd::Erase, TbStatus::Ok, 0x400, |_| {});
        f.status = 0x08;
        assert_eq!(
            check(&f, Cmd::Erase, 0x400),
            Err(Error::UnexpectedReply(
                "a tinyboot status the protocol defines"
            ))
        );
    }

    #[test]
    fn wrong_echo_is_an_unexpected_reply() {
        let f = device_reply(Cmd::Write, TbStatus::Ok, 0x500, |_| {});
        assert_eq!(check(&f, Cmd::Erase, 0x500), Err(BAD_ECHO));
        assert_eq!(check(&f, Cmd::Write, 0x600), Err(BAD_ECHO));
    }

    #[test]
    fn expect_one_timeout_is_error_timeout() {
        let r = reply(vec![], Outcome::Timeout { slot: 0 }, 3);
        assert_eq!(only(r), Err(Error::Timeout { slot: 0 }));
    }

    #[test]
    fn select_returns_every_id_and_the_garble() {
        let a = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
        let b = [0xC0; 12];
        let frames = [a, b]
            .map(|id| device_reply(Cmd::Select, TbStatus::Ok, 0, |f| raw(f, &id)))
            .to_vec();
        assert_eq!(
            selected(reply(frames, Outcome::Complete, 7)),
            Ok(Selected {
                ids: vec![BootUid(a.to_vec()), BootUid(b.to_vec())],
                garble: 7,
            })
        );
    }

    #[test]
    fn select_reply_with_wrong_echo_is_an_unexpected_reply() {
        let f = device_reply(Cmd::Info, TbStatus::Ok, 0, |f| raw(f, &[1; 12]));
        assert_eq!(
            selected(reply(vec![f], Outcome::Complete, 0)),
            Err(BAD_ECHO)
        );
    }

    #[test]
    fn image_reads_the_tail() {
        let mut bytes = vec![0x11; 20];
        bytes.extend_from_slice(&0x1234_5678u32.to_le_bytes());
        bytes.extend_from_slice(&0x0A41u16.to_le_bytes());
        let img = Image::parse(bytes.clone()).expect("image");
        assert_eq!(
            (img.compat(), img.version(), img.bytes()),
            (0x1234_5678, 0x0A41, &bytes[..])
        );
        assert_eq!(
            Image::parse(vec![0xFF; 6]).map(|i| (i.compat(), i.version())),
            Ok((COMPAT_UNSET, 0xFFFF))
        );
    }

    #[test]
    fn image_refuses_an_elf_a_short_file_and_a_misaligned_tail() {
        let mut elf = b"\x7FELF".to_vec();
        elf.resize(26, 0);
        assert_eq!(Image::parse(elf), Err(ImageError::Elf));
        assert_eq!(
            Image::parse(vec![0; 5]),
            Err(ImageError::TooShort { len: 5 })
        );
        for len in [24, 25, 27] {
            assert_eq!(
                Image::parse(vec![0; len]),
                Err(ImageError::Misaligned { len })
            );
        }
    }

    const K500: u32 = 500_000;
    const M3: u32 = 3_000_000;

    fn us(us: u64) -> Duration {
        Duration::from_micros(us)
    }

    // Device time by hand: CRCs at 3 us per byte over header + data each
    // way, then the command's own work; doubled; plus 10 bits per reply
    // byte, 20 us at 500k and 3.33 us at 3M.

    #[test]
    fn info_window_by_hand() {
        // CRC (10 + 0) + (10 + 18) = 114 us; reply 30 B.
        assert_eq!(info_window(K500), us(228 + 600));
        assert_eq!(info_window(M3), us(228 + 100));
    }

    #[test]
    fn select_window_by_hand() {
        // A full 12-byte prefix: CRC (10 + 14) + (10 + 16) + id hash 16 =
        // 198 us; 15 slot units of 96 bit-times + 4 us; reply 28 B.
        // 500k: 198 + 15 x 196 = 3138 us.
        assert_eq!(select_window(K500, 12), us(2 * 3138 + 560));
        // 3M: 198 + 15 x 36 = 738 us; reply 93.33 us, rounded up.
        assert_eq!(select_window(M3, 12), us(2 * 738 + 94));
    }

    #[test]
    fn erase_window_by_hand() {
        // One page: CRC (10 + 2) + 10 = 66 us, META 5 ms, page erase 3 ms.
        assert_eq!(erase_window(K500, 256), us(2 * 8066 + 240));
        assert_eq!(erase_window(M3, 256), us(2 * 8066 + 40));
    }

    #[test]
    fn write_window_by_hand() {
        // 240 B: CRC (10 + 240) + 10 = 780 us, copy 168 us, then one
        // program, or two with the flush.
        let flush = 780 + 168 + 4000;
        let plain = 780 + 168 + 2000;
        assert_eq!(
            write_window(K500, 240, WriteFlags::FLUSH),
            us(2 * flush + 240)
        );
        assert_eq!(write_window(M3, 240, WriteFlags::FLUSH), us(2 * flush + 40));
        assert_eq!(
            write_window(K500, 240, WriteFlags::empty()),
            us(2 * plain + 240)
        );
        assert_eq!(
            write_window(M3, 240, WriteFlags::empty()),
            us(2 * plain + 40)
        );
    }

    #[test]
    fn verify_window_by_hand() {
        // 4096 B: CRC (10 + 0) + (10 + 2) = 66 us, app CRC 12288 us,
        // META 5 ms; reply 14 B, 46.67 us at 3M rounded up.
        let device = 66 + 12_288 + 5000;
        assert_eq!(verify_window(K500, 4096), us(2 * device + 280));
        assert_eq!(verify_window(M3, 4096), us(2 * device + 47));
    }

    #[test]
    fn reset_window_by_hand() {
        // CRC 10 + 10 = 60 us, plus META 5 ms to store a rate.
        assert_eq!(reset_window(K500, ResetFlags::BOOTLOADER), us(2 * 60 + 240));
        assert_eq!(reset_window(M3, ResetFlags::BOOTLOADER), us(2 * 60 + 40));
        let baud = ResetFlags::BOOTLOADER | ResetFlags::BAUD;
        assert_eq!(reset_window(K500, baud), us(2 * 5060 + 240));
        assert_eq!(reset_window(M3, baud), us(2 * 5060 + 40));
    }
}

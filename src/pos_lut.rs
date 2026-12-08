//! Position table, the host half of the firmware's `pos_lut` module: the
//! 256-point table behind the CONTROL window (`pos_lut_page`, `pos_lut_cmd`,
//! `pos_lut_points`, `pos_lut_state`), STOREd a page at a time, COMMITted as
//! one, FETCHed back. The window fields come from the descriptor. The grid,
//! the page size and the state and command values come from
//! `osc_servo_abi::pos_lut`.

use std::fmt;
use std::time::Duration;

use osc_protocol::wire::Id;

use crate::client::Client;
use crate::descriptor::{Descriptor, Field};
use crate::error::Error;
use crate::pipe::Pipe;

/// How long the client waits for the servo to judge a table after a
/// COMMIT's reply. The servo judges it in its main loop, after the reply.
pub const VERDICT_WAIT: Duration = Duration::from_millis(20);
/// How often the client reads `pos_lut_state` while it waits for the
/// verdict.
pub const VERDICT_TICK: Duration = Duration::from_millis(1);
const VERDICT_TRIES: u32 = (VERDICT_WAIT.as_millis() / VERDICT_TICK.as_millis()) as u32;

pub use osc_servo_abi::pos_lut::{INTERVALS, PAGE_POINTS, PAGES, cmd};
/// Raw counts per interval.
pub const GRID: u16 = osc_servo_abi::pos_lut::GRID as u16;

/// `pos_lut_state` values.
pub mod state {
    pub use osc_servo_abi::pos_lut::state::{
        IDENTITY, LIVE, LOADING, REJECT_ENDS, REJECT_SHAPE, REJECT_TORQUE, name,
    };
}

/// Why a table did not go live.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum LutError {
    /// `torque_enable` is on: the servo refuses STORE and COMMIT, so the
    /// host never sends them.
    TorqueOn,
    /// The servo refused STORE or COMMIT under torque (it came on mid-write).
    RejectTorque,
    /// A nonzero point at or beyond a stop: the stops must map to themselves.
    RejectEnds,
    /// An interval with local gain outside `[1/16, 16)` of nominal.
    RejectShape,
    /// Still LOADING after [`VERDICT_WAIT`]. The servo has not judged the
    /// COMMIT yet.
    Pending,
    /// `pos_lut_state` after COMMIT is none of the above, and not the state
    /// the points give (IDENTITY for all-zero points, LIVE otherwise).
    State(u8),
    /// The page FETCHed back differs from the page STOREd.
    Readback {
        /// The page that differs.
        page: u8,
    },
}

impl fmt::Display for LutError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LutError::TorqueOn => write!(f, "torque is on; the lut is written with torque off"),
            LutError::RejectTorque => write!(f, "servo refused the lut: torque came on"),
            LutError::RejectEnds => write!(
                f,
                "servo refused the lut: a nonzero point at or beyond a stop (REJECT_ENDS)"
            ),
            LutError::RejectShape => write!(
                f,
                "servo refused the lut: an interval is not monotone or gains over 16x (REJECT_SHAPE)"
            ),
            LutError::Pending => write!(f, "servo has not judged the lut (LOADING after COMMIT)"),
            LutError::State(s) => write!(f, "pos_lut_state {s} after COMMIT"),
            LutError::Readback { page } => write!(f, "lut page {page} read back differently"),
        }
    }
}

impl std::error::Error for LutError {}

/// The position table as the servo holds it, and its state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PosLut {
    /// The `pos_lut_state` value (see [`state`]).
    pub state: u8,
    /// The points, one per interval of the grid.
    pub points: [i16; INTERVALS],
}

impl PosLut {
    /// Whether the servo applies the table (state LIVE).
    pub fn live(&self) -> bool {
        self.state == state::LIVE
    }

    /// The name of the state, or `None` for a value the crate does not
    /// know.
    pub fn state_name(&self) -> Option<&'static str> {
        state::name(self.state)
    }

    /// The points the servo applies: `Some` while LIVE, `None` when it runs
    /// the identity.
    pub fn effective(&self) -> Option<&[i16; INTERVALS]> {
        self.live().then_some(&self.points)
    }
}

impl<P: Pipe> Client<P> {
    /// Reads the table of `id` as the servo holds it, whatever its state.
    /// Each page takes a WRITE of the FETCH command and a READ. The fields
    /// come from `d`.
    pub async fn pos_lut(&mut self, id: Id, d: &Descriptor) -> Result<PosLut, Error> {
        let w = Window::resolve(d)?;
        let mut lut = PosLut {
            state: state::IDENTITY,
            points: [0; INTERVALS],
        };
        for page in 0..PAGES {
            let (points, state) = fetch(self, id, &w, page as u8).await?;
            lut.points[page * PAGE_POINTS..][..PAGE_POINTS].copy_from_slice(&points);
            lut.state = state;
        }
        Ok(lut)
    }

    /// Reads the `pos_lut_state` of `id` (see [`state`]).
    pub async fn pos_lut_state(&mut self, id: Id, d: &Descriptor) -> Result<u8, Error> {
        let w = Window::resolve(d)?;
        read_state(self, id, &w).await
    }

    /// The points the servo applies now: `Some` only while LIVE. It reads the
    /// state first, so a servo on the identity costs no page FETCH.
    pub async fn pos_lut_effective(
        &mut self,
        id: Id,
        d: &Descriptor,
    ) -> Result<Option<[i16; INTERVALS]>, Error> {
        if self.pos_lut_state(id, d).await? != state::LIVE {
            return Ok(None);
        }
        let lut = self.pos_lut(id, d).await?;
        Ok(lut.effective().copied())
    }

    /// Writes `points` as the table of `id`. It STOREs every page, COMMITs,
    /// then FETCHes every page back. On `Ok` the table is LIVE, or IDENTITY
    /// when every point is 0, and point for point what was sent. Otherwise
    /// [`Error::Lut`] says why not. Torque must be off. The client reads
    /// `torque_enable` before it sends anything and refuses as
    /// [`LutError::TorqueOn`]. The servo reads unsaved after it until a SAVE.
    pub async fn pos_lut_write(
        &mut self,
        id: Id,
        d: &Descriptor,
        points: &[i16; INTERVALS],
    ) -> Result<(), Error> {
        let w = Window::resolve(d)?;
        torque_off(self, id, d).await?;
        for page in 0..PAGES {
            let k = &points[page * PAGE_POINTS..][..PAGE_POINTS];
            command(self, id, &w, page as u8, cmd::STORE, Some(k)).await?;
        }
        let landed = if points.iter().all(|&k| k == 0) {
            state::IDENTITY
        } else {
            state::LIVE
        };
        match commit(self, id, &w).await? {
            s if s == landed => {}
            state::LOADING => return Err(Error::Lut(LutError::Pending)),
            state::REJECT_TORQUE => return Err(Error::Lut(LutError::RejectTorque)),
            state::REJECT_ENDS => return Err(Error::Lut(LutError::RejectEnds)),
            state::REJECT_SHAPE => return Err(Error::Lut(LutError::RejectShape)),
            other => return Err(Error::Lut(LutError::State(other))),
        }
        for page in 0..PAGES {
            let (back, _) = fetch(self, id, &w, page as u8).await?;
            if back != points[page * PAGE_POINTS..][..PAGE_POINTS] {
                return Err(Error::Lut(LutError::Readback { page: page as u8 }));
            }
        }
        Ok(())
    }

    /// Returns the table of `id` to IDENTITY with a [`Self::pos_lut_write`]
    /// of all-zero points.
    pub async fn pos_lut_clear(&mut self, id: Id, d: &Descriptor) -> Result<(), Error> {
        self.pos_lut_write(id, d, &[0; INTERVALS]).await
    }

    /// COMMITs the table the servo already holds and returns `pos_lut_state`
    /// after it: LIVE, or the REJECT that says why the servo now runs the
    /// identity. The servo checks a table only at COMMIT and at boot. After
    /// the stops move under a LIVE table, a recommit checks it against the
    /// new stops at once and not at the next boot. Torque must be off, as
    /// for [`Self::pos_lut_write`].
    pub async fn pos_lut_recommit(&mut self, id: Id, d: &Descriptor) -> Result<u8, Error> {
        let w = Window::resolve(d)?;
        torque_off(self, id, d).await?;
        commit(self, id, &w).await
    }
}

/// The window's fields, contiguous so one WRITE carries page, command and
/// points and one READ returns points and state.
struct Window<'a> {
    page: &'a Field,
    points: &'a Field,
    state: &'a Field,
    /// Points and state: the one READ's length.
    read_len: u16,
}

impl<'a> Window<'a> {
    fn resolve(d: &'a Descriptor) -> Result<Self, Error> {
        let field = |name: &str| {
            d.field(name)
                .ok_or_else(|| Error::Descriptor(format!("no {name} in {}", d.model)))
        };
        let (page, points, state) = (
            field("pos_lut_page")?,
            field("pos_lut_points")?,
            field("pos_lut_state")?,
        );
        let cmd = field("pos_lut_cmd")?;
        let end = |f: &Field| f.addr.checked_add(f.width);
        match points.width.checked_add(state.width) {
            Some(read_len)
                if Some(cmd.addr) == end(page)
                    && Some(points.addr) == end(cmd)
                    && Some(state.addr) == end(points)
                    && end(state).is_some()
                    && points.width as usize == 2 * PAGE_POINTS =>
            {
                Ok(Window {
                    page,
                    points,
                    state,
                    read_len,
                })
            }
            _ => Err(Error::Descriptor(format!(
                "{}: lut window is not page, cmd, {PAGE_POINTS} points, state in a row",
                d.model
            ))),
        }
    }
}

/// One committed window write: page and command, plus the page's points
/// for STORE.
async fn command<P: Pipe>(
    c: &mut Client<P>,
    id: Id,
    w: &Window<'_>,
    page: u8,
    cmd: u8,
    points: Option<&[i16]>,
) -> Result<(), Error> {
    let mut b = vec![page, cmd];
    if let Some(k) = points {
        for c in k {
            b.extend_from_slice(&c.to_le_bytes());
        }
    }
    c.write(id, w.page.addr, &b).await
}

/// FETCH one page and read it back with the state behind it.
async fn fetch<P: Pipe>(
    c: &mut Client<P>,
    id: Id,
    w: &Window<'_>,
    page: u8,
) -> Result<([i16; PAGE_POINTS], u8), Error> {
    command(c, id, w, page, cmd::FETCH, None).await?;
    let b = c.read(id, w.points.addr, w.read_len).await?;
    if b.len() < 2 * PAGE_POINTS + 1 {
        return Err(Error::UnexpectedReply("a whole position table page"));
    }
    let mut points = [0i16; PAGE_POINTS];
    for (k, pair) in points.iter_mut().zip(b.as_chunks::<2>().0) {
        *k = i16::from_le_bytes(*pair);
    }
    Ok((points, b[2 * PAGE_POINTS]))
}

async fn read_state<P: Pipe>(c: &mut Client<P>, id: Id, w: &Window<'_>) -> Result<u8, Error> {
    let b = c.read(id, w.state.addr, w.state.width).await?;
    b.first()
        .copied()
        .ok_or(Error::UnexpectedReply("a pos_lut_state byte"))
}

/// COMMIT, then the verdict: the servo judges the array in its main loop
/// after the reply, so `pos_lut_state` reads LOADING until it lands. Returns
/// the first state past LOADING, or LOADING itself after the wait.
async fn commit<P: Pipe>(c: &mut Client<P>, id: Id, w: &Window<'_>) -> Result<u8, Error> {
    command(c, id, w, 0, cmd::COMMIT, None).await?;
    let mut s = state::LOADING;
    for _ in 0..VERDICT_TRIES {
        s = read_state(c, id, w).await?;
        if s != state::LOADING {
            break;
        }
        c.pause(VERDICT_TICK).await;
    }
    Ok(s)
}

/// STORE and COMMIT are refused under torque, and from LIVE the refusal
/// leaves the state standing, so a readback would say nothing: check first.
async fn torque_off<P: Pipe>(c: &mut Client<P>, id: Id, d: &Descriptor) -> Result<(), Error> {
    let torque = d
        .field("torque_enable")
        .ok_or_else(|| Error::Descriptor(format!("no torque_enable in {}", d.model)))?;
    let b = c.read(id, torque.addr, torque.width).await?;
    if b.first().is_some_and(|&on| on != 0) {
        return Err(Error::Lut(LutError::TorqueOn));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn states_name_themselves() {
        for s in 0..6 {
            assert!(state::name(s).is_some(), "{s}");
        }
        assert_eq!(state::name(state::LIVE), Some("LIVE"));
        assert_eq!(state::name(6), None);
        let lut = PosLut {
            state: state::LOADING,
            points: [1; INTERVALS],
        };
        assert!(!lut.live());
        assert_eq!(lut.effective(), None);
        let lut = PosLut {
            state: state::LIVE,
            ..lut
        };
        assert_eq!(lut.effective(), Some(&[1; INTERVALS]));
    }

    #[test]
    fn window_must_be_contiguous() {
        const SPEC: &str = r#"{
            "format": 2, "model": "osc-servo", "class": "servo", "model_number": 257,
            "firmware_major": 0, "firmware_minor": 1, "table_size": 1024,
            "generator": "test",
            "fields": [
                {"name": "pos_lut_page", "addr": 412, "width": 1, "access": "rw", "kind": "uint"},
                {"name": "pos_lut_cmd", "addr": 413, "width": 1, "access": "rw", "kind": "uint"},
                {"name": "pos_lut_points", "addr": 414, "width": 64, "access": "rw", "kind": "bytes"},
                {"name": "pos_lut_state", "addr": 478, "width": 1, "access": "ro", "kind": "uint"}
            ]
        }"#;
        let d = Descriptor::parse(SPEC).unwrap();
        assert!(Window::resolve(&d).is_ok());
        let d = Descriptor::parse(&SPEC.replacen("\"addr\": 478", "\"addr\": 479", 1)).unwrap();
        assert!(matches!(Window::resolve(&d), Err(Error::Descriptor(_))));
        let d = Descriptor::parse(&SPEC.replacen("\"width\": 64", "\"width\": 32", 1)).unwrap();
        assert!(matches!(Window::resolve(&d), Err(Error::Descriptor(_))));
        let d = Descriptor::parse(&SPEC.replacen("pos_lut_state", "pos_lut_stat", 1)).unwrap();
        assert!(
            matches!(Window::resolve(&d), Err(Error::Descriptor(m)) if m.contains("pos_lut_state"))
        );
    }

    /// A descriptor built by hand skips `parse`'s checks.
    #[test]
    fn a_window_past_the_address_space_is_refused() {
        const SPEC: &str = r#"{
            "format": 2, "model": "osc-servo", "model_number": 257,
            "firmware_major": 0, "firmware_minor": 1, "table_size": 1024,
            "fields": [
                {"name": "pos_lut_page", "addr": 412, "width": 1, "access": "rw", "kind": "uint"},
                {"name": "pos_lut_cmd", "addr": 413, "width": 1, "access": "rw", "kind": "uint"},
                {"name": "pos_lut_points", "addr": 414, "width": 64, "access": "rw", "kind": "bytes"},
                {"name": "pos_lut_state", "addr": 478, "width": 1, "access": "ro", "kind": "uint"}
            ]
        }"#;
        let edit = |name: &str, f: fn(&mut Field)| {
            let mut d = Descriptor::parse(SPEC).unwrap();
            d.fields.iter_mut().filter(|x| x.name == name).for_each(f);
            d
        };
        let d = edit("pos_lut_page", |f| f.addr = u16::MAX);
        assert!(matches!(Window::resolve(&d), Err(Error::Descriptor(_))));
        let d = edit("pos_lut_state", |f| f.width = u16::MAX);
        assert!(matches!(Window::resolve(&d), Err(Error::Descriptor(_))));
    }
}

//! Stored state and refused modes, the host half of the servo's
//! `status_flags` store bits and its `refused_modes`: which persisted images
//! boot did not load, whether the table in RAM changed since SAVE, and which
//! modes the servo refuses on the constants it holds. The store bits are
//! information and refuse nothing. Only the mode check refuses a mode, and
//! it latches `fault::CONFIG` when a refused mode is asked for. Bits and
//! codes are the table's (`StatusFlags`, `ModeSet`, `FaultCode`). The texts
//! are what an operator sees.

use osc_protocol::wire::Id;
use osc_servo_abi::table;

use crate::client::Client;
use crate::descriptor::Descriptor;
use crate::error::Error;
use crate::pipe::Pipe;

use osc_servo_abi::table::telemetry::StatusFlags;

/// `status_flags` bit: a persisted byte was written since boot or the last
/// SAVE, even with the value already there.
pub const UNSAVED: u8 = StatusFlags::UNSAVED.bits();
/// `status_flags` bit: boot loaded no CONFIG image, so the defaults run.
pub const CONFIG_DEFAULTS: u8 = StatusFlags::CONFIG_DEFAULTS.bits();
/// `status_flags` bit: boot loaded no CALIB image, so the defaults run.
pub const CALIB_DEFAULTS: u8 = StatusFlags::CALIB_DEFAULTS.bits();
/// The `status_flags` bits a successful SAVE clears.
pub const SAVE_CLEARS: u8 = StatusFlags::SAVE_CLEARS.bits();

/// `fault_code`: the servo's latched fault kinds, as the byte a read
/// returns.
pub mod fault {
    use osc_servo_abi::table::telemetry::FaultCode;

    /// No fault latched since the acknowledgement.
    pub const NONE: u8 = FaultCode::None as u8;
    /// Overcurrent.
    pub const OVER_CURRENT: u8 = FaultCode::OverCurrent as u8;
    /// Overtemperature.
    pub const OVER_TEMP: u8 = FaultCode::OverTemp as u8;
    /// Stall.
    pub const STALL: u8 = FaultCode::Stall as u8;
    /// Position error.
    pub const POSITION_ERROR: u8 = FaultCode::PositionError as u8;
    /// Sensor fault.
    pub const SENSOR: u8 = FaultCode::Sensor as u8;
    /// A mode the servo refuses was asked for. Ke, the current cap or the
    /// speed ceiling is unset.
    pub const CONFIG: u8 = FaultCode::Config as u8;
    /// The bus fell silent under torque for `bus_deadman_ticks`.
    pub const DEADMAN: u8 = FaultCode::Deadman as u8;

    /// The name of `code`, or `None` for a code the crate does not know.
    pub fn name(code: u8) -> Option<&'static str> {
        Some(match FaultCode::from_u8(code)? {
            FaultCode::None => "none",
            FaultCode::OverCurrent => "over_current",
            FaultCode::OverTemp => "over_temp",
            FaultCode::Stall => "stall",
            FaultCode::PositionError => "position_error",
            FaultCode::Sensor => "sensor",
            FaultCode::Config => "config",
            FaultCode::Deadman => "deadman",
        })
    }
}

/// The operator line for an image on its defaults: whichever it is, and
/// whatever the cause (blank, unreadable or another layout), the action is
/// the same. The line names no tool; a command-line consumer adds its own
/// command.
pub const DEFAULTS: &str = "settings not identified (defaults); the servo needs an identification";

/// The operator line for unsaved changes.
pub const NOT_SAVED: &str = "changes not saved: a reboot loses them";

/// The operator line for a refused mode, which the servo refuses on a
/// constant it cannot run on. Like [`DEFAULTS`], it names no tool.
pub const REFUSED: &str = "closed mode refused: Ke, the current cap or the speed ceiling is 0, unset; the servo needs an identification";

/// The stored state and the refused modes of one servo, as
/// [`Client::store_state`] reads them.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct StoreState {
    /// `status_flags`, whole.
    pub status: u8,
    /// `refused_modes`: bit `mode` set refuses that mode.
    pub refused: u8,
    /// `fault_code`: the fault that latched last (see [`fault`]).
    pub fault_code: u8,
    /// The refused modes by the descriptor's `mode` names, lowest first.
    pub refused_modes: Vec<String>,
}

impl StoreState {
    /// Whether a persisted byte was written since boot or the last SAVE, so
    /// that a reboot can load other values.
    pub fn unsaved(&self) -> bool {
        self.status & UNSAVED != 0
    }

    /// The images on their defaults, by name.
    pub fn defaults(&self) -> Vec<&'static str> {
        [(CONFIG_DEFAULTS, "CONFIG"), (CALIB_DEFAULTS, "CALIB")]
            .into_iter()
            .filter(|&(bit, _)| self.status & bit != 0)
            .map(|(_, name)| name)
            .collect()
    }

    /// Both images loaded.
    pub fn loaded(&self) -> bool {
        self.status & (CONFIG_DEFAULTS | CALIB_DEFAULTS) == 0
    }

    /// The settings word: `loaded`, or `defaults: CONFIG, CALIB` naming
    /// each image on its defaults.
    pub fn settings(&self) -> String {
        match self.defaults().as_slice() {
            [] => "loaded".into(),
            names => format!("defaults: {}", names.join(", ")),
        }
    }

    /// Whether the servo refuses `mode` (its `mode` value) now.
    pub fn refuses(&self, mode: u8) -> bool {
        mode < 8 && self.refused >> mode & 1 != 0
    }

    /// The refused modes, joined, or `none`.
    pub fn refused_said(&self) -> String {
        if self.refused_modes.is_empty() {
            "none".into()
        } else {
            self.refused_modes.join(", ")
        }
    }

    /// The operator lines, most urgent first: a refusal (latched or
    /// standing), the defaults, unsaved changes. Empty when nothing needs
    /// doing.
    pub fn messages(&self) -> Vec<&'static str> {
        let mut out = Vec::new();
        if self.fault_code == fault::CONFIG || self.refused != 0 {
            out.push(REFUSED);
        }
        if !self.loaded() {
            out.push(DEFAULTS);
        }
        if self.unsaved() {
            out.push(NOT_SAVED);
        }
        out
    }
}

/// The refused mode names in `refused`, through the descriptor's `mode`
/// variants (`mode N` for one it does not name).
pub fn mode_names(refused: u8, d: &Descriptor) -> Vec<String> {
    let mode = d.field("mode");
    (0..8u8)
        .filter(|m| refused >> m & 1 != 0)
        .map(|m| {
            mode.and_then(|f| f.variant(m))
                .map_or_else(|| format!("mode {m}"), |v| v.name.clone())
        })
        .collect()
}

impl<P: Pipe> Client<P> {
    /// Reads the stored state of `id` in one span from `status_flags` to the
    /// end of the `refused_modes` and `fault_code` fields of `d`. It checks
    /// the layout first ([`Client::check_layout`], which can send a PING).
    pub async fn store_state(&mut self, id: Id, d: &Descriptor) -> Result<StoreState, Error> {
        self.check_layout(id).await?;
        let refused = field(d, "refused_modes")?;
        let code = field(d, "fault_code")?;
        let end = |f: &crate::descriptor::Field| {
            f.addr.checked_add(f.width).ok_or_else(|| {
                Error::Descriptor(format!("{} in {} ends past 0xFFFF", f.name, d.model))
            })
        };
        let lo = table::addr::telemetry::common::STATUS_FLAGS;
        let hi = end(refused)?.max(end(code)?);
        let b = self.read_span(id, lo, hi).await?;
        let at = |f: &str, addr: u16| {
            addr.checked_sub(lo)
                .and_then(|i| b.get(i as usize))
                .copied()
                .ok_or_else(|| {
                    Error::Descriptor(format!("{f} in {} lies below status_flags", d.model))
                })
        };
        let refused = at(&refused.name, refused.addr)?;
        Ok(StoreState {
            status: at("status_flags", lo)?,
            refused,
            fault_code: at(&code.name, code.addr)?,
            refused_modes: mode_names(refused, d),
        })
    }
}

fn field<'a>(d: &'a Descriptor, name: &str) -> Result<&'a crate::descriptor::Field, Error> {
    d.field(name)
        .ok_or_else(|| Error::Descriptor(format!("no {name} in {}", d.model)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state(status: u8, refused: u8, fault_code: u8) -> StoreState {
        StoreState {
            status,
            refused,
            fault_code,
            refused_modes: Vec::new(),
        }
    }

    #[test]
    fn settings_name_each_image_on_its_defaults() {
        assert_eq!(state(0, 0, 0).settings(), "loaded");
        assert_eq!(state(UNSAVED, 0, 0).settings(), "loaded");
        assert_eq!(state(CALIB_DEFAULTS, 0, 0).settings(), "defaults: CALIB");
        assert_eq!(
            state(CONFIG_DEFAULTS | CALIB_DEFAULTS, 0, 0).settings(),
            "defaults: CONFIG, CALIB"
        );
        assert!(state(UNSAVED, 0, 0).unsaved());
        assert!(!state(CONFIG_DEFAULTS, 0, 0).unsaved());
    }

    #[test]
    fn messages_lead_with_the_refusal() {
        assert!(state(0, 0, fault::NONE).messages().is_empty());
        assert_eq!(state(UNSAVED, 0, 0).messages(), [NOT_SAVED]);
        assert_eq!(
            state(CONFIG_DEFAULTS | UNSAVED, 0b1100, 0).messages(),
            [REFUSED, DEFAULTS, NOT_SAVED]
        );
        assert_eq!(state(0, 0, fault::CONFIG).messages(), [REFUSED]);
        assert!(state(0, 0b1100, 0).refuses(3));
        assert!(!state(0, 0b1100, 0).refuses(0));
        assert!(!state(0, 0xFF, 0).refuses(9));
        assert_eq!(fault::name(fault::CONFIG), Some("config"));
        assert_eq!(fault::name(fault::DEADMAN), Some("deadman"));
        assert_eq!(fault::name(6), None, "code 6 (undervolt) is gone");
        assert_eq!(fault::name(8), None);
    }

    #[test]
    fn save_clears_unsaved_and_both_store_bits() {
        assert_eq!(SAVE_CLEARS, UNSAVED | CONFIG_DEFAULTS | CALIB_DEFAULTS);
        assert_eq!(SAVE_CLEARS, 0b111);
    }

    /// The servo's refusals are at the modes' bits of `refused_modes`.
    #[cfg(feature = "fake-adapter")]
    #[test]
    fn the_belts_bits_are_the_modes() {
        use osc_servo_abi::table::control::Mode;
        use osc_servo_abi::table::telemetry::ModeSet;
        use osc_servo_core::kernel::belt;
        assert_eq!(
            belt::KE_UNSET,
            ModeSet::of(Mode::Velocity) | ModeSet::of(Mode::Position)
        );
        assert_eq!(
            belt::LIMITS_UNSET,
            belt::KE_UNSET | ModeSet::of(Mode::Current)
        );
        assert_eq!((fault::CONFIG, fault::DEADMAN), (7, 9));
    }
}

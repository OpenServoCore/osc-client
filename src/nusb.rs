//! USB bulk backend over nusb (pure rust, no libusb): the adapter's vendor
//! interface, IF0 of 1209:0001 with class ff/4f/00 (adapter-protocol
//! sec 11).

use std::time::Duration;

use nusb::transfer::{Control, ControlType, Queue, Recipient, RequestBuffer, TransferError};
use osc_adapter_protocol::usb::{EP_IN, EP_OUT, OPEN_SESSION};

use crate::pipe::{
    INTERFACE, INTERFACE_CLASS, INTERFACE_PROTOCOL, INTERFACE_SUBCLASS, OLD_ADAPTER, PID, Pipe,
    PipeError, VID,
};

// Each IN transfer completes on a short packet, so it carries one record
// (~200 B at TEL rates), not IN_CAP: the queue holds IN_DEPTH records, about
// 0.8 ms each. 128 cover a ~100 ms client stall; past that the adapter's TX
// queue fills and its UART RX ring laps (one lap = 1024 B of frames lost).
const IN_CAP: usize = 4096;
const IN_DEPTH: usize = 128;

/// A [`Pipe`] to one adapter over USB bulk transfers. Opening one opens a
/// new session (adapter-protocol sec 11.3), which drops whatever an earlier
/// client left queued.
pub struct NusbPipe {
    interface: nusb::Interface,
    rx: Queue<RequestBuffer>,
}

/// An adapter on the bus, as [`NusbPipe::list`] finds it: what tells two
/// adapters apart.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct AdapterPort {
    /// The USB serial number, the name [`NusbPipe::open_serial`] takes;
    /// none when the device reports none.
    pub serial: Option<String>,
    /// The USB bus number.
    pub bus: u8,
    /// The device address on that bus. It changes when the adapter is
    /// plugged in again.
    pub address: u8,
    /// The USB link speed: `low`, `full`, `high`, `super`, `super+` or
    /// `other`; none when the system does not report it.
    pub speed: Option<&'static str>,
}

impl NusbPipe {
    /// Find and claim the first adapter on the bus. The adapter uses the
    /// shared test USB ID 1209:0001, which other devices also use, so the
    /// interface class decides (adapter-protocol sec 11.1).
    pub fn open() -> Result<Self, PipeError> {
        let mut skipped = None;
        for found in candidates()? {
            match found {
                Ok((_, device)) => return claim(device),
                Err(why) => skipped = Some(why),
            }
        }
        Err(PipeError::Io(match skipped {
            Some(why) => format!("no OSC adapter on the bus: {VID:04x}:{PID:04x} {why}"),
            None => format!("no OSC adapter ({VID:04x}:{PID:04x}) on the bus"),
        }))
    }

    /// Every adapter on the bus, found by the same test as [`open`](Self::open).
    /// Nothing is claimed. A device that the system does not let the program
    /// open is not listed.
    pub fn list() -> Result<Vec<AdapterPort>, PipeError> {
        Ok(candidates()?
            .filter_map(Result::ok)
            .map(|(info, _)| AdapterPort {
                serial: info.serial_number().map(String::from),
                bus: info.bus_number(),
                address: info.device_address(),
                speed: info.speed().map(speed_name),
            })
            .collect())
    }

    /// Find and claim the one adapter whose USB serial number is `serial`.
    /// None is an error that lists the serial numbers on the bus, and so are
    /// several alike.
    pub fn open_serial(serial: &str) -> Result<Self, PipeError> {
        let mut skipped = None;
        let mut found = Vec::new();
        for candidate in candidates()? {
            match candidate {
                Ok(adapter) => found.push(adapter),
                Err(why) => skipped = Some(why),
            }
        }
        match pick(found, |(info, _)| info.serial_number(), serial) {
            Ok((_, device)) => claim(device),
            // A device that cannot be opened may be the one asked for.
            Err(PipeError::Io(e)) => Err(PipeError::Io(match skipped {
                Some(why) => format!("{e}; a device on {VID:04x}:{PID:04x} was skipped: {why}"),
                None => e,
            })),
            Err(e) => Err(e),
        }
    }
}

/// The devices on the adapter's IDs, each opened and tested: the adapter,
/// or why it is not one.
fn candidates()
-> Result<impl Iterator<Item = Result<(nusb::DeviceInfo, nusb::Device), String>>, PipeError> {
    Ok(nusb::list_devices()
        .map_err(|e| PipeError::Io(e.to_string()))?
        .filter(|d| d.vendor_id() == VID && d.product_id() == PID)
        .map(|info| match info.open() {
            Ok(d) if speaks_the_protocol(&d) => Ok((info, d)),
            Ok(_) => Err(NOT_AN_ADAPTER.to_string()),
            Err(e) => Err(e.to_string()),
        }))
}

/// The one adapter of `found` whose serial number is `serial`.
fn pick<T>(
    found: Vec<T>,
    serial_of: impl Fn(&T) -> Option<&str>,
    serial: &str,
) -> Result<T, PipeError> {
    let seen: Vec<&str> = found
        .iter()
        .map(|t| serial_of(t).unwrap_or("(no serial number)"))
        .collect();
    let seen = if seen.is_empty() {
        "none".to_string()
    } else {
        seen.join(", ")
    };
    let mut hits = found.into_iter().filter(|t| serial_of(t) == Some(serial));
    match (hits.next(), hits.next()) {
        (Some(t), None) => Ok(t),
        (None, _) => Err(PipeError::Io(format!(
            "no OSC adapter with serial number {serial} on the bus; adapters seen: {seen}"
        ))),
        (Some(_), Some(_)) => Err(PipeError::Io(format!(
            "several OSC adapters have serial number {serial}; adapters seen: {seen}"
        ))),
    }
}

fn claim(device: nusb::Device) -> Result<NusbPipe, PipeError> {
    let io = |e: String| PipeError::Io(e);
    // Vendor-class device: no OS driver configures it, so the pipe selects
    // configuration 1 before it claims the interface. WinUSB selects it on
    // its own and refuses the call. A refusal here is a dead or busy device.
    #[cfg(not(windows))]
    device
        .set_configuration(1)
        .map_err(|e| io(format!("set_configuration(1): {e}")))?;
    let interface = device
        .claim_interface(INTERFACE)
        .map_err(|e| io(e.to_string()))?;
    open_session(&interface)?;
    let mut rx = interface.bulk_in_queue(EP_IN);
    while rx.pending() < IN_DEPTH {
        rx.submit(RequestBuffer::new(IN_CAP));
    }
    Ok(NusbPipe { interface, rx })
}

fn speed_name(s: nusb::Speed) -> &'static str {
    match s {
        nusb::Speed::Low => "low",
        nusb::Speed::Full => "full",
        nusb::Speed::High => "high",
        nusb::Speed::Super => "super",
        nusb::Speed::SuperPlus => "super+",
        _ => "other",
    }
}

impl Pipe for NusbPipe {
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        self.interface
            .bulk_out(EP_OUT, bytes.to_vec())
            .await
            .into_result()
            .map_err(|e| transfer_error(EP_OUT, e))?;
        Ok(())
    }

    async fn recv(&mut self) -> Result<Vec<u8>, PipeError> {
        let done = self.rx.next_complete().await;
        self.rx.submit(RequestBuffer::new(IN_CAP));
        done.into_result().map_err(|e| transfer_error(EP_IN, e))
    }
}

const NOT_AN_ADAPTER: &str = "has no interface of class ff/4f/00: an adapter with older \
     firmware, or another device on the shared test PID";

/// Whether a configuration of `d` has the protocol's interface. The
/// descriptors are read from the device, as the listing lacks them on
/// Windows for a device bound to WinUSB whole.
fn speaks_the_protocol(d: &nusb::Device) -> bool {
    d.configurations().any(|c| has_the_interface(&c))
}

fn has_the_interface(c: &nusb::descriptors::Configuration) -> bool {
    c.interface_alt_settings().any(|a| {
        (a.interface_number(), a.class(), a.subclass(), a.protocol())
            == (
                INTERFACE,
                INTERFACE_CLASS,
                INTERFACE_SUBCLASS,
                INTERFACE_PROTOCOL,
            )
    })
}

/// Before any bulk traffic: a previous client may have left records queued
/// (adapter-protocol sec 11.3).
fn open_session(interface: &nusb::Interface) -> Result<(), PipeError> {
    let control = Control {
        control_type: ControlType::Vendor,
        recipient: Recipient::Interface,
        request: OPEN_SESSION,
        value: 0,
        index: 0,
    };
    match interface.control_out_blocking(control, &[], Duration::from_secs(1)) {
        Ok(_) => Ok(()),
        Err(TransferError::Stall) => Err(PipeError::Io(OLD_ADAPTER.into())),
        Err(e) => Err(transfer_error(0, e)),
    }
}

/// nusb folds every OS status it has no variant for into a bare "unknown
/// error"; on macOS that includes the transaction error a dropping USB link
/// produces (kIOReturnNotResponding), which Linux reports as a fault.
fn transfer_error(ep: u8, e: TransferError) -> PipeError {
    let dir = if ep & 0x80 != 0 { "IN" } else { "OUT" };
    let what = match e {
        TransferError::Unknown => {
            "transfer failed with an OS status nusb does not name (a USB link fault such \
             as a transaction error; macOS logs the status under subsystem com.apple.usb)"
                .to_string()
        }
        e => e.to_string(),
    };
    PipeError::Io(format!("usb {dir} endpoint {ep:#04x}: {what}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_unnamed_transfer_status_names_the_endpoint_and_the_link() {
        let PipeError::Io(m) = transfer_error(EP_IN, TransferError::Unknown) else {
            panic!("io error expected");
        };
        assert!(m.starts_with("usb IN endpoint 0x81: "), "{m}");
        assert!(m.contains("USB link fault"), "{m}");
        assert!(!m.contains("unknown error"), "{m}");
    }

    /// A configuration descriptor with one interface of `class` and its
    /// two bulk endpoints.
    fn configuration(class: [u8; 3]) -> Vec<u8> {
        let [c, s, p] = class;
        let mut d = vec![9, 2, 32, 0, 1, 1, 0, 0x80, 50];
        d.extend_from_slice(&[9, 4, INTERFACE, 0, 2, c, s, p, 0]);
        d.extend_from_slice(&[7, 5, EP_OUT, 2, 64, 0, 0]);
        d.extend_from_slice(&[7, 5, EP_IN, 2, 64, 0, 0]);
        d
    }

    #[test]
    fn only_the_interface_of_class_ff_4f_00_is_the_adapter() {
        use nusb::descriptors::Configuration;
        let is = |class| has_the_interface(&Configuration::new(&configuration(class)));
        assert!(is([0xFF, 0x4F, 0x00]));
        assert!(!is([0xFF, 0x00, 0x00]), "an adapter with older firmware");
        assert!(!is([0xFF, 0x4F, 0x01]));
        assert!(!is([0x02, 0x4F, 0x00]));
    }

    fn picked(found: &[Option<&'static str>], serial: &str) -> Result<usize, String> {
        let indexed: Vec<_> = found.iter().copied().enumerate().collect();
        pick(indexed, |&(_, s)| s, serial)
            .map(|(i, _)| i)
            .map_err(|e| e.to_string())
    }

    #[test]
    fn the_serial_number_picks_the_one_adapter() {
        assert_eq!(picked(&[Some("A1"), None, Some("B2")], "B2"), Ok(2));
        assert_eq!(picked(&[Some("A1")], "A1"), Ok(0));
    }

    #[test]
    fn no_adapter_with_the_serial_number_lists_those_seen() {
        let e = picked(&[Some("A1"), None], "B2").unwrap_err();
        assert!(e.contains("no OSC adapter with serial number B2"), "{e}");
        assert!(e.ends_with("adapters seen: A1, (no serial number)"), "{e}");
        let e = picked(&[], "B2").unwrap_err();
        assert!(e.ends_with("adapters seen: none"), "{e}");
    }

    #[test]
    fn several_adapters_alike_are_refused() {
        let e = picked(&[Some("A1"), Some("A1")], "A1").unwrap_err();
        assert!(
            e.contains("several OSC adapters have serial number A1"),
            "{e}"
        );
    }

    #[test]
    fn a_named_transfer_status_keeps_its_name() {
        let e = transfer_error(EP_OUT, TransferError::Disconnected);
        assert_eq!(
            e,
            PipeError::Io("usb OUT endpoint 0x01: device disconnected".into())
        );
    }
}

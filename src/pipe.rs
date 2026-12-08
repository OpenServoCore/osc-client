//! The transport seam: the carrier of the OSC adapter protocol to one
//! adapter (adapter-protocol sec 10). Carrier chunking carries no meaning -
//! records reassemble in the session.

use std::fmt;
use std::time::Duration;

/// The adapter's USB identity (adapter-protocol sec 11.1).
pub use osc_adapter_protocol::usb::{
    INTERFACE, INTERFACE_CLASS, INTERFACE_PROTOCOL, INTERFACE_SUBCLASS, PID, VID,
};

/// A stalled OPEN_SESSION request: the adapter firmware predates it.
#[cfg(any(feature = "nusb", all(feature = "webusb", target_arch = "wasm32")))]
pub(crate) const OLD_ADAPTER: &str =
    "the adapter refused OPEN_SESSION: its firmware is too old, reflash it";

/// A carrier of the adapter protocol (adapter-protocol sec 10). An
/// implementer:
///
/// - opens a session before it hands the pipe to a client, with the open its
///   binding defines (adapter-protocol sec 11.3 for USB), so that no byte of
///   an earlier session reaches [`Pipe::recv`] (property 5);
/// - delivers each direction's bytes once, in order and unchanged, or
///   reports an error (property 1), and hands bytes on without waiting for
///   more to fill a transfer (property 3);
/// - gives chunk boundaries no meaning: a chunk may hold part of a record or
///   several records (property 2);
/// - holds a send back while the adapter takes no bytes, and drops nothing
///   (property 4);
/// - reports the adapter's reset or departure as an error and does not go
///   silent (property 6).
pub trait Pipe {
    /// Delivers `bytes` to the adapter in order and whole.
    fn send(&mut self, bytes: &[u8]) -> impl Future<Output = Result<(), PipeError>>;
    /// The next delivered chunk (never empty). Pends until bytes arrive.
    fn recv(&mut self) -> impl Future<Output = Result<Vec<u8>, PipeError>>;
    /// Lets `d` of bus time pass with nothing sent, for a caller that paces
    /// the bus (to let the servos settle after garble, for example). The
    /// default waits wall time. The fake adapter waits simulator time, so
    /// that the time passes for the simulated servos too.
    fn pause(&mut self, d: Duration) -> impl Future<Output = ()> {
        futures_timer::Delay::new(d)
    }
}

/// Why a pipe failed.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum PipeError {
    /// The carrier failed: a USB error, or the device is gone. The text
    /// comes from the backend.
    Io(String),
    /// The pipe delivered nothing within the client's guard
    /// ([`crate::Client::set_guard`]). The adapter is dead or hung. A reply
    /// that does not come in time is the adapter's to report, as
    /// [`crate::Error::Timeout`].
    Stalled,
}

impl fmt::Display for PipeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PipeError::Io(m) => write!(f, "pipe: {m}"),
            PipeError::Stalled => write!(f, "pipe stalled past the guard window"),
        }
    }
}

impl std::error::Error for PipeError {}

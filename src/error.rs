//! Three-layer errors mirroring protocol sec 4.3, plus the carrier:
//! the pipe died / the adapter refused or desynced / the frame layer went
//! silent / the servo answered a non-OK result. ALERT is a flag on replies
//! (device layer, orthogonal), never an error.

use std::fmt;

use osc_adapter_protocol::code::ErrorCode;
use osc_protocol::wire::ResultCode;
use tinyboot_protocol::Status as BootStatus;

use crate::boot::InstallError;
use crate::pipe::PipeError;
use crate::pos_lut::LutError;

#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    Pipe(PipeError),
    Link(LinkError),
    /// No reply within the engine's window; `slot` is the silent GREAD list
    /// position (0 for unicast).
    Timeout {
        slot: u8,
    },
    /// Instruction-level rejection from the servo.
    Servo(ResultCode),
    /// A tinyboot reply whose status is not `Ok`.
    Boot(BootStatus),
    /// The descriptor cannot name what the call needs (a field): the servo
    /// was never asked.
    Descriptor(String),
    /// A position table write that did not go live.
    Lut(LutError),
    /// A firmware install the host stopped.
    Install(InstallError),
    /// The servo runs firmware of another table layout than this host's
    /// protocol block constants (`osc_servo_abi::table::LAYOUT_MINOR`): no
    /// block was read or written. The firmware update reaches it.
    Layout {
        /// The packed version the servo reported.
        fw: u16,
    },
}

// tinyboot's `Status` is a fieldless enum without `Eq`; its `PartialEq` is
// already total.
impl Eq for Error {}

/// The adapter protocol's errors (adapter-protocol secs 3 and 4).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LinkError {
    /// The adapter answered ERROR (adapter-protocol sec 3.4), or the client
    /// refused to send a request the adapter would answer so, as MALFORMED.
    Rejected(ErrorCode),
    /// A record the session cannot reconcile (wrong seq or kind, a record
    /// for nothing outstanding): an adapter-invariant breach on a reliable
    /// pipe. The session is poisoned; reconnect. Also an adapter of another
    /// protocol version, named with both numbers: it takes no request but
    /// GET_INFO and ADAPTER_IAP (adapter-protocol sec 4).
    Desync(String),
    /// A record that does not parse at all.
    Malformed,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Pipe(e) => write!(f, "{e}"),
            Error::Link(LinkError::Rejected(r)) => write!(f, "adapter rejected: {r}"),
            Error::Link(LinkError::Desync(m)) => write!(f, "adapter desync: {m}"),
            Error::Link(LinkError::Malformed) => write!(f, "malformed record"),
            Error::Timeout { slot } => write!(f, "no reply (slot {slot})"),
            Error::Servo(code) => write!(f, "servo answered {code:?}"),
            Error::Boot(s) => write!(f, "bootloader answered {s:?}"),
            Error::Descriptor(m) => write!(f, "descriptor: {m}"),
            Error::Lut(e) => write!(f, "{e}"),
            Error::Install(e) => write!(f, "{e}"),
            Error::Layout { fw } => {
                let (major, minor, patch) = osc_servo_abi::version::unpack_version(*fw);
                write!(
                    f,
                    "the servo runs firmware {major}.{minor}.{patch}, this host speaks the \
                     {}.{} table: update the servo's firmware first",
                    osc_servo_abi::table::LAYOUT_MAJOR,
                    osc_servo_abi::table::LAYOUT_MINOR
                )
            }
        }
    }
}

impl From<PipeError> for Error {
    fn from(e: PipeError) -> Self {
        Error::Pipe(e)
    }
}

impl From<LinkError> for Error {
    fn from(e: LinkError) -> Self {
        Error::Link(e)
    }
}

impl std::error::Error for Error {}

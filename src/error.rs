//! Errors by the layer that produced them (protocol sec 4.3), plus the
//! carrier and the client itself: the pipe died, the client refused the
//! caller's input, the adapter refused or the session lost step, a reply had
//! the wrong shape, the frame layer went quiet, the servo answered a non-OK
//! result. ALERT is a flag on replies (device layer, orthogonal), never an
//! error.

use std::fmt;

use osc_adapter_protocol::code::ErrorCode;
use osc_protocol::wire::ResultCode;
use tinyboot_protocol::Status as BootStatus;

use crate::boot::InstallError;
use crate::pipe::PipeError;
use crate::pos_lut::LutError;

/// The error of every call, by the layer that produced it.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum Error {
    /// The pipe failed, or delivered nothing within the guard.
    Pipe(PipeError),
    /// The adapter refused the request, or the record stream broke.
    Link(LinkError),
    /// The client refused the caller's input: nothing was sent.
    Invalid(Invalid),
    /// A reply of another shape than the call expects, named by what was
    /// expected. The session is still in step: the next call works.
    UnexpectedReply(&'static str),
    /// No reply within the adapter's window. `slot` is the position, in the
    /// request's id list, of the first servo that did not answer: 0 for a
    /// request to one servo or one bootloader.
    Timeout {
        /// The list position of the first servo that did not answer.
        slot: u8,
    },
    /// The servo refused the instruction with this result code (protocol
    /// sec 4.3). The session is still in step.
    Servo(ResultCode),
    /// A tinyboot reply whose status is not `Ok`.
    Boot(BootStatus),
    /// The descriptor has no field the call needs, or has it at an address
    /// the call cannot use. The text names the field and the model.
    Descriptor(String),
    /// A position table write that did not go live.
    Lut(LutError),
    /// A firmware install the host stopped.
    Install(InstallError),
    /// The servo runs firmware of another table layout than this host's
    /// protocol block constants (`osc_servo_abi::table::LAYOUT_MAJOR` and
    /// `LAYOUT_MINOR`, matched as [`crate::layout_matches`] states). No block
    /// was read or written, though one PING may have been sent to learn the
    /// firmware version. The firmware update reaches it.
    Layout {
        /// The packed version the servo reported.
        fw: u16,
    },
}

// tinyboot's `Status` is a fieldless enum without `Eq`; its `PartialEq` is
// already total.
impl Eq for Error {}

/// What is wrong with an input the client refused before sending a byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Invalid {
    /// Longer than the wire or the adapter takes: a payload past the
    /// frame's 252 bytes, a record past the adapter's INFO `max_request`, a
    /// WIRE_BURST frame past 255 bytes or a train past
    /// `wire_burst_stream_max`, a bootloader id past its length.
    TooLong,
    /// Nothing to send: no target id, no group entry, an empty WIRE_SEND or
    /// WIRE_BURST frame, an empty bootloader id.
    Empty,
    /// The data does not match the shape the call declares: a slice not
    /// `count` bytes wide, a payload list not one slice per `Cycle` slot, a
    /// select prefix shorter than its bit count.
    Mismatch,
    /// A value the wire cannot carry: a zero `count`, a GWRITE `count` past
    /// 255, a tinyboot address past 24 bits, a reply window of 0.
    OutOfRange,
    /// The bus is in another mode than the call needs.
    BusMode,
}

/// The adapter protocol's errors (adapter-protocol secs 3 and 4).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum LinkError {
    /// The adapter refused the request with this code (adapter-protocol
    /// sec 3.4), and nothing went on the bus. After the code `Framing`, the
    /// adapter ignores every request until a new session opens. The caller
    /// then opens a new pipe and connects again.
    Rejected(ErrorCode),
    /// A record the session cannot match to the request in flight (a wrong
    /// seq or kind, or a record for no request). On a pipe that keeps its
    /// promises the adapter never sends one. The session is lost, and the
    /// caller opens a new pipe and connects again.
    Desync(String),
    /// A response record, or a result or frame inside one, that does not
    /// parse. When the record itself does not parse, the client cannot read
    /// past it, and every later call answers `Malformed`. The caller then
    /// opens a new pipe and connects again.
    Malformed,
    /// The adapter lost the reply before it copied it out, because its
    /// receive buffer was overrun. The servo did answer, but what it
    /// answered is not known.
    Overrun,
    /// The adapter speaks another version of the adapter protocol: it takes
    /// no request but GET_INFO and ADAPTER_IAP (adapter-protocol sec 4), so
    /// it needs a firmware update ([`crate::enter_bootloader`]).
    Version {
        /// The version the adapter's INFO names.
        adapter: u8,
        /// The version this client speaks.
        client: u8,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Pipe(e) => write!(f, "{e}"),
            Error::Link(e) => write!(f, "{e}"),
            Error::Invalid(e) => write!(f, "refused before sending: {e}"),
            Error::UnexpectedReply(what) => write!(f, "unexpected reply: expected {what}"),
            Error::Timeout { slot: 0 } => f.write_str("no reply"),
            Error::Timeout { slot } => write!(
                f,
                "no reply from the servo at position {slot} of the request's id list"
            ),
            Error::Servo(code) => write!(f, "the servo answered {}", result_words(*code)),
            Error::Boot(s) => write!(f, "the bootloader answered {}", boot_words(*s)),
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

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LinkError::Rejected(code) => write!(f, "the adapter refused the request: {code}"),
            LinkError::Desync(m) => {
                write!(f, "the adapter session lost step ({m}): connect again")
            }
            LinkError::Malformed => f.write_str("a response record does not parse"),
            LinkError::Overrun => {
                f.write_str("the adapter lost the reply: its receive ring was overrun")
            }
            LinkError::Version { adapter, client } => write!(
                f,
                "the adapter speaks adapter protocol version {adapter}, this client speaks \
                 version {client}: update the adapter's firmware"
            ),
        }
    }
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Invalid::TooLong => "the request is longer than the wire or the adapter takes",
            Invalid::Empty => "the request has nothing to send",
            Invalid::Mismatch => "the data does not match the shape the call declares",
            Invalid::OutOfRange => "a value is out of the range the wire carries",
            Invalid::BusMode => "the bus is in another mode than the call needs",
        })
    }
}

// Apps class a message by its words (PREDECESSOR_SILENT as a quiet bus), so
// each code keeps its wire name.
fn result_words(code: ResultCode) -> &'static str {
    match code {
        ResultCode::Ok => "OK",
        ResultCode::Instruction => "INSTRUCTION: unknown opcode or flags",
        ResultCode::Range => "RANGE: an address or count out of bounds, or a bad profile slot",
        ResultCode::Access => {
            "ACCESS: a read-only byte, or a request the servo's state does not allow"
        }
        ResultCode::Validation => "VALIDATION: a field rule rejected the value",
        ResultCode::Busy => "BUSY: the servo cannot take the request now",
        ResultCode::Limit => "LIMIT: the reply would be larger than the frame ceiling",
        ResultCode::PredecessorSilent => {
            "PREDECESSOR_SILENT: the servo before it in the chain was silent"
        }
        ResultCode::Hardware => "HARDWARE: a hardware fault kept the servo from carrying it out",
        ResultCode::Stream => "STREAM: a telemetry burst frame, not a reply",
        _ => "a result code this client does not know",
    }
}

fn boot_words(s: BootStatus) -> &'static str {
    match s {
        BootStatus::Request => "REQUEST: a request frame, not a reply",
        BootStatus::Ok => "OK",
        BootStatus::WriteError => "WRITE_ERROR: a flash write or erase failed",
        BootStatus::CrcMismatch => "CRC_MISMATCH: the CRC check failed",
        BootStatus::AddrOutOfBounds => "ADDR_OUT_OF_BOUNDS: an address or length out of range",
        BootStatus::Unsupported => "UNSUPPORTED: the command is not valid in the current state",
        BootStatus::PayloadOverflow => "PAYLOAD_OVERFLOW: the payload exceeds the maximum size",
        BootStatus::Incompatible => {
            "INCOMPATIBLE: the image's compatibility key differs from the bootloader's"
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

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl std::error::Error for Error {}

impl std::error::Error for LinkError {}

impl std::error::Error for Invalid {}

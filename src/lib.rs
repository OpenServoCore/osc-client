// The README's programs use `osc_client::nusb`, so it is the crate doc only
// where that module exists. Other builds get the short text below.
#![cfg_attr(
    all(feature = "nusb", not(target_arch = "wasm32")),
    doc = include_str!("../README.md")
)]
#![cfg_attr(
    not(all(feature = "nusb", not(target_arch = "wasm32"))),
    doc = "osc-client is the Rust library that a program uses to control \
           OpenServoCore smart servos through the OSC USB adapter. [`Client`] \
           is the async client over any [`pipe::Pipe`]. The crate's README \
           has the example programs for a new project."
)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(not(target_arch = "wasm32"))]
pub mod blocking;
pub mod boot;
pub mod calib;
mod client;
pub mod common;
pub mod cyclic;
pub mod descriptor;
mod error;
#[cfg(any(test, all(feature = "webusb", target_arch = "wasm32")))]
mod in_queue;
pub mod mgmt;
pub mod pipe;
pub mod pos_lut;
#[cfg(test)]
mod scripted;
pub mod session;
pub mod store_state;
#[cfg(feature = "instrument")]
pub mod wire;

#[cfg(feature = "fake-adapter")]
pub mod fake;
#[cfg(feature = "nusb")]
pub mod nusb;
#[cfg(all(feature = "webusb", target_arch = "wasm32"))]
pub mod webusb;

pub use client::{
    Chain, Client, DEFAULT_GUARD, Ping, Reply, Status, StreamReply, TbFrame, TbReply,
    enter_bootloader, layout_matches,
};
pub use error::{Error, Invalid, LinkError};
pub use session::AdapterInfo;

/// The OSC adapter protocol's records, codes and results.
pub use osc_adapter_protocol as adapter_protocol;
pub use osc_adapter_protocol::code::{BusMode, ErrorCode, Expect, Outcome};
/// The OSC protocol: ids, instructions, result codes and the frame builders.
pub use osc_protocol as protocol;
pub use osc_protocol::wire::{Id, Inst, MgmtOp, Opcode, ResultCode};
/// The servo ABI: the control table's addresses and widths, its layout
/// version and the descriptors.
pub use osc_servo_abi as abi;
pub use osc_servo_abi::baud::BaudRate;

//! osc-client - the host-side client for the OSC bus.
//! It is transport-generic. An async [`Client`] drives the adapter's
//! record pipe over any [`pipe::Pipe`]; [`blocking`] wraps it for
//! synchronous callers. Register access is raw addr+len; protocol-normative
//! common registers arrive as osc-servo-abi consts, per-model names through
//! a [`descriptor`] the caller supplies (none is compiled in).
//!
//! All protocol timing lives in the adapter's engine; the only clock here is
//! a coarse pipe guard that catches an unplugged adapter.

#![forbid(unsafe_code)]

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
#[cfg(feature = "bench")]
pub mod wire;

#[cfg(feature = "fake-adapter")]
pub mod fake;
#[cfg(feature = "nusb")]
pub mod nusb;
#[cfg(all(feature = "webusb", target_arch = "wasm32"))]
pub mod webusb;

pub use client::{
    Chain, Client, DEFAULT_GUARD, Ping, Reply, Status, StreamReply, TbFrame, TbReply,
    layout_matches,
};
pub use error::{Error, LinkError, RejectReason};
pub use session::BusMode;

pub use osc_adapter_link::record;
pub use osc_adapter_link::request::{Outcome, TbExpect};
pub use osc_protocol::wire::{Id, Inst, MgmtOp, Opcode, ResultCode};
pub use osc_servo_abi::baud::BaudRate;

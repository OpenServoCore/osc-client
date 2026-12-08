//! Client -> records -> production ProtocolServer -> production engine -> sim
//! wire -> production servo stack, all in-process (fake-adapter backend).
//! Exercised through the blocking facade so both wrappers stay covered.

#![cfg(feature = "fake-adapter")]

mod support;

mod boot;
mod mgmt;
mod read_write;
mod session;
mod store;
mod tel;
mod update;
#[cfg(feature = "instrument")]
mod wire;

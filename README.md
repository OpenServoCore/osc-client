# osc-client

[![CI](https://github.com/OpenServoCore/osc-client/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-client/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)

osc-client is the Rust library that a program on a computer uses to control [OpenServoCore](https://github.com/OpenServoCore) (OSC) smart servos through the OSC USB adapter.

The OSC USB adapter connects the computer to a bus of servos. The adapter runs the bus and keeps its timing. A program still has to open a session with the adapter, encode each request, match the replies to the requests and run the jobs that take many steps, such as finding the servos or updating their firmware. osc-client does that work and gives the program one method per operation, with typed results and errors.

## Highlights

- One method per operation: register reads and writes, group reads and writes, discovery, ids and bus rates, saving, and the servo firmware update.
- An async client, and a blocking client with the same methods.
- Desktop USB through [nusb](https://crates.io/crates/nusb), which is pure Rust and needs no libusb, and WebUSB in the browser.
- A simulated adapter and servos (the `fake-adapter` feature), so that a program and its tests run with no hardware.
- A web page in JavaScript or TypeScript uses [osc-client-web](https://github.com/OpenServoCore/osc-client-web), which builds this library into an npm package.

## Getting started

A program needs an OSC USB adapter. The adapter is a WCH-LinkE debug probe that runs the [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32) firmware. The library builds with stable Rust 1.92 or later. Only the `fake-adapter` feature needs nightly Rust. The crate is not on crates.io, so a project takes it from git:

```toml
[dependencies]
osc-client = { git = "https://github.com/OpenServoCore/osc-client", branch = "main" }
```

This program finds the rate of the bus and lists every servo on it:

```rust,no_run
use osc_client::blocking::Client;
use osc_client::nusb::NusbPipe;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut client = Client::connect(NusbPipe::open()?)?;
    let rate = client.find_bus_baud()?.ok_or("no servo answers at any bus rate")?;
    println!("bus at {} bit/s", rate.as_hz());
    for servo in client.discover()? {
        let ping = client.ping(servo.id)?;
        println!("id {} uid {} model {:#06x}", servo.id.as_byte(), servo.uid, ping.model);
    }
    Ok(())
}
```

Without an adapter, the program can run against simulated servos. The `fake-adapter` feature under [Feature flags](#feature-flags) shows how.

## Reading a register

This program reads one register of servo 1 two times, first by its address and then by its name. The adapter keeps its bus rate from one session to the next, so the program does not search for the rate again.

```rust,no_run
use osc_client::Id;
use osc_client::abi::table::telemetry::field::estimates::THETA_HAT_Q16;
use osc_client::blocking::Client;
use osc_client::descriptor::{self, Descriptor};
use osc_client::nusb::NusbPipe;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let id = Id::new(1);
    let mut client = Client::connect(NusbPipe::open()?)?;
    // The addresses in `abi` are valid only for a servo of the same table layout.
    client.check_layout(id)?;

    // By address: the constant gives the address and the width.
    let bytes = client.read(id, THETA_HAT_Q16.addr(), THETA_HAT_Q16.width())?;
    let raw = i32::from_le_bytes(bytes.try_into().map_err(|_| "short reply")?);
    // Q16: the low 16 bits are the fraction of a position count.
    println!("position {:.1} counts", raw as f64 / 65536.0);

    // By name: the descriptor of the same layout gives the field.
    let d = Descriptor::parse(osc_client::abi::descriptors::CURRENT)?;
    let field = d.field("theta_hat_q16").ok_or("no such field")?;
    let bytes = client.read(id, field.addr, field.width)?;
    println!("{} = {:?}", field.name, descriptor::decode(field, &bytes)?);
    Ok(())
}
```

The addresses and widths of the registers come from `osc_client::abi`, which is the [osc-servo-abi](https://github.com/OpenServoCore/osc-servo-abi) crate. A descriptor is a JSON file that names every register of one table layout. osc-servo-abi ships them. `abi::descriptors::CURRENT` is the descriptor of the layout that the constants describe, and `abi::descriptors::ALL` holds every layout. `descriptor::Registry` picks the right descriptor for the model and firmware version that a servo reports. osc-client also re-exports osc-protocol as `osc_client::protocol` and osc-adapter-protocol as `osc_client::adapter_protocol`. A program that uses these crates through osc-client has one version of each type in its build.

In a clone of this repository, `cargo run --example read_register -- 3` runs the same read by address on servo 3.

## Feature flags

| Feature | Default | What it adds |
|---|---|---|
| `nusb` | yes | `osc_client::nusb`, the desktop USB backend, over nusb. |
| `webusb` | no | `osc_client::webusb`, the browser backend, over WebUSB. It exists only on `wasm32`. On other targets the feature adds nothing. |
| `fake-adapter` | no | `osc_client::fake`, a simulated adapter with simulated servos in the same process. It needs nightly Rust, because it builds the core of the servo firmware. |
| `instrument` | no | `osc_client::wire`, the instrument requests of the adapter. These are raw sends on the wire and capture of the wire's edges. The adapter firmware must also be built with its `instrument` feature. |

The fake adapter is for tests of a program that uses osc-client. `FakePipe::new(BaudRate::B1000000, &[1, 2])` takes the place of `NusbPipe::open()?` and gives a bus at 1000000 bit/s with servos 1 and 2. It runs the adapter's own protocol server and bus controller and the servo firmware's own protocol code in simulated time. So no reply window takes real time, and every run gives the same result.

## Concepts

### Two clients

`Client` is async and works over any `Pipe`. A pipe is one of the USB pipes, the fake pipe or a transport that the program supplies. `Client` needs no particular async runtime. `blocking::Client` wraps it for synchronous programs and runs each call to completion on the calling thread. It does not exist on `wasm32`. Both clients have the same methods, with the same arguments. A client sends one request to the adapter at a time. `NusbPipe::open` opens the first adapter it finds. On a computer with two or more adapters, `NusbPipe::list` gives the USB serial number of each, and `NusbPipe::open_serial` opens the adapter with a given serial number.

### The guard

The adapter times every reply window of the bus. A servo that does not answer in time is `Error::Timeout`. The client itself waits for the pipe only up to a guard, 2 seconds by default (`Client::set_guard`). When the pipe delivers nothing within the guard, the call returns `PipeError::Stalled`, because the adapter is unplugged or hung. A call with a longer reply window of its own waits at least that window plus 1 second.

### Errors

The variant of `Error` names the layer that failed. `Error::Invalid` means the client refused the program's input and sent nothing. `Error::Pipe` is a USB failure or a stall. `Error::Link` means the adapter refused the request or the session broke. `Error::Timeout` means that no servo answered in time. `Error::Servo` means that the servo refused the request with a result code. The other variants come from the firmware update, the descriptors and the position table. After most errors the next call works. These errors lose the session:

- `LinkError::Desync`.
- `LinkError::Malformed` for a response record that does not parse.
- `LinkError::Rejected` with the code `Framing`.
- `PipeError::Io` for an adapter that is gone.

After one of them, the program opens a new pipe and connects again. `connect` returns `LinkError::Version` for an adapter that speaks another version of the adapter protocol. That adapter needs a firmware update, and `enter_bootloader` hands it to its loader. The ALERT flag of a reply (`Status::alert`, `Ping::alert`) reports a fault on the servo and is not an error.

### The table layout

The constants in `osc_client::abi` are valid for one layout of the control table. The calls that read or write the common register blocks, such as `health`, `set_baud` and `store_state`, first call `Client::check_layout`. It uses the firmware version from the servo's last PING or identity read in the session, or sends one PING. For a servo of another layout, the call returns `Error::Layout`, and the client sends nothing more to that servo. That servo needs a firmware update. `read` and `write` do not check the layout, so a program that reads by address calls `check_layout` first.

### Saving changes

A write changes the table in the servo's RAM. The same is true for a new id from `assign` and a new rate from `set_baud`. A reboot loses the change unless `Client::save` stores it first. The servo refuses `save` while its torque is on, and the call returns `Error::Servo`.

## Further reading

- The API docs. `cargo doc --open` builds them in a project that depends on the crate. Each method of `Client` has the details of its call. The `cyclic` module runs the step of a control loop, `mgmt` holds discovery and the management of the bus, and `boot` holds the servo firmware update.
- [The OSC protocol specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md) describes the frames, the instructions, the management operations and the timing of the bus.
- [The OSC adapter protocol specification](https://github.com/OpenServoCore/osc-adapter-protocol/blob/main/docs/specification.md) describes the sessions, records and USB binding between the computer and the adapter.
- [Descriptors](https://github.com/OpenServoCore/osc-servo-abi/blob/main/docs/descriptors.md) tells what a descriptor file holds and how a program picks one.
- [Testing a change](https://openservocore.dev/tests.html) lists which tests of the OpenServoCore repositories cover a change to the client.
- [osc-bus](https://github.com/OpenServoCore/osc-bus) is a command line tool built on this library. It is also a complete example of its use.

## Contributing

There is no separate contributing guide. The repository's `rust-toolchain.toml` selects nightly Rust, which the tests need. The tests run the client against the fake adapter and need no hardware. CI runs these checks on every pull request, together with plain builds of the same feature sets. A contributor can run them locally first:

```sh
cargo fmt --all -- --check
cargo clippy --tests -- -D warnings
cargo clippy --tests --no-default-features --features fake-adapter -- -D warnings
cargo clippy --tests --no-default-features --features fake-adapter,instrument -- -D warnings
cargo test
cargo test --no-default-features --features fake-adapter
cargo test --no-default-features --features fake-adapter,instrument
cargo build --all-targets
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --no-default-features --features fake-adapter
cargo clippy --target wasm32-unknown-unknown --no-default-features -- -D warnings
cargo clippy --target wasm32-unknown-unknown --no-default-features --features webusb -- -D warnings
```

The wasm32 checks need the wasm32 target. `rustup target add wasm32-unknown-unknown` installs it.

## License

osc-client is licensed under either the [Apache License, Version 2.0](https://github.com/OpenServoCore/osc-client/blob/main/LICENSE-APACHE) or the [MIT license](https://github.com/OpenServoCore/osc-client/blob/main/LICENSE-MIT), at your option.

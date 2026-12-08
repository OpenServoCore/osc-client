# osc-client

[![CI](https://github.com/OpenServoCore/osc-client/actions/workflows/ci.yml/badge.svg)](https://github.com/OpenServoCore/osc-client/actions/workflows/ci.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)

osc-client is a Rust library for host programs that drive a bus of [OpenServoCore](https://github.com/OpenServoCore) servos through an osc-adapter.

The osc-adapter is a USB device that owns the servo bus and keeps every timing rule of the OSC protocol. A program on the computer still has to open a session to the adapter, build valid requests, read the replies back and run the jobs that take many steps. osc-client does this work and gives the program typed calls for it.

## Highlights

- Typed calls for the bus instructions, for discovery, ids, bus rates and saving, and for the firmware update.
- One async client, with a blocking wrapper over it for synchronous programs.
- Runs on the desktop through [nusb](https://crates.io/crates/nusb) (pure Rust, no libusb) and in the browser through WebUSB.
- A simulated adapter and servo fleet, so a program and its tests run with no hardware.
- [osc-client-web](https://github.com/OpenServoCore/osc-client-web) builds the npm package `@openservocore/client`, with TypeScript declarations, for browser apps.

## Getting started

The library needs an osc-adapter on a USB port. The osc-adapter is a WCH-LinkE that runs the [osc-adapter-ch32](https://github.com/OpenServoCore/osc-adapter-ch32) firmware. CI builds and tests the library with nightly Rust. The `fake-adapter` feature needs nightly, because it builds the core of the servo firmware.

```toml
[dependencies]
osc-client = { git = "https://github.com/OpenServoCore/osc-client", branch = "main" }
```

osc-client re-exports osc-servo-abi as `osc_client::abi`, osc-protocol as `osc_client::protocol` and osc-adapter-protocol as `osc_client::adapter_protocol`, so that a program which uses their types through osc-client has one version of each type in its build.

This program finds the bus rate and lists every servo on the bus:

```rust
use osc_client::blocking::Client;
use osc_client::nusb::NusbPipe;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut client = Client::connect(NusbPipe::open()?)?;
    let rate = client.find_bus_baud()?.ok_or("no servo answers at any bus rate")?;
    println!("bus at {} bit/s", rate.as_hz());
    for servo in client.discover()? {
        let ping = client.ping(servo.id)?;
        println!("id {} uid {:?} model {:#06x}", servo.id.as_byte(), servo.uid, ping.model);
    }
    Ok(())
}
```

`NusbPipe::open()` opens the first adapter on the bus. On a host with more than one adapter, `NusbPipe::list()` gives the USB serial number of each, and `NusbPipe::open_serial(serial)` opens the one with that serial number.

With the `fake-adapter` feature, `osc_client::fake::FakePipe::new(BaudRate::B1000000, &[1, 2])` takes the place of `NusbPipe::open()?` and opens a simulated adapter with servos 1 and 2.

`cargo run --example read_register -- 3` pings servo 3 and reads its position estimate. The example only reads from the bus.

### In the browser

The wasm bindings are in [osc-client-web](https://github.com/OpenServoCore/osc-client-web), which builds the npm package `@openservocore/client`. The package exports `requestDevice` and `OscClient`. `OscClient.fake(ids)` opens a simulated fleet in place of a device. The [osc-web](https://github.com/OpenServoCore/osc-web) app is built on this package.

## Feature flags

`osc-client`:

| Feature | Default | What it turns on |
|---------|---------|------------------|
| `nusb` | yes | The desktop USB backend, `osc_client::nusb`. |
| `webusb` | no | The browser backend, `osc_client::webusb`. It builds only for `wasm32`. |
| `fake-adapter` | no | `osc_client::fake`: an adapter and servo fleet simulated in the process, for tests with no hardware. It pulls in the servo firmware core and its simulator. |
| `instrument` | no | `osc_client::wire`: the adapter's instrument requests (raw transmit and edge capture). The adapter firmware must have its own `instrument` feature. |

## Concepts

**The adapter owns the timing.** Every reply window and pacing gap of the protocol runs in the adapter. The client sends one request at a time and waits for its records. The only clock of the client is a guard of 2 seconds by default (`set_guard`). The guard catches an unplugged or stuck adapter and reports `PipeError::Stalled`.

**The transport is a `Pipe`.** `Client` is generic over `pipe::Pipe`. A `Pipe` carries the OSC adapter protocol to one adapter: it opens a session, then moves an ordered byte stream in each direction. The trait's documentation lists what a transport must provide. `NusbPipe`, the WebUSB pipe and `FakePipe` implement it, and so can any other transport. The USB pipes find the adapter by its vendor and product IDs and by the class of its interface. `FakePipe::new(rate, &ids)` runs the real adapter code and real servo firmware in a simulation, with simulated time.

**Registers by address, names by descriptor.** Calls read and write the control table by address and length. The common registers that every servo has are constants from [osc-servo-abi](https://github.com/OpenServoCore/osc-servo-abi), in `osc_client::abi::table`. The library has no built-in descriptor. For register names, the caller passes the descriptor JSON to `descriptor::Descriptor::parse`. Calls on the common register blocks first check the servo's table layout. If the servo has another layout, the call returns `Error::Layout` and the client sends nothing to the servo. Only the firmware update (`boot`) still reaches that servo.

**Errors follow the protocol's layers.** `Error::Pipe` is a transport failure. `Error::Invalid` means the client refused the program's input and sent nothing, for example a payload longer than a frame or an empty id list. `Error::Link` means the adapter refused a request (`LinkError::Rejected`), or the session lost track of the records (`LinkError::Desync`). After a desync the program must connect again. `connect` answers `LinkError::Version`, with both version numbers, for an adapter that speaks another version of the adapter protocol. Such an adapter needs a firmware update: `enter_bootloader` hands an adapter of any version to its bootloader without a connection. `Error::UnexpectedReply` means a reply had another shape than the call expects. The session is still in step, and the next call works. `Error::Timeout` means no servo replied in time. `Error::Servo` means the servo answered a result code other than OK. The ALERT bit on a reply is a flag on that reply. It is not an error.

**Changes are volatile until saved.** A write changes the table in the servo's RAM, and it is lost at the next reboot. `save` asks the servo to store its configuration. The servo decides whether it accepts. It refuses while its torque is on.

## Further reading

- API documentation: `cargo doc --open`.
- [The OSC protocol specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md): the frames, the instructions, the management plane and the timing rules.
- [The OSC adapter protocol specification](https://github.com/OpenServoCore/osc-adapter-protocol/blob/main/docs/specification.md): sessions, records and the USB binding between the host and the osc-adapter. The [osc-adapter-protocol](https://github.com/OpenServoCore/osc-adapter-protocol) crate implements it, and osc-client re-exports it as `osc_client::adapter_protocol`.
- [Descriptors](https://github.com/OpenServoCore/osc-servo-abi/blob/main/docs/descriptors.md): what a descriptor file holds.
- [osc-bus](https://github.com/OpenServoCore/osc-bus): a command line tool built on this library. It is a full example of the use of the library.

## Contributing

There is no separate contributing guide. CI runs these checks on every pull request, with nightly Rust and the `wasm32-unknown-unknown` target:

- `cargo fmt --all -- --check`.
- `cargo clippy` with `-D warnings` for each backend, and for the fake adapter with and without `instrument`.
- The tests over the fake adapter, which need no hardware: `cargo test --no-default-features --features fake-adapter`, and the same with `fake-adapter,instrument`.

[Testing a change](https://openservocore.dev/tests.html) in the OpenServoCore book says which other repositories' tests see a change to the client.

## License

osc-client is licensed under either the [Apache License, Version 2.0](LICENSE-APACHE) or the [MIT license](LICENSE-MIT) at your option.

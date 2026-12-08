# Changelog

## 0.1.0 (unreleased)

The first release.

- `Client`, the async client over a `pipe::Pipe`, and `blocking::Client`, which wraps every call for synchronous programs. Every operation is a method of the client, and the two clients have the same methods with the same arguments. The modules hold the types of each area. The client sends one request at a time, and a guard of 2 seconds by default (`DEFAULT_GUARD`) catches a dead adapter.
- `session`: requests and response records of the OSC adapter protocol, version 1, over the [osc-adapter-protocol](https://github.com/OpenServoCore/osc-adapter-protocol) crate, which `adapter_protocol` re-exports. `connect` refuses an adapter of another protocol version and names both versions. `enter_bootloader`, also in `blocking`, hands an adapter of any version to its bootloader through the stable core alone.
- The OSC protocol calls: ping, read, write (also held and with no reply), the group reads and writes, COMMIT, profile reads and the raw exchange. `stream_write` arms a TEL burst with one WRITE and collects its frames.
- `mgmt`: discovery by UID, ASSIGN, the bus rate search, the fleet baud change, the rescue sweep, CAL with its readback, SAVE, REBOOT and FACTORY.
- `boot`: the tinyboot commands over the adapter, and the firmware install of an image on a fleet. An update that the adapter session stops returns the report up to the stop with the error (`UpdateError`), and its documentation names the steps that finish the job. The id of a device in its bootloader is a `boot::BootUid`. The tinyboot types `BaudRate` and `Status` are re-exported as `boot::TbBaudRate` and `boot::TbStatus`, so they do not share a name with the bus rate and the reply status.
- `common`: the identity and health views of the common register blocks, and the table layout check, which answers `Error::Layout` for a servo of another layout.
- `descriptor`: parsing, selection and value coding of descriptor JSON that the caller supplies.
- `store_state`, `calib` and `pos_lut`: the stored state and refused modes, the gear class, and the position table read and write.
- `cyclic`: `Cycle`, the hot loop of held group writes, one COMMIT and a telemetry group read, which `Client::step` runs. `Cycle::new` refuses a group or a telemetry read that the client would refuse at send time, so a step never stops between its writes on such a refusal.
- A count of bytes is a `u16` in every call. Where the wire carries the count in one byte, a larger count answers `Invalid::OutOfRange`, and the client sends nothing.
- `pipe::Pipe`, the transport, with the carrier contract a transport meets. The USB pipes match the adapter by its vendor and product IDs and its interface class `ff/4f/00`. `nusb::NusbPipe::list` lists the adapters on the bus with their USB serial numbers, and `NusbPipe::open_serial` opens the one with a given serial number.
- `Error`, by the layer that produced it: the pipe, the client's refusal of an input before any byte is sent (`Invalid`), the adapter protocol (`LinkError`, with `Version` for an adapter of another protocol version), a reply of another shape than the call expects (`UnexpectedReply`), the timeout, the servo's result code, tinyboot, the descriptor, the position table, the install and the table layout.
- The errors and the results the library builds are `#[non_exhaustive]`. `BootInfo`, `TbReply`, `StoreState` and `boot::Report` implement `Default`, and `boot::Device::new` builds a device, so a program can build one by hand.
- The crates whose types are in the API are re-exported: `abi` (osc-servo-abi), `protocol` (osc-protocol) and `adapter_protocol` (osc-adapter-protocol).
- Features `nusb` (default), `webusb`, `fake-adapter` and `instrument`.

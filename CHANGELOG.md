# Changelog

## 0.1.0 (unreleased)

The first release.

- `Client`, the async client over a `pipe::Pipe`, and `blocking::Client`, which wraps every call for synchronous programs. The client sends one request at a time, and a guard of 2 seconds by default (`DEFAULT_GUARD`) catches a dead adapter.
- `session`: the record framing of the adapter link in both directions.
- The OSC protocol calls: ping, read, write (also held and with no reply), the group reads and writes, COMMIT, profile reads and the raw exchange.
- `mgmt`: discovery by UID, ASSIGN, the bus rate search, the fleet baud change, the rescue sweep, CAL with its readback, SAVE, REBOOT and FACTORY.
- `boot`: the tinyboot commands over the adapter, and the firmware install of an image on a fleet.
- `common`: the identity and health views of the common register blocks, and the table layout check, which answers `Error::Layout` for a servo of another layout.
- `descriptor`: parsing, selection and value coding of descriptor JSON that the caller supplies.
- `store_state`, `calib` and `pos_lut`: the stored state and refused modes, the gear class, and the position table read and write.
- `cyclic`: `Cycle`, the hot loop of held group writes, one COMMIT and a telemetry group read.
- `Error`, with the pipe, link, timeout, servo, tinyboot, descriptor, position table, install and layout cases.
- Features `nusb` (default), `webusb`, `fake-adapter` and `bench`.
- `osc-client-web`: the wasm bindings with TypeScript declarations, built as the npm package `@openservocore/client`. Its `fake` feature, on by default, builds in `OscClient.fake`. It also exports the input checks of osc-ident-inputs (`validateProfile`, `validatePolicy`, `resolvePreview` and `migrate`).

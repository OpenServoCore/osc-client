# osc-client

The host-side client for the osc-native bus. It opens a session to an osc-adapter over the adapter link pipe, sends typed commands, and runs the MGMT choreographies: discover, provision, firmware update.

The repository holds two crates:

- `osc-client`, the library, with the `nusb` backend for desktop hosts and the `webusb` backend for the browser. The `fake-adapter` feature runs it against the simulated servo of osc-integration, with no hardware.
- `web/` (`osc-client-web`), the browser bindings, published to npm as `@openservocore/client`.

## Getting started

```toml
[dependencies]
osc-client = { git = "https://github.com/OpenServoCore/osc-client", branch = "main" }
```

The web package builds with `wasm-pack build --target web --out-dir pkg` in `web/`.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

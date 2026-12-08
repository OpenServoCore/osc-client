//! Pings one servo and reads its position estimate.
//!
//!   cargo run --example read_register -- 3

use osc_client::Id;
use osc_client::abi::table::telemetry::field::estimates::THETA_HAT_Q16;
use osc_client::blocking::Client;
use osc_client::nusb::NusbPipe;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let id = match std::env::args().nth(1) {
        Some(arg) => Id::new(arg.parse()?),
        None => Id::new(1),
    };
    let mut client = Client::connect(NusbPipe::open()?)?;

    let ping = client.ping(id)?;
    println!(
        "id {}: model {:#06x} fw {}",
        id.as_byte(),
        ping.model,
        ping.fw
    );

    let bytes = client.read(id, THETA_HAT_Q16.addr(), THETA_HAT_Q16.width())?;
    let raw = i32::from_le_bytes(bytes.try_into().map_err(|_| "short reply")?);
    // Q16: the low 16 bits are the fraction of a position count.
    println!("position {:.1} counts", raw as f64 / 65536.0);
    Ok(())
}

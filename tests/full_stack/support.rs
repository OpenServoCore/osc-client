use osc_client::blocking::Client;
use osc_client::boot::Image;
use osc_client::fake::FakePipe;
use osc_client::{BaudRate, Id};

pub fn fleet(ids: &[u8]) -> Client<FakePipe> {
    Client::connect(FakePipe::new(BaudRate::B1000000, ids)).expect("connect")
}

pub fn read_u16(c: &mut Client<FakePipe>, id: Id, addr: u16) -> u16 {
    let b = c.read(id, addr, 2).expect("read u16");
    u16::from_le_bytes([b[0], b[1]])
}

/// The newest descriptor osc-servo-abi ships: the register names the
/// stored-state helpers resolve.
pub const DESCRIPTOR: &str =
    osc_servo_abi::descriptors::ALL[osc_servo_abi::descriptors::ALL.len() - 1];

/// An image for the fake bootloader, its tail `[compat, version]`.
pub fn boot_image(len: usize, compat: &str, version: u16) -> Vec<u8> {
    let mut img: Vec<u8> = (0..len).map(|i| (i * 7) as u8).collect();
    img[len - 6..len - 2].copy_from_slice(&tinyboot_protocol::compat_key(compat).to_le_bytes());
    img[len - 2..].copy_from_slice(&version.to_le_bytes());
    img
}

pub const BOARD: &str = "osc-dev-v006";

/// `len` bytes for the fake bootloader, parsed.
pub fn image(len: usize, compat: &str, version: u16) -> Image {
    Image::parse(boot_image(len, compat, version)).expect("image")
}

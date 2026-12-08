//! Calibration fields a host reads by meaning rather than by number.

use osc_protocol::wire::Id;

use crate::client::Client;
use crate::descriptor::Descriptor;
use crate::error::Error;
use crate::pipe::Pipe;

/// `gear_class`: the gear train's material, which calibration sets from the
/// servo's nameplate. A byte outside the known codes reads `Unknown`, as a
/// never-calibrated servo's 0 does.
pub use osc_servo_abi::table::GearClass;

impl<P: Pipe> Client<P> {
    /// Reads the gear class of `id` at the `gear_class` field of `d`. A
    /// descriptor without that field is [`Error::Descriptor`], and nothing is
    /// sent.
    pub async fn gear_class(&mut self, id: Id, d: &Descriptor) -> Result<GearClass, Error> {
        let f = d
            .field("gear_class")
            .ok_or_else(|| Error::Descriptor(format!("no gear_class in {}", d.model)))?;
        let b = self.read_span(id, f.addr, f.end()).await?;
        let byte = b.first().copied().ok_or_else(|| {
            Error::Descriptor(format!("gear_class in {} is 0 bytes wide", d.model))
        })?;
        Ok(GearClass::from_u8(byte))
    }
}

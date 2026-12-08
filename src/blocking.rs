//! Blocking facade: every async method wrapped in `block_on`, one for one.
//! The async core stays the single implementation.

use std::time::Duration;

use futures_lite::future::block_on;
use osc_adapter_protocol::code::{BusMode, Expect};
use osc_protocol::wire::{Id, Inst};
use osc_servo_abi::baud::BaudRate;

use crate::boot::{
    self, BootDevice, BootInfo, BootUid, Chosen, Device, Image, Progress, Report, ResetFlags,
    Selected, UpdateError, WriteFlags,
};
use crate::calib::GearClass;
use crate::client::{Chain, Ping, Reply, StreamReply, TbReply};
use crate::common::{Health, Identity};
use crate::cyclic::Cycle;
use crate::descriptor::Descriptor;
use crate::error::Error;
use crate::mgmt::{CalTrace, Found, Uid};
use crate::pipe::Pipe;
use crate::pos_lut::{self, PosLut};
use crate::session::AdapterInfo;
use crate::store_state::StoreState;
#[cfg(feature = "instrument")]
use crate::wire::EdgeDrain;

/// The blocking form of [`crate::Client`]. Each method runs the async
/// method of the same name to completion on the calling thread.
pub struct Client<P: Pipe>(crate::Client<P>);

/// See [`crate::enter_bootloader`].
pub fn enter_bootloader<P: Pipe>(pipe: P) -> Result<u8, Error> {
    block_on(crate::enter_bootloader(pipe))
}

impl<P: Pipe> Client<P> {
    /// See [`crate::Client::connect`].
    pub fn connect(pipe: P) -> Result<Self, Error> {
        Ok(Self(block_on(crate::Client::connect(pipe))?))
    }

    /// See [`crate::Client::info`].
    pub fn info(&self) -> AdapterInfo {
        self.0.info()
    }

    /// See [`crate::Client::pipe_mut`].
    pub fn pipe_mut(&mut self) -> &mut P {
        self.0.pipe_mut()
    }

    /// See [`crate::Client::into_pipe`].
    pub fn into_pipe(self) -> P {
        self.0.into_pipe()
    }

    /// See [`crate::Client::set_guard`].
    pub fn set_guard(&mut self, guard: Duration) {
        self.0.set_guard(guard);
    }

    /// See [`crate::Client::guard`].
    pub fn guard(&self) -> Duration {
        self.0.guard()
    }

    /// See [`crate::Client::set_resend`].
    pub fn set_resend(&mut self, on: bool) {
        self.0.set_resend(on);
    }

    /// See [`crate::Client::take_resent`].
    pub fn take_resent(&mut self) -> u32 {
        self.0.take_resent()
    }

    /// See [`crate::Client::ticks`].
    pub fn ticks(&self, span: u32) -> Duration {
        self.0.ticks(span)
    }

    /// See [`crate::Client::exchange`].
    pub fn exchange(&mut self, id: Id, inst: Inst, payload: &[u8]) -> Result<Reply, Error> {
        block_on(self.0.exchange(id, inst, payload))
    }

    /// See [`crate::Client::exchange_stream`].
    pub fn exchange_stream(
        &mut self,
        id: Id,
        inst: Inst,
        payload: &[u8],
        window: Duration,
    ) -> Result<StreamReply, Error> {
        block_on(self.0.exchange_stream(id, inst, payload, window))
    }

    /// See [`crate::Client::stream_write`].
    pub fn stream_write(
        &mut self,
        id: Id,
        addr: u16,
        bytes: &[u8],
        window: Duration,
    ) -> Result<StreamReply, Error> {
        block_on(self.0.stream_write(id, addr, bytes, window))
    }

    /// See [`crate::Client::pause`].
    pub fn pause(&mut self, d: Duration) {
        block_on(self.0.pause(d));
    }

    /// See [`crate::Client::ping`].
    pub fn ping(&mut self, id: Id) -> Result<Ping, Error> {
        block_on(self.0.ping(id))
    }

    /// See [`crate::Client::forget_versions`].
    pub fn forget_versions(&mut self) {
        self.0.forget_versions();
    }

    /// See [`crate::Client::check_layout`].
    pub fn check_layout(&mut self, id: Id) -> Result<(), Error> {
        block_on(self.0.check_layout(id))
    }

    /// See [`crate::Client::read`].
    pub fn read(&mut self, id: Id, addr: u16, count: u16) -> Result<Vec<u8>, Error> {
        block_on(self.0.read(id, addr, count))
    }

    /// See [`crate::Client::write`].
    pub fn write(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        block_on(self.0.write(id, addr, data))
    }

    /// See [`crate::Client::write_hold`].
    pub fn write_hold(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        block_on(self.0.write_hold(id, addr, data))
    }

    /// See [`crate::Client::write_noreply`].
    pub fn write_noreply(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        block_on(self.0.write_noreply(id, addr, data))
    }

    /// See [`crate::Client::gread`].
    pub fn gread(&mut self, ids: &[Id], addr: u16, count: u16) -> Result<Chain, Error> {
        block_on(self.0.gread(ids, addr, count))
    }

    /// See [`crate::Client::gwrite`].
    pub fn gwrite(&mut self, addr: u16, count: u16, pairs: &[(Id, &[u8])]) -> Result<(), Error> {
        block_on(self.0.gwrite(addr, count, pairs))
    }

    /// See [`crate::Client::gwrite_hold`].
    pub fn gwrite_hold(
        &mut self,
        addr: u16,
        count: u16,
        pairs: &[(Id, &[u8])],
    ) -> Result<(), Error> {
        block_on(self.0.gwrite_hold(addr, count, pairs))
    }

    /// See [`crate::Client::commit`].
    pub fn commit(&mut self) -> Result<(), Error> {
        block_on(self.0.commit())
    }

    /// See [`crate::Client::rescue`].
    pub fn rescue(&mut self) -> Result<(), Error> {
        block_on(self.0.rescue())
    }

    /// See [`crate::Client::bus_baud`].
    pub fn bus_baud(&mut self, rate: BaudRate) -> Result<(), Error> {
        block_on(self.0.bus_baud(rate))
    }

    /// See [`crate::Client::set_bus`].
    pub fn set_bus(&mut self, mode: BusMode, bps: u32) -> Result<(), Error> {
        block_on(self.0.set_bus(mode, bps))
    }

    /// See [`crate::Client::tb_exchange`].
    pub fn tb_exchange(
        &mut self,
        expect: Expect,
        cmd: u8,
        addr: u32,
        flags: u8,
        data: &[u8],
    ) -> Result<TbReply, Error> {
        block_on(self.0.tb_exchange(expect, cmd, addr, flags, data))
    }

    /// See [`crate::Client::set_response_deadline`].
    pub fn set_response_deadline(&mut self, us: u16) -> Result<(), Error> {
        block_on(self.0.set_response_deadline(us))
    }

    /// See [`crate::Client::set_rails`].
    pub fn set_rails(&mut self, v3v3: bool, v5: bool) -> Result<(bool, bool), Error> {
        block_on(self.0.set_rails(v3v3, v5))
    }

    /// See [`crate::Client::set_rail_3v3`].
    pub fn set_rail_3v3(&mut self, on: bool) -> Result<(bool, bool), Error> {
        block_on(self.0.set_rail_3v3(on))
    }

    /// See [`crate::Client::set_rail_5v`].
    pub fn set_rail_5v(&mut self, on: bool) -> Result<(bool, bool), Error> {
        block_on(self.0.set_rail_5v(on))
    }

    /// See [`crate::Client::rails`].
    pub fn rails(&mut self) -> Result<(bool, bool), Error> {
        block_on(self.0.rails())
    }

    /// See [`crate::Client::enter_bootloader`].
    pub fn enter_bootloader(&mut self) -> Result<(), Error> {
        block_on(self.0.enter_bootloader())
    }

    /// See [`crate::Client::discover`].
    pub fn discover(&mut self) -> Result<Vec<Found>, Error> {
        block_on(self.0.discover())
    }

    /// See [`crate::Client::bus_present`].
    pub fn bus_present(&mut self) -> Result<bool, Error> {
        block_on(self.0.bus_present())
    }

    /// See [`crate::Client::find_bus_baud`].
    pub fn find_bus_baud(&mut self) -> Result<Option<BaudRate>, Error> {
        block_on(self.0.find_bus_baud())
    }

    /// See [`crate::Client::assign`].
    pub fn assign(&mut self, uid: &Uid, new_id: Id) -> Result<(), Error> {
        block_on(self.0.assign(uid, new_id))
    }

    /// See [`crate::Client::cal`].
    pub fn cal(&mut self, trains: u8, gap_us: u16, gaps: u8) -> Result<(), Error> {
        block_on(self.0.cal(trains, gap_us, gaps))
    }

    /// See [`crate::Client::save`].
    pub fn save(&mut self, id: Id) -> Result<(), Error> {
        block_on(self.0.save(id))
    }

    /// See [`crate::Client::reboot`].
    pub fn reboot(&mut self, id: Id) -> Result<(), Error> {
        block_on(self.0.reboot(id))
    }

    /// See [`crate::Client::reboot_bootloader`].
    pub fn reboot_bootloader(&mut self, id: Id, baud: BaudRate) -> Result<(), Error> {
        block_on(self.0.reboot_bootloader(id, baud))
    }

    /// See [`crate::Client::factory`].
    pub fn factory(&mut self, id: Id) -> Result<(), Error> {
        block_on(self.0.factory(id))
    }

    /// See [`crate::Client::rescue_sweep`].
    pub fn rescue_sweep(&mut self, ids: &[Id]) -> Result<Vec<(Id, bool)>, Error> {
        block_on(self.0.rescue_sweep(ids))
    }

    /// See [`crate::Client::set_baud`].
    pub fn set_baud(&mut self, ids: &[Id], rate: BaudRate) -> Result<Vec<(Id, bool)>, Error> {
        block_on(self.0.set_baud(ids, rate))
    }

    /// See [`crate::Client::cal_verify`].
    pub fn cal_verify(
        &mut self,
        ids: &[Id],
        trains: u8,
        gap_us: u16,
        gaps: u8,
    ) -> Result<Vec<CalTrace>, Error> {
        block_on(self.0.cal_verify(ids, trains, gap_us, gaps))
    }

    /// See [`crate::Client::boot_select`].
    pub fn boot_select(&mut self, seed: u8, prefix: &[u8], bits: u8) -> Result<Selected, Error> {
        block_on(self.0.boot_select(seed, prefix, bits))
    }

    /// See [`crate::Client::boot_discover`].
    pub fn boot_discover(&mut self) -> Result<Vec<BootUid>, Error> {
        block_on(self.0.boot_discover())
    }

    /// See [`crate::Client::boot_info`].
    pub fn boot_info(&mut self) -> Result<BootInfo, Error> {
        block_on(self.0.boot_info())
    }

    /// See [`crate::Client::boot_erase`].
    pub fn boot_erase(&mut self, addr: u32, byte_count: u16) -> Result<(), Error> {
        block_on(self.0.boot_erase(addr, byte_count))
    }

    /// See [`crate::Client::boot_write`].
    pub fn boot_write(&mut self, addr: u32, data: &[u8], flags: WriteFlags) -> Result<(), Error> {
        block_on(self.0.boot_write(addr, data, flags))
    }

    /// See [`crate::Client::boot_verify`].
    pub fn boot_verify(&mut self, app_size: u32) -> Result<u16, Error> {
        block_on(self.0.boot_verify(app_size))
    }

    /// See [`crate::Client::boot_reset`].
    pub fn boot_reset(
        &mut self,
        flags: ResetFlags,
        baud: Option<boot::TbBaudRate>,
    ) -> Result<(), Error> {
        block_on(self.0.boot_reset(flags, baud))
    }

    /// See [`crate::Client::boot_reset_all`].
    pub fn boot_reset_all(&mut self) -> Result<(), Error> {
        block_on(self.0.boot_reset_all())
    }

    /// See [`crate::Client::boot_install`].
    pub fn boot_install(
        &mut self,
        uid: &BootUid,
        image: &Image,
        progress: impl FnMut(u32, u32),
    ) -> Result<(), Error> {
        block_on(self.0.boot_install(uid, image, progress))
    }

    /// See [`crate::Client::boot_apps`].
    pub fn boot_apps(&mut self) -> Result<Vec<(BaudRate, Found)>, Error> {
        block_on(self.0.boot_apps())
    }

    /// See [`crate::Client::boot_enter`].
    pub fn boot_enter(&mut self, rate: BaudRate) -> Result<Vec<Found>, Error> {
        block_on(self.0.boot_enter(rate))
    }

    /// See [`crate::Client::boot_list`].
    pub fn boot_list(&mut self) -> Result<Vec<BootDevice>, Error> {
        block_on(self.0.boot_list())
    }

    /// See [`crate::Client::boot_confirm`].
    pub fn boot_confirm(
        &mut self,
        waiting: &[Found],
        installed: &[BootUid],
        version: u16,
    ) -> Result<Vec<Device>, Error> {
        block_on(self.0.boot_confirm(waiting, installed, version))
    }

    /// See [`crate::Client::boot_update`].
    pub fn boot_update(
        &mut self,
        image: &Image,
        chosen: &Chosen,
        rate: BaudRate,
        progress: impl FnMut(Progress<'_>),
    ) -> Result<Report, UpdateError> {
        block_on(self.0.boot_update(image, chosen, rate, progress))
    }

    /// See [`crate::Client::identity`].
    pub fn identity(&mut self, id: Id) -> Result<Identity, Error> {
        block_on(self.0.identity(id))
    }

    /// See [`crate::Client::health`].
    pub fn health(&mut self, id: Id) -> Result<Health, Error> {
        block_on(self.0.health(id))
    }

    /// See [`crate::Client::clear_counters`].
    pub fn clear_counters(&mut self, id: Id) -> Result<(), Error> {
        block_on(self.0.clear_counters(id))
    }

    /// See [`crate::Client::sync_response_deadline`].
    pub fn sync_response_deadline(&mut self, ids: &[Id], us: u16) -> Result<Vec<(Id, u16)>, Error> {
        block_on(self.0.sync_response_deadline(ids, us))
    }

    /// See [`crate::Client::read_span`].
    pub fn read_span(&mut self, id: Id, lo: u16, hi: u16) -> Result<Vec<u8>, Error> {
        block_on(self.0.read_span(id, lo, hi))
    }

    /// See [`crate::Client::store_state`].
    pub fn store_state(&mut self, id: Id, d: &Descriptor) -> Result<StoreState, Error> {
        block_on(self.0.store_state(id, d))
    }

    /// See [`crate::Client::gear_class`].
    pub fn gear_class(&mut self, id: Id, d: &Descriptor) -> Result<GearClass, Error> {
        block_on(self.0.gear_class(id, d))
    }

    /// See [`crate::Client::pos_lut`].
    pub fn pos_lut(&mut self, id: Id, d: &Descriptor) -> Result<PosLut, Error> {
        block_on(self.0.pos_lut(id, d))
    }

    /// See [`crate::Client::pos_lut_state`].
    pub fn pos_lut_state(&mut self, id: Id, d: &Descriptor) -> Result<u8, Error> {
        block_on(self.0.pos_lut_state(id, d))
    }

    /// See [`crate::Client::pos_lut_effective`].
    pub fn pos_lut_effective(
        &mut self,
        id: Id,
        d: &Descriptor,
    ) -> Result<Option<[i16; pos_lut::INTERVALS]>, Error> {
        block_on(self.0.pos_lut_effective(id, d))
    }

    /// See [`crate::Client::pos_lut_write`].
    pub fn pos_lut_write(
        &mut self,
        id: Id,
        d: &Descriptor,
        points: &[i16; pos_lut::INTERVALS],
    ) -> Result<(), Error> {
        block_on(self.0.pos_lut_write(id, d, points))
    }

    /// See [`crate::Client::pos_lut_clear`].
    pub fn pos_lut_clear(&mut self, id: Id, d: &Descriptor) -> Result<(), Error> {
        block_on(self.0.pos_lut_clear(id, d))
    }

    /// See [`crate::Client::pos_lut_recommit`].
    pub fn pos_lut_recommit(&mut self, id: Id, d: &Descriptor) -> Result<u8, Error> {
        block_on(self.0.pos_lut_recommit(id, d))
    }

    /// See [`crate::Client::read_profile`].
    pub fn read_profile(&mut self, id: Id, slot: u8) -> Result<Vec<u8>, Error> {
        block_on(self.0.read_profile(id, slot))
    }

    /// See [`crate::Client::gread_profile`].
    pub fn gread_profile(&mut self, ids: &[Id], slot: u8) -> Result<Chain, Error> {
        block_on(self.0.gread_profile(ids, slot))
    }

    /// See [`crate::Client::step`].
    pub fn step(&mut self, cycle: &Cycle, payloads: &[&[u8]]) -> Result<Chain, Error> {
        block_on(self.0.step(cycle, payloads))
    }
}

#[cfg(feature = "instrument")]
impl<P: Pipe> Client<P> {
    /// See [`crate::Client::wire_send`].
    pub fn wire_send(&mut self, bytes: &[u8]) -> Result<u32, Error> {
        block_on(self.0.wire_send(bytes))
    }

    /// See [`crate::Client::wire_burst`].
    pub fn wire_burst(&mut self, frames: &[&[u8]]) -> Result<u32, Error> {
        block_on(self.0.wire_burst(frames))
    }

    /// See [`crate::Client::wire_burst_stream_max`].
    pub fn wire_burst_stream_max(&self) -> usize {
        self.0.wire_burst_stream_max()
    }

    /// See [`crate::Client::wire_pulse_low`].
    pub fn wire_pulse_low(&mut self, us: u16) -> Result<u32, Error> {
        block_on(self.0.wire_pulse_low(us))
    }

    /// See [`crate::Client::wire_train`].
    pub fn wire_train(&mut self, announce: &[u8], gap_us: u16, breaks: u8) -> Result<u32, Error> {
        block_on(self.0.wire_train(announce, gap_us, breaks))
    }

    /// See [`crate::Client::wire_baud`].
    pub fn wire_baud(&mut self, bps: u32) -> Result<(), Error> {
        block_on(self.0.wire_baud(bps))
    }

    /// See [`crate::Client::drain_edges`].
    pub fn drain_edges(&mut self) -> Result<EdgeDrain, Error> {
        block_on(self.0.drain_edges())
    }

    /// See [`crate::Client::reset_capture`].
    pub fn reset_capture(&mut self) -> Result<(), Error> {
        block_on(self.0.reset_capture())
    }

    /// See [`crate::Client::panic_adapter`].
    pub fn panic_adapter(&mut self) -> Result<(), Error> {
        block_on(self.0.panic_adapter())
    }
}

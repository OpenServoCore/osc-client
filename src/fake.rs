//! The fake adapter: the adapter's own protocol server and bus controller,
//! run with the servos' own firmware stacks in a discrete-event simulator,
//! behind the [`Pipe`] trait. It runs the whole stack with no hardware. Time
//! is simulator time, so every reply window ends at once and the same way
//! on every run.

use osc_adapter_protocol::kind;
use osc_integration::sim::{RamStore, Sim, WireFrame};
use osc_protocol::wire::{Id, UID_LEN};
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table::ControlTable;
use osc_servo_core::estimator::thermal::{self, NtcCfg, ThermFlags, UNSET_CC};
use osc_servo_core::kernel::belt;
use osc_servo_core::kernel::phases::loops::limits::{
    FoldIn, LimitState, SLOW_PERIOD_MS, tau_shift, yield_current_or_cap,
};

use crate::pipe::{Pipe, PipeError};

pub use osc_integration::plant::duty_counts;
pub use osc_integration::sim::{TelSample, tel_sample};
pub use osc_servo_abi::table::telemetry::{TelemetryTick, TickFlags};

/// The values that make a simulated servo read back like a servo that was
/// calibrated and identified, and not like one that never was: the
/// osc-dev-v006 board's own data, the calibration of an SG90 and the
/// identified motor of an MG90.
pub mod seed {
    use osc_integration::sim::{CalibSense, CalibSenseExt, DEV_V006_SENSE, DEV_V006_SENSE_EXT};

    /// The board's sense data. The firmware writes it at every start-up,
    /// and it is read-only in the table, so FACTORY never changes it.
    pub const SENSE: CalibSense = DEV_V006_SENSE;
    /// The rest of the board's sense data, written as [`SENSE`] is.
    pub const SENSE_EXT: CalibSenseExt = DEV_V006_SENSE_EXT;

    // Table state a calibration writes and SAVEs: the CALIB region and the
    // CONFIG travel limits. FACTORY wipes every one of them.
    /// CALIB `raw_min`.
    pub const RAW_MIN: u16 = 5;
    /// CALIB `raw_max`.
    pub const RAW_MAX: u16 = 4095;
    /// CALIB `angle_min_cdeg`.
    pub const ANGLE_MIN_CDEG: i16 = 0;
    /// CALIB `angle_max_cdeg`.
    pub const ANGLE_MAX_CDEG: i16 = 20200;
    /// CALIB `gear_ratio_centi`.
    pub const GEAR_RATIO_CENTI: u16 = 25464;
    /// CALIB `gear_class`: the calibrated servo is an SG90, with a plastic
    /// train.
    pub const GEAR_CLASS: u8 = 1;
    /// CONFIG `pos_min_phys_counts`.
    pub const POS_MIN_PHYS_COUNTS: i32 = 5;
    /// CONFIG `pos_max_phys_counts`.
    pub const POS_MAX_PHYS_COUNTS: i32 = 4095;
    /// CONFIG `pos_min_soft_counts`.
    pub const POS_MIN_SOFT_COUNTS: i32 = 228;
    /// CONFIG `pos_max_soft_counts`.
    pub const POS_MAX_SOFT_COUNTS: i32 = 3872;
    /// CONFIG `drive_polarity`.
    pub const DRIVE_POLARITY: bool = true;
    /// CONFIG `current_limit_counts`, 500 mA through the board's shunt. While
    /// it or [`SPEED_CEILING_CPS`] reads 0, the servo refuses every closed
    /// mode.
    pub const CURRENT_LIMIT_COUNTS: u16 = osc_servo_abi::units::current_counts(
        500,
        &osc_servo_abi::units::ShuntChain {
            shunt_r_mohm: SENSE.shunt_r_mohm,
            gain_milli: SENSE.shunt_gain_milli,
            vdd_mv: SENSE.vdd_mv,
        },
    );
    /// CONFIG `speed_ceiling_cps`.
    pub const SPEED_CEILING_CPS: u16 = 1500;
    // The identified motor, fitted on a 2S rail. A nonzero Ke is what lets
    // the servo run its closed modes.
    /// CALIB `r_q12`.
    pub const R_Q12: u16 = 7270;
    /// CALIB `recip_ke_q610`.
    pub const RECIP_KE_Q610: u16 = 6957;
    /// CALIB `b_i_q313`.
    pub const B_I_Q313: u16 = 2427;
    /// CALIB `fric_fc_counts`.
    pub const FRIC_FC_COUNTS: u16 = 53;
    /// CALIB `fric_fv_q016`.
    pub const FRIC_FV_Q016: u16 = 356;
    /// CALIB `ke_vpc_q412`.
    pub const KE_VPC_Q412: u16 = 603;
    // The winding estimate's rise for an MG90 on this board, and the curve
    // of the 10K/10K/3950 NTC divider.
    /// CALIB `th_rise_q016`.
    pub const TH_RISE_Q016: u16 = 1044;
    /// CALIB `ntc_raw_ref`.
    pub const NTC_RAW_REF: u16 = 2048;
    /// CALIB `ntc_t_ref_cc`.
    pub const NTC_T_REF_CC: i16 = 2500;
    /// CALIB `ntc_k1_q88`.
    pub const NTC_K1_Q88: i16 = 563;
    /// CALIB `ntc_k2_q24`.
    pub const NTC_K2_Q24: u16 = 5779;
    /// The NTC divider reading at 28 C (beta curve). The fake writes it into
    /// a servo's `ntc_raw` whenever that register reads 0.
    pub const NTC_RAW_ROOM: u16 = 1913;
}

/// A fake servo's winding estimate.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Therm {
    /// The seed writes the thermal calibration, and `t_winding_cc` reads the
    /// NTC temperature plus a rise. The rise follows the mean square of the
    /// track's current ([`FakePipe::set_track`]) with the time constant
    /// [`heat_tau_s`] gives. Without a track the mean square is 0, so the
    /// rise falls to 0.
    #[default]
    On,
    /// No thermal block: `t_winding_cc` reads the sentinel.
    Off,
}

/// The fake's stand-in for the kernel winding estimate (the sim runs no
/// kernel).
#[derive(Default)]
struct Winding {
    heat: f64,
    i_sq_mean: f64,
    at_us: u64,
}

impl Winding {
    /// Advance to `now_us` and publish what the kernel would: UNSET under
    /// the firmware's own predicate, else NTC plus the excess; `i_lim` the
    /// limit fold's electrical ceiling; the modes the belt refuses on the
    /// table's constants.
    fn publish(&mut self, t: &mut ControlTable, now_us: u64) {
        let th = t.calib.thermal;
        let raw = match t.telemetry.tick.ntc_raw {
            0 => seed::NTC_RAW_ROOM,
            r => r,
        };
        let ntc = NtcCfg {
            raw_ref: th.ntc_raw_ref,
            t_ref_cc: th.ntc_t_ref_cc,
            k1_q88: th.ntc_k1_q88,
            k2_q24: th.ntc_k2_q24,
        };
        let lim = t.config.limits;
        let dt_s = now_us.saturating_sub(self.at_us) as f64 * 1e-6;
        self.at_us = now_us;
        let t_ntc = thermal::ntc_cc(raw, &ntc);
        let (t_cc, flags) = match t_ntc {
            Some(base) if th.th_rise_q016 != 0 => {
                let tau_s = heat_tau_s(t.config.thermal.thermal_tau_s);
                self.heat += (self.i_sq_mean - self.heat) * -(-dt_s / tau_s).exp_m1();
                let t_cc = base as i32 + thermal::rise_cc(self.heat as u32, th.th_rise_q016);
                (
                    t_cc.clamp(i16::MIN as i32 + 1, i16::MAX as i32) as i16,
                    ThermFlags::empty(),
                )
            }
            _ => (UNSET_CC, ThermFlags::UNSET),
        };
        let mut limits = LimitState::new();
        let mut lim = lim;
        lim.yield_current_counts = yield_current_or_cap(&lim);
        let travel = t.config.pos_soft.or_stops(&t.config.pos_phys);
        let fold = limits.fold(&FoldIn::default(), &lim, &travel);
        t.telemetry.tick.ntc_raw = raw;
        t.telemetry.estimates.t_winding_cc = t_cc;
        t.telemetry.estimates.i_lim_counts = fold.lim;
        t.telemetry.estimates.t_ntc_cc = t_ntc.unwrap_or(0);
        t.telemetry.estimates.therm_flags = flags;
        let m = t.calib.motor;
        t.telemetry.state.refused_modes = belt::of(
            m.recip_ke_q610,
            m.ke_vpc_q412,
            t.config.limits.current_limit_counts,
            t.config.loop_position.speed_ceiling_cps,
        );
    }
}

/// Returns the time constant, in seconds, of the firmware's winding heat
/// average for `thermal_tau_s`, the CONFIG field of that name in seconds.
/// It is a power of two of the firmware's 16 ms heat periods, the one
/// nearest to `thermal_tau_s`.
pub fn heat_tau_s(thermal_tau_s: u16) -> f64 {
    (1u32 << tau_shift(thermal_tau_s)) as f64 * SLOW_PERIOD_MS as f64 / 1000.0
}

/// A UID made from `id` with splitmix64, for a caller to give a fake servo
/// through `sim_mut().seed_servo_uid`. The same id always gives the same
/// UID, and its bits vary as a real part's do. [`FakePipe::new`] does not
/// use it.
pub fn uid_of(id: u8) -> [u8; UID_LEN] {
    let mut s = 0x05C0_DE00_0000_0000 | id as u64;
    let mut out = [0u8; UID_LEN];
    for w in out.chunks_mut(8) {
        s = s.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = s;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        w.copy_from_slice(&(z ^ (z >> 31)).to_le_bytes());
    }
    out
}

/// A [`Pipe`] to a fake adapter with a fleet of simulated servos.
pub struct FakePipe {
    sim: Sim,
    frames: Vec<WireFrame>,
    windings: Vec<Winding>,
    lose: u32,
    deaf: u8,
    /// Where the next read ends early (see [`FakePipe::cut_next_read`]).
    cut: Option<usize>,
    /// Bytes the adapter sent that the last read left for the next one.
    held: Vec<u8>,
}

impl FakePipe {
    /// A fake adapter at `rate` with one simulated servo on each id of
    /// `servo_ids`. Each servo's UID is `[id; 16]` until a caller seeds
    /// another through [`Self::sim_mut`] (see [`uid_of`]). Each servo gets
    /// a store for SAVE that is leaked, so every call keeps that memory
    /// until the program ends.
    pub fn new(rate: BaudRate, servo_ids: &[u8]) -> Self {
        let mut sim = Sim::new(rate);
        sim.attach_bus_controller();
        sim.attach_adapter();
        for &id in servo_ids {
            // One store per servo, leaked: the sim wants `&'static`, and a
            // fake fleet lives as long as the client that owns it, so the
            // leak is bounded by the roster. Without a store the servo
            // answers SAVE and FACTORY `hardware` (protocol sec 8.4).
            sim.add_servo_with_store(id, RamStore::leak());
        }
        // SAVE/FACTORY only mean anything with the reboot behind them: the
        // sim's main loop honors the staged reset, so a wiped store boots
        // board defaults and the servo answers on its default id again.
        sim.set_self_reboot(true);
        Self {
            sim,
            frames: Vec::new(),
            windings: servo_ids.iter().map(|_| Winding::default()).collect(),
            lose: 0,
            deaf: (1..=0xF9).find(|i| !servo_ids.contains(i)).unwrap_or(0xF9),
            cut: None,
            held: Vec::new(),
        }
    }

    /// The next `n` unicast exchanges, this send's first, are lost on the
    /// wire: each goes out addressed to an id the roster this pipe was made
    /// with does not hold, so no servo acts on it and the adapter times out,
    /// as it does on a frame a servo dropped (protocol sec 4.3).
    pub fn lose_next(&mut self, n: u32) {
        self.lose = n;
    }

    /// The next read ends after `at` bytes, as a host read does at a short
    /// packet, and the bytes past it come with the read after. The adapter
    /// sends such a packet where its IN queue wraps, at any record boundary
    /// (adapter-protocol sec 11.2). A cut inside a record stands for any other place a
    /// transfer may end.
    pub fn cut_next_read(&mut self, at: usize) {
        self.cut = Some(at);
    }

    /// The simulator, to seed UIDs, look at tables and read its counters.
    pub fn sim_mut(&mut self) -> &mut Sim {
        &mut self.sim
    }

    /// Servo `i` carries the osc-dev-v006 board's sense data as board data
    /// ([`seed::SENSE`], [`seed::SENSE_EXT`]). The firmware writes it again
    /// at every start-up, so FACTORY leaves it in place. Alone, the servo is
    /// factory-fresh (both images on their defaults, never saved, never
    /// identified).
    pub fn seed_board(&mut self, i: usize) {
        self.sim.set_servo_sense(i, seed::SENSE, seed::SENSE_EXT);
        self.publish_therm();
    }

    /// Servo `i` comes up calibrated and identified ([`seed`]): the CALIB
    /// values, the travel limits and the identified motor are written and
    /// SAVEd, then the board data goes in. The app then reads real units
    /// from the first scan with both images loaded, a reboot keeps them,
    /// and FACTORY wipes them back to board defaults, as on hardware
    /// (protocol secs 8.4 and 8.5).
    pub fn seed_calibrated(&mut self, i: usize) {
        self.seed_calibrated_with(i, Therm::On);
    }

    /// [`Self::seed_calibrated`] with the winding estimate as `therm`.
    pub fn seed_calibrated_with(&mut self, i: usize, therm: Therm) {
        self.sim.servo_table_mut(i, |t| {
            t.calib.pot.raw_min = seed::RAW_MIN;
            t.calib.pot.raw_max = seed::RAW_MAX;
            t.calib.kinematics.angle_min_cdeg = seed::ANGLE_MIN_CDEG;
            t.calib.kinematics.angle_max_cdeg = seed::ANGLE_MAX_CDEG;
            t.calib.kinematics.gear_ratio_centi = seed::GEAR_RATIO_CENTI;
            t.calib.gear.gear_class = seed::GEAR_CLASS;
            t.calib.motor.r_q12 = seed::R_Q12;
            t.calib.motor.recip_ke_q610 = seed::RECIP_KE_Q610;
            t.calib.motor.b_i_q313 = seed::B_I_Q313;
            t.calib.motor.fric_fc_counts = seed::FRIC_FC_COUNTS;
            t.calib.motor.fric_fv_q016 = seed::FRIC_FV_Q016;
            t.calib.motor.ke_vpc_q412 = seed::KE_VPC_Q412;
            t.config.pos_phys.pos_min_phys_counts = seed::POS_MIN_PHYS_COUNTS;
            t.config.pos_phys.pos_max_phys_counts = seed::POS_MAX_PHYS_COUNTS;
            t.config.pos_soft.pos_min_soft_counts = seed::POS_MIN_SOFT_COUNTS;
            t.config.pos_soft.pos_max_soft_counts = seed::POS_MAX_SOFT_COUNTS;
            t.config.limits.drive_polarity = seed::DRIVE_POLARITY;
            t.config.limits.current_limit_counts = seed::CURRENT_LIMIT_COUNTS;
            t.config.loop_position.speed_ceiling_cps = seed::SPEED_CEILING_CPS;
            if therm != Therm::Off {
                let th = &mut t.calib.thermal;
                th.th_rise_q016 = seed::TH_RISE_Q016;
                th.ntc_raw_ref = seed::NTC_RAW_REF;
                th.ntc_t_ref_cc = seed::NTC_T_REF_CC;
                th.ntc_k1_q88 = seed::NTC_K1_Q88;
                th.ntc_k2_q24 = seed::NTC_K2_Q24;
            }
        });
        self.sim.persist_servo(i);
        // The sense swap power-cycles the servo onto the images just saved:
        // the boot verdict is the firmware's own, not a flag set here.
        self.seed_board(i);
    }

    /// Servo `i` (roster index) plays `track` back, one row per 50 us
    /// control tick, and starts again at the end. Its bursts and live
    /// telemetry registers show the recorded rows in place of generated
    /// samples. An empty track brings the generated samples back.
    pub fn set_track(&mut self, i: usize, track: Vec<TelSample>) {
        let n = track.len().max(1) as f64;
        self.windings[i].i_sq_mean = track
            .iter()
            .map(|s| (s.tick.i_tick_counts as f64).powi(2))
            .sum::<f64>()
            / n;
        self.sim.set_track(i, track);
        self.publish_therm();
    }

    fn publish_therm(&mut self) {
        let now = self.sim.now_us();
        for (i, w) in self.windings.iter_mut().enumerate() {
            self.sim.servo_table_mut(i, |t| w.publish(t, now));
        }
    }

    /// The host closes and reopens the adapter: every open configures it,
    /// which starts a fresh session (see `Sim::adapter_reopen`).
    pub fn reopen(&mut self) {
        self.sim.adapter_reopen();
    }

    /// Takes the wire frames recorded since the last call, with their
    /// simulator timing, which is the same on every run.
    pub fn take_frames(&mut self) -> Vec<WireFrame> {
        std::mem::take(&mut self.frames)
    }
}

impl Pipe for FakePipe {
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        let mut lost;
        // Where the request's osc id sits: after the header, and after
        // `window_us` in OSC_STREAM.
        let id_at = match bytes.get(2) {
            Some(&kind::OSC_EXCHANGE) => Some(5),
            Some(&kind::OSC_STREAM) => Some(9),
            _ => None,
        };
        let bytes = match id_at.and_then(|at| Some((at, *bytes.get(at)?))) {
            Some((at, id)) if self.lose > 0 && Id::new(id).is_unicast() => {
                self.lose -= 1;
                lost = bytes.to_vec();
                lost[at] = self.deaf;
                &lost[..]
            }
            _ => bytes,
        };
        self.sim.adapter_send(bytes);
        // Play the whole exchange out; records accumulate for recv.
        self.frames.extend(self.sim.run());
        self.publish_therm();
        Ok(())
    }

    async fn recv(&mut self) -> Result<Vec<u8>, PipeError> {
        let mut out = std::mem::take(&mut self.held);
        out.extend(self.sim.adapter_recv());
        if let Some(at) = self.cut.take().filter(|&at| at < out.len()) {
            self.held = out.split_off(at);
        }
        if out.is_empty() {
            // Every send resolves its records synchronously (sim time), so
            // an empty recv means the client awaits something that will
            // never come - fail fast instead of pending into the guard.
            return Err(PipeError::Io("fake adapter has nothing to deliver".into()));
        }
        Ok(out)
    }

    async fn pause(&mut self, d: std::time::Duration) {
        self.sim.idle(d.as_micros() as u64);
        self.publish_therm();
    }
}

use osc_client::adapter_protocol::request::Request;
use osc_client::blocking::Client;
use osc_client::fake::FakePipe;
use osc_client::session::{AdapterInfo, Record, Session};
use osc_client::{
    BaudRate, BusMode, Error, ErrorCode, Expect, Id, Inst, Invalid, LinkError, Opcode, Outcome,
    ResultCode,
};

use crate::support::fleet;

#[test]
fn connect_reports_adapter_info() {
    use osc_adapter_core::server::{MAX_REQUEST, MAX_RESPONSE};
    use osc_client::adapter_protocol::code::Features;
    use osc_client::adapter_protocol::result::VERSION;
    let c = fleet(&[1]);
    let info = c.info();
    assert_eq!(info.version, VERSION);
    assert!(info.ticks_per_us > 0);
    // The sim stands in for a LinkE.
    let instrument = if cfg!(feature = "instrument") {
        Features::INSTRUMENT
    } else {
        0
    };
    assert_eq!(
        info.features,
        Features(Features::RAILS | Features::ADAPTER_IAP | Features::TINYBOOT | instrument)
    );
    assert_eq!(info.max_request as usize, MAX_REQUEST);
    assert_eq!(info.max_response as usize, MAX_RESPONSE);
    assert_eq!(
        info.max_tb_payload as usize,
        osc_bus_controller::engine::MAX_TB_PAYLOAD
    );
    assert_eq!(info.mode, BusMode::Osc);
    assert_eq!(info.bps, 1_000_000);
    assert_eq!(info.deadline_us, 1000);
    // A chip-less adapter has nothing to report.
    assert_eq!(info.diag, Default::default());
}

#[test]
fn adapter_errors_surface_as_their_reject_reason() {
    let mut c = fleet(&[5]);
    // An ERROR on the active seq names its code; the session stays in step.
    let read = Inst::instruction(Opcode::Read, 0);
    assert_eq!(
        c.exchange(Id::new(5), read, &[1]).unwrap_err(),
        Error::Link(LinkError::Rejected(ErrorCode::BadPayload))
    );
    let status = Inst::status(ResultCode::Ok, false);
    assert_eq!(
        c.exchange(Id::new(5), status, &[]).unwrap_err(),
        Error::Link(LinkError::Rejected(ErrorCode::BadInst))
    );
    c.ping(Id::new(5)).expect("still in step");

    // A framing breach answers on no seq; the client surfaces it as the
    // adapter refusing its request, and only a new session recovers.
    let mut pipe = c.into_pipe();
    pipe.sim_mut().adapter_send(&[1, 0]);
    assert_eq!(
        Client::connect(pipe).err(),
        Some(Error::Link(LinkError::Rejected(ErrorCode::Framing)))
    );
}

#[test]
fn a_new_session_recovers_from_a_framing_breach() {
    let mut pipe = FakePipe::new(BaudRate::B1000000, &[5]);
    pipe.sim_mut().adapter_send(&[0xFF, 0xFF]);
    pipe.reopen();
    let mut c = Client::connect(pipe).expect("connect");
    c.ping(Id::new(5)).expect("ping");
}

#[test]
fn rails_and_bootloader_ack() {
    let mut c = fleet(&[1]);
    assert_eq!(c.set_rails(true, false).expect("rails"), (true, false));
    c.enter_bootloader().expect("bootloader");
}

#[test]
fn rails_masked_sets_compose_and_read_back() {
    let mut c = fleet(&[1]);
    // Boot mirror: both rails on.
    assert_eq!(c.rails().expect("readback"), (true, true));
    assert_eq!(c.set_rail_5v(false).expect("5v off"), (true, false));
    assert_eq!(c.set_rail_3v3(false).expect("3v3 off"), (false, false));
    assert_eq!(c.set_rail_5v(true).expect("5v on"), (false, true));
    assert_eq!(c.rails().expect("readback"), (false, true));
}

/// GET_INFO sent beside the client's own session, so its answer is the
/// adapter's view rather than the client's cached copy.
fn fresh_info(c: &mut Client<FakePipe>) -> AdapterInfo {
    let mut s = Session::new();
    let mut out = Vec::new();
    s.encode(&mut out, &Request::GetInfo).expect("GET_INFO");
    let sim = c.pipe_mut().sim_mut();
    sim.adapter_send(&out);
    sim.run();
    s.on_bytes(&sim.adapter_recv());
    let Ok(Some(Record::Done { result, .. })) = s.next_record() else {
        panic!("no INFO");
    };
    AdapterInfo::parse(&result).expect("INFO parses")
}

const WRONG_MODE: Error = Error::Link(LinkError::Rejected(ErrorCode::WrongMode));
const TB_WINDOW_US: u32 = 5_000;

#[test]
fn set_bus_moves_the_bus_to_tinyboot_and_back() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 115_200).expect("to tinyboot");
    assert_eq!((c.info().mode, c.info().bps), (BusMode::Tinyboot, 115_200));
    let fresh = fresh_info(&mut c);
    assert_eq!((fresh.mode, fresh.bps), (BusMode::Tinyboot, 115_200));

    c.set_bus(BusMode::Osc, 2_000_000).expect("back to osc");
    assert_eq!((c.info().mode, c.info().bps), (BusMode::Osc, 2_000_000));
    let fresh = fresh_info(&mut c);
    assert_eq!((fresh.mode, fresh.bps), (BusMode::Osc, 2_000_000));
}

#[test]
fn tinyboot_mode_refuses_osc_exchanges() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 115_200).expect("to tinyboot");
    assert_eq!(c.ping(Id::new(1)).unwrap_err(), WRONG_MODE);
}

#[test]
fn osc_mode_refuses_tb_exchange() {
    let mut c = fleet(&[1]);
    assert_eq!(
        c.tb_exchange(collect(), 0, 0, 0, &[]).unwrap_err(),
        WRONG_MODE
    );
}

#[test]
fn tb_collect_with_no_device_completes_empty() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 115_200).expect("to tinyboot");
    let r = c.tb_exchange(collect(), 0, 0, 0, &[]).expect("collect");
    assert_eq!(r.outcome, Outcome::Complete);
    assert!(r.frames.is_empty());
    assert_eq!(r.garble, 0);
}

#[test]
fn tb_expect_one_with_no_device_times_out() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 115_200).expect("to tinyboot");
    let r = c
        .tb_exchange(
            Expect::One {
                window_us: TB_WINDOW_US,
            },
            0,
            0,
            0,
            &[],
        )
        .expect("one");
    assert!(matches!(r.outcome, Outcome::Timeout { .. }), "{r:?}");
    assert!(r.frames.is_empty());
}

#[test]
fn tb_expect_none_is_sent() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 115_200).expect("to tinyboot");
    let r = c
        .tb_exchange(Expect::None, 3, 0x0008_0400, 0x01, &[0xDE, 0xAD])
        .expect("none");
    assert_eq!(r.outcome, Outcome::Sent);
    assert!(r.frames.is_empty());
}

#[test]
fn tb_addr_past_24_bits_is_refused_unsent() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 115_200).expect("to tinyboot");
    assert_eq!(
        c.tb_exchange(Expect::None, 3, 0x0100_0000, 0, &[])
            .unwrap_err(),
        Error::Invalid(Invalid::OutOfRange)
    );
    c.tb_exchange(Expect::None, 3, 0x00FF_FFFF, 0, &[])
        .expect("24-bit addr");
}

fn collect() -> Expect {
    Expect::Collect {
        window_us: TB_WINDOW_US,
    }
}

#[test]
fn reconnect_returns_the_bus_to_osc() {
    let mut c = fleet(&[1]);
    c.set_bus(BusMode::Tinyboot, 115_200).expect("to tinyboot");
    let mut pipe = c.into_pipe();
    pipe.reopen();
    let c = Client::connect(pipe).expect("reconnect");
    assert_eq!((c.info().mode, c.info().bps), (BusMode::Osc, 500_000));
}

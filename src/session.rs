//! The adapter session's record codec: requests onto the pipe's byte stream
//! and response records off it (adapter-protocol sec 3). It does no I/O. The
//! caller moves the bytes. It hands out the seq numbers and keeps the bytes
//! of a record not yet whole. One bus request is outstanding at a time
//! (adapter-protocol sec 3.2). The seq of each response shows when the
//! adapter and the pipe disagree.
//!
//! [`crate::Client`] runs a [`Session`] of its own, so a user of the client
//! does not need this module. [`Session`], [`Record`] and [`Tag`] are for a
//! program that speaks the adapter protocol over its own transport, or that
//! tests an adapter.

use osc_adapter_protocol::envelope::{self, SEQ_NONE};
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::response::Response;
use osc_adapter_protocol::{EncodeError, code::ErrorCode};

use crate::error::LinkError;

/// GET_INFO's result (adapter-protocol sec 5.1).
pub use osc_adapter_protocol::result::Info as AdapterInfo;

/// The longest record the session reads before INFO names the adapter's
/// `max_response`: its own buffer grows to any record `len` can count
/// (adapter-protocol sec 5.1).
const OWN_MAX_RESPONSE: usize = 2 + u16::MAX as usize;

/// What a request was sent as: the seq its responses carry and the kind its
/// DONE must echo.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tag {
    /// The seq of the request.
    pub seq: u16,
    /// The request kind.
    pub kind: u8,
}

/// One response record, owned (adapter-protocol sec 3.3). A response kind
/// the crate does not know is skipped and never shows up here
/// (adapter-protocol sec 4).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Record {
    /// A FRAME: one clean frame received from the bus.
    Frame {
        /// The seq of the request it belongs to.
        seq: u16,
        /// The position of the reply (adapter-protocol sec 3.3).
        slot: u8,
        /// The frame, without its framing and CRC.
        bytes: Vec<u8>,
    },
    /// A DONE: the request ended with this result.
    Done {
        /// The seq of the request.
        seq: u16,
        /// The request kind, echoed.
        kind: u8,
        /// The result of the request.
        result: Vec<u8>,
    },
    /// An ERROR: the adapter refused the request and sent nothing on the
    /// bus.
    Error {
        /// The seq of the request, or `0xFFFF` for a framing breach.
        seq: u16,
        /// The request kind, echoed.
        kind: u8,
        /// Why the adapter refused it.
        code: ErrorCode,
    },
}

/// The record codec of one adapter session, with no I/O. It encodes requests
/// under fresh seq numbers and reassembles response records from the bytes a
/// pipe delivers. [`crate::Client`] runs one over its pipe.
pub struct Session {
    rx: Vec<u8>,
    next_seq: u16,
    max_response: usize,
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}

impl Session {
    /// A codec for a new session, whose first request goes out on seq 0.
    pub fn new() -> Self {
        Self {
            rx: Vec::new(),
            next_seq: 0,
            max_response: OWN_MAX_RESPONSE,
        }
    }

    /// Appends `req` as one record to `out`, under a fresh seq.
    ///
    /// # Errors
    ///
    /// The crate's refusal of a field out of range, or of a record longer
    /// than its 16-bit `len` can count (adapter-protocol sec 3). Nothing is
    /// appended and no seq is used.
    pub fn encode(&mut self, out: &mut Vec<u8>, req: &Request<'_>) -> Result<Tag, EncodeError> {
        let seq = self.next_seq;
        let at = out.len();
        out.resize(at + req.encoded_len(), 0);
        if let Err(e) = req.encode(&mut out[at..], seq) {
            out.truncate(at);
            return Err(e);
        }
        self.next_seq = match seq.wrapping_add(1) {
            SEQ_NONE => 0,
            s => s,
        };
        Ok(Tag {
            seq,
            kind: req.kind(),
        })
    }

    /// The adapter's INFO `max_response`: a longer response record from here
    /// on means the stream is lost (adapter-protocol sec 3.5).
    pub fn set_max_response(&mut self, max: u16) {
        self.max_response = usize::from(max);
    }

    /// Adds a chunk the pipe delivered to the bytes not yet read.
    pub fn on_bytes(&mut self, chunk: &[u8]) {
        self.rx.extend_from_slice(chunk);
    }

    /// Takes the next response record off the bytes delivered, or `None`
    /// until one has arrived whole. A response kind the crate does not know
    /// is skipped.
    ///
    /// # Errors
    ///
    /// [`LinkError::Malformed`] for a `len` below 3 or past `max_response`,
    /// a request kind, or a FRAME, DONE or ERROR shorter than its layout.
    /// The bytes stay where they are, so every later call fails the same way
    /// (adapter-protocol sec 3.5).
    pub fn next_record(&mut self) -> Result<Option<Record>, LinkError> {
        loop {
            let Some((rec, used)) =
                envelope::split(&self.rx, self.max_response).map_err(|_| LinkError::Malformed)?
            else {
                return Ok(None);
            };
            let seq = rec.seq;
            let record = match Response::parse(&rec).map_err(|_| LinkError::Malformed)? {
                Response::Frame { slot, frame } => Some(Record::Frame {
                    seq,
                    slot,
                    bytes: frame.to_vec(),
                }),
                Response::Done { kind, result } => Some(Record::Done {
                    seq,
                    kind,
                    result: result.to_vec(),
                }),
                Response::Error { kind, code } => Some(Record::Error { seq, kind, code }),
                _ => None,
            };
            self.rx.drain(..used);
            if let Some(record) = record {
                return Ok(Some(record));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use osc_adapter_protocol::code::{BusMode, Expect, Outcome};
    use osc_adapter_protocol::kind;
    use osc_adapter_protocol::response;
    use osc_adapter_protocol::result::Exchange;
    use osc_protocol::wire::{Inst, Opcode};
    use osc_servo_abi::baud::BaudRate;

    use super::*;

    fn decode_one(bytes: &[u8]) -> Result<Option<Record>, LinkError> {
        let mut s = Session::new();
        s.on_bytes(bytes);
        s.next_record()
    }

    #[test]
    fn responses_decode() {
        let mut buf = [0u8; 64];
        let mut r = Exchange::default();
        r.outcome = Outcome::Timeout { slot: 1 };
        r.tick = 7;
        r.frames = 12;
        r.garble = 188;
        r.trailing = true;
        r.laps = 2;
        let n = response::done(&mut buf, 9, kind::OSC_EXCHANGE, &r).unwrap();
        let Ok(Some(Record::Done { seq, kind, result })) = decode_one(&buf[..n]) else {
            panic!("not a DONE");
        };
        assert_eq!((seq, kind), (9, kind::OSC_EXCHANGE));
        assert_eq!(Exchange::parse(&result), Ok(r));

        let n = response::osc_frame(&mut buf, 3, 2, 5, 0x80, (&[1u8, 2][..]).into()).unwrap();
        assert_eq!(
            decode_one(&buf[..n]),
            Ok(Some(Record::Frame {
                seq: 3,
                slot: 2,
                bytes: vec![5, 0x80, 1, 2]
            }))
        );

        let n = response::error(&mut buf, 4, kind::SET_BUS, ErrorCode::BadRate).unwrap();
        assert_eq!(
            decode_one(&buf[..n]),
            Ok(Some(Record::Error {
                seq: 4,
                kind: kind::SET_BUS,
                code: ErrorCode::BadRate
            }))
        );
    }

    #[test]
    fn decode_refuses_what_has_no_reading() {
        for bad in [
            // A request kind.
            &[3, 0, kind::GET_INFO, 0, 0][..],
            // DONE without its kind, FRAME without its slot.
            &[3, 0, kind::DONE, 0, 0],
            &[3, 0, kind::FRAME, 0, 0],
            // ERROR without its code.
            &[4, 0, kind::ERROR, 0, 0, 1],
            // `len` with no room for kind and seq.
            &[2, 0, kind::DONE, 0],
        ] {
            assert_eq!(decode_one(bad), Err(LinkError::Malformed), "{bad:?}");
        }
        assert_eq!(decode_one(&[9, 0, kind::DONE]), Ok(None), "partial");
    }

    /// adapter-protocol sec 4: a newer adapter's response kinds are skipped
    /// by their `len`, and a longer ERROR reads its two fields.
    #[test]
    fn decode_skips_an_unknown_response_kind_and_reads_a_longer_error() {
        let mut s = Session::new();
        s.on_bytes(&[4, 0, 0x83, 0, 0, 0xAA]);
        s.on_bytes(&[6, 0, kind::ERROR, 1, 0, kind::SET_BUS, 0x05, 0xEE, 0xEE]);
        assert_eq!(
            s.next_record(),
            Ok(Some(Record::Error {
                seq: 1,
                kind: kind::SET_BUS,
                code: ErrorCode::BadRate
            }))
        );
        assert_eq!(s.next_record(), Ok(None));
    }

    #[test]
    fn a_response_past_max_response_loses_the_stream() {
        let mut buf = [0u8; 64];
        let n = response::osc_frame(&mut buf, 0, 0, 1, 0x80, (&[0u8; 20][..]).into()).unwrap();
        let mut s = Session::new();
        s.on_bytes(&buf[..n]);
        assert!(matches!(s.next_record(), Ok(Some(Record::Frame { .. }))));
        s.set_max_response(n as u16 - 1);
        s.on_bytes(&buf[..2]);
        assert_eq!(s.next_record(), Err(LinkError::Malformed));
    }

    #[test]
    fn encoders_tag_and_frame_each_request() {
        let mut s = Session::new();
        let mut out = Vec::new();
        let a = s.encode(&mut out, &Request::GetInfo).unwrap();
        let b = s
            .encode(
                &mut out,
                &Request::SetBus {
                    mode: BusMode::Osc,
                    bps: BaudRate::B2000000.as_hz(),
                },
            )
            .unwrap();
        let ping = Inst::instruction(Opcode::Ping, 0).as_byte();
        let c = s
            .encode(
                &mut out,
                &Request::OscExchange {
                    id: 5,
                    inst: ping,
                    payload: &[],
                },
            )
            .unwrap();
        assert_eq!(
            [a, b, c],
            [
                Tag {
                    seq: 0,
                    kind: kind::GET_INFO
                },
                Tag {
                    seq: 1,
                    kind: kind::SET_BUS
                },
                Tag {
                    seq: 2,
                    kind: kind::OSC_EXCHANGE
                },
            ]
        );
        let mut want = vec![3, 0, kind::GET_INFO, 0, 0];
        want.extend_from_slice(&[8, 0, kind::SET_BUS, 1, 0, 0, 0x80, 0x84, 0x1E, 0]);
        want.extend_from_slice(&[5, 0, kind::OSC_EXCHANGE, 2, 0, 5, ping]);
        assert_eq!(out, want);
    }

    #[test]
    fn tb_exchange_encodes_its_body() {
        let mut s = Session::new();
        let mut out = Vec::new();
        let t = s
            .encode(
                &mut out,
                &Request::TbExchange {
                    expect: Expect::Collect {
                        window_us: 0x0001_0203,
                    },
                    cmd: 3,
                    addr: 0x0008_0400,
                    flags: 0x01,
                    data: &[0xDE, 0xAD],
                },
            )
            .unwrap();
        assert_eq!(t.kind, kind::TB_EXCHANGE);
        assert_eq!(
            out,
            [
                15,
                0,
                kind::TB_EXCHANGE,
                0,
                0,
                2,
                0x03,
                0x02,
                0x01,
                0x00,
                3,
                0x00,
                0x04,
                0x08,
                0x01,
                0xDE,
                0xAD
            ]
        );
    }

    #[test]
    fn set_bus_encodes_mode_and_bps() {
        let mut s = Session::new();
        let mut out = Vec::new();
        let set = |mode, bps| Request::SetBus { mode, bps };
        let a = s
            .encode(&mut out, &set(BusMode::Tinyboot, 115_200))
            .unwrap();
        let b = s.encode(&mut out, &set(BusMode::Osc, 3_000_000)).unwrap();
        assert_eq!((a.kind, b.kind), (kind::SET_BUS, kind::SET_BUS));
        assert_eq!(
            out,
            [
                8,
                0,
                kind::SET_BUS,
                0,
                0,
                1,
                0x00,
                0xC2,
                0x01,
                0x00,
                8,
                0,
                kind::SET_BUS,
                1,
                0,
                0,
                0xC0,
                0xC6,
                0x2D,
                0x00
            ]
        );
    }

    /// A `len` that wrapped would name a shorter record and turn the rest of
    /// the body into records of its own.
    #[test]
    fn a_body_past_the_len_field_is_refused_and_appends_nothing() {
        let mut s = Session::new();
        let mut out = vec![0xAB];
        let data = vec![0u8; 65536 - 3 - 11 + 5];
        let tb = Request::TbExchange {
            expect: Expect::None,
            cmd: 2,
            addr: 0,
            flags: 0,
            data: &data,
        };
        assert_eq!(s.encode(&mut out, &tb), Err(EncodeError::TooLong));
        assert_eq!(out, [0xAB]);
        assert_eq!(s.encode(&mut out, &Request::GetInfo).map(|t| t.seq), Ok(0));
    }

    #[test]
    fn seq_skips_seq_none() {
        let mut s = Session::new();
        s.next_seq = SEQ_NONE - 1;
        let mut out = Vec::new();
        let mut info = || s.encode(&mut out, &Request::GetInfo).map(|t| t.seq);
        assert_eq!(info(), Ok(SEQ_NONE - 1));
        assert_eq!(info(), Ok(0));
    }
}

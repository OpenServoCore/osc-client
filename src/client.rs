//! The async client: one adapter, one request in flight, typed replies over
//! the raw record stream. Payloads come from `osc_protocol::build`, so a
//! client cannot emit a malformed instruction: an input the builders refuse
//! answers [`Error::Invalid`] unsent. The adapter re-validates and its
//! rejections surface as [`Error::Link`].

use std::collections::BTreeMap;
use std::time::Duration;

use futures_lite::future;
use osc_adapter_protocol::EncodeError;
use osc_adapter_protocol::code::{BusMode, Expect, Outcome};
use osc_adapter_protocol::envelope::{KIND_NONE, SEQ_NONE};
use osc_adapter_protocol::request::Request;
use osc_adapter_protocol::response::{self, OscFrame};
use osc_adapter_protocol::result::{self as results, BusState, Exchange, RailState};
use osc_protocol::build;
use osc_protocol::wire::{Id, Inst, MAX_PAYLOAD, Opcode, ResultCode};
use osc_servo_abi::baud::BaudRate;
use osc_servo_abi::table;
use osc_servo_abi::version::unpack_version;

use crate::error::{Error, Invalid, LinkError};
use crate::pipe::{Pipe, PipeError};
use crate::session::{AdapterInfo, Record, Session, Tag};

/// One status frame from a servo: its result code, its ALERT flag and its
/// payload.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Status {
    /// The position of the reply: the list position in a group read, 0 for
    /// a single reply, the arrival order when replies are collected.
    pub slot: u8,
    /// The id the status frame names.
    pub id: Id,
    /// The result code. `None` for a reserved code, which no servo of this
    /// protocol version sends, so it points to a frame from another sender.
    pub result: Option<ResultCode>,
    /// The device-level alarm (protocol sec 4.3). It is set while the
    /// servo's fault register is nonzero, whatever `result` is.
    pub alert: bool,
    /// The payload: the bytes read, or empty for an acknowledgement or a
    /// refusal.
    pub payload: Vec<u8>,
}

/// The reply to one [`Client::exchange`]: the status frames received and the
/// adapter's result for the request (adapter-protocol sec 7.3).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Reply {
    /// The clean status frames, in arrival order.
    pub statuses: Vec<Status>,
    /// How the exchange ended. A `Timeout` is part of the reply, not an
    /// error.
    pub outcome: Outcome,
    /// The adapter tick at which the exchange ended. The difference of two
    /// ticks is a span, which [`Client::ticks`] converts to time.
    pub tick: u32,
    /// Received bytes that formed no clean status frame: noise, CRC
    /// failures and replies that collided.
    pub garble: u16,
    /// Garble arrived after the last clean frame (protocol sec 8.2).
    pub trailing: bool,
    /// Whole adapter receive buffers lost before the adapter read them,
    /// because the client did not read its records in time, or the carrier
    /// is slower than the bus (adapter-protocol sec 7.2). Garble and gaps in
    /// a burst's sequence numbers that follow a lap can come from the lost
    /// bytes.
    pub laps: u16,
}

/// One telemetry burst, as [`Client::exchange_stream`] collects it. Payload
/// byte 0 of each frame is the burst's sequence number (protocol sec 4.4).
/// The adapter drops a corrupt frame, which then shows as `garble` and a gap
/// in that number.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct StreamReply {
    /// The reply to the instruction that armed the burst, when it owed one.
    /// A broadcast or NOREPLY instruction owes none.
    pub ack: Option<Status>,
    /// The clean burst frames (result `Stream`), in arrival order.
    pub frames: Vec<Status>,
    /// `Complete` at the frame marked LAST, `Timeout` when the window ended
    /// first.
    pub outcome: Outcome,
    /// See [`Reply::tick`].
    pub tick: u32,
    /// The clean statuses the adapter counted, the ack and the frames
    /// together, to check against those that arrived.
    pub statuses: u16,
    /// See [`Reply::garble`].
    pub garble: u16,
    /// See [`Reply::trailing`].
    pub trailing: bool,
    /// See [`Reply::laps`].
    pub laps: u16,
}

/// One clean tinyboot reply (adapter-protocol sec 8.2), without its sync
/// word, length and CRC.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TbFrame {
    /// The position of the reply: 0 for a single reply, the arrival order
    /// when replies are collected.
    pub slot: u8,
    /// The tinyboot command byte.
    pub cmd: u8,
    /// The tinyboot status byte.
    pub status: u8,
    /// The 24-bit address field.
    pub addr: u32,
    /// The flags byte.
    pub flags: u8,
    /// The data after the header.
    pub data: Vec<u8>,
}

impl TbFrame {
    pub(crate) fn parse(slot: u8, frame: &[u8]) -> Result<Self, Error> {
        let f = response::TbFrame::parse(frame).map_err(|_| LinkError::Malformed)?;
        Ok(Self {
            slot,
            cmd: f.cmd,
            status: f.status,
            addr: f.addr,
            flags: f.flags,
            data: f.data.to_vec(),
        })
    }
}

/// The reply to one [`Client::tb_exchange`]: the clean tinyboot frames
/// received and the adapter's result for the request.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct TbReply {
    /// The clean tinyboot frames, in arrival order.
    pub frames: Vec<TbFrame>,
    /// See [`Reply::outcome`].
    pub outcome: Outcome,
    /// See [`Reply::tick`].
    pub tick: u32,
    /// Received bytes that formed no clean tinyboot frame.
    pub garble: u16,
    /// See [`Reply::trailing`].
    pub trailing: bool,
    /// See [`Reply::laps`].
    pub laps: u16,
}

/// A servo's answer to PING.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct Ping {
    /// The model number.
    pub model: u16,
    /// The packed firmware version (`osc_servo_abi::version::unpack_version`
    /// splits it).
    pub fw: u16,
    /// The servo's ALERT flag (see [`Status::alert`]).
    pub alert: bool,
}

/// The replies to a group read (protocol sec 5). A silent servo is not an
/// `Err`. The servo after it answers with the result `PredecessorSilent`,
/// and that status still carries its data. When the chain ends early,
/// `timeout_slot` names the missing slot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Chain {
    /// The statuses in list order, up to the end of the chain.
    pub statuses: Vec<Status>,
    /// The slot that produced nothing, when the chain timed out.
    pub timeout_slot: Option<u8>,
}

/// The default guard: how long a call waits for the pipe to deliver bytes
/// before it answers [`PipeError::Stalled`]. The guard catches a dead
/// adapter. The adapter times every reply window itself, and the guard is
/// far longer than any of them.
pub const DEFAULT_GUARD: Duration = Duration::from_secs(2);

/// How far a call with its own reply window holds the guard past that
/// window: the DONE still has to cross USB once the window closes.
const WINDOW_MARGIN: Duration = Duration::from_secs(1);

/// An async client of one adapter over the pipe `P`.
///
/// A call sends one request and reads the adapter's records up to the
/// request's result, so one request is in flight at a time. A future
/// dropped after its send leaves the records of its request queued. The
/// next call reads them off first, so the session stays in step.
///
/// Some errors lose the session: [`LinkError::Desync`], a
/// [`LinkError::Malformed`] record and [`LinkError::Rejected`] with the code
/// `Framing`. The caller then opens a new pipe, which opens a new session
/// (adapter-protocol sec 2), and connects again. A [`PipeError::Io`] for an
/// adapter that is gone needs the same. After any other error the session
/// is still in step.
pub struct Client<P: Pipe> {
    pub(crate) pipe: P,
    pub(crate) session: Session,
    #[cfg(feature = "instrument")]
    pub(crate) anchor: crate::wire::EdgeAnchor,
    info: AdapterInfo,
    guard: Duration,
    /// A request sent whose DONE or ERROR was never read, and its guard:
    /// its future was dropped after the send. The next request reads its
    /// records off first.
    outstanding: Option<(Tag, Duration)>,
    resend: bool,
    resent: u32,
    /// Each id's packed firmware version as its last PING or identity read
    /// reported it this session; a discover or a timeout forgets it.
    versions: BTreeMap<u8, u16>,
}

/// Whether a servo of packed firmware version `fw` has its protocol blocks
/// where `osc_servo_abi::table` puts them. The major must match. While the
/// major is 0, the minor must match too. Past 0, a later minor only adds, so
/// it matches as well.
pub fn layout_matches(fw: u16) -> bool {
    let (major, minor, _) = unpack_version(fw);
    major == table::LAYOUT_MAJOR
        && (minor == table::LAYOUT_MINOR || (major != 0 && minor > table::LAYOUT_MINOR))
}

impl<P: Pipe> Client<P> {
    /// Connects over `pipe`, which has opened a new session ([`Pipe`]), and
    /// reads the adapter's INFO. GET_INFO is the session's first request
    /// (adapter-protocol sec 2). Its INFO carries the protocol version and
    /// the tick rate of every result. An adapter of another version is
    /// refused as [`LinkError::Version`] with both numbers, and nothing but
    /// the GET_INFO is sent to it (adapter-protocol sec 4).
    pub async fn connect(pipe: P) -> Result<Self, Error> {
        let mut c = Self::before_info(pipe);
        let result = c.request_done(&Request::GetInfo).await?;
        let version = results::version(&result).map_err(|_| LinkError::Malformed)?;
        if version != results::VERSION {
            return Err(LinkError::Version {
                adapter: version,
                client: results::VERSION,
            }
            .into());
        }
        c.info = AdapterInfo::parse(&result)
            .ok()
            .filter(|i| i.ticks_per_us != 0)
            .ok_or(LinkError::Malformed)?;
        c.session.set_max_response(c.info.max_response);
        Ok(c)
    }

    /// A client that has read no INFO yet: its limits are its own.
    fn before_info(pipe: P) -> Self {
        let mut info = AdapterInfo::default();
        info.ticks_per_us = 1;
        info.max_request = u16::MAX;
        Self {
            pipe,
            session: Session::new(),
            #[cfg(feature = "instrument")]
            anchor: Default::default(),
            info,
            guard: DEFAULT_GUARD,
            outstanding: None,
            resend: false,
            resent: 0,
            versions: BTreeMap::new(),
        }
    }

    /// The adapter's INFO from [`Self::connect`], with the bus mode and rate
    /// as this client last set them.
    pub fn info(&self) -> AdapterInfo {
        self.info
    }

    /// The pipe, for calls of its own (the fake adapter's simulator
    /// controls, for example).
    pub fn pipe_mut(&mut self) -> &mut P {
        &mut self.pipe
    }

    /// Sets the guard, which is how long a call waits for the pipe to deliver
    /// bytes before it answers [`PipeError::Stalled`]. The default is
    /// [`DEFAULT_GUARD`]. A call with a reply window of its own waits at
    /// least that window plus 1 s.
    pub fn set_guard(&mut self, guard: Duration) {
        self.guard = guard;
    }

    /// The guard in force.
    pub fn guard(&self) -> Duration {
        self.guard
    }

    /// Sets whether a unicast READ or WRITE that draws no reply is sent once
    /// more. A frame the servo dropped draws no reply, and protocol sec 4.3
    /// leaves the retry to the host. Off until a caller turns it on. Only
    /// those two instructions go again, because a second receipt leaves the
    /// table as one does. MGMT, PING, the telemetry burst, group and
    /// broadcast instructions never go again, and neither does a WRITE over
    /// `id` or `baud_rate_idx`.
    pub fn set_resend(&mut self, on: bool) {
        self.resend = on;
    }

    /// Returns the count of instructions sent once more since the last call,
    /// and sets it to 0.
    pub fn take_resent(&mut self) -> u32 {
        std::mem::take(&mut self.resent)
    }

    /// Gives the pipe back, to close a pipe that closes by value.
    pub fn into_pipe(self) -> P {
        self.pipe
    }

    /// Converts a span of adapter ticks, the difference of two `tick`
    /// values, to time.
    pub fn ticks(&self, span: u32) -> Duration {
        Duration::from_nanos(span as u64 * 1_000 / self.info.ticks_per_us as u64)
    }

    /// The guard for a call whose reply may take `window`.
    fn window_guard(&self, window: Duration) -> Duration {
        self.guard.max(window.saturating_add(WINDOW_MARGIN))
    }

    async fn recv_guarded(&mut self, guard: Duration) -> Result<Vec<u8>, Error> {
        let recv = async { Some(self.pipe.recv().await) };
        let lapse = async {
            futures_timer::Delay::new(guard).await;
            None
        };
        match future::or(recv, lapse).await {
            Some(chunk) => Ok(chunk?),
            None => Err(Error::Pipe(PipeError::Stalled)),
        }
    }

    pub(crate) async fn next_record(&mut self, guard: Duration) -> Result<Record, Error> {
        loop {
            if let Some(record) = self.session.next_record()? {
                return Ok(record);
            }
            let chunk = self.recv_guarded(guard).await?;
            self.session.on_bytes(&chunk);
        }
    }

    /// Send one request and gather it to its DONE: the FRAMEs on its seq
    /// (as `slot, frame`), then the DONE's result. An ERROR on the seq, or
    /// the framing ERROR no seq owns, is the adapter refusing it. A request
    /// the codec refuses, or one whose record passes INFO `max_request`, is
    /// [`Error::Invalid`] and not sent: the adapter would answer it
    /// MALFORMED, or take it as a framing breach (adapter-protocol sec 3.5).
    pub(crate) async fn request(
        &mut self,
        req: &Request<'_>,
    ) -> Result<(Vec<(u8, Vec<u8>)>, Vec<u8>), Error> {
        self.request_within(req, self.guard).await
    }

    /// [`Self::request`] under `guard` in place of the client's own.
    async fn request_within(
        &mut self,
        req: &Request<'_>,
        guard: Duration,
    ) -> Result<(Vec<(u8, Vec<u8>)>, Vec<u8>), Error> {
        let mut out = Vec::new();
        let tag = self.encode(&mut out, req)?;
        self.read_off_outstanding().await?;
        self.pipe.send(&out).await?;
        self.outstanding = Some((tag, guard));
        let mut frames = Vec::new();
        loop {
            match self.next_record(guard).await? {
                Record::Frame { seq, slot, bytes } if seq == tag.seq => frames.push((slot, bytes)),
                Record::Done { seq, kind, result } if seq == tag.seq && kind == tag.kind => {
                    self.outstanding = None;
                    return Ok((frames, result));
                }
                Record::Error { seq, kind, code }
                    if (seq, kind) == (tag.seq, tag.kind)
                        || (seq, kind) == (SEQ_NONE, KIND_NONE) =>
                {
                    self.outstanding = None;
                    return Err(Error::Link(LinkError::Rejected(code)));
                }
                other => return Err(desync("a response to the request", tag, &other)),
            }
        }
    }

    /// Encode `req` onto `out` for sending: [`Error::Invalid`] when the
    /// codec refuses it or its record passes INFO `max_request`.
    pub(crate) fn encode(&mut self, out: &mut Vec<u8>, req: &Request<'_>) -> Result<Tag, Error> {
        if req.encoded_len() > self.info.max_request as usize {
            return Err(Invalid::TooLong.into());
        }
        self.session.encode(out, req).map_err(|e| {
            Error::Invalid(match e {
                EncodeError::DoesNotFit | EncodeError::TooLong => Invalid::TooLong,
                _ => Invalid::OutOfRange,
            })
        })
    }

    /// Discard the records of a request dropped after its send, up to and
    /// including its DONE or ERROR.
    async fn read_off_outstanding(&mut self) -> Result<(), Error> {
        while let Some((tag, guard)) = self.outstanding {
            match self.next_record(guard).await? {
                Record::Frame { seq, .. } if seq == tag.seq => {}
                Record::Done { seq, .. } if seq == tag.seq => self.outstanding = None,
                Record::Error { seq, .. } if seq == tag.seq || seq == SEQ_NONE => {
                    self.outstanding = None
                }
                other => return Err(desync("the rest of a dropped request", tag, &other)),
            }
        }
        Ok(())
    }

    /// [`Self::request`] for a kind that streams no FRAMEs.
    pub(crate) async fn request_done(&mut self, req: &Request<'_>) -> Result<Vec<u8>, Error> {
        match self.request(req).await? {
            (frames, result) if frames.is_empty() => Ok(result),
            _ => Err(Error::UnexpectedReply("a DONE with no FRAME ahead of it")),
        }
    }

    /// Run one exchange-shaped request (OSC_EXCHANGE, OSC_STREAM,
    /// OSC_RESCUE) to its DONE.
    async fn run_exchange(
        &mut self,
        req: &Request<'_>,
        guard: Duration,
    ) -> Result<(Vec<Status>, Exchange), Error> {
        let (frames, result) = self.request_within(req, guard).await?;
        let statuses = frames
            .into_iter()
            .map(|(slot, frame)| {
                let f = OscFrame::parse(&frame).map_err(|_| LinkError::Malformed)?;
                let inst = Inst::from_byte(f.inst);
                Ok(Status {
                    slot,
                    id: Id::new(f.id),
                    result: inst.result(),
                    alert: inst.alert(),
                    payload: f.payload.to_vec(),
                })
            })
            .collect::<Result<Vec<_>, Error>>()?;
        let x = Exchange::parse(&result).map_err(|_| LinkError::Malformed)?;
        Ok((statuses, x))
    }

    /// Sends one instruction of the OSC protocol to `id` and collects what it
    /// owes (adapter-protocol sec 7.1): no reply, one status, a chain or the
    /// replies to a collect. The adapter sizes the reply window. A timeout
    /// and a non-OK result are in the [`Reply`], not an `Err`. A unicast
    /// timeout makes the client forget the version it noted for `id`
    /// ([`Self::check_layout`]).
    pub async fn exchange(&mut self, id: Id, inst: Inst, payload: &[u8]) -> Result<Reply, Error> {
        let req = Request::OscExchange {
            id: id.as_byte(),
            inst: inst.as_byte(),
            payload,
        };
        let (statuses, x) = self.run_exchange(&req, self.guard).await?;
        if matches!(x.outcome, Outcome::Timeout { .. }) && id.is_unicast() {
            self.versions.remove(&id.as_byte());
        }
        Ok(Reply {
            statuses,
            outcome: x.outcome,
            tick: x.tick,
            garble: x.garble,
            trailing: x.trailing,
            laps: x.laps,
        })
    }

    /// Sends an instruction that arms a telemetry burst (protocol sec 4.4)
    /// and collects the burst (adapter-protocol sec 7.2). Collection stops at
    /// the frame marked LAST, or when `window` ends, and the reply then
    /// carries `Outcome::Timeout`. No byte received extends `window`. The
    /// call waits for the pipe at least `window` plus 1 s, whatever the
    /// guard, so a burst that goes quiet is waited out.
    pub async fn exchange_stream(
        &mut self,
        id: Id,
        inst: Inst,
        payload: &[u8],
        window: Duration,
    ) -> Result<StreamReply, Error> {
        let window_us = u32::try_from(window.as_micros()).unwrap_or(u32::MAX);
        let guard = self.window_guard(window);
        let req = Request::OscStream {
            window_us,
            id: id.as_byte(),
            inst: inst.as_byte(),
            payload,
        };
        let (mut statuses, t) = self.run_exchange(&req, guard).await?;
        let ack = match statuses.first() {
            Some(s) if s.result != Some(ResultCode::Stream) => Some(statuses.remove(0)),
            _ => None,
        };
        Ok(StreamReply {
            ack,
            frames: statuses,
            outcome: t.outcome,
            tick: t.tick,
            statuses: t.frames,
            garble: t.garble,
            trailing: t.trailing,
            laps: t.laps,
        })
    }

    /// Arms a telemetry burst with a WRITE of `bytes` at `addr` on `id`
    /// (protocol sec 4.4) and collects it as [`Self::exchange_stream`] does.
    /// A WRITE longer than a frame carries is [`Invalid::TooLong`], and
    /// nothing is sent.
    pub async fn stream_write(
        &mut self,
        id: Id,
        addr: u16,
        bytes: &[u8],
        window: Duration,
    ) -> Result<StreamReply, Error> {
        let mut p = vec![0u8; bytes.len() + 4];
        let n = build::write(&mut p, addr, bytes).map_err(invalid)?;
        let inst = Inst::instruction(Opcode::Write, 0);
        self.exchange_stream(id, inst, &p[..n], window).await
    }

    /// Waits `d` with nothing sent ([`Pipe::pause`]). The wait is wall time
    /// on hardware and simulator time on the fake adapter.
    pub async fn pause(&mut self, d: Duration) {
        self.pipe.pause(d).await;
    }

    /// The status of a reply to `id` that holds exactly one OK status, else
    /// the error. A unicast reply must come from `id`, because a late status
    /// of another servo can arrive in this exchange's window.
    fn sole_ok(id: Id, reply: Reply) -> Result<Status, Error> {
        if let Outcome::Timeout { slot } = reply.outcome {
            return Err(Error::Timeout { slot });
        }
        if reply.statuses.is_empty() && reply.laps > 0 {
            return Err(LinkError::Overrun.into());
        }
        let [status] = <[Status; 1]>::try_from(reply.statuses)
            .map_err(|_| Error::UnexpectedReply("one status"))?;
        if id.is_unicast() && status.id != id {
            return Err(Error::UnexpectedReply("a status from the addressed id"));
        }
        match status.result {
            Some(ResultCode::Ok) => Ok(status),
            Some(code) => Err(Error::Servo(code)),
            None => Err(Error::UnexpectedReply("a result code the protocol defines")),
        }
    }

    /// Sends PING to `id` and returns its model and firmware version. The
    /// client notes the version for [`Self::check_layout`].
    pub async fn ping(&mut self, id: Id) -> Result<Ping, Error> {
        let inst = Inst::instruction(Opcode::Ping, 0);
        let status = Self::sole_ok(id, self.exchange(id, inst, &[]).await?)?;
        if status.payload.len() < 4 {
            return Err(Error::UnexpectedReply("a 4-byte PING payload"));
        }
        let fw = u16::from_le_bytes([status.payload[2], status.payload[3]]);
        self.note_version(id, fw);
        Ok(Ping {
            model: u16::from_le_bytes([status.payload[0], status.payload[1]]),
            fw,
            alert: status.alert,
        })
    }

    /// Note the packed firmware version `id` reported (PING or identity).
    pub(crate) fn note_version(&mut self, id: Id, fw: u16) {
        if id.is_unicast() {
            self.versions.insert(id.as_byte(), fw);
        }
    }

    /// Forgets the firmware version noted for every id. After a discover,
    /// any id may be another servo.
    pub fn forget_versions(&mut self) {
        self.versions.clear();
    }

    /// Checks that `id` runs firmware of this crate's table layout
    /// ([`layout_matches`]) before a call that reads or writes a protocol
    /// block (status, counters, bus settings). The check uses the version
    /// noted this session. Where there is none, it sends one PING. A servo of
    /// another layout answers [`Error::Layout`], and nothing more is sent to
    /// it. Its blocks are at other addresses, and only a firmware update
    /// reaches it.
    pub async fn check_layout(&mut self, id: Id) -> Result<(), Error> {
        let fw = match self.versions.get(&id.as_byte()) {
            Some(&fw) => fw,
            None => self.ping(id).await?.fw,
        };
        if layout_matches(fw) {
            Ok(())
        } else {
            Err(Error::Layout { fw })
        }
    }

    /// Reads `count` bytes at `addr` from the servo `id`. The bytes are the
    /// status payload as the servo sent it, and the client does not check
    /// their number against `count` ([`Self::read_span`] does).
    pub async fn read(&mut self, id: Id, addr: u16, count: u16) -> Result<Vec<u8>, Error> {
        let mut p = [0u8; 8];
        let n = build::read(&mut p, addr, count).map_err(invalid)?;
        let inst = Inst::instruction(Opcode::Read, 0);
        let status = Self::sole_ok(id, self.exchange_again(id, inst, &p[..n]).await?)?;
        Ok(status.payload)
    }

    /// [`Self::exchange`], sent once more on a timeout while resend is on.
    async fn exchange_again(&mut self, id: Id, inst: Inst, payload: &[u8]) -> Result<Reply, Error> {
        let reply = self.exchange(id, inst, payload).await?;
        if !self.resend || !matches!(reply.outcome, Outcome::Timeout { .. }) {
            return Ok(reply);
        }
        self.resent += 1;
        self.exchange(id, inst, payload).await
    }

    /// Reads the bytes `[lo, hi)` from `id` in as many READs as the frame
    /// size needs. A READ that returns fewer bytes than it asked for is
    /// [`Error::UnexpectedReply`].
    pub async fn read_span(&mut self, id: Id, lo: u16, hi: u16) -> Result<Vec<u8>, Error> {
        const CHUNK: u16 = MAX_PAYLOAD as u16;
        let mut out = Vec::with_capacity(hi.saturating_sub(lo) as usize);
        let mut addr = lo;
        while addr < hi {
            let len = CHUNK.min(hi - addr);
            let b = self.read(id, addr, len).await?;
            if b.len() < len as usize {
                return Err(Error::UnexpectedReply(
                    "as many bytes as the READ asked for",
                ));
            }
            out.extend_from_slice(&b[..len as usize]);
            addr += len;
        }
        Ok(out)
    }

    /// Reads the profile slot `slot` from `id` (protocol sec 4.2). The reply
    /// carries the spans the servo was set up to gather for that slot, back
    /// to back.
    pub async fn read_profile(&mut self, id: Id, slot: u8) -> Result<Vec<u8>, Error> {
        let mut p = [0u8; 1];
        let n = build::read_profile(&mut p, slot).map_err(invalid)?;
        let inst = Inst::instruction(Opcode::Read, Inst::FLAG_PROFILE);
        let status = Self::sole_ok(id, self.exchange_again(id, inst, &p[..n]).await?)?;
        Ok(status.payload)
    }

    /// Writes `data` at `addr` on the servo `id` and waits for its OK.
    /// Resend ([`Self::set_resend`]) never repeats a WRITE over `id` or
    /// `baud_rate_idx`, because the servo moves after its reply, and a lost
    /// reply can hide a move it made.
    pub async fn write(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        self.write_flags(id, addr, data, 0).await
    }

    /// Writes `data` at `addr` on `id` with HOLD. The servo stages it and
    /// applies it at the next COMMIT ([`Self::commit`]).
    pub async fn write_hold(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        self.write_flags(id, addr, data, Inst::FLAG_HOLD).await
    }

    async fn write_flags(
        &mut self,
        id: Id,
        addr: u16,
        data: &[u8],
        flags: u8,
    ) -> Result<(), Error> {
        let mut p = vec![0u8; data.len() + 4];
        let n = build::write(&mut p, addr, data).map_err(invalid)?;
        let inst = Inst::instruction(Opcode::Write, flags);
        // The servo moves its address or rate after the reply: a lost reply
        // may hide a move it made, and a resend can only garble it.
        let moves = addr <= table::addr::config::common::BAUD_RATE_IDX
            && addr as usize + data.len() > table::addr::config::common::ID as usize;
        let reply = if moves {
            self.exchange(id, inst, &p[..n]).await?
        } else {
            self.exchange_again(id, inst, &p[..n]).await?
        };
        Self::sole_ok(id, reply)?;
        Ok(())
    }

    /// Writes with NOREPLY. No status is owed, and the call returns once the
    /// frame has left the wire. A refusal by the servo is not reported.
    pub async fn write_noreply(&mut self, id: Id, addr: u16, data: &[u8]) -> Result<(), Error> {
        let mut p = vec![0u8; data.len() + 4];
        let n = build::write(&mut p, addr, data).map_err(invalid)?;
        let inst = Inst::instruction(Opcode::Write, Inst::FLAG_NOREPLY);
        self.exchange(id, inst, &p[..n]).await?;
        Ok(())
    }

    /// Reads `count` bytes at `addr` from each servo of `ids` in one group
    /// read (GREAD, protocol sec 5). The servos answer in list order.
    pub async fn gread(&mut self, ids: &[Id], addr: u16, count: u16) -> Result<Chain, Error> {
        let p = gread_payload(ids, addr, count)?;
        let inst = Inst::instruction(Opcode::Gread, 0);
        let reply = self.exchange(Id::BROADCAST, inst, &p).await?;
        Ok(chain_digest(reply))
    }

    /// Reads the profile slot `slot` from each servo of `ids` in one group
    /// read (protocol sec 4.2).
    pub async fn gread_profile(&mut self, ids: &[Id], slot: u8) -> Result<Chain, Error> {
        let p = gread_profile_payload(ids, slot)?;
        let inst = Inst::instruction(Opcode::Gread, Inst::FLAG_PROFILE);
        let reply = self.exchange(Id::BROADCAST, inst, &p).await?;
        Ok(chain_digest(reply))
    }

    /// Writes `count` bytes at `addr` on each servo of `pairs` in one uniform
    /// group write (GWRITE). Each slice is `count` bytes wide, or the call is
    /// [`Invalid::Mismatch`]. A GWRITE draws no reply. The call returns once
    /// the frame has left the wire, and a refusal by a servo is not
    /// reported. The wire carries `count` in one byte, so a `count` past 255
    /// is [`Invalid::OutOfRange`]. A refused call sends nothing.
    pub async fn gwrite(
        &mut self,
        addr: u16,
        count: u16,
        pairs: &[(Id, &[u8])],
    ) -> Result<(), Error> {
        self.gwrite_flags(addr, count, pairs, 0).await
    }

    /// [`Self::gwrite`] with HOLD. The servos apply it at the next COMMIT.
    pub async fn gwrite_hold(
        &mut self,
        addr: u16,
        count: u16,
        pairs: &[(Id, &[u8])],
    ) -> Result<(), Error> {
        self.gwrite_flags(addr, count, pairs, Inst::FLAG_HOLD).await
    }

    async fn gwrite_flags(
        &mut self,
        addr: u16,
        count: u16,
        pairs: &[(Id, &[u8])],
        flags: u8,
    ) -> Result<(), Error> {
        let p = gwrite_payload(addr, count, pairs)?;
        let inst = Inst::instruction(Opcode::Gwrite, flags);
        self.exchange(Id::BROADCAST, inst, &p).await?;
        Ok(())
    }

    /// Broadcasts COMMIT. Every servo applies its held writes in the same
    /// instant. No reply is owed.
    pub async fn commit(&mut self) -> Result<(), Error> {
        let inst = Inst::instruction(Opcode::Commit, 0);
        self.exchange(Id::BROADCAST, inst, &[]).await?;
        Ok(())
    }

    /// Sends the rescue pulse (protocol sec 8.1, adapter-protocol sec 7.4).
    /// Every servo that sees it moves to 500000 bit/s, and the adapter moves
    /// the bus to that rate in the same request.
    pub async fn rescue(&mut self) -> Result<(), Error> {
        self.run_exchange(&Request::OscRescue, self.guard).await?;
        self.info.bps = BaudRate::RESCUE.as_hz();
        Ok(())
    }

    /// Sets the adapter's bus rate in osc mode and changes no servo.
    /// [`Self::set_baud`] moves the servos first and the bus after them.
    pub async fn bus_baud(&mut self, rate: BaudRate) -> Result<(), Error> {
        self.set_bus(BusMode::Osc, rate.as_hz()).await
    }

    /// Sets the bus mode and the adapter's rate together (SET_BUS,
    /// adapter-protocol sec 6). A rate the mode does not list is refused as
    /// `LinkError::Rejected(BadRate)`.
    pub async fn set_bus(&mut self, mode: BusMode, bps: u32) -> Result<(), Error> {
        let result = self.request_done(&Request::SetBus { mode, bps }).await?;
        match BusState::parse(&result) {
            Ok(s) if s.mode == mode && s.bps == bps => {
                self.info.mode = mode;
                self.info.bps = bps;
                Ok(())
            }
            _ => Err(Error::UnexpectedReply(
                "a SET_BUS result of the mode and rate asked for",
            )),
        }
    }

    /// Sends one tinyboot frame with no break (adapter-protocol sec 8) and
    /// collects the replies `expect` names. The bus is in tinyboot mode
    /// ([`Self::set_bus`]). `expect` carries the whole reply window in
    /// microseconds, at least 1 when a reply is owed, and the call waits for
    /// the pipe at least that window plus 1 s. `addr` is 24 bits on the
    /// wire. A wider one, or a window of 0 when a reply is owed, is
    /// [`Invalid::OutOfRange`] and is never truncated. A frame whose record
    /// passes INFO `max_request` is [`Invalid::TooLong`]. A refused call
    /// sends nothing.
    pub async fn tb_exchange(
        &mut self,
        expect: Expect,
        cmd: u8,
        addr: u32,
        flags: u8,
        data: &[u8],
    ) -> Result<TbReply, Error> {
        let req = Request::TbExchange {
            expect,
            cmd,
            addr,
            flags,
            data,
        };
        let guard = self.window_guard(Duration::from_micros(expect.window_us().into()));
        let (frames, result) = self.request_within(&req, guard).await?;
        let frames = frames
            .into_iter()
            .map(|(slot, frame)| TbFrame::parse(slot, &frame))
            .collect::<Result<Vec<_>, _>>()?;
        let x = Exchange::parse(&result).map_err(|_| LinkError::Malformed)?;
        Ok(TbReply {
            frames,
            outcome: x.outcome,
            tick: x.tick,
            garble: x.garble,
            trailing: x.trailing,
            laps: x.laps,
        })
    }

    /// Sets the adapter's response deadline in microseconds, from which it
    /// sizes every reply window (adapter-protocol sec 7.5). It matches the
    /// servos' RESPONSE_DEADLINE register but changes no servo
    /// ([`Self::sync_response_deadline`] sets both). The value persists
    /// across sessions.
    pub async fn set_response_deadline(&mut self, us: u16) -> Result<(), Error> {
        self.request_empty(&Request::OscDeadline { us }).await
    }

    /// Drives both target power rails of an adapter that has them
    /// (adapter-protocol sec 5.2) and returns their `(3V3, 5V)` state after
    /// the change. A rail the adapter's board does not have reads `false`.
    pub async fn set_rails(&mut self, v3v3: bool, v5: bool) -> Result<(bool, bool), Error> {
        self.rails_op(v3v3 as u8 | (v5 as u8) << 1, 0b11).await
    }

    /// Drives the 3V3 rail and leaves 5V as it is. Returns as
    /// [`Self::set_rails`] does.
    pub async fn set_rail_3v3(&mut self, on: bool) -> Result<(bool, bool), Error> {
        self.rails_op(on as u8, 0b01).await
    }

    /// Drives the 5V rail and leaves 3V3 as it is. Returns as
    /// [`Self::set_rails`] does.
    pub async fn set_rail_5v(&mut self, on: bool) -> Result<(bool, bool), Error> {
        self.rails_op((on as u8) << 1, 0b10).await
    }

    /// Reads the rails' `(3V3, 5V)` state without driving them.
    pub async fn rails(&mut self) -> Result<(bool, bool), Error> {
        self.rails_op(0, 0).await
    }

    async fn rails_op(&mut self, state: u8, mask: u8) -> Result<(bool, bool), Error> {
        let result = self.request_done(&Request::Rails { state, mask }).await?;
        let rails = RailState::parse(&result).map_err(|_| LinkError::Malformed)?;
        Ok((rails.v3v3(), rails.v5()))
    }

    /// Hands the adapter to its resident loader, which replaces the
    /// adapter's own firmware (adapter-protocol sec 5.3). The session ends
    /// with it. The adapter answers no later request, and it comes back on
    /// the carrier as its loader.
    pub async fn enter_bootloader(&mut self) -> Result<(), Error> {
        self.request_empty(&Request::AdapterIap).await
    }

    /// [`Self::request_done`] for a kind whose DONE carries no result. Bytes
    /// a newer adapter appends are ignored (adapter-protocol sec 4).
    pub(crate) async fn request_empty(&mut self, req: &Request<'_>) -> Result<(), Error> {
        self.request_done(req).await.map(drop)
    }
}

/// Hands an adapter of any protocol version to its resident loader and
/// returns that version. Only the stable core is used: GET_INFO, of whose
/// INFO only the version byte is read, then ADAPTER_IAP (adapter-protocol
/// sec 4). No feature bit is checked first, since their positions are not
/// part of that core: an adapter without the request refuses it as
/// `UNSUPPORTED`. The DONE is the last record the session delivers. A
/// client already connected uses [`Client::enter_bootloader`].
pub async fn enter_bootloader<P: Pipe>(pipe: P) -> Result<u8, Error> {
    let mut c = Client::before_info(pipe);
    let info = c.request_done(&Request::GetInfo).await?;
    let version = results::version(&info).map_err(|_| LinkError::Malformed)?;
    c.request_empty(&Request::AdapterIap).await?;
    Ok(version)
}

fn chain_digest(reply: Reply) -> Chain {
    Chain {
        statuses: reply.statuses,
        timeout_slot: match reply.outcome {
            Outcome::Timeout { slot } => Some(slot),
            _ => None,
        },
    }
}

/// The session lost step: `got` is not the record `expected` names, of the
/// request `tag`.
fn desync(expected: &str, tag: Tag, got: &Record) -> Error {
    let (what, seq, kind) = match got {
        Record::Frame { seq, .. } => ("FRAME", seq, None),
        Record::Done { seq, kind, .. } => ("DONE", seq, Some(kind)),
        Record::Error { seq, kind, .. } => ("ERROR", seq, Some(kind)),
    };
    let kind = kind.map_or(String::new(), |k| format!(" of kind {k:#04x}"));
    Error::Link(LinkError::Desync(format!(
        "expected {expected} on seq {} of kind {:#04x}, got a {what} on seq {seq}{kind}",
        tag.seq, tag.kind
    )))
}

/// The payload of a uniform GWRITE of `count` bytes at `addr` to each of
/// `pairs`.
pub(crate) fn gwrite_payload(
    addr: u16,
    count: u16,
    pairs: &[(Id, &[u8])],
) -> Result<Vec<u8>, Invalid> {
    let count = u8::try_from(count).map_err(|_| Invalid::OutOfRange)?;
    let mut p = vec![0u8; 4 + pairs.len() * (1 + count as usize)];
    let mut b = build::GwriteUniformBuilder::new(&mut p, addr, count).map_err(refusal)?;
    for (id, data) in pairs {
        b.push(*id, data).map_err(refusal)?;
    }
    let n = b.finish().map_err(refusal)?;
    p.truncate(n);
    Ok(p)
}

/// The payload of a uniform GREAD of `count` bytes at `addr` from each of
/// `ids`.
pub(crate) fn gread_payload(ids: &[Id], addr: u16, count: u16) -> Result<Vec<u8>, Invalid> {
    let mut p = vec![0u8; ids.len() + 8];
    let n = build::gread_uniform(&mut p, addr, count, ids).map_err(refusal)?;
    p.truncate(n);
    Ok(p)
}

/// The payload of a uniform GREAD+PROFILE of slot `slot` from each of `ids`.
pub(crate) fn gread_profile_payload(ids: &[Id], slot: u8) -> Result<Vec<u8>, Invalid> {
    let mut p = vec![0u8; ids.len() + 4];
    let n = build::gread_profile_uniform(&mut p, slot, ids).map_err(refusal)?;
    p.truncate(n);
    Ok(p)
}

/// What the client calls a builder's refusal of the caller's input.
fn refusal(e: build::Error) -> Invalid {
    match e {
        build::Error::NoRoom => Invalid::TooLong,
        build::Error::WrongLen => Invalid::Mismatch,
        build::Error::Empty => Invalid::Empty,
        _ => Invalid::OutOfRange,
    }
}

fn invalid(e: build::Error) -> Error {
    Error::Invalid(refusal(e))
}

#[cfg(test)]
mod tests {
    use std::pin::pin;
    use std::task::{Context, Waker};

    use futures_lite::future::block_on;

    use osc_adapter_protocol::code::ErrorCode;
    use osc_adapter_protocol::kind;
    use osc_adapter_protocol::result::Encode;

    use super::*;
    use crate::scripted::{Scripted, info};

    #[test]
    fn a_call_dropped_after_its_send_costs_the_next_calls_nothing() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        c.pipe_mut().pend_once = true;
        {
            let mut f = pin!(c.set_bus(BusMode::Osc, 1_000_000));
            let mut cx = Context::from_waker(Waker::noop());
            assert!(f.as_mut().poll(&mut cx).is_pending());
        }
        for _ in 0..5 {
            assert_eq!(block_on(c.set_bus(BusMode::Osc, 2_000_000)), Ok(()));
        }
        assert_eq!(c.pipe_mut().replies_left(), 0);
    }

    /// Replies held back 200 ms: past the 50 ms guard, inside a 100 ms
    /// window plus its margin.
    #[test]
    fn a_reply_window_longer_than_the_guard_is_waited_out() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let guard = Duration::from_millis(50);
        c.set_guard(guard);
        c.pipe_mut().delay = Duration::from_millis(200);
        let window = Duration::from_millis(100);
        let one = Expect::One { window_us: 100_000 };
        let tb = block_on(c.tb_exchange(one, 2, 0, 0, &[]));
        assert!(tb.is_ok(), "{tb:?}");
        let inst = Inst::instruction(Opcode::Write, 0);
        let stream = block_on(c.exchange_stream(Id::new(1), inst, &[0, 1, 0], window));
        assert!(stream.is_ok(), "{stream:?}");
        assert_eq!(c.guard(), guard);
        assert_eq!(
            block_on(c.set_bus(BusMode::Osc, 1_000_000)),
            Err(Error::Pipe(PipeError::Stalled))
        );
    }

    #[test]
    fn a_stream_write_past_a_frame_is_refused_unsent() {
        let mut pipe = Scripted::new();
        let mut c = block_on(Client::connect(&mut pipe)).unwrap();
        let window = Duration::from_millis(100);
        assert_eq!(
            block_on(c.stream_write(Id::new(1), 0, &[0; 251], window)),
            Err(Error::Invalid(Invalid::TooLong))
        );
        drop(c);
        assert_eq!(pipe.sent.len(), 1, "only GET_INFO went out");
    }

    #[test]
    fn an_info_with_no_tick_rate_is_malformed() {
        let pipe = Scripted::with_info(info(0, 512, 512));
        assert_eq!(
            block_on(Client::connect(pipe)).err(),
            Some(Error::Link(LinkError::Malformed))
        );
    }

    /// An old adapter's INFO starts with its features' low byte, 0x0E
    /// here; a newer one's with a version past 1. Either way only the
    /// GET_INFO went out.
    #[test]
    fn an_adapter_of_another_protocol_version_is_refused_with_both_numbers() {
        let mut newer = [0; AdapterInfo::LEN];
        info(1, 512, 512).encode(&mut newer).unwrap();
        newer[0] = 2;
        let mut older = [0u8; 49];
        older[0] = 0x0E;
        for (result, v) in [(&newer[..], 2), (&older[..], 14)] {
            let pipe = Scripted::with_info_result(result);
            assert_eq!(
                block_on(Client::connect(pipe)).err(),
                Some(Error::Link(LinkError::Version {
                    adapter: v,
                    client: 1
                }))
            );
        }
        let mut pipe = Scripted::with_info_result(&older);
        let c = block_on(Client::connect(&mut pipe));
        assert!(c.is_err());
        assert_eq!(pipe.sent.len(), 1, "only GET_INFO went out");
    }

    /// adapter-protocol sec 4: a newer INFO with bytes past version 1's,
    /// and a pre-version INFO of 49 bytes whose first byte is a features
    /// byte, both reach the bootloader and give their version.
    #[test]
    fn an_adapter_of_any_version_enters_its_bootloader() {
        let mut newer = [0; AdapterInfo::LEN + 8];
        info(1, 512, 512).encode(&mut newer).unwrap();
        newer[0] = 2;
        let mut older = [0u8; 49];
        older[0] = 0x0E;
        for (result, v) in [(&newer[..], 2), (&older[..], 14)] {
            let mut pipe = Scripted::with_info_result(result);
            assert_eq!(block_on(enter_bootloader(&mut pipe)), Ok(v));
            let kinds: Vec<u8> = pipe.sent.iter().map(|r| r[2]).collect();
            assert_eq!(kinds, [kind::GET_INFO, kind::ADAPTER_IAP], "version {v}");
        }
    }

    #[test]
    fn an_adapter_without_the_request_refuses_the_bootloader() {
        let mut pipe = Scripted::new();
        pipe.refuse = Some((kind::ADAPTER_IAP, ErrorCode::Unsupported));
        assert_eq!(
            block_on(enter_bootloader(&mut pipe)),
            Err(Error::Link(LinkError::Rejected(ErrorCode::Unsupported)))
        );
    }

    /// The two records are the stable core's, byte for byte: `len` 3, the
    /// kind, the seq, no body.
    #[test]
    fn the_bootloader_entry_sends_only_the_stable_core_records() {
        let mut older = [0u8; 49];
        older[0] = 0x0F;
        let mut pipe = Scripted::with_info_result(&older);
        assert_eq!(block_on(enter_bootloader(&mut pipe)), Ok(15));
        assert_eq!(pipe.sent, [[3, 0, 0x00, 0, 0], [3, 0, 0x02, 1, 0]]);
    }

    /// adapter-protocol sec 4 and 5.1: an INFO longer than version 1's
    /// reads its known fields, whatever its length; from INFO on, a
    /// response past `max_response` is a lost stream.
    #[test]
    fn a_longer_info_is_read_and_its_max_response_bounds_what_follows() {
        let mut result = vec![0; AdapterInfo::LEN];
        info(1, 512, 56).encode(&mut result).unwrap();
        result.extend_from_slice(&[0xEE; 20]);
        let mut c = block_on(Client::connect(Scripted::with_info_result(&result))).unwrap();
        assert_eq!((c.info().max_request, c.info().max_response), (512, 56));
        let status = |n| status_frame(1, ResultCode::Ok, &vec![0; n]);
        c.pipe_mut().frames.push_back(status(48));
        assert!(
            block_on(c.read(Id::new(1), 0, 4)).is_ok(),
            "a 56-byte FRAME"
        );
        c.pipe_mut().frames.push_back(status(49));
        assert_eq!(
            block_on(c.read(Id::new(1), 0, 4)).err(),
            Some(Error::Link(LinkError::Malformed)),
            "a 57-byte FRAME"
        );
    }

    /// A TB_EXCHANGE record is 15 bytes plus its data.
    #[test]
    fn a_request_past_max_request_is_refused_unsent_and_the_session_lives_on() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        assert_eq!(c.info().max_request, 512);
        let tb = |c: &mut Client<Scripted>, n: usize| {
            block_on(c.tb_exchange(Expect::None, 2, 0, 0, &vec![0; n]))
        };
        assert_eq!(
            tb(&mut c, 498).err(),
            Some(Error::Invalid(Invalid::TooLong))
        );
        assert_eq!(c.pipe_mut().sent.len(), 1, "only GET_INFO went out");
        assert!(tb(&mut c, 497).is_ok());
        assert_eq!(c.pipe_mut().sent.last().map(Vec::len), Some(512));
        assert_eq!(block_on(c.set_bus(BusMode::Osc, 1_000_000)), Ok(()));
    }

    #[test]
    fn a_record_too_long_for_its_len_field_is_refused_unsent() {
        let mut c = block_on(Client::connect(Scripted::with_info(info(1, u16::MAX, 512)))).unwrap();
        let data = vec![0u8; 65536 - 3 - 11 + 5];
        assert_eq!(
            block_on(c.tb_exchange(Expect::None, 2, 0, 0, &data)).err(),
            Some(Error::Invalid(Invalid::TooLong))
        );
        assert_eq!(c.pipe_mut().sent.len(), 1, "only GET_INFO went out");
    }

    #[test]
    fn a_refusal_of_the_callers_input_answers_invalid_and_sends_nothing() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let id = Id::new(1);
        assert_eq!(
            block_on(c.write(id, 0x100, &[0; 251])),
            Err(Error::Invalid(Invalid::TooLong))
        );
        assert_eq!(
            block_on(c.gread(&[], 0x100, 4)).err(),
            Some(Error::Invalid(Invalid::Empty))
        );
        assert_eq!(
            block_on(c.gwrite(0x100, 2, &[(id, &[0][..])])),
            Err(Error::Invalid(Invalid::Mismatch))
        );
        assert_eq!(
            block_on(c.gwrite(0x100, 0, &[])),
            Err(Error::Invalid(Invalid::OutOfRange))
        );
        assert_eq!(
            block_on(c.tb_exchange(Expect::None, 3, 0x0100_0000, 0, &[])).err(),
            Some(Error::Invalid(Invalid::OutOfRange))
        );
        assert_eq!(c.pipe_mut().sent.len(), 1, "only GET_INFO went out");
    }

    #[test]
    fn a_gwrite_count_past_one_byte_answers_invalid_and_sends_nothing() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let data = [0u8; 256];
        assert_eq!(
            block_on(c.gwrite(0x100, 256, &[(Id::new(1), &data[..])])),
            Err(Error::Invalid(Invalid::OutOfRange))
        );
        assert_eq!(c.pipe_mut().sent.len(), 1, "only GET_INFO went out");
    }

    #[test]
    fn a_reply_of_the_wrong_shape_answers_unexpected_reply_and_the_next_call_works() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let id = Id::new(1);
        assert!(
            matches!(block_on(c.ping(id)), Err(Error::UnexpectedReply(_))),
            "no status"
        );
        c.pipe_mut()
            .frames
            .push_back(status_frame(1, ResultCode::Ok, &[0x34]));
        assert!(
            matches!(block_on(c.ping(id)), Err(Error::UnexpectedReply(_))),
            "a short payload"
        );
        c.pipe_mut()
            .frames
            .push_back(status_frame(1, ResultCode::Ok, &[0x34, 0x12, 0x01, 0x00]));
        assert_eq!(block_on(c.ping(id)).map(|p| p.model), Ok(0x1234));
    }

    #[test]
    fn a_reply_lost_to_a_ring_overrun_answers_overrun_and_not_a_wrong_shape() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let id = Id::new(1);
        c.pipe_mut().laps = 1;
        assert_eq!(
            block_on(c.ping(id)).err(),
            Some(Error::Link(LinkError::Overrun))
        );
        c.pipe_mut()
            .frames
            .push_back(status_frame(1, ResultCode::Ok, &[0x34, 0x12, 0x01, 0x00]));
        assert_eq!(
            block_on(c.ping(id)).map(|p| p.model),
            Ok(0x1234),
            "a reply that arrived stands, whatever was lost around it"
        );
    }

    fn status_frame(id: u8, result: ResultCode, payload: &[u8]) -> Vec<u8> {
        [&[id, Inst::status(result, false).as_byte()][..], payload].concat()
    }

    /// A late status of servo 2 lands in an exchange with servo 1.
    #[test]
    fn a_unicast_status_from_another_id_is_refused_as_an_unexpected_reply() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let foreign = |c: &mut Client<Scripted>, result| {
            c.pipe_mut()
                .frames
                .push_back(status_frame(2, result, &[0x34, 0x12, 0x01, 0x00]));
        };
        let refused = |r: Result<(), Error>| {
            assert_eq!(
                r,
                Err(Error::UnexpectedReply("a status from the addressed id"))
            )
        };
        foreign(&mut c, ResultCode::Ok);
        refused(block_on(c.ping(Id::new(1))).map(|_| ()));
        assert!(!c.versions.contains_key(&1));
        foreign(&mut c, ResultCode::Ok);
        refused(block_on(c.read(Id::new(1), 0, 4)).map(|_| ()));
        foreign(&mut c, ResultCode::Ok);
        refused(block_on(c.read_profile(Id::new(1), 0)).map(|_| ()));
        foreign(&mut c, ResultCode::Ok);
        refused(block_on(c.write(Id::new(1), 0x100, &[0])));
        foreign(&mut c, ResultCode::Range);
        refused(block_on(c.write_hold(Id::new(1), 0x100, &[0])));
    }

    #[test]
    fn a_unicast_status_from_its_target_passes() {
        let mut c = block_on(Client::connect(Scripted::new())).unwrap();
        let own = status_frame(1, ResultCode::Ok, &[0x34, 0x12, 0x01, 0x00]);
        c.pipe_mut().frames.push_back(own.clone());
        let ping = block_on(c.ping(Id::new(1))).unwrap();
        assert_eq!((ping.model, ping.fw), (0x1234, 0x0001));
        c.pipe_mut().frames.push_back(own.clone());
        assert_eq!(
            block_on(c.read(Id::new(1), 0, 4)),
            Ok(vec![0x34, 0x12, 0x01, 0x00])
        );
        c.pipe_mut().frames.push_back(own);
        assert_eq!(block_on(c.write(Id::new(1), 0x100, &[0])), Ok(()));
        c.pipe_mut()
            .frames
            .push_back(status_frame(1, ResultCode::Range, &[]));
        assert_eq!(
            block_on(c.write(Id::new(1), 0x100, &[0])),
            Err(Error::Servo(ResultCode::Range))
        );
    }

    #[test]
    fn tb_frame_parses_the_frame_body() {
        assert_eq!(
            TbFrame::parse(2, &[3, 1, 0x00, 0x04, 0x08, 0x01, 0xDE, 0xAD]),
            Ok(TbFrame {
                slot: 2,
                cmd: 3,
                status: 1,
                addr: 0x0008_0400,
                flags: 0x01,
                data: vec![0xDE, 0xAD],
            })
        );
        assert_eq!(
            TbFrame::parse(0, &[3, 1, 0, 0, 0, 0]).map(|f| f.data),
            Ok(vec![])
        );
    }

    #[test]
    fn tb_frame_shorter_than_its_header_is_malformed() {
        assert_eq!(
            TbFrame::parse(0, &[3, 1, 0, 0, 0]),
            Err(Error::Link(LinkError::Malformed))
        );
    }
}

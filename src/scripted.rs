//! A pipe with no simulator behind it: each request draws a fixed answer,
//! so a unit test can stop a call half way or hold a reply back.

use std::collections::VecDeque;
use std::time::Duration;

use osc_adapter_protocol::EncodeError;
use osc_adapter_protocol::code::{ErrorCode, Outcome};
use osc_adapter_protocol::envelope::HEADER;
use osc_adapter_protocol::kind;
use osc_adapter_protocol::response;
use osc_adapter_protocol::result::{Encode, Exchange, Info};

use crate::pipe::{Pipe, PipeError};

pub(crate) struct Scripted {
    /// GET_INFO's result.
    pub info: Vec<u8>,
    /// Every record the client sent, GET_INFO included.
    pub sent: Vec<Vec<u8>>,
    replies: VecDeque<Vec<u8>>,
    /// The next `recv` pends once before it delivers.
    pub pend_once: bool,
    /// Each `recv` waits this long before it delivers.
    pub delay: Duration,
    /// Status frames (`id inst payload`): each OSC_EXCHANGE or OSC_STREAM
    /// delivers the next one as its FRAME ahead of its DONE.
    pub frames: VecDeque<Vec<u8>>,
    /// A request kind answered by an ERROR of this code.
    pub refuse: Option<(u8, ErrorCode)>,
    /// The ring laps the DONE of each exchange reports.
    pub laps: u16,
}

/// A version 1 INFO with these limits.
pub(crate) fn info(ticks_per_us: u32, max_request: u16, max_response: u16) -> Info {
    let mut i = Info::default();
    i.ticks_per_us = ticks_per_us;
    i.max_request = max_request;
    i.max_response = max_response;
    i
}

/// A result of these bytes as they are.
struct Raw<'a>(&'a [u8]);

impl Encode for Raw<'_> {
    fn encode(&self, dst: &mut [u8]) -> Result<usize, EncodeError> {
        let d = dst.get_mut(..self.0.len()).ok_or(EncodeError::DoesNotFit)?;
        d.copy_from_slice(self.0);
        Ok(self.0.len())
    }
}

impl Scripted {
    pub fn new() -> Self {
        Self::with_info(info(1, 512, 512))
    }

    pub fn with_info(info: Info) -> Self {
        let mut result = [0; Info::LEN];
        let n = info.encode(&mut result).expect("fits");
        Self::with_info_result(&result[..n])
    }

    /// GET_INFO answers `result` as it is.
    pub fn with_info_result(result: &[u8]) -> Self {
        Self {
            info: result.to_vec(),
            sent: Vec::new(),
            replies: VecDeque::new(),
            pend_once: false,
            delay: Duration::ZERO,
            frames: VecDeque::new(),
            refuse: None,
            laps: 0,
        }
    }

    /// Records answered and not yet delivered.
    pub fn replies_left(&self) -> usize {
        self.replies.len()
    }
}

impl Pipe for Scripted {
    /// A refused kind answers its ERROR, GET_INFO answers the INFO, SET_BUS
    /// echoes its body, an exchange completes with the next scripted frame
    /// if any, anything else answers an empty DONE.
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        self.sent.push(bytes.to_vec());
        let (kind, seq, body) = (
            bytes[2],
            u16::from_le_bytes([bytes[3], bytes[4]]),
            &bytes[HEADER..],
        );
        let mut buf = [0u8; 128];
        let frame = match kind {
            kind::OSC_EXCHANGE | kind::OSC_STREAM => self.frames.pop_front(),
            _ => None,
        };
        if let Some(f) = &frame {
            let (id, inst, payload) = (f[0], f[1], &f[2..]);
            let n = response::osc_frame(&mut buf, seq, 0, id, inst, payload.into()).expect("fits");
            self.replies.push_back(buf[..n].to_vec());
        }
        let mut x = Exchange::default();
        x.outcome = Outcome::Complete;
        x.frames = frame.is_some() as u16;
        x.laps = self.laps;
        let done = match kind {
            _ if self.refuse.is_some_and(|(k, _)| k == kind) => {
                let code = self.refuse.map_or(ErrorCode::Malformed, |(_, c)| c);
                response::error(&mut buf, seq, kind, code)
            }
            kind::GET_INFO => response::done(&mut buf, seq, kind, &Raw(&self.info)),
            kind::SET_BUS => response::done(&mut buf, seq, kind, &Raw(body)),
            kind::OSC_EXCHANGE | kind::OSC_STREAM | kind::TB_EXCHANGE => {
                response::done(&mut buf, seq, kind, &x)
            }
            _ => response::done(&mut buf, seq, kind, &()),
        };
        let n = done.expect("fits");
        self.replies.push_back(buf[..n].to_vec());
        Ok(())
    }

    async fn recv(&mut self) -> Result<Vec<u8>, PipeError> {
        if std::mem::take(&mut self.pend_once) {
            futures_lite::future::yield_now().await;
        }
        if !self.delay.is_zero() {
            futures_timer::Delay::new(self.delay).await;
        }
        self.replies
            .pop_front()
            .ok_or_else(|| PipeError::Io("no reply scripted".into()))
    }
}

impl Pipe for &mut Scripted {
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        (**self).send(bytes).await
    }

    async fn recv(&mut self) -> Result<Vec<u8>, PipeError> {
        (**self).recv().await
    }
}

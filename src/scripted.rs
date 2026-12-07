//! A pipe with no simulator behind it: each request draws a fixed answer,
//! so a unit test can stop a call half way or hold a reply back.

use std::collections::VecDeque;
use std::time::Duration;

use osc_adapter_link::record::{self as rec, ExchangeResult, Info};
use osc_adapter_link::request::Outcome;

use crate::pipe::{Pipe, PipeError};

pub(crate) struct Scripted {
    pub info: Info,
    /// Every record the client sent, GET_INFO included.
    pub sent: Vec<Vec<u8>>,
    replies: VecDeque<Vec<u8>>,
    /// The next `recv` pends once before it delivers.
    pub pend_once: bool,
    /// Each `recv` waits this long before it delivers.
    pub delay: Duration,
}

impl Scripted {
    pub fn new() -> Self {
        Self::with_info(Info {
            ticks_per_us: 1,
            max_request: 512,
            max_response: 512,
            ..Default::default()
        })
    }

    pub fn with_info(info: Info) -> Self {
        Self {
            info,
            sent: Vec::new(),
            replies: VecDeque::new(),
            pend_once: false,
            delay: Duration::ZERO,
        }
    }

    /// Records answered and not yet delivered.
    pub fn replies_left(&self) -> usize {
        self.replies.len()
    }
}

impl Pipe for Scripted {
    /// GET_INFO answers the INFO, SET_BUS echoes its body, an exchange
    /// completes with no frames, anything else answers an empty DONE.
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        self.sent.push(bytes.to_vec());
        let (kind, seq, body) = (
            bytes[2],
            u16::from_le_bytes([bytes[3], bytes[4]]),
            &bytes[rec::HEADER..],
        );
        let info = self.info;
        let mut buf = [0u8; 128];
        let done = match kind {
            rec::GET_INFO => rec::done(&mut buf, seq, kind, |d| info.write(d)),
            rec::SET_BUS => rec::done(&mut buf, seq, kind, |d| {
                d[..body.len()].copy_from_slice(body);
                Ok(body.len())
            }),
            rec::OSC_EXCHANGE | rec::TB_EXCHANGE => rec::done(&mut buf, seq, kind, |d| {
                ExchangeResult {
                    outcome: Outcome::Complete,
                    tick: 0,
                    frames: 0,
                    garble: 0,
                    trailing: false,
                    laps: 0,
                }
                .write(d)
            }),
            _ => rec::done(&mut buf, seq, kind, |_| Ok(0)),
        };
        self.replies.push_back(done.expect("fits").to_vec());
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

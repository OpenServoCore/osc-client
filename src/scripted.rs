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
    /// Status frames (`id inst payload`): each OSC_EXCHANGE delivers the
    /// next one as its FRAME ahead of its DONE.
    pub frames: VecDeque<Vec<u8>>,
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
            frames: VecDeque::new(),
        }
    }

    /// Records answered and not yet delivered.
    pub fn replies_left(&self) -> usize {
        self.replies.len()
    }
}

impl Pipe for Scripted {
    /// GET_INFO answers the INFO, SET_BUS echoes its body, an exchange
    /// completes with the next scripted frame if any, anything else answers
    /// an empty DONE.
    async fn send(&mut self, bytes: &[u8]) -> Result<(), PipeError> {
        self.sent.push(bytes.to_vec());
        let (kind, seq, body) = (
            bytes[2],
            u16::from_le_bytes([bytes[3], bytes[4]]),
            &bytes[rec::HEADER..],
        );
        let info = self.info;
        let mut buf = [0u8; 128];
        let frame = match kind {
            rec::OSC_EXCHANGE => self.frames.pop_front(),
            _ => None,
        };
        if let Some(f) = &frame {
            let len = (rec::HEADER - 2 + 1 + f.len()) as u16;
            let [l0, l1] = len.to_le_bytes();
            let [s0, s1] = seq.to_le_bytes();
            let mut r = vec![l0, l1, rec::FRAME, s0, s1, 0];
            r.extend_from_slice(f);
            self.replies.push_back(r);
        }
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
                    frames: frame.is_some() as u16,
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

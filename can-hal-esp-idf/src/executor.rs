// SPDX-FileCopyrightText: 2026-2026. Aeolionics, LLC
//
// SPDX-License-Identifier: MIT OR Apache-2.0

//! Runs a thread's future beside the controller, for a task that sees to the bus. It can't be tokio's runtime: tokio sleeps where only an `eventfd`
//! can wake it, and ESP-IDF's isn't in IRAM, while the controller's interrupt has to run with the
//! flash cache off. So it sleeps on the controller's own queue, which the interrupt fills: what
//! wakes the thread is what it is waiting for, with no other task to go through. Other threads wake
//! it through the same queue, so channels work across cores.

use std::cell::Cell;
use std::future::Future;
use std::pin::pin;
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};
use std::time::Duration;

use crate::Twai;

/// When a future wants polling again if nothing comes first.
#[derive(Default)]
pub struct Timer(Cell<Option<Duration>>);

impl Timer {
    /// Asks that the future being polled be polled again at `at`, on the chip's monotonic clock.
    pub fn wake_at(&self, at: Duration) {
        self.0.set(Some(self.0.get().map_or(at, |earliest| earliest.min(at))));
    }
}

struct Wakes(Arc<Twai>);

impl Wake for Wakes {
    fn wake(self: Arc<Self>) {
        self.0.wake();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.0.wake();
    }
}

/// Runs `future` on this thread until it is done, asleep on `twai`'s queue when it can't go on, until
/// `timer` at the latest.
pub fn block_on<F: Future>(twai: &Arc<Twai>, timer: &Timer, future: F) -> F::Output {
    let waker = Waker::from(Arc::new(Wakes(twai.clone())));
    let mut cx = Context::from_waker(&waker);
    let mut future = pin!(future);
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return output;
        }
        let wait = timer.0.take().map_or(Duration::from_secs(1), |at| at.saturating_sub(Duration::from_micros(crate::now_us())).max(Duration::from_millis(1)));
        // Whichever way it ended, the future is polled again.
        let _ = twai.wait(wait);
    }
}

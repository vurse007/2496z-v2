//! A tiny deterministic single-threaded executor, standing in for vexide's. Like vexide, tasks
//! only switch at `.await`, so the core code's `RefCell` borrow rules hold the same way.
//! Tasks are polled in spawn order every round; sleeping tasks just return `Pending`.

use std::future::Future;
use std::pin::Pin;
use std::task::{Context, Poll, Waker};

struct Task {
    name: &'static str,
    future: Option<Pin<Box<dyn Future<Output = ()>>>>,
}

#[derive(Default)]
pub struct Executor {
    tasks: Vec<Task>,
}

impl Executor {
    pub fn spawn(&mut self, name: &'static str, future: impl Future<Output = ()> + 'static) {
        self.tasks.push(Task { name, future: Some(Box::pin(future)) });
    }

    /// Poll every unfinished task once, in spawn order.
    pub fn poll_all(&mut self) {
        let mut cx = Context::from_waker(Waker::noop());
        for task in &mut self.tasks {
            if let Some(f) = task.future.as_mut() {
                if let Poll::Ready(()) = f.as_mut().poll(&mut cx) {
                    task.future = None;
                }
            }
        }
    }

    pub fn is_done(&self, name: &str) -> bool {
        self.tasks.iter().any(|t| t.name == name && t.future.is_none())
    }
}

//! Lets the caller of a long build end it early, between its stages and batches of layers.
use std::cell::Cell;

thread_local! {
    static CHECK: Cell<Option<fn() -> bool>> = const { Cell::new(None) };
}

/// What a build ended by its caller returns.
pub const STOPPED: &str = "The structure was stopped";

/// Run `f`, whose builds on this thread end with [`STOPPED`] once `check` says so.
pub fn watching<R>(check: fn() -> bool, f: impl FnOnce() -> R) -> R {
    struct Restore(Option<fn() -> bool>);
    impl Drop for Restore {
        fn drop(&mut self) {
            CHECK.set(self.0);
        }
    }
    let _restore = Restore(CHECK.replace(Some(check)));
    f()
}

pub(super) fn point() -> Result<(), &'static str> {
    if CHECK.get().is_some_and(|check| check()) {
        Err(STOPPED)
    } else {
        Ok(())
    }
}

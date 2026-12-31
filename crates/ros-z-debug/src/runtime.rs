#[cfg(not(target_arch = "wasm32"))]
pub(crate) use tokio::{spawn, task::spawn_blocking, time::sleep};

#[cfg(target_arch = "wasm32")]
pub(crate) use wasm_bindgen_futures::spawn_local as spawn;

#[cfg(target_arch = "wasm32")]
pub(crate) async fn sleep(duration: std::time::Duration) {
    gloo_timers::future::TimeoutFuture::new(duration.as_millis().min(i32::MAX as u128) as u32)
        .await;
}

#[cfg(target_arch = "wasm32")]
pub(crate) fn spawn_blocking(work: impl FnOnce() + 'static) {
    // Defer until the feed lock has been released.
    spawn(async move { work() });
}

pub use crate::{
    filter::BallFilter,
    hypothesis::{BallHypothesis, BallMode},
};

mod filter;
mod hypothesis;

#[cfg(not(target_arch = "wasm32"))]
mod runtime;
#[cfg(not(target_arch = "wasm32"))]
pub use runtime::{run, run_boxed};

//! Reference downstream host for editor layers.

mod app;
mod ipc;
mod mount;
mod winit_input;

pub use app::IsoTreeApp;
pub use ipc::DaemonLink;
pub use mount::LayerMount;

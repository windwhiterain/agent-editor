//! Direct winit host for the editor layer.

use std::error::Error;

use agent_editor_host::IsoTreeApp;
use agent_renderer::WgpuRenderer;
use agent_renderer_viewport::run_viewport;

fn main() -> Result<(), Box<dyn Error>> {
    let smoke = std::env::args().any(|argument| argument == "--smoke");
    let trace = std::env::args().any(|argument| argument == "--trace");
    let renderer = pollster::block_on(WgpuRenderer::new())?;
    run_viewport(renderer, IsoTreeApp::new(smoke, trace), smoke)
}

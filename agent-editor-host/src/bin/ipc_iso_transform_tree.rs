//! Agent IPC host for the editor layer.

use std::error::Error;
use std::fs;
use std::net::SocketAddr;
use std::path::PathBuf;

use agent_editor::{InputEvent, Key, PointerButton};
use agent_editor_host::{DaemonLink, IsoTreeApp};
use agent_renderer_ipc::InputEvent as IpcInputEvent;

#[derive(Default)]
struct Mirror {
    frame: Option<u64>,
}

impl Mirror {
    fn push(
        &mut self,
        app: &mut IsoTreeApp,
        link: &mut DaemonLink<impl std::io::Read, impl std::io::Write>,
    ) -> Result<(), Box<dyn Error>> {
        let frame = app.prepare_frame();
        if self.frame != Some(frame.frame) {
            link.set_state(app.graph(), app.resources())?;
            self.frame = Some(frame.frame);
        }
        if let Some(query) = frame.pick {
            let view = frame.view;
            let (x, y, width, height) = query.clipped_rect(view.width, view.height);
            if width != 0 && height != 0 {
                let texture = app.editor().program().id_texture;
                let (width, height, rgba8) = link.read_texture(texture, x, y, width, height)?;
                app.resolve_pick_region(&agent_editor::PickRegion {
                    x,
                    y,
                    width,
                    height,
                    rgba8,
                });

                // Resolution changes the snapped outline. Publish that state
                // immediately instead of waiting for another window event.
                let resolved = app.prepare_frame();
                if self.frame != Some(resolved.frame) {
                    link.set_state(app.graph(), app.resources())?;
                    self.frame = Some(resolved.frame);
                }
            }
        }
        Ok(())
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut arguments = std::env::args().skip(1);
    let address: SocketAddr = arguments
        .next()
        .ok_or_else(|| {
            std::io::Error::other(
                "usage: ipc_iso_transform_tree <127.0.0.1:port> [--smoke] [--trace]",
            )
        })?
        .parse()?;
    let flags = arguments.collect::<Vec<_>>();
    let smoke = flags.iter().any(|argument| argument == "--smoke");
    let trace = flags.iter().any(|argument| argument == "--trace");

    let mut link = DaemonLink::connect(address)?;
    let (width, height) = link.hello("agent-editor")?;
    let mut app = IsoTreeApp::new(smoke, trace);
    app.on_resize(width, height)?;
    let mut mirror = Mirror::default();
    mirror.push(&mut app, &mut link)?;

    if smoke {
        let png = link.render_still(width, height)?;
        let output = PathBuf::from(".dev/ipc-still.png");
        if let Some(parent) = output.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::write(&output, &png)?;
        println!("wrote {} bytes to {}", png.len(), output.display());
        link.shutdown()?;
        return Ok(());
    }

    println!("READY {width}x{height}");
    loop {
        let event = link.next_event()?;
        if trace {
            eprintln!("event {event:?}");
        }
        match event {
            IpcInputEvent::Resized { width, height } => app.on_resize(width, height)?,
            IpcInputEvent::CloseRequested => break,
            IpcInputEvent::TextInput { text } => {
                for character in text.chars() {
                    if let Some(key) = Key::from_character(character.encode_utf8(&mut [0; 4])) {
                        app.on_input(InputEvent::Key { key, pressed: true });
                        app.on_input(InputEvent::Key {
                            key,
                            pressed: false,
                        });
                    }
                }
            }
            event => {
                if let Some(input) = input_from_ipc(event) {
                    app.on_input(input);
                }
            }
        }
        mirror.push(&mut app, &mut link)?;
        if app.should_exit() {
            break;
        }
    }
    Ok(())
}

fn input_from_ipc(event: IpcInputEvent) -> Option<InputEvent> {
    match event {
        IpcInputEvent::CursorMoved { x, y } => Some(InputEvent::CursorMoved {
            x: x as f32,
            y: y as f32,
        }),
        IpcInputEvent::MouseInput { button, pressed } => {
            let button = match button {
                0 => PointerButton::Primary,
                1 => PointerButton::Secondary,
                2 => PointerButton::Middle,
                _ => return None,
            };
            Some(InputEvent::PointerButton { button, pressed })
        }
        IpcInputEvent::MouseWheel { lines } => Some(InputEvent::Wheel { lines }),
        IpcInputEvent::KeyInput { key, pressed } => Some(InputEvent::Key {
            key: key_from_ipc(&key)?,
            pressed,
        }),
        IpcInputEvent::Resized { .. }
        | IpcInputEvent::TextInput { .. }
        | IpcInputEvent::CloseRequested => None,
    }
}

fn key_from_ipc(name: &str) -> Option<Key> {
    let name = name
        .strip_prefix("Named(")
        .and_then(|rest| rest.strip_suffix(')'))
        .unwrap_or(name);
    match name {
        "Tab" => Some(Key::Tab),
        "Escape" => Some(Key::Escape),
        _ => {
            let character = name
                .strip_prefix("Character(\"")
                .and_then(|rest| rest.strip_suffix("\")"))
                .unwrap_or(name);
            Key::from_character(character)
        }
    }
}

//! A renderer-daemon connection for the agent IPC front-end.
//!
//! The daemon forwards window events as soon as they happen, so an input event
//! can overtake the response to a command that is still in flight. This link
//! queues those events instead of mistaking them for the response.

use std::collections::VecDeque;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};

use agent_renderer::{BufferId, Graph, Resources, TextureId};
use agent_renderer_ipc::{Command, InputEvent, PROTOCOL_VERSION, Response, write_message};
use serde::Deserialize;

/// Why a daemon command or read failed.
#[derive(Debug)]
pub enum LinkError {
    Io(std::io::Error),
    Decode(String),
    Remote(String),
}

impl std::fmt::Display for LinkError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(error) => write!(formatter, "daemon connection failed: {error}"),
            Self::Decode(message) => {
                write!(formatter, "daemon message could not be decoded: {message}")
            }
            Self::Remote(message) => write!(formatter, "daemon refused the request: {message}"),
        }
    }
}

impl std::error::Error for LinkError {}

impl From<std::io::Error> for LinkError {
    fn from(error: std::io::Error) -> Self {
        Self::Io(error)
    }
}

/// A connection to the agent-renderer daemon.
pub struct DaemonLink<R, W> {
    reader: R,
    writer: W,
    pending: VecDeque<InputEvent>,
}

impl DaemonLink<TcpStream, TcpStream> {
    pub fn connect(address: SocketAddr) -> Result<Self, LinkError> {
        let stream = TcpStream::connect(address)?;
        Ok(Self::new(stream.try_clone()?, stream))
    }
}

impl<R: Read, W: Write> DaemonLink<R, W> {
    pub fn new(reader: R, writer: W) -> Self {
        Self {
            reader,
            writer,
            pending: VecDeque::new(),
        }
    }

    /// Performs the handshake and returns the daemon's viewport size.
    pub fn hello(&mut self, client: &str) -> Result<(u32, u32), LinkError> {
        self.send(&Command::Hello {
            client: client.to_owned(),
        })?;
        match self.response()? {
            Response::Hello {
                protocol,
                width,
                height,
                ..
            } if protocol == PROTOCOL_VERSION => Ok((width, height)),
            other => Err(unexpected(&other)),
        }
    }

    pub fn set_state(&mut self, graph: &Graph, resources: &Resources) -> Result<(), LinkError> {
        self.send(&Command::SetState {
            graph: graph.clone(),
            resources: resources.clone(),
        })?;
        expect_ok(self.response()?)
    }

    /// Fire-and-forget: the daemon does not answer uniform updates.
    pub fn update_uniform(&mut self, buffer: BufferId, bytes: &[u8]) -> Result<(), LinkError> {
        self.send(&Command::UpdateUniform {
            buffer,
            bytes: bytes.to_vec(),
        })
    }

    pub fn read_texture(
        &mut self,
        texture: TextureId,
        x: u32,
        y: u32,
        width: u32,
        height: u32,
    ) -> Result<(u32, u32, Vec<u8>), LinkError> {
        self.send(&Command::ReadTexture {
            texture,
            x,
            y,
            width,
            height,
        })?;
        match self.response()? {
            Response::Texels {
                width,
                height,
                bytes,
            } => Ok((width, height, bytes)),
            other => Err(unexpected(&other)),
        }
    }

    pub fn render_still(&mut self, width: u32, height: u32) -> Result<Vec<u8>, LinkError> {
        self.send(&Command::RenderStill { width, height })?;
        match self.response()? {
            Response::Png(png) => Ok(png),
            other => Err(unexpected(&other)),
        }
    }

    pub fn shutdown(&mut self) -> Result<(), LinkError> {
        self.send(&Command::Shutdown)?;
        expect_ok(self.response()?)
    }

    /// Blocks until the next input event, including events that arrived while
    /// a command was waiting for its response.
    pub fn next_event(&mut self) -> Result<InputEvent, LinkError> {
        if let Some(event) = self.pending.pop_front() {
            return Ok(event);
        }
        let frame = self.read_frame()?;
        if let Some(event) = decode::<InputEvent>(&frame) {
            return Ok(event);
        }
        if decode::<Response>(&frame).is_some() {
            return Err(LinkError::Decode(
                "unsolicited response from the daemon".into(),
            ));
        }
        Err(LinkError::Decode("unrecognised daemon message".into()))
    }

    fn send(&mut self, command: &Command) -> Result<(), LinkError> {
        write_message(&mut self.writer, command)
            .map_err(|error| LinkError::Decode(error.to_string()))
    }
    /// Reads the next response, queueing input events that overtake it.
    fn response(&mut self) -> Result<Response, LinkError> {
        loop {
            let frame = self.read_frame()?;
            if let Some(response) = decode::<Response>(&frame) {
                return Ok(response);
            }
            if let Some(event) = decode::<InputEvent>(&frame) {
                self.pending.push_back(event);
                continue;
            }
            return Err(LinkError::Decode("unrecognised daemon message".into()));
        }
    }

    fn read_frame(&mut self) -> Result<Vec<u8>, LinkError> {
        let mut length = [0; 4];
        self.reader.read_exact(&mut length)?;
        let mut payload = vec![0; u32::from_be_bytes(length) as usize];
        self.reader.read_exact(&mut payload)?;
        Ok(payload)
    }
}

fn expect_ok(response: Response) -> Result<(), LinkError> {
    match response {
        Response::Ok => Ok(()),
        Response::Error(message) => Err(LinkError::Remote(message)),
        other => Err(unexpected(&other)),
    }
}

fn unexpected(response: &Response) -> LinkError {
    LinkError::Decode(format!("unexpected response: {response:?}"))
}

/// Decodes a frame only if it is exactly one message of type `T`.
///
/// The two message types share one stream and are not tagged, so the exact
/// length is what tells a one-byte `Response::Ok` apart from a three-byte
/// `InputEvent::MouseInput` that starts with the same variant index.
fn decode<'a, T: Deserialize<'a>>(payload: &'a [u8]) -> Option<T> {
    match postcard::take_from_bytes::<T>(payload) {
        Ok((value, [])) => Some(value),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde::Serialize;

    fn frame<T: Serialize>(message: &T) -> Vec<u8> {
        let mut bytes = Vec::new();
        write_message(&mut bytes, message).unwrap();
        bytes
    }

    fn stream(messages: &[Vec<u8>]) -> Vec<u8> {
        messages.iter().flatten().copied().collect()
    }

    #[test]
    fn input_events_that_overtake_a_response_are_queued() {
        let input = stream(&[
            frame(&InputEvent::CursorMoved { x: 10.0, y: 20.0 }),
            frame(&Response::Ok),
            frame(&InputEvent::MouseWheel { lines: 1.0 }),
        ]);
        let mut link = DaemonLink::new(input.as_slice(), Vec::new());
        assert!(
            link.set_state(&Graph::default(), &Resources::default())
                .is_ok()
        );
        assert!(matches!(
            link.next_event().unwrap(),
            InputEvent::CursorMoved { x, y } if x == 10.0 && y == 20.0
        ));
        assert!(matches!(
            link.next_event().unwrap(),
            InputEvent::MouseWheel { lines } if lines == 1.0
        ));
    }

    #[test]
    fn a_mouse_button_event_is_not_mistaken_for_an_ok_response() {
        // Both start with variant index 1; only the length tells them apart.
        let input = stream(&[
            frame(&InputEvent::MouseInput {
                button: 1,
                pressed: true,
            }),
            frame(&Response::Ok),
        ]);
        let mut link = DaemonLink::new(input.as_slice(), Vec::new());
        assert!(
            link.set_state(&Graph::default(), &Resources::default())
                .is_ok()
        );
        assert!(matches!(
            link.next_event().unwrap(),
            InputEvent::MouseInput {
                button: 1,
                pressed: true
            }
        ));
    }

    #[test]
    fn a_png_response_is_not_mistaken_for_a_cursor_move() {
        // Both start with variant index 2.
        let input = stream(&[frame(&Response::Png(vec![0x89, b'P', b'N', b'G']))]);
        let mut link = DaemonLink::new(input.as_slice(), Vec::new());
        assert!(link.next_event().is_err());
    }

    #[test]
    fn hello_returns_the_daemon_viewport_size() {
        let input = stream(&[frame(&Response::Hello {
            protocol: PROTOCOL_VERSION,
            version: "0.1.0".to_owned(),
            adapter: "test".to_owned(),
            width: 1680,
            height: 1260,
        })]);
        let mut written = Vec::new();
        let mut link = DaemonLink::new(input.as_slice(), &mut written);
        assert_eq!(link.hello("agent-editor").unwrap(), (1680, 1260));
        drop(link);
        assert_eq!(
            written,
            stream(&[frame(&Command::Hello {
                client: "agent-editor".to_owned()
            })])
        );
    }

    #[test]
    fn hello_rejects_a_protocol_mismatch() {
        let input = stream(&[frame(&Response::Hello {
            protocol: PROTOCOL_VERSION - 1,
            version: "old".to_owned(),
            adapter: "test".to_owned(),
            width: 64,
            height: 32,
        })]);
        let mut link = DaemonLink::new(input.as_slice(), Vec::new());
        assert!(link.hello("agent-editor").is_err());
    }

    #[test]
    fn a_refused_command_reports_the_daemon_message() {
        let input = stream(&[frame(&Response::Error("no such buffer".to_owned()))]);
        let mut link = DaemonLink::new(input.as_slice(), Vec::new());
        let error = link
            .set_state(&Graph::default(), &Resources::default())
            .unwrap_err();
        assert!(matches!(error, LinkError::Remote(message) if message == "no such buffer"));
    }
}

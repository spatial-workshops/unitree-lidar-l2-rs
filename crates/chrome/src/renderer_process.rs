//! Spawns the renderer process and talks to it over its stdin / stdout.

use futures::channel::mpsc::{unbounded, UnboundedReceiver};
use l2_ipc::{Command, Event};
use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use std::process::{Child, ChildStdin, Stdio};

pub const RENDERER_BINARY: &str = if cfg!(windows) { "l2-viewer-renderer.exe" } else { "l2-viewer-renderer" };

/// What the renderer reported, or `None` once its stdout closed (it exited).
pub type Incoming = Option<Event>;

pub struct RendererProcess {
    child: Option<Child>,
    stdin: ChildStdin,
}

/// Locates the renderer binary: `L2_VIEWER_RENDERER` first, then next to this executable
/// (both binaries land in the same `target/` directory, or `Contents/MacOS` in the app).
pub fn renderer_binary() -> Option<PathBuf> {
    if let Ok(path) = std::env::var("L2_VIEWER_RENDERER") {
        return Some(path.into());
    }
    let path = std::env::current_exe().ok()?.parent()?.join(RENDERER_BINARY);
    path.exists().then_some(path)
}

impl RendererProcess {
    /// Starts the renderer. `position` / `size` are the 3D window's logical geometry.
    pub fn spawn(
        position: Option<(f32, f32)>,
        size: Option<(f32, f32)>,
    ) -> Result<(RendererProcess, UnboundedReceiver<Incoming>), String> {
        let path = renderer_binary().ok_or_else(|| {
            format!("{RENDERER_BINARY} not found next to this program. Build the whole workspace (cargo build --workspace) or set L2_VIEWER_RENDERER.")
        })?;
        let mut command = std::process::Command::new(&path);
        if let Some((x, y)) = position {
            command.arg("--position").arg(format!("{x:.0},{y:.0}"));
        }
        if let Some((w, h)) = size {
            command.arg("--size").arg(format!("{w:.0}x{h:.0}"));
        }
        let mut child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .map_err(|e| format!("Failed to start {}: {e}", path.display()))?;
        let stdin = child.stdin.take().expect("piped stdin");
        let stdout = child.stdout.take().expect("piped stdout");

        let (tx, rx) = unbounded();
        std::thread::Builder::new()
            .name("renderer events".into())
            .spawn(move || {
                for line in BufReader::new(stdout).lines() {
                    let Ok(line) = line else { break };
                    match Event::parse(&line) {
                        Ok(event) => {
                            if tx.unbounded_send(Some(event)).is_err() {
                                return;
                            }
                        }
                        Err(e) => log::warn!("unexpected output from the renderer: {line:?} ({e})"),
                    }
                }
                let _ = tx.unbounded_send(None);
            })
            .map_err(|e| e.to_string())?;
        Ok((RendererProcess { child: Some(child), stdin }, rx))
    }

    pub fn send(&mut self, command: &Command) -> std::io::Result<()> {
        writeln!(self.stdin, "{}", command.to_line())?;
        self.stdin.flush()
    }
}

impl Drop for RendererProcess {
    fn drop(&mut self) {
        // The renderer exits on `quit` or when its stdin closes; reap it in the background.
        let _ = self.send(&Command::Quit);
        if let Some(mut child) = self.child.take() {
            std::thread::spawn(move || {
                let _ = child.wait();
            });
        }
    }
}

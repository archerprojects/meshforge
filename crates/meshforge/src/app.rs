//! MeshForge — application lifecycle | v1.0.0 | Thursday 31 December 2026
//!
//! Implements the winit [`ApplicationHandler`]: creates the main window on
//! `resumed`, routes window events to egui, and renders frames on demand.
//!
//! Rendering model: reactive. A frame is drawn only when input arrives or egui asks
//! for a repaint; timed repaints (animations, tooltips) are scheduled with
//! `ControlFlow::WaitUntil`.
//!
//! Closing the window asks the shell first. The window title follows the shell.
//!
//! Lone taps of right Alt and right Ctrl are found here, from the raw key
//! events, since egui does not tell left from right (`keys.rs`); a tap while
//! a text field has the keyboard is ignored.

use std::num::NonZeroU32;
use std::sync::Arc;
use std::time::Instant;

/// The file named on the command line (if any), its mesh and its
/// `SUITE_shared` (SD-MF-021).
pub type StartMesh = (
    Option<std::path::PathBuf>,
    RawMesh,
    Option<forge_io::suite::Suite>,
);

use anyhow::Context as _;
use egui::ViewportId;
use winit::application::ApplicationHandler;
use winit::dpi::LogicalSize;
use winit::event::{ElementState, StartCause, WindowEvent};
use winit::keyboard::{KeyCode, PhysicalKey};

use winit::event_loop::{ActiveEventLoop, ControlFlow};
use winit::window::{Window, WindowAttributes, WindowId};

use forge_mesh::raw::RawMesh;

use crate::keys::{TapDetector, TapKey};
use crate::paths::AppPaths;
use crate::shell::Shell;
use crate::{APP_ID, APP_NAME, gpu, theme};

/// Window clear colour (linear RGBA), matching the canvas background. The 3D
/// canvas covers the central area with its own rendered image.
const CANVAS_CLEAR: [f32; 4] = [1.0, 1.0, 1.0, 1.0];

/// Initial window size in logical pixels.
const INITIAL_SIZE: LogicalSize<f64> = LogicalSize::new(1280.0, 800.0);

/// Smallest usable window: room for the bottom bar, tool column and a canvas.
const MIN_SIZE: LogicalSize<f64> = LogicalSize::new(800.0, 500.0);

/// Top-level application state handed to the winit event loop.
pub struct App {
    paths: AppPaths,
    /// A mesh to show once the window is up (`--test-mesh`).
    start_mesh: Option<StartMesh>,
    running: Option<Running>,
    fatal: Option<anyhow::Error>,
}

/// Everything that exists only while the main window is open.
struct Running {
    window: Arc<Window>,
    egui_ctx: egui::Context,
    egui_state: egui_winit::State,
    painter: egui_wgpu::winit::Painter,
    shell: Shell,
    /// When egui has asked for a delayed repaint, the instant it is due.
    next_repaint: Option<Instant>,
    /// When the redraw causes were last logged (diagnostic, 0.0.49).
    causes_logged: Option<Instant>,
    /// The title last given to the window.
    title: String,
    /// Lone taps of right Alt and right Ctrl.
    taps: TapDetector,
}

impl App {
    /// Creates the application. The window and GPU are created later, on `resumed`.
    pub fn new(paths: AppPaths, start_mesh: Option<StartMesh>) -> Self {
        Self {
            paths,
            start_mesh,
            running: None,
            fatal: None,
        }
    }

    /// Consumes the app after the event loop ends, returning any fatal error that
    /// stopped it so `main` exits with a non-zero status.
    pub fn exit_result(self) -> anyhow::Result<()> {
        self.fatal.map_or(Ok(()), Err)
    }

    /// Records a fatal error and stops the event loop.
    fn fail(&mut self, event_loop: &ActiveEventLoop, error: anyhow::Error) {
        log::error!("{error:#}");
        self.fatal = Some(error);
        event_loop.exit();
    }
}

impl ApplicationHandler for App {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.running.is_some() {
            return;
        }
        match Running::start(event_loop, &self.paths) {
            Ok(mut running) => {
                if let Some((path, mesh, suite)) = self.start_mesh.take() {
                    running.shell.show_start(path.as_deref(), mesh, suite);
                }
                // Ask for the keyboard focus, so the keys work at once; a
                // desktop may refuse a window started in the background.
                running.window.focus_window();
                running.window.request_redraw();
                self.running = Some(running);
            }
            Err(error) => self.fail(event_loop, error),
        }
    }

    fn new_events(&mut self, _event_loop: &ActiveEventLoop, cause: StartCause) {
        if let StartCause::ResumeTimeReached { .. } = cause
            && let Some(running) = self.running.as_mut()
        {
            running.next_repaint = None;
            running.window.request_redraw();
        }
    }

    fn window_event(
        &mut self,
        event_loop: &ActiveEventLoop,
        _window_id: WindowId,
        event: WindowEvent,
    ) {
        let Some(running) = self.running.as_mut() else {
            return;
        };

        let response = running.egui_state.on_window_event(&running.window, &event);
        let mut quit = false;

        match event {
            WindowEvent::CloseRequested => {
                running.shell.request_close();
                running.window.request_redraw();
            }
            WindowEvent::Resized(size) => {
                if let (Some(width), Some(height)) =
                    (NonZeroU32::new(size.width), NonZeroU32::new(size.height))
                {
                    running
                        .painter
                        .on_window_resized(ViewportId::ROOT, width, height);
                }
                running.window.request_redraw();
            }
            WindowEvent::RedrawRequested => quit = running.redraw(),
            WindowEvent::KeyboardInput { event, .. } => {
                let key = match event.physical_key {
                    PhysicalKey::Code(KeyCode::AltRight) => Some(TapKey::RightAlt),
                    PhysicalKey::Code(KeyCode::ControlRight) => Some(TapKey::RightCtrl),
                    _ => None,
                };
                let pressed = event.state == ElementState::Pressed;
                if let Some(tap) = running.taps.key(key, pressed, event.repeat)
                    && !running.egui_ctx.text_edit_focused()
                {
                    running.shell.key_tap(tap);
                    running.window.request_redraw();
                }
            }
            WindowEvent::Focused(focused) => {
                // Keys reach the window only while it has the focus.
                log::info!("window focus: {focused}");
                running.taps.interrupt();
            }
            WindowEvent::MouseInput { .. } | WindowEvent::MouseWheel { .. } => {
                running.taps.interrupt();
            }
            _ => {}
        }

        if response.repaint {
            running.window.request_redraw();
        }
        if quit {
            event_loop.exit();
        }
    }

    fn about_to_wait(&mut self, event_loop: &ActiveEventLoop) {
        let flow = match self.running.as_ref().and_then(|r| r.next_repaint) {
            Some(due) => ControlFlow::WaitUntil(due),
            None => ControlFlow::Wait,
        };
        event_loop.set_control_flow(flow);
    }

    fn exiting(&mut self, _event_loop: &ActiveEventLoop) {
        if let Some(mut running) = self.running.take() {
            running.painter.destroy();
        }
        log::info!("{APP_NAME} exiting");
    }
}

impl Running {
    /// Creates the main window, the GPU painter and the egui integration.
    fn start(event_loop: &ActiveEventLoop, paths: &AppPaths) -> anyhow::Result<Self> {
        let window = Arc::new(
            event_loop
                .create_window(window_attributes())
                .context("creating the main window")?,
        );

        let egui_ctx = egui::Context::default();
        theme::apply(&egui_ctx);

        let mut painter = pollster::block_on(egui_wgpu::winit::Painter::new(
            egui_ctx.clone(),
            gpu::painter_configuration(event_loop.owned_display_handle()),
            false,
            egui_wgpu::RendererOptions::default(),
        ));
        pollster::block_on(painter.set_window(ViewportId::ROOT, Some(Arc::clone(&window))))
            .context("initialising the GPU")?;

        let render_state = painter.render_state();
        let egui_state = egui_winit::State::new(
            egui_ctx.clone(),
            ViewportId::ROOT,
            &window,
            Some(window.scale_factor() as f32),
            window.theme(),
            painter.max_texture_side(),
        );

        let mut shell = Shell::new(paths.clone(), render_state);
        shell.set_dialog_parent(crate::portal::parent_of(&window));

        Ok(Self {
            egui_ctx,
            egui_state,
            painter,
            shell,
            window,
            next_repaint: None,
            causes_logged: None,
            title: String::new(),
            taps: TapDetector::default(),
        })
    }

    /// Runs one egui frame and paints it. Returns `true` if the user asked to quit.
    fn redraw(&mut self) -> bool {
        let started = Instant::now();
        let raw_input = self.egui_state.take_egui_input(&self.window);
        // Diagnostic (0.0.49): what input each frame brings.
        let input_events: Vec<String> = raw_input
            .events
            .iter()
            .map(|e| format!("{e:?}").chars().take(60).collect())
            .collect();
        let shell = &mut self.shell;
        let full_output = self.egui_ctx.run_ui(raw_input, |ui| shell.ui(ui));
        let ui_ms = started.elapsed().as_secs_f64() * 1e3;

        self.egui_state
            .handle_platform_output(&self.window, full_output.platform_output);

        let clipped = self
            .egui_ctx
            .tessellate(full_output.shapes, full_output.pixels_per_point);
        let tessellated_ms = started.elapsed().as_secs_f64() * 1e3;
        let mut textures_delta = full_output.textures_delta;
        self.painter.paint_and_update_textures(
            ViewportId::ROOT,
            full_output.pixels_per_point,
            CANVAS_CLEAR,
            &clipped,
            &mut textures_delta,
            Vec::new(),
            &self.window,
        );

        // Diagnostic (0.0.47): a frame over SLOW_FRAME_MS is logged with
        // where its time went.
        let total_ms = started.elapsed().as_secs_f64() * 1e3;
        if total_ms > SLOW_FRAME_MS {
            let phases: Vec<String> = self
                .shell
                .frame_times
                .iter()
                .map(|(name, ms)| format!("{name} {ms:.0}"))
                .collect();
            log::warn!(
                "slow frame {total_ms:.0} ms: ui {ui_ms:.0} ({}), tessellate {:.0}, paint and present {:.0}",
                phases.join(", "),
                tessellated_ms - ui_ms,
                total_ms - tessellated_ms
            );
        }
        if let Some(output) = full_output.viewport_output.get(&ViewportId::ROOT) {
            // Diagnostic (0.0.49): why the next frame comes at once, at
            // most once a second.
            if output.repaint_delay.is_zero()
                && self
                    .causes_logged
                    .is_none_or(|t| t.elapsed().as_secs_f64() >= 1.0)
            {
                let causes: Vec<String> = self
                    .egui_ctx
                    .repaint_causes()
                    .iter()
                    .map(|c| format!("{}:{}", c.file, c.line))
                    .collect();
                log::info!(
                    "redraw at once: {}; input {:?}",
                    causes.join(", "),
                    input_events
                );
                self.causes_logged = Some(Instant::now());
            }
            if output.repaint_delay.is_zero() {
                self.next_repaint = None;
                self.window.request_redraw();
            } else {
                // `Duration::MAX` ("no repaint needed") overflows and yields `None`.
                self.next_repaint = Instant::now().checked_add(output.repaint_delay);
            }
        }

        let title = self.shell.window_title();
        if title != self.title {
            self.window.set_title(&title);
            self.title = title;
        }
        self.shell.take_quit_request()
    }
}

/// A frame slower than this, ms, is logged (diagnostic, 0.0.47).
const SLOW_FRAME_MS: f64 = 200.0;
/// The application's icon, 128 px, as RGBA pixels with its width and
/// height: the hammer (`packaging/flatpak/…MeshForge.svg`, rendered once),
/// for the window (shown on X11; Wayland takes it from the installed
/// desktop file) and Help → About. `None` if it cannot be decoded.
pub fn icon_rgba() -> Option<(Vec<u8>, u32, u32)> {
    let bytes: &[u8] = include_bytes!("../assets/icon-128.png");
    let mut decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    decoder.set_transformations(png::Transformations::EXPAND);
    let mut reader = decoder.read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()?];
    let info = reader.next_frame(&mut buf).ok()?;
    if info.color_type != png::ColorType::Rgba || info.bit_depth != png::BitDepth::Eight {
        return None;
    }
    buf.truncate(info.buffer_size());
    Some((buf, info.width, info.height))
}

/// Main-window attributes. The Wayland `app_id` and X11 `WM_CLASS` are set to the
/// application ID so desktops match the window to its `.desktop` file and icon.
fn window_attributes() -> WindowAttributes {
    use winit::platform::wayland::WindowAttributesExtWayland;
    use winit::platform::x11::WindowAttributesExtX11;

    let attributes = Window::default_attributes()
        .with_title(APP_NAME)
        .with_window_icon(
            icon_rgba().and_then(|(rgba, w, h)| winit::window::Icon::from_rgba(rgba, w, h).ok()),
        )
        .with_inner_size(INITIAL_SIZE)
        .with_min_inner_size(MIN_SIZE);
    let attributes = WindowAttributesExtWayland::with_name(attributes, APP_ID, "meshforge");
    WindowAttributesExtX11::with_name(attributes, APP_ID, "meshforge")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_icon_decodes_to_128_square() {
        let (rgba, w, h) = icon_rgba().expect("the icon decodes");
        assert_eq!((w, h), (128, 128));
        assert_eq!(rgba.len(), 128 * 128 * 4);
        // The corner is outside the rounded square: clear.
        assert_eq!(rgba[3], 0);
    }
}

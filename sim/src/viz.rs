//! 2D top-down visualizer.
//!
//! It draws whatever `Sim` (the same object the headless run uses) says; it has no physics of its
//! own, and the only thing it can run is a routine from core's auton registry (the list the
//! robot's `autonomous()` dispatches). Replay draws the rows of a trace CSV and runs nothing.
//!
//! Buttons (bottom-right): Run Auto [Enter], auton picker [Tab], Pause/Play [Space], 1x [1],
//! 4x [4], Load CSV [L]. Keys: R reset to the start pose (stopped), E debug overlay,
//! Left/Right seek a replay by 1 s, mouse wheel zoom.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use macroquad::prelude::*;
use v2_core::auton::Routine;

use crate::cli::Args;
use crate::params::Params;
use crate::sim::{self, Options, Sim};
use crate::trace::{self, Row};

const BG: Color = BLACK;
const GRID_TILE: Color = Color::new(0.14, 0.14, 0.14, 1.0);
const WALL: Color = Color::new(0.38, 0.38, 0.38, 1.0);
const ORANGE: Color = Color::new(1.0, 0.55, 0.0, 1.0);
const TAN: Color = Color::new(0.82, 0.71, 0.55, 1.0);
const GHOST: Color = Color::new(0.82, 0.71, 0.55, 0.45);
const REF: Color = Color::new(0.3, 0.8, 1.0, 0.9);
const DIM: Color = Color::new(0.65, 0.65, 0.65, 1.0);

const HUD_SIZE: u16 = 18;
const FOOTER: &str = "Enter: Run Auto | R: Reset | E: Debug";

/// What's on screen: a live sim of a registry routine, or a recorded trace.
enum Source {
    /// `running` = Run Auto has been pressed for this sim (else it sits at the start pose).
    Live { sim: Box<Sim>, row: Row, running: bool, trace_saved: bool },
    Replay { name: String, rows: Vec<Row>, t: f64 },
}

struct App {
    params: Params,
    opts: Options,
    /// The routines the picker offers: core's registry minus robot-only (CALIB) ones.
    routines: Vec<Routine>,
    selected: usize,
    source: Source,
    playing: bool,
    speed: f64,
    debug: bool,
    zoom: f32,
    trace_path: Option<PathBuf>,
    trail_true: Vec<(f64, f64)>,
    trail_odom: Vec<(f64, f64)>,
    message: Option<(String, f64)>,
    font: Option<Font>,
}

impl App {
    fn routine(&self) -> Routine {
        self.routines[self.selected]
    }

    /// A fresh sim of the selected routine at its start pose, with an empty trace and trails.
    /// `run` = start it now (Run Auto) or leave it waiting (Reset / startup).
    fn fresh(&mut self, run: bool) {
        match Sim::new(self.params.clone(), self.routine(), &self.opts) {
            Ok(mut sim) => {
                sim.run_until(0);
                let row = sim.snapshot();
                self.source = Source::Live { sim: Box::new(sim), row, running: run, trace_saved: false };
                self.trail_true.clear();
                self.trail_odom.clear();
                self.playing = true;
            }
            Err(e) => self.say(e),
        }
    }

    /// Run Auto: reset to the routine's start pose, clear the trace, run it from the beginning.
    /// Pressed mid-run, it throws the run away and starts again.
    fn run_auto(&mut self) {
        self.fresh(true);
        self.say(format!("Run Auto: {} from its start pose", self.routine().name()));
    }

    fn reset(&mut self) {
        match &mut self.source {
            Source::Replay { t, .. } => {
                *t = 0.0;
                self.trail_true.clear();
                self.trail_odom.clear();
            }
            Source::Live { .. } => {
                self.fresh(false);
                self.say("reset to the start pose; press Run Auto");
            }
        }
    }

    fn next_routine(&mut self) {
        self.selected = (self.selected + 1) % self.routines.len();
        self.fresh(false);
        self.say(format!("selected {}; press Run Auto", self.routine().name()));
    }

    fn say(&mut self, text: impl Into<String>) {
        self.message = Some((text.into(), get_time() + 4.0));
    }

    fn row(&self) -> Row {
        match &self.source {
            Source::Live { row, .. } => row.clone(),
            Source::Replay { rows, t, .. } => replay_row(rows, *t).clone(),
        }
    }

    fn load_csv(&mut self, path: &Path) {
        match std::fs::read_to_string(path).map_err(|e| e.to_string()).and_then(|s| trace::read_csv(&s)) {
            Ok(rows) => {
                let name = path.file_name().map_or("trace".into(), |n| n.to_string_lossy().into_owned());
                self.say(format!("loaded {name}: {} rows, {:.2} s", rows.len(), rows.last().map_or(0.0, |r| r.t)));
                self.source = Source::Replay { name, rows, t: 0.0 };
                self.trail_true.clear();
                self.trail_odom.clear();
                self.playing = true;
            }
            Err(e) => self.say(format!("could not load {}: {e}", path.display())),
        }
    }

    /// Advance by one frame of wall time (scaled by the speed).
    fn update(&mut self, dt: f64) {
        let dt = dt.min(0.1) * self.speed; // a stalled frame doesn't jump the sim
        let mut saved = None;
        match &mut self.source {
            Source::Live { sim, row, running, trace_saved } => {
                if *running && self.playing {
                    let target = sim.now_us() + (dt * 1e6).round() as u64;
                    sim.run_until(target);
                }
                *row = sim.snapshot();
                if sim.auton_done() && !*trace_saved {
                    *trace_saved = true;
                    if let Some(path) = &self.trace_path {
                        saved = Some(match trace::save(path, &sim.trace) {
                            Ok(()) => format!("trace: {} rows -> {}", sim.trace.len(), path.display()),
                            Err(e) => format!("could not write trace: {e}"),
                        });
                    }
                }
            }
            Source::Replay { rows, t, .. } => {
                let end = rows.last().map_or(0.0, |r| r.t);
                if self.playing {
                    *t = (*t + dt).min(end);
                    if *t >= end {
                        self.playing = false;
                    }
                }
            }
        }
        if let Some(msg) = saved {
            println!("{msg}");
            self.say(msg);
        }
        let r = self.row();
        push_trail(&mut self.trail_true, (r.true_x, r.true_y));
        push_trail(&mut self.trail_odom, (r.odom_x, r.odom_y));
    }

    fn status(&self) -> String {
        match &self.source {
            Source::Live { sim, running, .. } => {
                let state = match (*running, sim.auton_done()) {
                    (false, _) => "ready (press Run Auto)",
                    (true, true) => "done",
                    (true, false) => "running",
                };
                format!("{}: {state}", sim.label)
            }
            Source::Replay { name, .. } => format!("replay: {name}"),
        }
    }
}

fn push_trail(trail: &mut Vec<(f64, f64)>, p: (f64, f64)) {
    if trail.last().is_none_or(|q| (q.0 - p.0).hypot(q.1 - p.1) > 0.25) {
        trail.push(p);
        if trail.len() > 20_000 {
            trail.drain(..5_000);
        }
    }
}

fn replay_row(rows: &[Row], t: f64) -> &Row {
    let i = rows.partition_point(|r| r.t <= t).saturating_sub(1);
    &rows[i]
}

/// Field inches -> screen pixels. Origin at the centre, +Y up (North), +X right (East).
struct View {
    cx: f32,
    cy: f32,
    ppi: f32,
}

impl View {
    fn pt(&self, x: f64, y: f64) -> Vec2 {
        vec2(self.cx + x as f32 * self.ppi, self.cy - y as f32 * self.ppi)
    }
}

/// The VEX field, fixed in world coordinates: 6 x 6 tiles of 24 in, 144 x 144 in, centred on
/// the origin (walls at +/-72 in). The window only changes how it's scaled, never its size.
pub const TILE_IN: f64 = 24.0;
pub const TILES: i32 = 6;
pub const FIELD_HALF_IN: f64 = TILE_IN * TILES as f64 / 2.0; // 72
/// Empty border around the field when fitting it to the window, in inches.
const FIELD_MARGIN_IN: f64 = 4.0;

impl View {
    /// Fit the whole field into the window as a square (letterboxed, never stretched), centred.
    /// `zoom` scales around the origin; the field stays 144 x 144 in.
    fn fit(w: f32, h: f32, zoom: f32) -> Self {
        let side = w.min(h);
        let ppi = side / (2.0 * (FIELD_HALF_IN + FIELD_MARGIN_IN)) as f32 * zoom;
        Self { cx: w * 0.5, cy: h * 0.5, ppi }
    }
}

fn draw_field(v: &View) {
    let half = FIELD_HALF_IN;
    // Tile lines every 24 in, inside the field only.
    for k in -TILES / 2 + 1..TILES / 2 {
        let c = k as f64 * TILE_IN;
        let (a, b) = (v.pt(c, -half), v.pt(c, half));
        draw_line(a.x, a.y, b.x, b.y, 1.0, GRID_TILE);
        let (a, b) = (v.pt(-half, c), v.pt(half, c));
        draw_line(a.x, a.y, b.x, b.y, 1.0, GRID_TILE);
    }
    // Perimeter walls at +/-72 in.
    let tl = v.pt(-half, half);
    let side = (2.0 * half) as f32 * v.ppi;
    draw_rectangle_lines(tl.x, tl.y, side, side, 3.0, WALL);
    // Orange axes through the origin, wall to wall.
    let (a, b) = (v.pt(-half, 0.0), v.pt(half, 0.0));
    draw_line(a.x, a.y, b.x, b.y, 2.0, ORANGE);
    let (a, b) = (v.pt(0.0, -half), v.pt(0.0, half));
    draw_line(a.x, a.y, b.x, b.y, 2.0, ORANGE);
}

/// Corners of the robot square, heading clockwise from +Y.
fn corners(v: &View, x: f64, y: f64, theta_deg: f64, size_in: f64) -> [Vec2; 4] {
    let (s, c) = theta_deg.to_radians().sin_cos();
    let h = size_in * 0.5;
    let (fx, fy) = (s * h, c * h); // forward half-vector (field)
    let (rx, ry) = (c * h, -s * h); // right half-vector (field)
    [
        v.pt(x + fx - rx, y + fy - ry),
        v.pt(x + fx + rx, y + fy + ry),
        v.pt(x - fx + rx, y - fy + ry),
        v.pt(x - fx - rx, y - fy - ry),
    ]
}

fn draw_robot(v: &View, x: f64, y: f64, theta_deg: f64, size_in: f64) {
    let c = corners(v, x, y, theta_deg, size_in);
    draw_triangle(c[0], c[1], c[2], TAN);
    draw_triangle(c[0], c[2], c[3], TAN);
    let center = v.pt(x, y);
    let th = theta_deg.to_radians();
    let front = v.pt(x + th.sin() * size_in * 0.5, y + th.cos() * size_in * 0.5);
    let tip = v.pt(x + th.sin() * (size_in * 0.5 + 4.0), y + th.cos() * (size_in * 0.5 + 4.0));
    draw_line(center.x, center.y, front.x, front.y, 2.0, Color::new(0.35, 0.25, 0.12, 1.0));
    draw_line(front.x, front.y, tip.x, tip.y, 3.0, ORANGE);
    draw_circle(center.x, center.y, 4.5, ORANGE);
}

fn draw_ghost(v: &View, x: f64, y: f64, theta_deg: f64, size_in: f64) {
    let c = corners(v, x, y, theta_deg, size_in);
    for i in 0..4 {
        let (a, b) = (c[i], c[(i + 1) % 4]);
        draw_line(a.x, a.y, b.x, b.y, 1.5, GHOST);
    }
    let th = theta_deg.to_radians();
    let center = v.pt(x, y);
    let front = v.pt(x + th.sin() * size_in * 0.5, y + th.cos() * size_in * 0.5);
    draw_line(center.x, center.y, front.x, front.y, 1.5, GHOST);
    draw_circle_lines(center.x, center.y, 3.5, 1.0, GHOST);
}

fn draw_trail(v: &View, trail: &[(f64, f64)], color: Color) {
    for w in trail.windows(2) {
        let (a, b) = (v.pt(w[0].0, w[0].1), v.pt(w[1].0, w[1].1));
        draw_line(a.x, a.y, b.x, b.y, 1.0, color);
    }
}

fn text(font: Option<&Font>, s: &str, x: f32, y: f32, size: u16, color: Color) {
    draw_text_ex(s, x, y, TextParams { font, font_size: size, color, ..Default::default() });
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Action {
    RunAuto,
    Pick,
    PlayPause,
    Speed1,
    Speed4,
    Load,
}

struct Button {
    action: Action,
    label: String,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    active: bool,
}

impl Button {
    fn clicked(&self) -> bool {
        let (mx, my) = mouse_position();
        is_mouse_button_pressed(MouseButton::Left)
            && (self.x..=self.x + self.w).contains(&mx)
            && (self.y..=self.y + self.h).contains(&my)
    }

    fn draw(&self, font: Option<&Font>) {
        let fill = if self.active { Color::new(0.35, 0.2, 0.0, 1.0) } else { Color::new(0.1, 0.1, 0.1, 1.0) };
        draw_rectangle(self.x, self.y, self.w, self.h, fill);
        draw_rectangle_lines(self.x, self.y, self.w, self.h, 1.0, ORANGE);
        let dims = measure_text(&self.label, font, 14, 1.0);
        text(font, &self.label, self.x + (self.w - dims.width) * 0.5, self.y + self.h * 0.5 + 5.0, 14, WHITE);
    }
}

/// Bottom-right, two right-aligned rows: [picker] [Run Auto] above
/// [Pause/Play] [1x] [4x] [Load CSV].
fn buttons(app: &App) -> Vec<Button> {
    let top = [
        (Action::Pick, format!("{} [Tab]", app.routine().name()), 150.0, false),
        (Action::RunAuto, "Run Auto [Enter]".to_string(), 140.0, true),
    ];
    let bottom = [
        (Action::PlayPause, (if app.playing { "Pause [Spc]" } else { "Play [Spc]" }).to_string(), 104.0, false),
        (Action::Speed1, "1x [1]".to_string(), 64.0, app.speed == 1.0),
        (Action::Speed4, "4x [4]".to_string(), 64.0, app.speed == 4.0),
        (Action::Load, "Load CSV [L]".to_string(), 112.0, matches!(app.source, Source::Replay { .. })),
    ];
    let (h, gap) = (28.0, 6.0);
    let mut out = Vec::new();
    for (row, specs) in [(1.0, &top[..]), (0.0, &bottom[..])] {
        let total: f32 = specs.iter().map(|s| s.2 + gap).sum();
        let mut x = screen_width() - total - 4.0;
        let y = screen_height() - h - 10.0 - row * (h + gap);
        for (action, label, w, active) in specs.iter().cloned() {
            out.push(Button { action, label, x, y, w, h, active });
            x += w + gap;
        }
    }
    out
}

fn pick_csv() -> Option<PathBuf> {
    rfd::FileDialog::new().add_filter("trace CSV", &["csv"]).set_title("Load a sim trace").pick_file()
}

fn fmt(v: f64, p: usize) -> String {
    if v.is_nan() { "-".into() } else { format!("{v:.p$}") }
}

/// Open the window. `autostart` = press Run Auto immediately (`cargo run -p sim`); otherwise
/// the routine waits at its start pose (`--bin viz`).
pub fn run(args: Args, autostart: bool) -> ExitCode {
    let routine = match args.routine() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::from(2);
        }
    };
    let params = match args.load_params() {
        Ok(p) => p,
        Err(e) => {
            eprintln!("error: {e}");
            return ExitCode::FAILURE;
        }
    };
    let conf = Conf {
        window_title: "2496Z sim".to_owned(),
        window_width: 1000,
        window_height: 900,
        high_dpi: true,
        ..Default::default()
    };
    macroquad::Window::from_config(conf, window(args, params, routine, autostart));
    ExitCode::SUCCESS
}

async fn window(args: Args, params: Params, routine: Routine, autostart: bool) {
    let routines: Vec<Routine> = sim::runnable().collect();
    let placeholders = params.placeholders().len();
    // macroquad's text path only renders ASCII reliably, so the HUD's degree sign is drawn as a
    // small ring and the debug lines say "deg".
    let font = std::fs::read("/System/Library/Fonts/Monaco.ttf").ok().and_then(|b| load_ttf_font_from_bytes(&b).ok());

    let mut app = App {
        selected: routines.iter().position(|r| *r == routine).unwrap_or(0),
        routines,
        params,
        opts: args.options(),
        source: Source::Replay { name: String::new(), rows: vec![Row::default()], t: 0.0 },
        playing: true,
        speed: if args.speed >= 4.0 { 4.0 } else { 1.0 },
        debug: args.debug,
        zoom: 1.0,
        trace_path: args.trace.clone(),
        trail_true: Vec::new(),
        trail_odom: Vec::new(),
        message: None,
        font,
    };
    match &args.replay {
        Some(path) => app.load_csv(path),
        None if autostart => app.run_auto(),
        None => {
            app.fresh(false);
            app.say(format!("{} at its start pose; press Run Auto", app.routine().name()));
        }
    }
    // Verification: jump ahead in fixed 10 ms steps before the first frame.
    for _ in 0..(args.start_at * 100.0).round() as usize {
        let speed = std::mem::replace(&mut app.speed, 1.0);
        app.update(0.01);
        app.speed = speed;
    }

    let mut frame = 0u32;
    loop {
        // ---- input
        let mut actions = Vec::new();
        for (key, action) in [
            (KeyCode::Enter, Action::RunAuto),
            (KeyCode::KpEnter, Action::RunAuto),
            (KeyCode::Tab, Action::Pick),
            (KeyCode::Space, Action::PlayPause),
            (KeyCode::Key1, Action::Speed1),
            (KeyCode::Key4, Action::Speed4),
            (KeyCode::L, Action::Load),
        ] {
            if is_key_pressed(key) {
                actions.push(action);
            }
        }
        actions.extend(buttons(&app).iter().filter(|b| b.clicked()).map(|b| b.action));
        for action in actions {
            match action {
                Action::RunAuto => app.run_auto(),
                Action::Pick => app.next_routine(),
                Action::PlayPause => app.playing = !app.playing,
                Action::Speed1 => app.speed = 1.0,
                Action::Speed4 => app.speed = 4.0,
                Action::Load => {
                    if let Some(path) = pick_csv() {
                        app.load_csv(&path);
                    }
                }
            }
        }
        if is_key_pressed(KeyCode::E) {
            app.debug = !app.debug;
        }
        if is_key_pressed(KeyCode::R) {
            app.reset();
        }
        if let Source::Replay { rows, t, .. } = &mut app.source {
            let end = rows.last().map_or(0.0, |r| r.t);
            if is_key_pressed(KeyCode::Right) {
                *t = (*t + 1.0).min(end);
            }
            if is_key_pressed(KeyCode::Left) {
                *t = (*t - 1.0).max(0.0);
            }
        }
        let (_, wheel) = mouse_wheel();
        if wheel != 0.0 {
            app.zoom = (app.zoom * if wheel > 0.0 { 1.1 } else { 1.0 / 1.1 }).clamp(0.3, 6.0);
        }

        // ---- step (frozen while taking a verification screenshot)
        app.update(if args.screenshot.is_none() { get_frame_time() as f64 } else { 0.0 });

        // ---- draw
        clear_background(BG);
        let (w, h) = (screen_width(), screen_height());
        let view = View::fit(w, h, app.zoom);
        draw_field(&view);
        let size = app.params.visual.robot_size_in.value;
        let r = app.row();
        if app.debug {
            draw_trail(&view, &app.trail_odom, GHOST);
            draw_trail(&view, &app.trail_true, Color::new(0.82, 0.71, 0.55, 0.8));
            if !r.ref_x.is_nan() {
                let p = view.pt(r.ref_x, r.ref_y);
                draw_circle(p.x, p.y, 3.5, REF);
            }
        }
        draw_robot(&view, r.true_x, r.true_y, r.true_theta, size);
        draw_ghost(&view, r.odom_x, r.odom_y, r.odom_theta, size);

        let font = app.font.as_ref();
        let lh = HUD_SIZE as f32 + 6.0;
        let mut y = 26.0;
        let hud = [
            format!("C++ Odom (in): X={:.2} (East), Y={:.2} (North)", r.odom_x, r.odom_y),
            format!("Actual (in): X={:.2}, Y={:.2}", r.true_x, r.true_y),
            format!("Angle: {:.2}", r.odom_theta),
        ];
        for line in &hud {
            text(font, line, 14.0, y, HUD_SIZE, WHITE);
            y += lh;
        }
        let angle_w = measure_text(&hud[2], font, HUD_SIZE, 1.0).width;
        draw_circle_lines(14.0 + angle_w + 5.0, y - lh - HUD_SIZE as f32 * 0.55, 2.6, 1.5, WHITE);
        if app.debug {
            y += 6.0;
            let dbg = [
                format!("{}   t={:.2} s   {}x   {}", app.status(), r.t, app.speed, if app.playing { "playing" } else { "paused" }),
                format!(
                    "odom - true: dx={:+.3} dy={:+.3} in  |d|={:.3} in  dth={:+.2} deg",
                    r.odom_x - r.true_x,
                    r.odom_y - r.true_y,
                    r.odom_err_in,
                    r.odom_err_deg
                ),
                format!("true heading {:.2} deg", r.true_theta),
                format!("true v={:+.3} m/s  w={:+.3} rad/s", r.true_v, r.true_omega),
                format!("cmd  v={} m/s  w={} rad/s", fmt(r.cmd_v, 3), fmt(r.cmd_omega, 3)),
                format!("wheel targets L={} R={} m/s", fmt(r.target_left, 3), fmt(r.target_right, 3)),
                format!(
                    "volts cmd L={:+.2} R={:+.2}  applied L={:+.2} R={:+.2}",
                    r.volts_left, r.volts_right, r.applied_left, r.applied_right
                ),
                format!("tracking err {} in, {} deg   phase: {}", fmt(r.track_err_in, 3), fmt(r.track_err_deg, 2), r.phase),
                format!(
                    "noise {}  seed {}  {placeholders} params PLACEHOLDER (sensor noise/timing)",
                    if app.opts.noise { "on" } else { "off" },
                    app.opts.seed
                ),
            ];
            for line in &dbg {
                text(font, line, 14.0, y, 15, DIM);
                y += 20.0;
            }
        }
        for b in buttons(&app) {
            b.draw(font);
        }
        let status_line = match &app.message {
            Some((msg, until)) if get_time() < *until => msg.clone(),
            _ => app.status(),
        };
        text(font, &status_line, 14.0, h - 44.0, 15, ORANGE);
        text(font, FOOTER, 14.0, h - 16.0, HUD_SIZE, WHITE);

        frame += 1;
        if let Some(path) = &args.screenshot {
            if frame >= args.frames {
                get_screen_data().export_png(path);
                println!("screenshot: {path}");
                break;
            }
        }
        next_frame().await;
    }
}

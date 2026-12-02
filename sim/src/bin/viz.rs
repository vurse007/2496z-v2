//! 2D top-down visualizer.
//!
//! ```text
//! cargo run -p sim --bin viz                         # drive with WASD
//! cargo run -p sim --bin viz -- --auton test_move    # watch an auton
//! cargo run -p sim --bin viz -- --replay out.csv     # replay a headless trace
//! ```
//!
//! It draws whatever `sim::Sim` (the same object the headless CLI runs) says; it has no physics
//! of its own. Replay draws the rows of a trace CSV and runs nothing.
//!
//! Keys: WASD drive (switches to manual), R reset to the origin, E debug overlay, Space
//! play/pause, 1 / 4 speed, L load a trace CSV, Left/Right seek a replay by 1 s,
//! mouse wheel zoom.

use macroquad::prelude::*;

use sim::trace::{self, Row};
use sim::{Mode, Options, Params, Sim};
use v2_core::localization::Pose;

const BG: Color = BLACK;
const GRID_FINE: Color = Color::new(0.07, 0.07, 0.07, 1.0);
const GRID_TILE: Color = Color::new(0.14, 0.14, 0.14, 1.0);
const ORANGE: Color = Color::new(1.0, 0.55, 0.0, 1.0);
const TAN: Color = Color::new(0.82, 0.71, 0.55, 1.0);
const GHOST: Color = Color::new(0.82, 0.71, 0.55, 0.45);
const REF: Color = Color::new(0.3, 0.8, 1.0, 0.9);
const DIM: Color = Color::new(0.65, 0.65, 0.65, 1.0);

const HUD_SIZE: u16 = 18;
const FOOTER: &str = "WASD: Move | R: Reset | E: Debug";

fn window_conf() -> Conf {
    Conf {
        window_title: "2496Z sim".to_owned(),
        window_width: 1000,
        window_height: 900,
        high_dpi: true,
        ..Default::default()
    }
}

struct Args {
    auton: Option<String>,
    replay: Option<String>,
    params: Option<String>,
    seed: u64,
    noise: bool,
    speed: f64,
    debug: bool,
    /// Verification: advance to this sim time before the first frame.
    start_at: f64,
    /// Verification: save a PNG of frame `frames` and exit.
    screenshot: Option<String>,
    frames: u32,
}

fn parse_args() -> Result<Args, String> {
    let mut a = Args {
        auton: None,
        replay: None,
        params: None,
        seed: 42,
        noise: false,
        speed: 1.0,
        debug: false,
        start_at: 0.0,
        screenshot: None,
        frames: 3,
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut val = || it.next().ok_or_else(|| format!("{arg} needs a value"));
        match arg.as_str() {
            "--auton" => a.auton = Some(val()?),
            "--replay" => a.replay = Some(val()?),
            "--params" => a.params = Some(val()?),
            "--seed" => a.seed = val()?.parse().map_err(|_| "--seed needs a whole number")?,
            "--noise" => a.noise = true,
            "--debug" => a.debug = true,
            "--speed" => a.speed = val()?.parse().map_err(|_| "--speed needs a number")?,
            "--start-at" => a.start_at = val()?.parse().map_err(|_| "--start-at needs seconds")?,
            "--screenshot" => a.screenshot = Some(val()?),
            "--frames" => a.frames = val()?.parse().map_err(|_| "--frames needs a whole number")?,
            "-h" | "--help" => {
                return Err("usage: viz [--auton NAME | --replay FILE.csv] [--params FILE] [--seed N] [--noise] [--speed 1|4] [--debug]".into());
            }
            other => return Err(format!("unknown argument `{other}`")),
        }
    }
    Ok(a)
}

/// What's on screen: a live sim (manual or auton) or a recorded trace.
enum Source {
    Live { sim: Box<Sim>, row: Row },
    Replay { name: String, rows: Vec<Row>, t: f64 },
}

struct App {
    params: Params,
    seed: u64,
    noise: bool,
    /// The auton to restart on R (live auton mode).
    auton: Option<String>,
    source: Source,
    playing: bool,
    speed: f64,
    debug: bool,
    zoom: f32,
    trail_true: Vec<(f64, f64)>,
    trail_odom: Vec<(f64, f64)>,
    message: Option<(String, f64)>,
    font: Option<Font>,
}

impl App {
    fn live(&mut self, mode: Mode, start: Pose) -> Result<(), String> {
        let opts = Options { seed: self.seed, noise: self.noise, echo_log: true, start };
        let mut sim = Sim::new(self.params.clone(), mode, &opts)?;
        sim.run_until(0);
        let row = sim.snapshot();
        self.source = Source::Live { sim: Box::new(sim), row };
        self.clear_trails();
        Ok(())
    }

    fn clear_trails(&mut self) {
        self.trail_true.clear();
        self.trail_odom.clear();
    }

    fn row(&self) -> Row {
        match &self.source {
            Source::Live { row, .. } => row.clone(),
            Source::Replay { rows, t, .. } => replay_row(rows, *t).clone(),
        }
    }

    fn reset(&mut self) {
        let result = match (&self.source, &self.auton) {
            (Source::Replay { .. }, _) => {
                if let Source::Replay { t, .. } = &mut self.source {
                    *t = 0.0;
                }
                self.clear_trails();
                Ok(())
            }
            (Source::Live { sim, .. }, Some(name)) if matches!(sim.mode, Mode::Auton(_)) => {
                let name = name.clone();
                self.live(Mode::Auton(name), Pose::ORIGIN)
            }
            _ => self.live(Mode::Manual, Pose::ORIGIN),
        };
        if let Err(e) = result {
            self.say(e);
        }
        self.playing = true;
    }

    fn say(&mut self, text: impl Into<String>) {
        self.message = Some((text.into(), get_time() + 4.0));
    }

    fn load_csv(&mut self, path: &std::path::Path) {
        match std::fs::read_to_string(path).map_err(|e| e.to_string()).and_then(|s| trace::read_csv(&s)) {
            Ok(rows) => {
                let name = path.file_name().map_or("trace".into(), |n| n.to_string_lossy().into_owned());
                self.say(format!("loaded {name}: {} rows, {:.2} s", rows.len(), rows.last().map_or(0.0, |r| r.t)));
                self.source = Source::Replay { name, rows, t: 0.0 };
                self.clear_trails();
                self.playing = true;
            }
            Err(e) => self.say(format!("could not load {}: {e}", path.display())),
        }
    }

    /// Advance by one frame of wall time (scaled by the speed).
    fn update(&mut self, dt: f64) {
        let dt = dt.min(0.1) * self.speed; // a stalled frame doesn't jump the sim
        match &mut self.source {
            Source::Live { sim, row } => {
                if self.playing {
                    let target = sim.now_us() + (dt * 1e6).round() as u64;
                    sim.run_until(target);
                }
                *row = sim.snapshot();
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
        let r = self.row();
        push_trail(&mut self.trail_true, (r.true_x, r.true_y));
        push_trail(&mut self.trail_odom, (r.odom_x, r.odom_y));
    }

    fn manual_input(&mut self) {
        let key = |k| is_key_down(k);
        let forward = match (key(KeyCode::W), key(KeyCode::S)) {
            (true, false) => 127,
            (false, true) => -127,
            _ => 0,
        };
        let turn = match (key(KeyCode::D), key(KeyCode::A)) {
            (true, false) => 127,
            (false, true) => -127,
            _ => 0,
        };
        let wants_drive = forward != 0 || turn != 0;
        let manual = matches!(&self.source, Source::Live { sim, .. } if matches!(sim.mode, Mode::Manual));
        if wants_drive && !manual {
            // Take over from the auton / replay where the robot is now.
            let r = self.row();
            let here = Pose { x: r.true_x, y: r.true_y, theta: r.true_theta.to_radians() };
            self.auton = None;
            if let Err(e) = self.live(Mode::Manual, here) {
                self.say(e);
            }
            self.playing = true;
            self.say("manual control (odometry reset to the robot's position)");
        }
        if let Source::Live { sim, .. } = &self.source {
            sim.input.set((forward, turn));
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

fn draw_field(v: &View) {
    let (w, h) = (screen_width(), screen_height());
    let span_x = (w / v.ppi) as i32 + 12;
    let span_y = (h / v.ppi) as i32 + 12;
    for step in [6, 24] {
        let color = if step == 6 { GRID_FINE } else { GRID_TILE };
        let mut k = -(span_x / step) - 1;
        while k <= span_x / step + 1 {
            let x = v.cx + (k * step) as f32 * v.ppi;
            draw_line(x, 0.0, x, h, 1.0, color);
            k += 1;
        }
        let mut k = -(span_y / step) - 1;
        while k <= span_y / step + 1 {
            let y = v.cy - (k * step) as f32 * v.ppi;
            draw_line(0.0, y, w, y, 1.0, color);
            k += 1;
        }
    }
    draw_line(0.0, v.cy, w, v.cy, 2.0, ORANGE);
    draw_line(v.cx, 0.0, v.cx, h, 2.0, ORANGE);
}

/// Corners of the robot square, heading clockwise from +Y.
fn corners(v: &View, x: f64, y: f64, theta_deg: f64, size_in: f64) -> [Vec2; 4] {
    let th = theta_deg.to_radians();
    let (s, c) = th.sin_cos();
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
    // Heading tick: from the front edge outward.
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

fn text(app: &App, s: &str, x: f32, y: f32, size: u16, color: Color) {
    draw_text_ex(s, x, y, TextParams { font: app.font.as_ref(), font_size: size, color, ..Default::default() });
}

struct Button {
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
            && mx >= self.x
            && mx <= self.x + self.w
            && my >= self.y
            && my <= self.y + self.h
    }

    fn draw(&self, app: &App) {
        let fill = if self.active { Color::new(0.35, 0.2, 0.0, 1.0) } else { Color::new(0.1, 0.1, 0.1, 1.0) };
        draw_rectangle(self.x, self.y, self.w, self.h, fill);
        draw_rectangle_lines(self.x, self.y, self.w, self.h, 1.0, ORANGE);
        let dims = measure_text(&self.label, app.font.as_ref(), 15, 1.0);
        text(app, &self.label, self.x + (self.w - dims.width) * 0.5, self.y + self.h * 0.5 + 5.0, 15, WHITE);
    }
}

fn buttons(app: &App) -> [Button; 4] {
    let (w, h, gap) = (116.0, 28.0, 8.0);
    let x0 = screen_width() - 4.0 * (w + gap) - 8.0;
    let mk = |i: usize, label: &str, active: bool| Button {
        label: label.to_string(),
        x: x0 + i as f32 * (w + gap),
        y: screen_height() - h - 10.0,
        w,
        h,
        active,
    };
    [
        mk(0, if app.playing { "Pause [Spc]" } else { "Play [Spc]" }, false),
        mk(1, "1x [1]", app.speed == 1.0),
        mk(2, "4x [4]", app.speed == 4.0),
        mk(3, "Load CSV [L]", false),
    ]
}

fn pick_csv() -> Option<std::path::PathBuf> {
    rfd::FileDialog::new().add_filter("trace CSV", &["csv"]).set_title("Load a sim trace").pick_file()
}

fn fmt(v: f64, p: usize) -> String {
    if v.is_nan() { "-".into() } else { format!("{v:.p$}") }
}

#[macroquad::main(window_conf)]
async fn main() {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    let params = match args.params.as_deref().map_or_else(Params::load_default, |p| Params::load(p.as_ref())) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
    };
    let placeholders = params.placeholders().len();

    // Monospace HUD font: macOS's Monaco if it's there, else macroquad's built-in font.
    // macroquad's text path only renders ASCII reliably, so the HUD's degree sign is drawn as a
    // small ring and the debug lines say "deg".
    let font = std::fs::read("/System/Library/Fonts/Monaco.ttf").ok().and_then(|b| load_ttf_font_from_bytes(&b).ok());
    let deg = " deg";

    let mut app = App {
        params,
        seed: args.seed,
        noise: args.noise,
        auton: args.auton.clone(),
        source: Source::Replay { name: String::new(), rows: vec![Row::default()], t: 0.0 },
        playing: true,
        speed: if args.speed >= 4.0 { 4.0 } else { 1.0 },
        debug: args.debug,
        zoom: 1.0,
        trail_true: Vec::new(),
        trail_odom: Vec::new(),
        message: None,
        font,
    };
    let start = match (&args.replay, &args.auton) {
        (Some(path), _) => {
            app.load_csv(path.as_ref());
            Ok(())
        }
        (None, Some(name)) => app.live(Mode::Auton(name.clone()), Pose::ORIGIN),
        (None, None) => app.live(Mode::Manual, Pose::ORIGIN),
    };
    if let Err(e) = start {
        eprintln!("error: {e}");
        std::process::exit(2);
    }
    if args.start_at > 0.0 {
        let steps = (args.start_at * 100.0).round() as usize;
        for _ in 0..steps {
            let saved = app.speed;
            app.speed = 1.0;
            app.update(0.01);
            app.speed = saved;
        }
    }

    let mut frame = 0u32;
    loop {
        // ---- input
        if is_key_pressed(KeyCode::E) {
            app.debug = !app.debug;
        }
        if is_key_pressed(KeyCode::R) {
            app.reset();
        }
        if is_key_pressed(KeyCode::Space) {
            app.playing = !app.playing;
        }
        if is_key_pressed(KeyCode::Key1) {
            app.speed = 1.0;
        }
        if is_key_pressed(KeyCode::Key4) {
            app.speed = 4.0;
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
        let mut load = is_key_pressed(KeyCode::L);
        for (i, b) in buttons(&app).iter().enumerate() {
            if b.clicked() {
                match i {
                    0 => app.playing = !app.playing,
                    1 => app.speed = 1.0,
                    2 => app.speed = 4.0,
                    _ => load = true,
                }
            }
        }
        if load {
            if let Some(path) = pick_csv() {
                app.load_csv(&path);
            }
        }
        app.manual_input();

        // ---- step
        if args.screenshot.is_none() {
            app.update(get_frame_time() as f64);
        } else {
            app.update(0.0);
        }

        // ---- draw
        clear_background(BG);
        let (w, h) = (screen_width(), screen_height());
        let view = View { cx: w * 0.5, cy: h * 0.55, ppi: (h / 130.0) * app.zoom };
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

        // HUD
        let lh = HUD_SIZE as f32 + 6.0;
        let mut y = 26.0;
        let hud = [
            format!("C++ Odom (in): X={:.2} (East), Y={:.2} (North)", r.odom_x, r.odom_y),
            format!("Actual (in): X={:.2}, Y={:.2}", r.true_x, r.true_y),
            format!("Angle: {:.2}", r.odom_theta),
        ];
        for line in &hud {
            text(&app, line, 14.0, y, HUD_SIZE, WHITE);
            y += lh;
        }
        // Degree sign after the angle.
        let angle_w = measure_text(&hud[2], app.font.as_ref(), HUD_SIZE, 1.0).width;
        draw_circle_lines(14.0 + angle_w + 5.0, y - lh - HUD_SIZE as f32 * 0.55, 2.6, 1.5, WHITE);
        if app.debug {
            y += 6.0;
            let mode = match &app.source {
                Source::Live { sim, .. } => match &sim.mode {
                    Mode::Manual => "live: manual".to_string(),
                    Mode::Auton(n) => format!("live: auton {n}{}", if sim.auton_done() { " (done)" } else { "" }),
                },
                Source::Replay { name, .. } => format!("replay: {name}"),
            };
            let dbg = [
                format!("{mode}   t={:.2} s   {}x   {}", r.t, app.speed, if app.playing { "playing" } else { "paused" }),
                format!(
                    "odom - true: dx={:+.3} dy={:+.3} in  |d|={:.3} in  dth={:+.2}{deg}",
                    r.odom_x - r.true_x,
                    r.odom_y - r.true_y,
                    r.odom_err_in,
                    r.odom_err_deg
                ),
                format!("true heading {:.2}{deg}", r.true_theta),
                format!("true v={:+.3} m/s  w={:+.3} rad/s", r.true_v, r.true_omega),
                format!("cmd  v={} m/s  w={} rad/s", fmt(r.cmd_v, 3), fmt(r.cmd_omega, 3)),
                format!("wheel targets L={} R={} m/s", fmt(r.target_left, 3), fmt(r.target_right, 3)),
                format!(
                    "volts cmd L={:+.2} R={:+.2}  applied L={:+.2} R={:+.2}",
                    r.volts_left, r.volts_right, r.applied_left, r.applied_right
                ),
                format!("tracking err {} in, {}{deg}   phase: {}", fmt(r.track_err_in, 3), fmt(r.track_err_deg, 2), r.phase),
                format!("noise {}  seed {}  {placeholders} physics params PLACEHOLDER", if app.noise { "on" } else { "off" }, app.seed),
            ];
            for line in &dbg {
                text(&app, line, 14.0, y, 15, DIM);
                y += 20.0;
            }
        }
        for b in buttons(&app) {
            b.draw(&app);
        }
        if let Some((msg, until)) = &app.message {
            if get_time() < *until {
                text(&app, msg, 14.0, h - 44.0, 15, ORANGE);
            }
        }
        text(&app, FOOTER, 14.0, h - 16.0, HUD_SIZE, WHITE);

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

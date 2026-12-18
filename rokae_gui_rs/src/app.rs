//! The window: Control, Fast DDS and Settings tabs. Logic lives in settings/net/process/tasks.
use crate::net::{self, best_local_address, local_ipv4_addresses, valid_ipv4};
use crate::settings::{self, expanduser, save_settings, settings_file, Settings, ROBOT_TYPES};
use crate::state;
use crate::tasks::{check_start, preflight_network, spec, Kind, RobotStatus, State, Task, TaskEvent, TASK_KEYS};
use crate::util;
use eframe::egui::{self, Color32, RichText};
use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::fs::File;
use std::io::Write;
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{atomic::Ordering, Arc};
use std::time::{Duration, Instant};

pub const ICON_PNG: &[u8] = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/../rokae_gui/assets/utm_icon.png"));
const HEADER_PNG: &[u8] = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/../rokae_gui/assets/cairo_logo.png"));

const MAROON: Color32 = Color32::from_rgb(0x5d, 0x00, 0x20);
const RED: Color32 = Color32::from_rgb(0xb7, 0x1c, 0x1c);
const GREEN: Color32 = Color32::from_rgb(0x1b, 0x5e, 0x20);
const AMBER: Color32 = Color32::from_rgb(0x8a, 0x5a, 0x00);
const MAX_LOG_LINES: usize = 6000;
const MAX_LOG_FILES: usize = 10;
const ISAAC_TOPICS: [&str; 2] = ["/isaac_joint_states", "/clock"];
const LOG_KEYS: [&str; 5] = ["mirror", "relay", "moveit", "manual", "gui"];

fn log_title(key: &str) -> &'static str {
    match key {
        "mirror" => "Mirror",
        "relay" => "Relay",
        "moveit" => "MoveIt",
        "manual" => "Set manual",
        _ => "Panel",
    }
}

fn led(state: State) -> Color32 {
    match state {
        State::Stopped => Color32::from_rgb(0x9e, 0x9e, 0x9e),
        State::Starting | State::Stopping => Color32::from_rgb(0xf5, 0xa6, 0x23),
        State::Running => Color32::from_rgb(0x2e, 0x9d, 0x3a),
        State::Failed => Color32::from_rgb(0xd3, 0x2f, 0x2f),
    }
}

pub enum Event {
    Task(TaskEvent),
    Call(Box<dyn FnOnce(&mut App) + Send>),
}

#[derive(Clone)]
enum Action {
    Confirm(&'static str), // after "start anyway?": go on to the safety question
    Launch(&'static str),
    StopLeftovers(BTreeMap<String, i32>),
    Quit,
}

struct Dialog {
    title: String,
    text: String,
    detail: Option<String>,
    yes: Option<Action>, // None: information only (Ok)
}

#[derive(PartialEq, Clone, Copy)]
enum Tab {
    Control,
    Dds,
    Settings,
}

pub struct App {
    ctx: egui::Context,
    tx: Sender<Event>,
    rx: Receiver<Event>,
    settings: Settings,
    shown: Settings, // what the widgets showed last frame, to notice edits
    save_at: Option<Instant>,
    tasks: Vec<Arc<Task>>,
    started_with: HashMap<String, String>,
    busy: BTreeSet<&'static str>, // tasks waiting for the network check
    logs: HashMap<&'static str, VecDeque<String>>,
    log_files: HashMap<String, File>,
    tab: Tab,
    log_tab: &'static str,
    robot: Option<(RobotStatus, String)>,
    dialogs: VecDeque<(Dialog, bool)>,
    closing: bool,
    signalled: bool,
    last_tick: Instant,
    leftover_at: Option<Instant>,
    addresses: Vec<(String, String)>,
    addresses_at: Instant,
    results: Vec<(String, String)>,
    check_busy: bool,
    apply_busy: bool,
    save_path: String,
    icon: Option<egui::TextureHandle>,
    header: Option<(egui::TextureHandle, egui::Vec2)>,
}

fn texture(ctx: &egui::Context, name: &str, bytes: &[u8]) -> Option<(egui::TextureHandle, egui::Vec2)> {
    let img = image::load_from_memory(bytes).ok()?.to_rgba8();
    let size = [img.width() as usize, img.height() as usize];
    let color = egui::ColorImage::from_rgba_unmultiplied(size, img.as_raw());
    Some((ctx.load_texture(name, color, egui::TextureOptions::LINEAR), egui::vec2(size[0] as f32, size[1] as f32)))
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>) -> App {
        let ctx = cc.egui_ctx.clone();
        let mut visuals = egui::Visuals::light();
        visuals.selection.bg_fill = MAROON;
        visuals.selection.stroke = egui::Stroke::new(1.0_f32, Color32::WHITE); // text on the selected tab
        ctx.set_visuals(visuals);
        let (tx, rx) = channel();
        let settings = settings::load_settings(&settings_file());
        let tasks = TASK_KEYS
            .iter()
            .map(|k| {
                let (tx, ctx) = (tx.clone(), ctx.clone());
                Task::new(spec(k), Arc::new(move |e| {
                    let _ = tx.send(Event::Task(e));
                    ctx.request_repaint();
                }))
            })
            .collect();
        let header = texture(&ctx, "cairo", HEADER_PNG).map(|(t, s)| (t, s));
        let mut app = App {
            ctx: ctx.clone(),
            tx,
            rx,
            shown: settings.clone(),
            settings,
            save_at: None,
            tasks,
            started_with: HashMap::new(),
            busy: BTreeSet::new(),
            logs: LOG_KEYS.iter().map(|k| (*k, VecDeque::new())).collect(),
            log_files: HashMap::new(),
            tab: Tab::Control,
            log_tab: "gui",
            robot: None,
            dialogs: VecDeque::new(),
            closing: false,
            signalled: false,
            last_tick: Instant::now(),
            leftover_at: Some(Instant::now() + Duration::from_millis(300)),
            addresses: local_ipv4_addresses(),
            addresses_at: Instant::now(),
            results: vec![],
            check_busy: false,
            apply_busy: false,
            save_path: settings::home().join("fastdds_server.xml").to_string_lossy().into_owned(),
            icon: None,
            header,
        };
        app.note("Panel started.");
        app
    }

    // ------------------------------------------------------------------ helpers
    fn task(&self, key: &str) -> &Arc<Task> {
        &self.tasks[TASK_KEYS.iter().position(|k| *k == key).unwrap()]
    }

    fn active_keys(&self) -> BTreeSet<String> {
        TASK_KEYS.iter().filter(|k| self.task(k).active()).map(|k| k.to_string()).collect()
    }

    fn tell(&mut self, title: &str, text: &str) {
        self.dialogs.push_back((Dialog { title: title.into(), text: text.into(), detail: None, yes: None }, false));
    }

    fn ask(&mut self, title: &str, text: &str, detail: Option<&str>, yes: Action) {
        self.dialogs.push_back((Dialog { title: title.into(), text: text.into(), detail: detail.map(String::from), yes: Some(yes) }, true));
    }

    fn run_async<T: Send + 'static>(&self, work: impl FnOnce() -> T + Send + 'static, done: impl FnOnce(&mut App, T) + Send + 'static) {
        let (tx, ctx) = (self.tx.clone(), self.ctx.clone());
        std::thread::spawn(move || {
            let result = work();
            let _ = tx.send(Event::Call(Box::new(move |app| done(app, result))));
            ctx.request_repaint();
        });
    }

    fn log(&mut self, key: &str, text: &str) {
        if let Some(buf) = self.logs.get_mut(key) {
            if buf.len() >= MAX_LOG_LINES {
                buf.pop_front();
            }
            buf.push_back(text.to_string());
        }
        if let Some(f) = self.log_files.get_mut(key) {
            let _ = writeln!(f, "{}", text);
        }
    }

    fn note(&mut self, text: &str) {
        let line = format!("{}  {}", util::hms(), text);
        self.log("gui", &line);
    }

    fn signature(&self, key: &str) -> String {
        let s = &self.settings;
        format!("{:?}|{}|{}|{:?}|{}", (spec(key).build)(s), s.ros_domain_id, s.dds_mode, s.peers(), s.profile_path)
    }

    // ------------------------------------------------------------------ starting and stopping
    fn start_task(&mut self, key: &'static str) {
        if let Err(e) = net::ensure_profile(&self.settings) {
            self.tell("Fast DDS profile", &format!("Could not write the Fast DDS profile:\n{}", e));
            return;
        }
        let (errors, warnings) = check_start(key, &self.active_keys(), &self.settings);
        if !errors.is_empty() {
            self.tell("Cannot start", &errors.join("\n\n"));
            return;
        }
        if self.settings.skip_preflight {
            self.after_preflight(key, warnings, (vec![], vec![]));
        } else {
            self.busy.insert(key);
            self.note(&format!("Checking the network before starting {}...", key));
            let s = self.settings.clone();
            self.run_async(move || preflight_network(key, &s), move |app, res| app.after_preflight(key, warnings, res));
        }
    }

    fn after_preflight(&mut self, key: &'static str, warnings: Vec<String>, result: (Vec<String>, Vec<String>)) {
        self.busy.remove(key);
        let (errors, net_warnings) = result;
        if !errors.is_empty() {
            self.tell("Cannot start", &errors.join("\n\n"));
            return;
        }
        let problems: Vec<String> = warnings.into_iter().chain(net_warnings).collect();
        if !problems.is_empty() {
            self.ask("Start anyway?", &problems.join("\n\n"), Some("Start anyway?"), Action::Confirm(key));
            return;
        }
        self.confirm_step(key);
    }

    fn confirm_step(&mut self, key: &'static str) {
        if self.task(key).active() {
            return; // started meanwhile
        }
        if key == "moveit" && !self.settings.fake_hardware {
            self.ask(
                "Take control of the arm?",
                "MoveIt will POWER ON the arm and take over real-time control. On stop it selects manual mode, then powers the arm off.",
                Some("Be sure the workspace is clear, someone is watching, and the emergency stop is within reach. Stop any HMI that is controlling the arm first."),
                Action::Launch(key),
            );
        } else if key == "manual" {
            self.ask(
                "Power off the arm?",
                "This stops motion control, selects manual mode and then powers the drives off.",
                Some("A powered arm may sag when the brakes close. Be sure nothing is in its way."),
                Action::Launch(key),
            );
        } else {
            self.launch(key);
        }
    }

    fn launch(&mut self, key: &'static str) {
        if self.task(key).active() {
            return;
        }
        let argv = (spec(key).build)(&self.settings).join(" ");
        self.note(&format!("Starting {}: {}", key, argv));
        let sig = self.signature(key);
        self.started_with.insert(key.to_string(), sig);
        let t = self.task(key).clone();
        if let Err(e) = t.start(&self.settings) {
            self.note(&e);
        }
    }

    fn stop_task(&mut self, key: &'static str) {
        self.note(&format!("Stopping {}...", key));
        self.task(key).stop();
    }

    fn stop_all(&mut self) {
        for key in ["relay", "mirror", "manual", "moveit"] {
            if self.task(key).active() {
                self.task(key).stop();
            }
        }
    }

    // ------------------------------------------------------------------ events
    fn on_task_event(&mut self, e: TaskEvent) {
        match e.kind {
            Kind::Line(l) => self.log(e.key, &l),
            Kind::State(s) => self.on_state(e.key, s),
            Kind::Status(st) => {
                if e.key == "mirror" {
                    self.robot = Some((st, util::hms()));
                }
            }
        }
    }

    fn on_state(&mut self, key: &'static str, state: State) {
        if state == State::Starting && !self.log_files.contains_key(key) {
            self.open_log_file(key);
        }
        if matches!(state, State::Stopped | State::Failed) {
            let (_, _, last_result, tail) = self.task(key).notes();
            if !last_result.is_empty() {
                self.log(key, &format!("[panel] {}", last_result));
            }
            self.log_files.remove(key);
            if key == "mirror" {
                self.robot = None;
            }
            if key == "moveit" && last_result.contains("still be powered") {
                self.tell("MoveIt did not shut down cleanly", &format!("{}\n\nPress 'Run' on the manual-mode card to power the arm off.", last_result));
            }
            if key == "manual" && state == State::Stopped {
                self.note("Set manual mode finished: the arm should be powered off in manual mode.");
            }
            if key == "manual" && state == State::Failed {
                let hint = self.task(key).notes().0;
                let text = if tail.is_empty() { hint } else { tail.join("\n") };
                self.tell("Set manual mode failed", &text);
            }
            self.started_with.remove(key);
        }
    }

    fn open_log_file(&mut self, key: &'static str) {
        let dir = settings::config_dir().join("logs");
        if std::fs::create_dir_all(&dir).is_err() {
            return;
        }
        let prefix = format!("{}-", key);
        let mut old: Vec<_> = std::fs::read_dir(&dir)
            .map(|r| r.filter_map(|e| e.ok()).map(|e| e.path()).collect())
            .unwrap_or_default();
        old.retain(|p| p.file_name().and_then(|n| n.to_str()).map_or(false, |n| n.starts_with(&prefix) && n.ends_with(".log")));
        old.sort();
        if old.len() >= MAX_LOG_FILES {
            for f in &old[..old.len() - (MAX_LOG_FILES - 1)] {
                let _ = std::fs::remove_file(f);
            }
        }
        if let Ok(f) = File::create(dir.join(format!("{}-{}.log", key, util::stamp()))) {
            self.log_files.insert(key.to_string(), f);
        }
    }

    fn do_action(&mut self, action: Action) {
        match action {
            Action::Confirm(k) => self.confirm_step(k),
            Action::Launch(k) => self.launch(k),
            Action::Quit => self.begin_close(),
            Action::StopLeftovers(left) => {
                let names: Vec<String> = left.keys().cloned().collect();
                self.note(&format!("Stopping leftovers: {}", names.join(", ")));
                for (key, pgid) in left {
                    let grace = TASK_KEYS.iter().find(|k| **k == key).map(|k| spec(k).grace).unwrap_or((10.0, 5.0, 3.0));
                    self.run_async(
                        move || crate::process::stop_group(pgid, grace.0, grace.1, grace.2),
                        move |app, _| {
                            state::clear_state(&key);
                            app.note(&format!("Leftover {} stopped.", key));
                        },
                    );
                }
            }
        }
    }

    fn check_leftovers(&mut self) {
        let own: BTreeSet<i32> = self.tasks.iter().filter(|t| t.active()).filter_map(|t| t.pgid()).collect();
        let left: BTreeMap<String, i32> = state::find_leftovers().into_iter().filter(|(_, pg)| !own.contains(pg)).collect();
        if left.is_empty() {
            return;
        }
        let names: Vec<String> = left.keys().cloned().collect();
        self.ask("Leftover processes", &format!("An earlier session of this panel left these running: {}.", names.join(", ")), Some("Stop them now?"), Action::StopLeftovers(left));
    }

    fn begin_close(&mut self) {
        self.closing = true;
        self.stop_all();
        self.note("Stopping everything before quitting...");
    }

    fn tick(&mut self) {
        for t in self.tasks.clone() {
            t.poll_health();
        }
        if crate::SIGNALLED.load(Ordering::SeqCst) && !self.closing {
            self.signalled = true;
            self.ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if let Some(at) = self.leftover_at {
            if Instant::now() >= at {
                self.leftover_at = None;
                self.check_leftovers();
            }
        }
        if self.closing && self.active_keys().is_empty() {
            self.ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if self.addresses_at.elapsed() > Duration::from_secs(3) {
            self.addresses = local_ipv4_addresses();
            self.addresses_at = Instant::now();
        }
        if let Some(at) = self.save_at {
            if Instant::now() >= at {
                self.save_at = None;
                if let Err(e) = save_settings(&self.settings, &settings_file()) {
                    self.note(&format!("Could not save settings: {}", e));
                }
            }
        }
    }

    fn handle_close(&mut self, ctx: &egui::Context) {
        if !ctx.input(|i| i.viewport().close_requested()) {
            return;
        }
        let active = self.active_keys();
        if active.is_empty() {
            if self.save_at.take().is_some() {
                let _ = save_settings(&self.settings, &settings_file());
            }
            return; // let the window close
        }
        ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
        if self.closing {
            return;
        }
        if self.signalled {
            self.begin_close();
        } else if !self.dialogs.iter().any(|(d, _)| d.title == "Quit") {
            let names: Vec<String> = active.into_iter().collect();
            self.ask("Quit", &format!("These are still running: {}.\n\nStop them and quit?", names.join(", ")), Some("MoveIt powers the arm off while stopping."), Action::Quit);
        }
    }

    // ------------------------------------------------------------------ views
    fn card_view(&self, key: &str) -> (State, String, String) {
        let t = self.task(key);
        let (hint, warning, last_result, tail) = t.notes();
        let state = t.state();
        let mut note = if !hint.is_empty() { hint.clone() } else { warning };
        let mut restart = String::new();
        if state.active() {
            if let Some(sig) = self.started_with.get(key) {
                if *sig != self.signature(key) {
                    restart = "Settings changed since start: restart to apply.".into();
                }
            }
        }
        if state == State::Stopped && key == "manual" && !last_result.is_empty() && hint.is_empty() {
            let summary = tail.iter().rev().find(|l| l.contains("power=")).cloned().or_else(|| tail.last().cloned()).unwrap_or_default();
            note = format!("Last run: {}", if summary.is_empty() { last_result } else { summary });
        }
        (state, note, restart)
    }

    fn show_card(&mut self, ui: &mut egui::Ui, key: &'static str) {
        let sp = spec(key);
        let (state, note, restart) = self.card_view(key);
        let busy = self.busy.contains(key);
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.set_min_height(110.0);
            ui.label(RichText::new(sp.title).strong());
            ui.label(sp.description);
            ui.horizontal(|ui| {
                let (rect, _) = ui.allocate_exact_size(egui::vec2(16.0, 16.0), egui::Sense::hover());
                ui.painter().circle_filled(rect.center(), 8.0, led(state));
                ui.label(state.text());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Log").clicked() {
                        self.log_tab = key;
                    }
                    let stop_label = if sp.oneshot { "Cancel" } else { "Stop" };
                    if ui.add_enabled(matches!(state, State::Starting | State::Running), egui::Button::new(stop_label)).clicked() {
                        self.stop_task(key);
                    }
                    let start_label = if sp.oneshot { "Run" } else { "Start" };
                    if ui.add_enabled(!state.active() && !busy, egui::Button::new(start_label)).clicked() {
                        self.start_task(key);
                    }
                });
            });
            let text = [note, restart].iter().filter(|t| !t.is_empty()).cloned().collect::<Vec<_>>().join(" ");
            if !text.is_empty() {
                ui.label(RichText::new(text).color(if state == State::Failed { RED } else { AMBER }));
            }
        });
    }

    fn control_tab(&mut self, ui: &mut egui::Ui) {
        let moveit_active = self.task("moveit").active();
        if moveit_active && !self.settings.fake_hardware {
            egui::Frame::new().fill(RED).inner_margin(6.0).show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(RichText::new("MoveIt is CONTROLLING THE ARM. Keep the emergency stop within reach.").color(Color32::WHITE).strong());
            });
        }
        let mut fake = self.settings.fake_hardware;
        ui.add_enabled_ui(!moveit_active, |ui| {
            ui.checkbox(&mut fake, "MoveIt on fake hardware (simulated arm, the real robot is not touched)")
                .on_hover_text("On: MoveIt runs on a simulated arm. Off: MoveIt connects to the real robot, powers it on and moves it. Locked while MoveIt is running.");
        });
        self.settings.fake_hardware = fake;
        match &self.robot {
            None => {
                ui.label(RichText::new("Robot state: unknown. Start the mirror to read it.").color(Color32::from_gray(0x55)));
            }
            Some((st, at)) => {
                let estop = matches!(st.power.to_lowercase().as_str(), "e-stop" | "estop");
                let extra = if estop { "   EMERGENCY STOP: release it and clear it on the pendant." } else { "" };
                ui.label(
                    RichText::new(format!("Robot state: power={}  mode={}  state={}  ({}){}", st.power, st.mode, st.state, at, extra))
                        .color(if estop { RED } else { GREEN })
                        .strong(),
                );
            }
        }
        ui.add_space(4.0);
        for row in [["mirror", "relay"], ["moveit", "manual"]] {
            ui.columns(2, |cols| {
                for (i, key) in row.iter().enumerate() {
                    self.show_card(&mut cols[i], key);
                }
            });
        }
        // inside horizontal(): a bare with_layout would take all the remaining height and push the log off screen
        ui.horizontal(|ui| {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("Stop all").clicked() {
                    self.stop_all();
                }
            });
        });
        ui.horizontal(|ui| {
            for key in LOG_KEYS {
                ui.selectable_value(&mut self.log_tab, key, log_title(key));
            }
        });
        let lines = &self.logs[self.log_tab];
        let row_h = ui.text_style_height(&egui::TextStyle::Monospace);
        egui::Frame::new().fill(Color32::WHITE).stroke(egui::Stroke::new(1.0_f32, Color32::from_gray(0xcc))).show(ui, |ui| {
            egui::ScrollArea::both().auto_shrink([false, false]).stick_to_bottom(true).show_rows(ui, row_h, lines.len(), |ui, range| {
                for i in range {
                    ui.add(egui::Label::new(RichText::new(&lines[i]).monospace()).wrap_mode(egui::TextWrapMode::Extend));
                }
            });
        });
    }

    fn bad(ui: &mut egui::Ui, text: &mut String, ok: bool) {
        let mut edit = egui::TextEdit::singleline(text).desired_width(360.0);
        if !ok {
            edit = edit.text_color(RED);
        }
        ui.add(edit);
    }

    fn settings_tab(&mut self, ui: &mut egui::Ui) {
        let mut s = self.settings.clone();
        egui::Grid::new("settings").num_columns(2).spacing([12.0, 8.0]).show(ui, |ui| {
            ui.label("Robot IP");
            let ok = valid_ipv4(&s.robot_ip);
            Self::bad(ui, &mut s.robot_ip, ok);
            ui.end_row();
            ui.label("Local IP (this PC on the robot network)");
            ui.horizontal(|ui| {
                let ok = valid_ipv4(&s.local_ip);
                Self::bad(ui, &mut s.local_ip, ok);
                egui::ComboBox::from_id_salt("local_ip_pick").selected_text("pick").show_ui(ui, |ui| {
                    for (name, ip) in &self.addresses {
                        if ui.selectable_label(s.local_ip == *ip, format!("{}  ({})", ip, name)).clicked() {
                            s.local_ip = ip.clone();
                        }
                    }
                });
                if ui.button("Refresh addresses").clicked() {
                    self.addresses = local_ipv4_addresses();
                }
            });
            ui.end_row();
            ui.label("Robot type");
            egui::ComboBox::from_id_salt("robot_type").selected_text(s.robot_type.clone()).show_ui(ui, |ui| {
                for t in ROBOT_TYPES {
                    ui.selectable_value(&mut s.robot_type, t.to_string(), t);
                }
            });
            ui.end_row();
            ui.label("Axes (dof)");
            egui::ComboBox::from_id_salt("dof").selected_text(s.dof.to_string()).show_ui(ui, |ui| {
                ui.selectable_value(&mut s.dof, 6, "6");
                ui.selectable_value(&mut s.dof, 7, "7");
            });
            ui.end_row();
            ui.label("");
            ui.checkbox(&mut s.rviz, "Open RViz");
            ui.end_row();
            ui.label("ROS setup file");
            let ok = std::path::Path::new(&s.ros_setup).is_file();
            Self::bad(ui, &mut s.ros_setup, ok);
            ui.end_row();
            ui.label("Workspace setup file");
            let ok = std::path::Path::new(&s.ws_setup).is_file();
            Self::bad(ui, &mut s.ws_setup, ok);
            ui.end_row();
            ui.label("");
            ui.checkbox(&mut s.skip_preflight, "Skip the network check before starting (ping and local address)");
            ui.end_row();
        });
        self.settings = s;
        let mut problems: Vec<String> = vec![];
        let s = &self.settings;
        if !valid_ipv4(&s.robot_ip) {
            problems.push("Robot IP is not a valid IPv4 address.".into());
        }
        if !valid_ipv4(&s.local_ip) {
            problems.push("Local IP is not a valid IPv4 address.".into());
        } else if !self.addresses.iter().any(|(_, ip)| *ip == s.local_ip) {
            problems.push(format!("Local IP {} is not assigned to this PC right now.", s.local_ip));
        }
        if !std::path::Path::new(&s.ros_setup).is_file() {
            problems.push("ROS setup file not found.".into());
        }
        if !std::path::Path::new(&s.ws_setup).is_file() {
            problems.push("Workspace setup file not found (build the workspace first).".into());
        }
        if !problems.is_empty() {
            ui.add_space(6.0);
            ui.label(RichText::new(problems.join("\n")).color(RED));
        }
    }

    fn best_address(&self) -> Option<(String, String)> {
        let peers = self.settings.peers();
        best_local_address(peers.first()?, &self.addresses)
    }

    fn isaac_profile_text(&self) -> Result<String, String> {
        let best = self.best_address().ok_or("Enter a valid Isaac machine IP first.")?;
        net::render_profile(&[best.1.clone()], &format!("Fast DDS peers for the Isaac Sim machine: the ROS PC is {}", best.1))
    }

    fn network_tab(&mut self, ui: &mut egui::Ui) {
        ui.label("ROS 2 finds other machines with multicast. When that is blocked (for example the Isaac Sim machine on another subnet), each side must list the other as a unicast peer. This tab writes that profile for this PC and gives you the matching file for the Isaac machine.");
        ui.add_space(6.0);
        let mut s = self.settings.clone();
        ui.group(|ui| {
            ui.label(RichText::new("This PC").strong());
            let mut unicast = s.dds_mode == "unicast";
            ui.radio_value(&mut unicast, false, "Multicast (default)");
            ui.radio_value(&mut unicast, true, "Unicast peers: needed when topics from the other machine do not appear");
            s.dds_mode = if unicast { "unicast" } else { "multicast" }.into();
            egui::Grid::new("dds_grid").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                ui.label("Isaac machine IP");
                ui.add_enabled_ui(unicast, |ui| {
                    let ok = net::render_profile(&s.peers(), "").is_ok();
                    let mut e = egui::TextEdit::singleline(&mut s.peer_ips).desired_width(360.0).hint_text("Isaac Sim machine IP (several: comma separated)");
                    if !ok && unicast {
                        e = e.text_color(RED);
                    }
                    ui.add(e);
                });
                ui.end_row();
                ui.label("ROS domain ID");
                let mut d = s.ros_domain_id as i32;
                ui.add(egui::DragValue::new(&mut d).range(0..=232));
                s.ros_domain_id = d as i64;
                ui.end_row();
                ui.label("Profile file");
                ui.add_enabled(unicast, egui::TextEdit::singleline(&mut s.profile_path).desired_width(360.0));
                ui.end_row();
            });
        });
        self.settings = s;

        ui.group(|ui| {
            ui.label(RichText::new("Addresses of this PC").strong());
            let mut text: Vec<String> = self.addresses.iter().map(|(n, ip)| format!("{}  {}", ip, n)).collect();
            if text.is_empty() {
                text.push("no network addresses found".into());
            }
            ui.label(text.join("\n"));
            if let Some(best) = self.best_address() {
                ui.label(format!("On the Isaac machine, list {} as the peer (it is on the same network as {}).", best.1, self.settings.peers()[0]));
            }
            ui.horizontal(|ui| {
                if ui.button("Copy the address Isaac should use").clicked() {
                    match self.best_address() {
                        Some(b) => {
                            ui.ctx().copy_text(b.1.clone());
                            self.note(&format!("Copied {}", b.1));
                        }
                        None => self.tell("Address", "Enter a valid Isaac machine IP first."),
                    }
                }
                if ui.button("Copy profile for the Isaac machine").clicked() {
                    match self.isaac_profile_text() {
                        Ok(t) => {
                            ui.ctx().copy_text(t);
                            self.note("Copied the profile for the Isaac machine. Save it there and set FASTRTPS_DEFAULT_PROFILES_FILE.");
                        }
                        Err(e) => self.tell("Profile", &e),
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Save it as a file:");
                ui.add(egui::TextEdit::singleline(&mut self.save_path).desired_width(320.0));
                if ui.button("Save").clicked() {
                    match self.isaac_profile_text().and_then(|t| net::write_profile(&self.save_path, &t)) {
                        Ok(p) => self.note(&format!("Saved {}. Copy it to the Isaac machine.", p.display())),
                        Err(e) => self.tell("Profile", &e),
                    }
                }
            });
        });

        ui.label("Profile written for this PC:");
        let preview = match net::render_profile(&self.settings.peers(), "") {
            Ok(_) if self.settings.peers().is_empty() => "(enter the Isaac machine IP)".to_string(),
            Ok(t) => t,
            Err(_) => String::new(),
        };
        egui::ScrollArea::vertical().id_salt("preview").max_height(110.0).show(ui, |ui| {
            ui.add(egui::Label::new(RichText::new(preview).monospace()).wrap_mode(egui::TextWrapMode::Extend));
        });
        ui.horizontal(|ui| {
            if ui.add_enabled(!self.apply_busy, egui::Button::new("Apply")).clicked() {
                self.net_apply();
            }
            if ui.add_enabled(!self.check_busy, egui::Button::new("Run checks")).clicked() {
                self.net_check();
            }
        });
        egui::ScrollArea::vertical().id_salt("results").auto_shrink([false, false]).show(ui, |ui| {
            for (level, text) in &self.results {
                let (mark, color) = match level.as_str() {
                    "ok" => ("OK", GREEN),
                    "warn" => ("!", AMBER),
                    "fail" => ("FAIL", RED),
                    _ => ("", Color32::BLACK),
                };
                if mark.is_empty() {
                    ui.label(text);
                } else {
                    ui.label(RichText::new(format!("[{}] {}", mark, text)).color(color));
                }
            }
        });
    }

    fn net_apply(&mut self) {
        let s = self.settings.clone();
        if s.dds_mode == "unicast" {
            if s.peers().is_empty() {
                self.tell("Fast DDS", "Enter the Isaac machine IP.");
                return;
            }
            match net::ensure_profile(&s) {
                Ok(Some(p)) => self.note(&format!("Wrote {}", p.display())),
                Ok(None) => {}
                Err(e) => {
                    self.tell("Fast DDS", &format!("Could not write the profile:\n{}", e));
                    return;
                }
            }
        }
        let _ = save_settings(&s, &settings_file());
        self.apply_busy = true;
        let s2 = s.clone();
        self.run_async(move || net::restart_daemon(&s2), |app, _| app.apply_busy = false);
        let running: Vec<String> = self.active_keys().into_iter().collect();
        let mut msg = "Fast DDS settings applied.".to_string();
        if !running.is_empty() {
            msg.push_str(&format!(" Restart {} to use them.", running.join(", ")));
        }
        self.note(&msg);
        self.results = vec![("info".into(), msg)];
    }

    fn net_check(&mut self) {
        let s = self.settings.clone();
        self.check_busy = true;
        self.results = vec![("info".into(), "Checking... (about 10 seconds)".into())];
        self.run_async(move || run_checks(&s), |app, results| {
            app.check_busy = false;
            for (level, text) in &results {
                app.note(&format!("DDS check: [{}] {}", level, text));
            }
            app.results = results;
        });
    }
}

/// List of (level, text); level is ok, warn or fail. Runs in a worker thread.
fn run_checks(s: &Settings) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = vec![];
    let r = |l: &str, t: String| (l.to_string(), t);
    let unicast = s.dds_mode == "unicast";
    if unicast {
        let peers = s.peers();
        if peers.is_empty() {
            return vec![r("fail", "No peer IP entered.".into())];
        }
        for p in &peers {
            if !valid_ipv4(p) {
                return vec![r("fail", format!("{:?} is not a valid IPv4 address.", p))];
            }
        }
        for p in &peers {
            out.push(if net::ping_host(p, 2) {
                r("ok", format!("Peer {} answers a ping.", p))
            } else {
                r("warn", format!("Peer {} does not answer a ping (it may only block ping).", p))
            });
        }
        if let Some(best) = best_local_address(&peers[0], &local_ipv4_addresses()) {
            out.push(r("ok", format!("This PC reaches the peer's network as {} ({}).", best.1, best.0)));
        }
        match std::fs::read_to_string(expanduser(&s.profile_path)) {
            Ok(profile) => {
                let missing: Vec<&String> = peers.iter().filter(|p| !profile.contains(&format!("<address>{}</address>", p))).collect();
                out.push(if missing.is_empty() {
                    r("ok", format!("Profile file {} lists the peer.", s.profile_path))
                } else {
                    r("fail", format!("The profile file lacks {}: press Apply.", missing.iter().map(|m| m.as_str()).collect::<Vec<_>>().join(", ")))
                });
            }
            Err(_) => out.push(r("fail", format!("Profile file {} is missing: press Apply.", s.profile_path))),
        }
    } else {
        out.push(r("ok", "Multicast mode: no profile in use.".into()));
    }
    let topics = match net::discover_topics(s, 5) {
        Ok(t) => t,
        Err(e) => {
            out.push(r("fail", format!("Could not list topics: {}", e)));
            return out;
        }
    };
    let isaac: Vec<&str> = ISAAC_TOPICS.iter().copied().filter(|t| topics.iter().any(|x| x == t)).collect();
    if !isaac.is_empty() {
        out.push(r("ok", format!("Isaac topics visible: {} ({} topics in all).", isaac.join(", "), topics.len())));
    } else {
        let best = if unicast { s.peers().first().and_then(|p| best_local_address(p, &local_ipv4_addresses())) } else { None };
        let hint = format!(
            "The Isaac machine must list {} as a peer in its profile and be restarted, and its firewall must allow UDP 7400-7500 from this PC. Both sides need domain {}.",
            best.map(|b| b.1).unwrap_or_else(|| "this PC".into()), s.ros_domain_id
        );
        out.push(r("fail", format!("No Isaac topics visible ({} topics in all). Is Isaac running? {}", topics.len(), hint)));
    }
    out
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        while let Ok(ev) = self.rx.try_recv() {
            match ev {
                Event::Task(e) => self.on_task_event(e),
                Event::Call(f) => f(self),
            }
        }
        if self.last_tick.elapsed() >= Duration::from_millis(300) {
            self.last_tick = Instant::now();
            self.tick();
        }
        ctx.request_repaint_after(Duration::from_millis(300));
        self.handle_close(ctx);
        if self.icon.is_none() {
            self.icon = texture(ctx, "icon", ICON_PNG).map(|(t, _)| t);
        }

        egui::TopBottomPanel::top("header")
            .frame(egui::Frame::new().fill(Color32::WHITE).inner_margin(egui::Margin::symmetric(14, 6)))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if let Some((tex, size)) = &self.header {
                        let h = 60.0;
                        ui.add(egui::Image::new((tex.id(), egui::vec2(size.x * h / size.y, h)))).on_hover_text("CAIRO, Universiti Teknologi Malaysia");
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(RichText::new("Rokae control panel").color(MAROON).size(18.0).strong());
                    });
                });
            });
        egui::TopBottomPanel::top("rule").frame(egui::Frame::new().fill(MAROON)).exact_height(3.0).show(ctx, |_| {});

        let modal = !self.dialogs.is_empty() || self.closing;
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.add_enabled_ui(!modal, |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.tab, Tab::Control, "Control");
                    ui.selectable_value(&mut self.tab, Tab::Dds, "Fast DDS");
                    ui.selectable_value(&mut self.tab, Tab::Settings, "Settings");
                });
                ui.separator();
                match self.tab {
                    Tab::Control => self.control_tab(ui),
                    Tab::Dds => self.network_tab(ui),
                    Tab::Settings => self.settings_tab(ui),
                }
            });
        });

        if self.settings != self.shown {
            self.shown = self.settings.clone();
            self.save_at = Some(Instant::now() + Duration::from_millis(400));
        }

        if self.closing {
            egui::Window::new("Quitting").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0]).show(ctx, |ui| {
                ui.label(format!("Stopping {}...", self.active_keys().into_iter().collect::<Vec<_>>().join(", ")));
            });
        } else if let Some((d, ask)) = self.dialogs.front() {
            let (title, text, detail, yes) = (d.title.clone(), d.text.clone(), d.detail.clone(), d.yes.clone());
            let ask = *ask;
            let mut answer: Option<bool> = None;
            egui::Window::new(&title).collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0]).show(ctx, |ui| {
                ui.set_max_width(520.0);
                ui.label(&text);
                if let Some(dt) = &detail {
                    ui.add_space(6.0);
                    ui.label(RichText::new(dt).color(Color32::from_gray(0x55)));
                }
                ui.add_space(10.0);
                ui.horizontal(|ui| {
                    if ask {
                        if ui.button("No").clicked() {
                            answer = Some(false);
                        }
                        if ui.button("Yes").clicked() {
                            answer = Some(true);
                        }
                    } else if ui.button("Ok").clicked() {
                        answer = Some(false);
                    }
                });
            });
            if let Some(a) = answer {
                self.dialogs.pop_front();
                if a {
                    if let Some(action) = yes {
                        self.do_action(action);
                    }
                }
            }
        }
    }
}

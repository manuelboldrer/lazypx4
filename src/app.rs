//! The application: UI session state, the main poll/render loop and the
//! keyboard controller. Mirrors `app.py` + `navigation.py`.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crossterm::event::{self, Event, KeyCode, KeyEvent, KeyEventKind, KeyModifiers};
use ratatui::DefaultTerminal;

use crate::config::*;
use crate::link::Link;
use crate::mav::modes::{self, ModeOption};
use crate::mav::{calibration, commands, flightlog, params, shell};
use crate::parammeta::ParamMeta;
use crate::state::{self, Shared, State, now};
use crate::ui;
use crate::voice::AlertAudio;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    Dashboard,
    Preflight,
    Map,
    ModeSelect,
    Parameters,
    Log,
    FlightLogs,
    Review,
    Shell,
    Host,
    Control,
    Payload,
    Calibration,
    Firmware,
    Record,
    Ros,
    About,
}

/// Sidebar order: (screen, label, hotkey). The dashboard has no hotkey -
/// every screen's own hotkey toggles back to it.
pub const NAV_ITEMS: &[(Screen, &str, Option<char>)] = &[
    (Screen::Dashboard, "DASHBOARD", None),
    (Screen::Preflight, "PREFLIGHT", Some('y')),
    (Screen::Map, "MISSION", Some('n')),
    (Screen::ModeSelect, "MODE", Some('m')),
    (Screen::Parameters, "PARAMETERS", Some('p')),
    (Screen::Log, "EVENT LOG", Some('g')),
    (Screen::FlightLogs, "FLIGHT LOGS", Some('l')),
    (Screen::Review, "FLIGHT REVIEW", Some('v')),
    (Screen::Shell, "NSH SHELL", Some('t')),
    (Screen::Host, "USB / NETWORK", Some('u')),
    (Screen::Control, "CONTROL", Some('c')),
    (Screen::Payload, "PAYLOAD", Some('o')),
    (Screen::Calibration, "CALIBRATE", Some('s')),
    (Screen::Firmware, "FLASH FIRMWARE", Some('f')),
    (Screen::Record, "RECORD", Some('e')),
    (Screen::Ros, "ROS", Some('w')),
    (Screen::About, "ABOUT", None),
];

impl Screen {
    pub fn title(self) -> &'static str {
        match self {
            Screen::Dashboard => "PX4 UAV · COMMAND / TELEMETRY",
            Screen::ModeSelect => "PX4 FLIGHT MODE SELECT",
            Screen::Log => "PX4 EVENT · WARNING · FAILSAFE LOG",
            Screen::FlightLogs => "PX4 FLIGHT LOGS",
            Screen::Review => "FLIGHT REVIEW · PX4 ULOG PLOTS",
            Screen::Firmware => "PX4 FIRMWARE FLASH",
            Screen::Parameters => "PX4 PARAMETERS",
            Screen::Control => "PX4 CONTROL / SETPOINTS · RC",
            Screen::Payload => "PAYLOAD · GIMBAL · CAMERA · GRIPPER / WINCH · ACTUATORS",
            Screen::Map => "PX4 MISSION · plan view, up = North",
            Screen::Calibration => "PX4 SENSOR CALIBRATION",
            Screen::Shell => "PX4 MAVLINK SHELL · NSH",
            Screen::Host => "HOST · USB / NETWORK",
            Screen::Record => "RECORD · TLOG · TMUX · ROSBAG · SCREEN · MARKERS",
            Screen::Ros => "ROS 2 · ROSOUT · PUBLISH · SERVICES",
            Screen::About => "ABOUT · LAZYPX4",
            Screen::Preflight => "PREFLIGHT · GO / NO-GO",
        }
    }

    /// Screens whose content is one scrollable page rather than a list with
    /// its own cursor - jk/arrows scroll the main panel there.
    pub fn scrolls_as_page(self) -> bool {
        !matches!(
            self,
            Screen::ModeSelect | Screen::Parameters | Screen::Log | Screen::FlightLogs | Screen::Shell | Screen::Review | Screen::Record | Screen::Ros
        )
    }

    fn searchable(self) -> bool {
        matches!(self, Screen::ModeSelect | Screen::Log | Screen::FlightLogs | Screen::Parameters)
    }
}

/// What a "type YES" confirmation runs.
#[derive(Debug, Clone)]
pub enum Action {
    Arm,
    Disarm,
    Hold,
    Reboot,
    Kill,
    SetHome,
    EkfReset,
    Takeoff(f64),
    Land,
    Rtl,
    /// true: switch to OFFBOARD; false: leave it for HOLD.
    Offboard(bool),
    SetMode(ModeOption),
    SetParam(String, f64),
    /// Bulk PARAM_SETs from a parameter file.
    LoadParams(Vec<(String, f64)>),
    Calibrate(&'static str),
    Goto(GotoTarget),
    /// Fly a waypoint queue / coverage path; previewed on the map while the
    /// confirmation is up.
    StartQueue { targets: Vec<crate::state::Target>, mode: String, face_target: bool },
    UploadFence,
    UploadMission,
    ArmJog,
    FlashFirmware(std::path::PathBuf, String),
    /// `:!cmd` / `:sh` while armed.
    HostShell(crate::app_cmd::HostRun),
    /// true = grab.
    Gripper(bool),
    Winch(crate::mav::payload::WinchAction),
    /// 0-based output, -1..1, and optionally (seconds, then).
    Actuator(usize, f32, Option<(f64, f32)>),
    /// [l] delete these downloaded .ulg files.
    DeleteLocalLogs(Vec<std::path::PathBuf>),
    /// [l] LOG_ERASE: every log on the vehicle.
    EraseVehicleLogs,
    /// Quit while the REC pane is recording: stop it first.
    QuitRecording,
}

#[derive(Debug, Clone)]
pub enum GotoTarget {
    /// forward, right, down (m) from the current position and heading.
    Body(f64, f64, f64, Option<f64>),
    /// north, east, down (m) in the local NED frame.
    Local(f64, f64, f64, Option<f64>),
    /// lat, lon, AMSL.
    Global(f64, f64, f64, Option<f64>),
    /// Over the home (takeoff) position at the current altitude.
    Home(Option<f64>),
}

/// What a single-line text input feeds.
#[derive(Debug, Clone, Copy)]
pub enum InputKind {
    Takeoff,
    Geofence,
    Goto,
    Kml,
    WpQueue,
    Coverage,
    ParamSave,
    ParamLoad,
    ParamDiff,
    GimbalRoi,
    CaptureInterval,
    Gripper,
    Winch,
    Actuator,
    /// A .ulg for the flight-review pane.
    ReviewLog,
    /// [e] RECORD: a marker note / a name for the run.
    RecMarker,
    RecRename,
}

pub struct Confirm {
    pub text: String,
    pub buffer: String,
    pub action: Action,
}

pub struct Input {
    pub prompt: String,
    pub buffer: String,
    pub kind: InputKind,
}

/// UI navigation state - only the main thread touches it.
pub struct Session {
    pub screen: Screen,
    pub sidebar_focused: bool,
    pub nav_index: usize,

    /// Page scroll for screens without their own list (clamped by the
    /// renderer, which knows the content height).
    pub main_scroll: usize,
    pub main_scroll_screen: Screen,

    /// Alert sound, picked on the About screen; lasts for this run.
    pub alert_audio: AlertAudio,

    pub mode_index: usize,
    pub log_scroll: usize,
    /// Event-log rows visible last frame - set by the renderer.
    pub log_page: usize,
    pub shell_scroll: isize,
    pub shell_follow: bool,
    pub shell_input: crate::lineedit::LineEdit,

    pub param_index: usize,
    pub param_changed_only: bool,
    pub param_page: usize,
    pub param_edit: Option<(String, String)>,

    pub flight_log_index: usize,

    /// Arrow-key gimbal step on the payload screen, degrees.
    pub gimbal_step: f64,

    /// Keyboard jog on the map screen.
    pub jog_armed: bool,
    pub jog_step: f64,
    pub jog_last: f64,

    /// [f] flash-firmware lists.
    pub firmware_files: Vec<std::path::PathBuf>,
    pub firmware_index: usize,
    pub firmware_ports: Vec<String>,
    pub firmware_port_index: usize,

    pub confirm: Option<Confirm>,
    pub input: Option<Input>,
    /// The ranger-style browser for "load a file" prompts.
    pub picker: Option<crate::picker::FilePicker>,
    /// Listing rows visible last frame - set by the renderer.
    pub picker_page: usize,
    /// Last directory picked from, per kind of file (kml / params).
    pub picker_dirs: std::collections::HashMap<&'static str, std::path::PathBuf>,
    pub search_active: bool,
    pub search_query: String,

    /// The `:` command line; the editor keeps its history between uses.
    pub cmd_active: bool,
    pub cmd_edit: crate::lineedit::LineEdit,
    /// TAB matches listed on the prompt's hint row.
    pub cmd_candidates: Vec<String>,
    /// A `:!` / `:sh` the main loop runs once it has the terminal.
    pub host_run: Option<crate::app_cmd::HostRun>,

    /// The `?` key popup.
    pub help_open: bool,
    pub help_scroll: usize,
}

impl Session {
    fn new() -> Self {
        Session {
            screen: Screen::Dashboard,
            sidebar_focused: false,
            nav_index: 0,
            main_scroll: 0,
            main_scroll_screen: Screen::Dashboard,
            alert_audio: AlertAudio::Ring,
            mode_index: 0,
            log_scroll: 0,
            log_page: 20,
            shell_scroll: 0,
            shell_follow: true,
            shell_input: Default::default(),
            param_index: 0,
            param_changed_only: false,
            param_page: 18,
            param_edit: None,
            flight_log_index: 0,
            gimbal_step: GIMBAL_STEP_DEG,
            jog_armed: false,
            jog_step: JOG_STEP_M,
            jog_last: 0.0,
            firmware_files: Vec::new(),
            firmware_index: 0,
            firmware_ports: Vec::new(),
            firmware_port_index: 0,
            confirm: None,
            input: None,
            picker: None,
            picker_page: 20,
            picker_dirs: Default::default(),
            search_active: false,
            search_query: String::new(),
            cmd_active: false,
            cmd_edit: Default::default(),
            cmd_candidates: Vec::new(),
            host_run: None,
            help_open: false,
            help_scroll: 0,
        }
    }
}

pub struct App {
    pub session: Session,
    pub shared: Shared,
    pub link: Arc<Link>,
    pub meta: ParamMeta,
    pub settings: Settings,
    pub ros: crate::ros::Ros,
    pub sys: Arc<Mutex<crate::host::SystemStats>>,
    pub net: Arc<Mutex<crate::host::NetStats>>,
    pub jobs: crate::jobs::Jobs,
    /// [v] flight-review pane: log list, loader and the loaded log.
    pub review: crate::app_review::ReviewState,
    /// [e] RECORD pane: recorders and the open run.
    pub rec: crate::record::Recording,
    pub(crate) rec_jobs: crate::app_record::RecJobs,
    /// [l] FLIGHT LOGS: marked logs and the queued downloads / uploads.
    pub(crate) log_batch: crate::app_logs::LogBatch,
    /// [w] ROS pane: its node (rosout, publishes, calls) and the view.
    pub ros_console: crate::rospane::Console,
    pub ros_pane: crate::rospane::RosPane,
    ros_console_thread: Option<std::thread::JoinHandle<()>>,
    /// Newest console result already copied into the event log.
    ros_feedback_seen: u64,
    pub(crate) log_rx: Arc<Mutex<Receiver<flightlog::Chunk>>>,
    pub(crate) shutdown: Arc<AtomicBool>,
    ros_thread: Option<std::thread::JoinHandle<()>>,
    last_gcs_heartbeat: f64,
}

/// Key names, as the Python keyboard thread produces them.
pub(crate) fn key_name(ev: KeyEvent) -> Option<String> {
    let ctrl = ev.modifiers.contains(KeyModifiers::CONTROL);
    Some(match ev.code {
        KeyCode::Char(c) if ctrl => format!("CTRL_{}", c.to_ascii_uppercase()),
        KeyCode::Char(c) => c.to_string(),
        KeyCode::Esc => "ESC".into(),
        KeyCode::Enter => "ENTER".into(),
        KeyCode::Backspace => "BACKSPACE".into(),
        KeyCode::Tab => "TAB".into(),
        KeyCode::BackTab => "TAB".into(),
        KeyCode::Up => "UP".into(),
        KeyCode::Down => "DOWN".into(),
        KeyCode::Left => "LEFT".into(),
        KeyCode::Right => "RIGHT".into(),
        KeyCode::PageUp => "PGUP".into(),
        KeyCode::PageDown => "PGDN".into(),
        KeyCode::Home => "HOME".into(),
        KeyCode::End => "END".into(),
        KeyCode::Delete => "DELETE".into(),
        _ => return None,
    })
}

pub(crate) fn is_text(key: &str) -> bool {
    let mut chars = key.chars();
    matches!((chars.next(), chars.next()), (Some(c), None) if !c.is_control())
}

pub(crate) fn normalize_vim_key(key: String) -> String {
    match key.as_str() {
        "j" => "DOWN".into(),
        "k" => "UP".into(),
        "CTRL_F" | "CTRL_D" => "PGDN".into(),
        "CTRL_B" | "CTRL_U" => "PGUP".into(),
        _ => key,
    }
}

const STARTUP_NOTES: &[&str] = &[
    "Console ready",
    "ARM/DISARM are explicit commands",
    "Heartbeat is authoritative for actual ARM state",
    "[T] takeoff  [L] land  [R] return-to-launch  [F] offboard on/off  (or pick the mode with [m])",
    "Use [m] MODE for all other PX4 flight-mode changes",
    "Press [p] for PX4 parameters ([/] to search)",
    "Press [c] control/setpoints, [s] sensor calibration, [o] payload (gimbal, camera, gripper, winch)",
    "Press [l] for PX4 flight logs, [t] for the NSH shell",
    "Press [n] for the mission map: goto, jog, KML overlay, waypoint queue, fence upload",
    "Press [u] for USB / network, [f] to flash firmware",
    "Press [:] for the command line (:help lists the commands, :!cmd runs a host command)",
    "Press [?] for the keys of any screen, [y] for the preflight go / no-go",
];

/// Default climb for [T] takeoff, matching PX4's MIS_TAKEOFF_ALT default.
const TAKEOFF_DEFAULT_ALT: f64 = 2.5;

impl App {
    pub fn new(settings: Settings) -> std::io::Result<Self> {
        let link = Arc::new(match &settings.replay {
            Some((path, speed)) => Link::replay(path, *speed)?,
            None => Link::bind(settings.port, settings.tlog_dir.as_deref())?,
        });
        let shared: Shared = Arc::new(Mutex::new(State::new()));
        let meta = ParamMeta::load(settings.param_defaults_file.as_deref());

        {
            let mut st = state::lock(&shared);
            // "Changed from default" uses the --param-defaults file (the
            // firmware actually flashed) when given, else the bundled
            // metadata's defaults, which may be from another PX4 release.
            st.parameter_defaults = meta.defaults();
            let n = st.parameter_defaults.len();
            match &settings.param_defaults_file {
                Some(path) if meta.source == *path => st.info(format!("Loaded {n} parameter defaults from {path}")),
                Some(path) => st.warn(format!(
                    "Could not read parameter defaults file: {path} - using bundled PX4 {} defaults",
                    meta.version
                )),
                None => st.info(format!(
                    "Parameter defaults: bundled PX4 {} ({n}); --param-defaults FILE to match your firmware",
                    meta.version
                )),
            }
            match (&settings.replay, &settings.tlog_dir) {
                (Some((path, speed)), _) => st.info(format!("REPLAY of {path} at {speed}x - nothing is sent (:replay pause|resume|speed X)")),
                (None, tlog) => {
                    st.info(format!("Listening for PX4 on udpin:0.0.0.0:{}", settings.port));
                    match tlog {
                        Some(dir) => st.info(format!("Recording telemetry to {dir}/ (.tlog, from the first packet)")),
                        None => st.info("Telemetry recording off"),
                    }
                }
            }
            st.info("Waiting for PX4 heartbeat...");
            for note in STARTUP_NOTES {
                st.info(note);
            }
            st.info(format!("Flight-log downloads go to {}", settings.log_dir));
            match &settings.config_path {
                Some(path) => st.info(format!("Settings from {path}")),
                None => st.info("No lazypx4.toml found - using defaults / command-line flags"),
            }
        }

        let (log_tx, log_rx) = std::sync::mpsc::channel();
        let shutdown = Arc::new(AtomicBool::new(false));
        {
            let (link, shared, shutdown) = (link.clone(), shared.clone(), shutdown.clone());
            std::thread::Builder::new()
                .name("MAVLinkThread".into())
                .spawn(move || crate::mav::handlers::receiver_thread(link, shared, log_tx, shutdown))?;
        }

        // Background helpers: host / network monitors, the waypoint queue,
        // and (in a `ros` build) the ROS 2 node.
        let sys = Arc::new(Mutex::new(crate::host::SystemStats::default()));
        let net = Arc::new(Mutex::new(crate::host::NetStats::default()));
        {
            let (sys, disk, sd) = (sys.clone(), settings.disk_path.clone(), shutdown.clone());
            std::thread::Builder::new().name("SysMon".into()).spawn(move || crate::host::sysmon_thread(sys, disk, sd))?;
            let (net, sd) = (net.clone(), shutdown.clone());
            std::thread::Builder::new().name("NetMon".into()).spawn(move || crate::host::netmon_thread(net, sd))?;
            let (link, shared, sd) = (link.clone(), shared.clone(), shutdown.clone());
            std::thread::Builder::new()
                .name("WpQueue".into())
                .spawn(move || crate::mav::guided::wp_queue_thread(link, shared, sd))?;
        }
        let ros = crate::ros::new(&settings);
        let ros_thread = crate::ros::spawn(ros.clone(), shared.clone(), &settings, shutdown.clone());

        let ros_console = crate::rospane::new_console();
        let ros_console_thread = crate::rospane::spawn(ros_console.clone(), shutdown.clone());
        let (ros_pane, ros_errors) = crate::rospane::RosPane::new(&settings.ros_actions, settings.ros_confirm, &settings.record.ros_setup);
        for e in ros_errors {
            state::lock(&shared).warn(e);
        }

        let rec = crate::record::Recording::new(settings.record.clone(), &["mavlink".to_string()], settings.replay.is_some());
        let mut app = App {
            session: Session {
                alert_audio: if settings.alert_bell { AlertAudio::Ring } else { AlertAudio::Mute },
                ..Session::new()
            },
            shared,
            link,
            meta,
            settings,
            ros,
            sys,
            net,
            jobs: Default::default(),
            review: Default::default(),
            rec,
            rec_jobs: Default::default(),
            log_batch: Default::default(),
            ros_console,
            ros_pane,
            ros_console_thread,
            ros_feedback_seen: 0,
            log_rx: Arc::new(Mutex::new(log_rx)),
            shutdown,
            ros_thread,
            last_gcs_heartbeat: 0.0,
        };
        if let Some(path) = app.settings.kml_path.clone() {
            app.load_kml(&path);
        }
        Ok(app)
    }

    pub fn run(mut self, terminal: &mut DefaultTerminal) -> std::io::Result<()> {
        let mut next_frame = Instant::now();
        while !self.shutdown.load(Ordering::Relaxed) {
            let timeout = next_frame.saturating_duration_since(Instant::now()).min(Duration::from_millis(20));
            if event::poll(timeout)? {
                // Drain everything queued so a burst of keys isn't rate
                // limited by the frame period.
                loop {
                    if let Event::Key(ev) = event::read()?
                        && ev.kind != KeyEventKind::Release {
                            // A quick ESC followed by a key arrives as Alt+key.
                            if ev.modifiers.contains(KeyModifiers::ALT) {
                                self.process_key("ESC".into());
                            }
                            if let Some(key) = key_name(ev) {
                                self.process_key(key);
                            }
                        }
                    if !event::poll(Duration::ZERO)? {
                        break;
                    }
                }
            }

            if let Some(run) = self.session.host_run.take() {
                self.run_host(terminal, run)?;
                next_frame = Instant::now();
            }

            self.tick();

            if Instant::now() >= next_frame {
                terminal.draw(|frame| ui::draw(frame, &mut self))?;
                crate::kitty::flush();
                next_frame = Instant::now() + FRAME_PERIOD;
            }
        }

        // Close the recording run cleanly (rosbag gets its SIGINT grace).
        let vehicles = [crate::record::Veh { id: 0, link: &self.link, ns: self.rec_tlog_ns() }];
        self.rec.shutdown(&vehicles);
        // Hand the NSH console back to whatever PX4 had on it.
        if state::lock(&self.shared).shell_active {
            shell::release_shell(&self.link);
        }
        // Let the ROS node see `shutdown` and tear down in order (its spin
        // is 100 ms, so this is quick).
        if let Some(t) = self.ros_thread.take() {
            let _ = t.join();
        }
        if let Some(t) = self.ros_console_thread.take() {
            let _ = t.join();
        }
        Ok(())
    }

    fn quit(&self) {
        self.shutdown.store(true, Ordering::Relaxed);
    }

    /// Periodic work: GCS heartbeat, stream setup on lock, timeouts, health.
    pub(crate) fn tick(&mut self) {
        let t = now();
        if t - self.last_gcs_heartbeat >= 1.0 && self.link.has_peer() {
            self.last_gcs_heartbeat = t;
            commands::send_gcs_heartbeat(&self.link);
        }

        let mut st = state::lock(&self.shared);

        let spoken = std::mem::take(&mut st.alert_voice);
        let audio = self.session.alert_audio;
        if std::mem::take(&mut st.alert_bell) && audio != AlertAudio::Mute {
            let speech = audio.language().map_or(Vec::new(), |lang| spoken.iter().map(|a| crate::voice::message(a, lang)).collect());
            crate::host::ring_alert(&self.settings.alert_sound, self.settings.alert_repeat, speech);
        }

        service_vehicle(&self.link, &mut st, &self.settings);
        drop(st);
        self.review_poll();
        self.rec_tick();
        self.log_batch_tick();
        self.ros_pane_tick();
        let mut st = state::lock(&self.shared);
        if self.session.screen == Screen::Payload {
            crate::mav::payload::poll_camera(&self.link, &mut st);
        }
        drop(st);
    }

    pub(crate) fn configure_streams_async(&self) {
        let link = self.link.clone();
        std::thread::spawn(move || commands::configure_streams(&link));
    }

    // -----------------------------------------------------------------
    // Confirmation / input / search prompts
    // -----------------------------------------------------------------

    pub(crate) fn request_confirmation(&mut self, text: impl Into<String>, action: Action) {
        self.session.confirm = Some(Confirm { text: text.into(), buffer: String::new(), action });
    }

    pub(crate) fn request_input(&mut self, prompt: impl Into<String>, kind: InputKind) {
        self.session.input = Some(Input { prompt: prompt.into(), buffer: String::new(), kind });
    }

    /// Browse for the file `kind` loads; TAB in the browser falls back to
    /// typing `prompt`.
    pub(crate) fn request_file(&mut self, prompt: impl Into<String>, kind: InputKind) {
        let group = picker_group(kind);
        let exts: &'static [&'static str] = match group {
            "kml" => &["kml", "plan"],
            "ulog" => &["ulg"],
            _ => &["params", "param", "txt", "yaml", "yml"],
        };
        let start = match self.session.picker_dirs.get(group) {
            Some(dir) => dir.clone(),
            None if group == "kml" => {
                let loaded = state::lock(&self.shared).kml_path.clone();
                let loaded = if loaded.is_empty() { self.settings.kml_path.clone().unwrap_or_default() } else { loaded };
                std::path::Path::new(&loaded).parent().map(|p| p.to_path_buf()).unwrap_or_default()
            }
            None if group == "ulog" => self.review_dir(),
            None => self.resolve_param_path(&self.settings.param_dir.clone()),
        };
        let start = if start.as_os_str().is_empty() { std::path::PathBuf::from(".") } else { start };
        let prompt = prompt.into();
        self.session.picker = Some(crate::picker::FilePicker::new(prompt, kind, exts, &start, None));
    }

    fn process_picker(&mut self, key: &str) {
        let Some(picker) = self.session.picker.as_mut() else { return };
        match picker.key(key, self.session.picker_page) {
            crate::picker::Outcome::Stay => {}
            crate::picker::Outcome::Cancel => self.session.picker = None,
            crate::picker::Outcome::Type(text) => {
                let picker = self.session.picker.take().unwrap();
                self.session.input = Some(Input { prompt: picker.title, buffer: text, kind: picker.kind });
            }
            crate::picker::Outcome::Pick(path) => {
                let picker = self.session.picker.take().unwrap();
                self.session.picker_dirs.insert(picker_group(picker.kind), picker.dir.clone());
                let text = path.display().to_string();
                match picker.kind {
                    InputKind::Kml => self.load_kml(&text),
                    InputKind::ParamLoad => self.param_load_submit(&text),
                    InputKind::ParamDiff => self.cmd_param_diff(&text, None),
                    InputKind::ReviewLog => self.review_open_path(&text),
                    _ => {}
                }
            }
        }
    }

    fn process_confirmation(&mut self, key: &str) {
        let Some(confirm) = self.session.confirm.as_mut() else { return };
        match key {
            "ESC" => self.session.confirm = None,
            "BACKSPACE" => {
                confirm.buffer.pop();
            }
            "ENTER" => {
                if confirm.buffer.eq_ignore_ascii_case("YES") {
                    let action = self.session.confirm.take().unwrap().action;
                    self.run_action(action);
                } else {
                    confirm.buffer.clear();
                    state::lock(&self.shared).warn("Type YES to confirm");
                }
            }
            k if is_text(k) => {
                confirm.buffer.push_str(&k.to_uppercase());
                let n = confirm.buffer.chars().count();
                if n > 3 {
                    confirm.buffer = confirm.buffer.chars().skip(n - 3).collect();
                }
            }
            _ => {}
        }
    }

    fn process_input(&mut self, key: &str) {
        let Some(input) = self.session.input.as_mut() else { return };
        match key {
            "ESC" => self.session.input = None,
            "ENTER" => {
                let input = self.session.input.take().unwrap();
                match input.kind {
                    InputKind::Takeoff => self.takeoff_submit(&input.buffer),
                    InputKind::Geofence => self.fence_submit(&input.buffer),
                    InputKind::Goto => self.goto_submit(&input.buffer),
                    InputKind::Kml => self.load_kml(&input.buffer),
                    InputKind::WpQueue => self.wp_queue_submit(&input.buffer),
                    InputKind::Coverage => self.coverage_submit(&input.buffer),
                    InputKind::ParamSave => self.param_save_submit(&input.buffer),
                    InputKind::ParamLoad => self.param_load_submit(&input.buffer),
                    InputKind::GimbalRoi => self.gimbal_roi_submit(&input.buffer),
                    InputKind::CaptureInterval => self.capture_interval_submit(&input.buffer),
                    InputKind::Gripper => self.gripper_submit(&input.buffer),
                    InputKind::Winch => self.winch_submit(&input.buffer),
                    InputKind::Actuator => self.actuator_submit(&input.buffer),
                    InputKind::ReviewLog => self.review_open_path(&input.buffer),
                    InputKind::RecMarker => self.rec_marker_text(&input.buffer),
                    InputKind::RecRename => self.rec_rename(&input.buffer),
                    InputKind::ParamDiff => {
                        let files: Vec<String> = input.buffer.split_whitespace().map(str::to_string).collect();
                        if !files.is_empty() {
                            self.cmd_param_diff(&files[0], files.get(1).map(String::as_str));
                        }
                    }
                }
            }
            "BACKSPACE" => {
                input.buffer.pop();
            }
            k if is_text(k)
                && input.buffer.chars().count() < 256 => {
                    input.buffer.push_str(k);
                }
            _ => {}
        }
    }

    fn process_search(&mut self, key: &str) {
        match key {
            "ESC" => {
                self.session.search_active = false;
                self.session.search_query.clear();
            }
            "ENTER" => {
                self.session.search_active = false;
                self.search_jump(0);
            }
            "BACKSPACE" => {
                self.session.search_query.pop();
                self.search_jump(0);
            }
            k if is_text(k) => {
                if self.session.search_query.chars().count() < 48 {
                    self.session.search_query.push_str(k);
                }
                self.search_jump(0);
            }
            _ => {}
        }
    }

    /// Rows the "/" search matches against on the active list screen.
    fn search_rows(&self) -> Vec<String> {
        let st = state::lock(&self.shared);
        match self.session.screen {
            Screen::ModeSelect => modes::mode_options(&st).into_iter().map(|o| o.label).collect(),
            Screen::Log => st
                .events
                .iter()
                .map(|e| format!("{} {} {}", e.time, e.level.as_str(), e.message))
                .collect(),
            Screen::FlightLogs => st
                .flight_logs_sorted()
                .into_iter()
                .map(|e| format!("{:06} {} {}", e.id, e.time_string(), e.size_string()))
                .collect(),
            Screen::Parameters => params::visible_parameters(&st, self.session.param_changed_only)
                .into_iter()
                .map(|p| format!("{} {}", p.name, params::format_value(p)))
                .collect(),
            _ => Vec::new(),
        }
    }

    /// Move the list cursor to a match: 0 = first at/after the cursor
    /// (while typing), >0 next, <0 previous. Wraps around.
    fn search_jump(&mut self, direction: i32) {
        if self.session.search_query.is_empty() {
            return;
        }
        let rows = self.search_rows();
        if rows.is_empty() {
            return;
        }
        let q = self.session.search_query.to_lowercase();
        let matches: Vec<usize> = rows
            .iter()
            .enumerate()
            .filter(|(_, r)| r.to_lowercase().contains(&q))
            .map(|(i, _)| i)
            .collect();
        if matches.is_empty() {
            return;
        }
        let last = rows.len() - 1;
        let cur = match self.session.screen {
            Screen::ModeSelect => self.session.mode_index,
            Screen::Log => self.session.log_scroll,
            Screen::FlightLogs => self.session.flight_log_index,
            Screen::Parameters => self.session.param_index,
            _ => 0,
        }
        .min(last);

        let target = match direction {
            0 => matches.iter().copied().find(|&m| m >= cur).unwrap_or(matches[0]),
            d if d > 0 => matches.iter().copied().find(|&m| m > cur).unwrap_or(matches[0]),
            _ => matches.iter().copied().rev().find(|&m| m < cur).unwrap_or(*matches.last().unwrap()),
        };

        match self.session.screen {
            Screen::ModeSelect => self.session.mode_index = target,
            Screen::Log => {
                self.session.log_scroll = target.min(rows.len().saturating_sub(self.session.log_page))
            }
            Screen::FlightLogs => self.session.flight_log_index = target,
            Screen::Parameters => self.session.param_index = target,
            _ => {}
        }
    }

    // -----------------------------------------------------------------
    // Actions
    // -----------------------------------------------------------------

    fn run_action(&mut self, action: Action) {
        let (link, shared) = (&self.link, &self.shared);
        match action {
            Action::QuitRecording => {
                self.rec_stop_all();
                self.quit();
            }
            Action::Arm => {
                commands::send_arm(link, shared, true);
            }
            Action::Disarm => {
                commands::send_arm(link, shared, false);
            }
            Action::Hold => {
                commands::send_hold(link, shared);
            }
            Action::Reboot => {
                commands::send_reboot(link, shared);
            }
            Action::Kill => {
                commands::send_kill(link, shared);
            }
            Action::SetHome => {
                commands::send_set_home_current(link, shared);
            }
            Action::Takeoff(alt) => {
                commands::send_takeoff(link, shared, alt);
            }
            Action::Land => {
                commands::send_land(link, shared);
            }
            Action::Rtl => {
                commands::send_rtl(link, shared);
            }
            Action::Offboard(enter) => {
                commands::send_offboard(link, shared, enter);
            }
            Action::SetMode(option) => modes::confirm_mode_option(link, shared, &option),
            Action::SetParam(name, value) => {
                params::send_parameter_set(link, &mut state::lock(shared), &name, value);
            }
            Action::LoadParams(changes) => {
                params::start_parameter_load(&mut state::lock(shared), changes);
            }
            Action::Calibrate(kind) => {
                calibration::send_calibration(link, shared, kind);
            }
            Action::Goto(target) => {
                send_goto(link, &mut state::lock(shared), target);
            }
            Action::StartQueue { targets, mode, face_target } => {
                crate::mav::guided::start_wp_queue(link, shared, targets, &mode, face_target);
            }
            Action::UploadFence => {
                crate::mav::guided::start_fence_upload(link, &mut state::lock(shared));
            }
            Action::UploadMission => {
                crate::mav::mission::start_mission_upload(link, &mut state::lock(shared));
            }
            Action::ArmJog => {
                self.session.jog_step = JOG_STEP_M;
                self.session.jog_armed = true;
                state::lock(shared).command("JOG armed - w/s up/down, k/j fwd/back, a/d strafe, h/l yaw, [/] step");
            }
            Action::HostShell(run) => self.session.host_run = Some(run),
            Action::Gripper(grab) => {
                crate::mav::payload::send_gripper(link, shared, grab);
            }
            Action::Winch(action) => {
                crate::mav::payload::send_winch(link, shared, action);
            }
            Action::Actuator(index, value, timer) => {
                crate::mav::payload::send_actuator(link, shared, index, value, timer);
            }
            Action::FlashFirmware(fw, port) => {
                let bauds = crate::jobs::FlashBauds {
                    bootloader: self.settings.flash_baud_bootloader,
                    flightstack: self.settings.flash_baud_flightstack.clone(),
                };
                if crate::jobs::is_uart_port(&port) {
                    crate::jobs::start_uart_firmware_flash(&self.jobs, shared, &self.settings.tools_dir, &fw, &port, bauds);
                } else {
                    crate::jobs::start_firmware_flash(&self.jobs, shared, &self.settings.tools_dir, &fw, &port, &bauds);
                }
            }
            Action::DeleteLocalLogs(paths) => self.delete_local_logs(paths),
            Action::EraseVehicleLogs => self.erase_vehicle_logs(),
            Action::EkfReset => {
                if !self.ensure_shell() {
                    state::lock(shared).error("Could not open MAVLink shell for EKF reset");
                    return;
                }
                shell::send_shell_raw(link, b"ekf stop\n");
                shell::send_shell_raw(link, b"ekf start\n");
                state::lock(shared).command("EKF reset: ekf stop / ekf start");
            }
        }
    }

    /// Clear the alert banner. False when there was nothing to clear (so
    /// the key falls through to the screen).
    pub(crate) fn acknowledge_alerts(&self) -> bool {
        let mut st = state::lock(&self.shared);
        if st.alerts.is_empty() {
            return false;
        }
        let n = st.alerts.len();
        st.alerts.clear();
        st.info(format!("{n} alert(s) acknowledged"));
        true
    }

    pub(crate) fn ensure_shell(&self) -> bool {
        let mut st = state::lock(&self.shared);
        if st.shell_active {
            return true;
        }
        if shell::claim_shell(&self.link) {
            st.shell_active = true;
            st.command("MAVLink shell opened (NSH)");
            true
        } else {
            false
        }
    }

    pub(crate) fn takeoff_ready(&self) -> bool {
        let mut st = state::lock(&self.shared);
        if !st.armed {
            st.warn("Takeoff: arm first with [a]");
            return false;
        }
        if !st.global_pos_valid {
            st.warn("Takeoff needs a GPS / global position");
            return false;
        }
        true
    }

    fn open_takeoff_input(&mut self) {
        if !self.takeoff_ready() {
            return;
        }
        self.request_input(
            format!("Takeoff altitude in metres (blank = {TAKEOFF_DEFAULT_ALT}):"),
            InputKind::Takeoff,
        );
    }

    pub(crate) fn takeoff_submit(&mut self, text: &str) {
        let text = text.trim();
        let altitude = if text.is_empty() {
            TAKEOFF_DEFAULT_ALT
        } else {
            match text.parse::<f64>() {
                Ok(a) if a.is_finite() => a,
                _ => {
                    state::lock(&self.shared).error("Takeoff: altitude must be a number");
                    return;
                }
            }
        };
        if altitude <= 0.0 {
            state::lock(&self.shared).error("Takeoff: altitude must be positive");
            return;
        }
        self.request_confirmation(
            format!("TAKEOFF and climb to {altitude:.1} m? Type YES"),
            Action::Takeoff(altitude),
        );
    }

    /// PX4 has no runtime geofence enable/disable (it answers
    /// MAV_CMD_DO_FENCE_ENABLE UNSUPPORTED) - GF_ACTION is the real switch.
    fn open_fence_input(&mut self) {
        let current = state::lock(&self.shared).param_value("GF_ACTION");
        let Some(current) = current else {
            commands::request_param(&self.link, "GF_ACTION");
            state::lock(&self.shared).warn("Reading GF_ACTION from PX4 - press [G] again in a moment");
            return;
        };
        self.request_input(
            format!(
                "Geofence action - n=none(disabled) w=warning h=hold r=return t=terminate:  (current: {})",
                gf_action_name(current.round() as i64)
            ),
            InputKind::Geofence,
        );
    }

    pub(crate) fn fence_submit(&mut self, text: &str) {
        let Some(action) = gf_action_from_letter(&text.trim().to_lowercase()) else {
            state::lock(&self.shared).error("Geofence: type one of n/w/h/r/t");
            return;
        };
        self.request_confirmation(
            format!("Set geofence action to {} (GF_ACTION={action})? Type YES", gf_action_name(action)),
            Action::SetParam("GF_ACTION".into(), action as f64),
        );
    }

    // -----------------------------------------------------------------
    // Screen openers
    // -----------------------------------------------------------------

    pub(crate) fn open_screen(&mut self, screen: Screen) {
        self.session.screen = screen;
        match screen {
            Screen::Review => self.review_opened(),
            Screen::Log => {
                let total = state::lock(&self.shared).events.len();
                self.session.log_scroll = total.saturating_sub(self.session.log_page);
            }
            Screen::ModeSelect => {
                let (options, current, custom, have_custom, requested) = {
                    let st = state::lock(&self.shared);
                    (
                        modes::mode_options(&st),
                        st.mode.clone(),
                        st.custom_mode,
                        !st.custom_modes.is_empty(),
                        st.custom_modes_requested_at > 0.0,
                    )
                };
                self.session.mode_index = options
                    .iter()
                    .position(|o| match &o.kind {
                        modes::ModeKind::Legacy(m) => *m == current,
                        _ => o.custom_mode == Some(custom),
                    })
                    .unwrap_or(0);
                // Lazily fetch the full list (custom / external modes) the
                // first time the screen opens.
                if !have_custom && !requested && self.link.has_peer() {
                    modes::request_available_modes(&self.link, &self.shared);
                }
            }
            Screen::Parameters => {
                self.session.param_index = 0;
                self.session.param_edit = None;
                let mut st = state::lock(&self.shared);
                // The EKF2_* params fetched for the dashboard must not
                // suppress the first full load.
                if st.vehicle_locked && !st.parameter_full_list_requested {
                    params::request_parameters(&self.link, &mut st);
                }
            }
            Screen::FlightLogs => {
                let mut st = state::lock(&self.shared);
                if st.flight_logs.is_empty() && st.flight_log_list_requested_at == 0.0 && st.vehicle_locked {
                    let allow = self.settings.allow_log_download_while_armed;
                    flightlog::request_flight_logs(&self.link, &mut st, allow);
                }
            }
            Screen::Shell => {
                self.session.shell_follow = true;
                if !self.ensure_shell() {
                    state::lock(&self.shared).error("Could not open MAVLink shell");
                }
            }
            Screen::Control | Screen::Calibration | Screen::Map => self.configure_streams_async(),
            Screen::Preflight => {
                // Calibration ids + GF_ACTION, one PARAM_REQUEST_READ each.
                let st = state::lock(&self.shared);
                let missing: Vec<&str> = crate::preflight::CALIBRATION_PARAMS
                    .iter()
                    .copied()
                    .chain(["GF_ACTION"])
                    .filter(|p| st.param_value(p).is_none())
                    .collect();
                drop(st);
                for p in missing {
                    commands::request_param(&self.link, p);
                }
            }
            Screen::Firmware => self.refresh_firmware_lists(),
            Screen::Payload => self.request_payload_streams(),
            _ => {}
        }
    }

    fn opener_for(key: &str) -> Option<Screen> {
        let c = key.chars().next()?;
        if key.len() != 1 {
            return None;
        }
        if c == 'r' {
            return Some(Screen::Control);
        }
        NAV_ITEMS.iter().find(|(_, _, hk)| *hk == Some(c)).map(|(s, _, _)| *s)
    }

    pub(crate) fn focus_sidebar(&mut self) {
        self.session.sidebar_focused = true;
        self.sync_nav_index();
    }

    fn sync_nav_index(&mut self) {
        if let Some(i) = NAV_ITEMS.iter().position(|(s, _, _)| *s == self.session.screen) {
            self.session.nav_index = i;
        }
    }

    /// jk/arrows/page keys scroll a page-style screen. True if consumed.
    pub(crate) fn scroll_main(&mut self, key: &str) -> bool {
        let s = &mut self.session.main_scroll;
        match key {
            "UP" => *s = s.saturating_sub(1),
            "DOWN" => *s += 1,
            "PGUP" => *s = s.saturating_sub(10),
            "PGDN" => *s += 10,
            "HOME" => *s = 0,
            "END" => *s = usize::MAX / 2,
            _ => return false,
        }
        true
    }

    // -----------------------------------------------------------------
    // Top-level key dispatch
    // -----------------------------------------------------------------

    fn process_key(&mut self, key: String) {
        // [keys] remaps apply only where a key is a command, never while
        // typing text.
        let typing = self.session.cmd_active
            || self.session.confirm.is_some()
            || self.session.input.is_some()
            || self.session.picker.is_some()
            || self.session.search_active
            || self.session.help_open
            || (self.session.screen == Screen::Shell && !self.session.sidebar_focused)
            || (self.session.screen == Screen::Ros && !self.session.sidebar_focused && self.ros_pane.typing())
            || (self.session.screen == Screen::Parameters && self.session.param_edit.is_some());
        let key = match self.settings.keys.get(&key) {
            Some(mapped) if !typing && mapped.is_empty() => return,
            Some(mapped) if !typing => mapped.clone(),
            _ => key,
        };
        let before = self.session.screen;
        self.dispatch_key(key);
        // A search belongs to the list it was typed on.
        if self.session.screen != before && !self.session.search_active {
            self.session.search_query.clear();
        }
    }

    fn dispatch_key(&mut self, key: String) {
        if self.session.help_open {
            match normalize_vim_key(key).as_str() {
                "DOWN" => self.session.help_scroll += 1,
                "UP" => self.session.help_scroll = self.session.help_scroll.saturating_sub(1),
                "PGDN" => self.session.help_scroll += 10,
                "PGUP" => self.session.help_scroll = self.session.help_scroll.saturating_sub(10),
                _ => self.session.help_open = false,
            }
            return;
        }
        if self.session.picker.is_some() {
            if key == "CTRL_C" {
                self.quit();
            } else {
                self.process_picker(&key);
            }
            return;
        }
        if self.session.cmd_active {
            if key == "CTRL_C" {
                self.session.cmd_active = false;
            } else {
                self.handle_cmdline_key(&key);
            }
            return;
        }
        if self.session.confirm.is_some() || self.session.input.is_some() || self.session.search_active {
            if key == "CTRL_C" {
                self.quit();
            } else if self.session.confirm.is_some() {
                self.process_confirmation(&key);
            } else if self.session.input.is_some() {
                self.process_input(&key);
            } else {
                self.process_search(&key);
            }
            return;
        }

        // A committed shell swallows every key, Tab and letters included.
        if self.session.screen == Screen::Shell && !self.session.sidebar_focused {
            self.handle_shell_key(&key);
            return;
        }
        // So does a ROS pane prompt (filter, publish line, YES).
        if self.session.screen == Screen::Ros && !self.session.sidebar_focused && self.ros_pane.typing() {
            if key == "CTRL_C" {
                self.quit();
            } else {
                self.handle_ros_key(&key);
            }
            return;
        }

        if key == "CTRL_C" {
            self.quit();
            return;
        }

        let param_editing = self.session.screen == Screen::Parameters && self.session.param_edit.is_some();

        if key == ":" && !param_editing {
            self.open_cmdline();
            return;
        }
        if key == "A" && !param_editing && self.acknowledge_alerts() {
            return;
        }
        if key == "?" && !param_editing {
            self.session.help_open = true;
            self.session.help_scroll = 0;
            return;
        }

        if key == "TAB" {
            if self.session.sidebar_focused {
                self.session.sidebar_focused = false;
            } else {
                self.focus_sidebar();
            }
            return;
        }

        if self.session.sidebar_focused {
            self.handle_sidebar_key(&key);
            return;
        }

        if self.session.screen.searchable() && !param_editing {
            match key.as_str() {
                "/" => {
                    self.session.search_active = true;
                    return;
                }
                "n" => {
                    self.search_jump(1);
                    return;
                }
                "N" => {
                    self.search_jump(-1);
                    return;
                }
                _ => {}
            }
        }

        if key == "q" {
            let busy = {
                let st = state::lock(&self.shared);
                param_editing || st.dl_active || st.cal_active || self.session.jog_armed
            };
            if !busy {
                if !self.rec_guard_quit() {
                    self.quit();
                }
                return;
            }
        }

        // On the map j/k are jog keys while jog is armed - it normalises
        // them itself once jog is off. The payload screen tells j/k
        // (scroll) from the arrows (gimbal) itself.
        let raw_keys = matches!(self.session.screen, Screen::Map | Screen::Payload);
        let key = if param_editing || raw_keys { key } else { normalize_vim_key(key) };

        match self.session.screen {
            Screen::Map => self.handle_map_key(key),
            Screen::Payload => self.handle_payload_key(key),
            Screen::Host => self.handle_host_key(&key),
            Screen::Firmware => self.handle_firmware_key(&key),
            Screen::Parameters => self.handle_parameter_key(&key),
            Screen::Log => self.handle_log_key(&key),
            Screen::ModeSelect => self.handle_mode_key(&key),
            Screen::FlightLogs => self.handle_flight_log_key(&key),
            Screen::Review => self.handle_review_key(&key),
            Screen::Calibration => self.handle_calibration_key(&key),
            Screen::Record => self.handle_record_key(&key),
            Screen::Ros => self.handle_ros_key(&key),
            Screen::Dashboard => self.handle_dashboard_key(&key),
            screen => {
                // Control, About and the not-yet-ported screens: own hotkey
                // toggles back, 'r' re-requests streams on Control.
                if NAV_ITEMS.iter().any(|(s, _, hk)| *s == screen && hk.map(|c| c.to_string()) == Some(key.clone()))
                {
                    self.session.screen = Screen::Dashboard;
                } else if key == "ESC" {
                    self.focus_sidebar();
                } else if screen == Screen::Control && key == "r" {
                    self.configure_streams_async();
                    state::lock(&self.shared).info("Re-requested control / setpoint streams");
                } else if screen == Screen::About && (key == "LEFT" || key == "RIGHT") {
                    let step = if key == "LEFT" { -1 } else { 1 };
                    self.session.alert_audio = self.session.alert_audio.cycled(step);
                    crate::voice::warm(self.session.alert_audio.language());
                } else {
                    self.scroll_main(&key);
                }
            }
        }
    }

    fn handle_sidebar_key(&mut self, key: &str) {
        let n = NAV_ITEMS.len();
        match key {
            "ESC" => self.session.sidebar_focused = false,
            "UP" | "k" => {
                self.session.nav_index = (self.session.nav_index + n - 1) % n;
                self.session.screen = NAV_ITEMS[self.session.nav_index].0;
            }
            "DOWN" | "j" => {
                self.session.nav_index = (self.session.nav_index + 1) % n;
                self.session.screen = NAV_ITEMS[self.session.nav_index].0;
            }
            "ENTER" => {
                self.session.sidebar_focused = false;
                self.open_screen(NAV_ITEMS[self.session.nav_index].0);
            }
            "q" if !self.rec_guard_quit() => self.quit(),
            _ => {}
        }
    }

    fn handle_dashboard_key(&mut self, key: &str) {
        if let Some(screen) = Self::opener_for(key) {
            self.open_screen(screen);
            return;
        }
        if self.scroll_main(key) || self.handle_flight_command_key(key) {
            return;
        }
        if key == "ESC" {
            self.focus_sidebar();
        }
    }

    /// Every flight command the dashboard exposes; each goes through its
    /// own "type YES" confirmation.
    pub(crate) fn handle_flight_command_key(&mut self, key: &str) -> bool {
        match key {
            "a" | "d" => {
                let arm = key == "a";
                {
                    let mut st = state::lock(&self.shared);
                    if st.pending_arm.is_some() {
                        st.warn("ARM/DISARM command already pending");
                        return true;
                    }
                    if st.armed == arm {
                        st.warn(if arm {
                            "ARM ignored: vehicle already ARMED"
                        } else {
                            "DISARM ignored: vehicle already DISARMED"
                        });
                        return true;
                    }
                }
                if arm {
                    let checks = {
                        let st = state::lock(&self.shared);
                        crate::preflight::checks(&st, &crate::host::lock(&self.sys), &self.settings)
                    };
                    self.request_confirmation(
                        format!("ARM vehicle? Preflight: {} ([y] details). Type YES", crate::preflight::verdict_text(&checks)),
                        Action::Arm,
                    );
                } else {
                    self.request_confirmation("DISARM vehicle? Type YES", Action::Disarm);
                }
            }
            "h" => self.request_confirmation("HOLD vehicle? Type YES", Action::Hold),
            "T" => self.open_takeoff_input(),
            "L" => self.request_confirmation("LAND here? Type YES", Action::Land),
            "R" => self.request_confirmation("RETURN TO LAUNCH? Type YES", Action::Rtl),
            // Toggle: enter OFFBOARD, or leave it (to HOLD) if already in it.
            "F" => {
                if state::lock(&self.shared).mode == "OFFBOARD" {
                    self.request_confirmation("EXIT OFFBOARD (switch to HOLD)? Type YES", Action::Offboard(false));
                } else {
                    self.request_confirmation(
                        "Switch to OFFBOARD? PX4 rejects it unless setpoints are already streaming. Type YES",
                        Action::Offboard(true),
                    );
                }
            }
            "E" => self.request_confirmation("RESET EKF (ekf stop / ekf start)? Type YES", Action::EkfReset),
            "K" => self.request_confirmation(
                "KILL motors NOW? This force-stops motors immediately, even in flight - NOT the same as disarm. Type YES",
                Action::Kill,
            ),
            "H" => {
                if !state::lock(&self.shared).global_pos_valid {
                    state::lock(&self.shared).warn("Set home needs a GPS / global position");
                    return true;
                }
                self.request_confirmation("Set HOME to current position? Type YES", Action::SetHome);
            }
            "G" => self.open_fence_input(),
            _ => return false,
        }
        true
    }

    fn handle_mode_key(&mut self, key: &str) {
        match key {
            "m" => {
                self.session.screen = Screen::Dashboard;
                return;
            }
            "ESC" => {
                self.focus_sidebar();
                return;
            }
            "r" => {
                modes::request_available_modes(&self.link, &self.shared);
                return;
            }
            _ => {}
        }
        let options = modes::mode_options(&state::lock(&self.shared));
        if options.is_empty() {
            return;
        }
        let count = options.len();
        let i = &mut self.session.mode_index;
        *i %= count;
        match key {
            "UP" => *i = (*i + count - 1) % count,
            "DOWN" => *i = (*i + 1) % count,
            "PGUP" => *i = i.saturating_sub(MODE_PAGE_SIZE),
            "PGDN" => *i = (*i + MODE_PAGE_SIZE).min(count - 1),
            "HOME" => *i = 0,
            "END" => *i = count - 1,
            "ENTER" => {
                let option = options[*i].clone();
                self.session.screen = Screen::Dashboard;
                self.request_confirmation(format!("Set mode to {}? Type YES", option.label), Action::SetMode(option));
            }
            _ => {}
        }
    }

    fn handle_log_key(&mut self, key: &str) {
        let total = state::lock(&self.shared).events.len();
        let page = self.session.log_page.max(1);
        let maximum = total.saturating_sub(page);
        let s = &mut self.session.log_scroll;
        match key {
            "g" => self.session.screen = Screen::Dashboard,
            "ESC" => self.focus_sidebar(),
            "c" => {
                let mut st = state::lock(&self.shared);
                st.events.clear();
                st.info("Event log cleared");
            }
            "UP" => *s = s.saturating_sub(1),
            "DOWN" => *s += 1,
            "PGUP" => *s = s.saturating_sub(page),
            "PGDN" => *s += page,
            "HOME" => *s = 0,
            "END" => *s = maximum,
            _ => {}
        }
        self.session.log_scroll = self.session.log_scroll.min(maximum);
    }

    fn handle_calibration_key(&mut self, key: &str) {
        let active = state::lock(&self.shared).cal_active;
        if key == "r" {
            self.configure_streams_async();
            let port = self.settings.port;
            state::lock(&self.shared).info(format!("Re-requested STATUSTEXT / EVENT / streams on port {port}"));
            return;
        }
        if active {
            if key == "ESC" || key == "x" {
                calibration::cancel_calibration(&self.link, &self.shared);
            }
            return;
        }
        let prompt = match key {
            "s" => {
                self.session.screen = Screen::Dashboard;
                return;
            }
            "ESC" => {
                self.focus_sidebar();
                return;
            }
            "g" => ("gyro", "Calibrate GYRO? Keep the vehicle completely still. Type YES"),
            "a" => ("accel", "Calibrate ACCEL? You must place the vehicle on all 6 sides when prompted. Type YES"),
            "l" => ("level", "Calibrate LEVEL HORIZON? Set the vehicle level and still. Type YES"),
            "c" => ("mag", "Calibrate COMPASS? You must rotate the vehicle about all axes when prompted. Type YES"),
            "b" => ("baro", "Calibrate BAROMETER? Keep the vehicle still. Type YES"),
            _ => {
                self.scroll_main(key);
                return;
            }
        };
        self.request_confirmation(prompt.1, Action::Calibrate(prompt.0));
    }

    /// The command line is edited locally and sent on ENTER (see
    /// lineedit.rs for why); PGUP/PGDN scroll the output.
    fn handle_shell_key(&mut self, key: &str) {
        let input = &mut self.session.shell_input;
        match key {
            // The NSH session stays open in the background.
            "ESC" => self.focus_sidebar(),
            "CTRL_C" => {
                input.clear();
                shell::send_shell_raw(&self.link, b"\x03");
            }
            "ENTER" => {
                let line = input.submit();
                shell::send_command(&self.link, &mut state::lock(&self.shared), &line);
                self.session.shell_follow = true;
            }
            "BACKSPACE" => input.backspace(),
            "DELETE" => input.delete(),
            "LEFT" => input.left(),
            "RIGHT" => input.right(),
            "HOME" | "CTRL_A" => input.home(),
            "END" | "CTRL_E" => input.end(),
            "UP" => input.history_prev(),
            "DOWN" => input.history_next(),
            "CTRL_L" => state::lock(&self.shared).shell_lines.clear(),
            // shell_scroll is an offset from the bottom (<= 0).
            "PGUP" => {
                if self.session.shell_follow {
                    self.session.shell_scroll = 0;
                }
                self.session.shell_scroll -= 10;
                self.session.shell_follow = false;
            }
            "PGDN" => {
                self.session.shell_scroll += 10;
                if self.session.shell_scroll >= 0 {
                    self.session.shell_follow = true;
                }
            }
            k if is_text(k) => {
                input.insert(k);
                self.session.shell_follow = true;
            }
            _ => {}
        }
    }

    fn handle_flight_log_key(&mut self, key: &str) {
        let mut st = state::lock(&self.shared);
        let count = st.flight_logs.len();

        if st.dl_active {
            if key == "ESC" || key == "x" {
                flightlog::cancel_download(&mut st);
            }
            return;
        }
        if crate::jobs::running(&self.jobs) && matches!(key, "ESC" | "x") {
            drop(st);
            crate::jobs::cancel(&self.jobs, &self.shared);
            return;
        }

        if key == "x" && self.log_batch.busy() {
            drop(st);
            self.clear_log_batch();
            return;
        }

        let i = &mut self.session.flight_log_index;
        match key {
            "l" => self.session.screen = Screen::Dashboard,
            "ESC" => {
                drop(st);
                self.focus_sidebar();
            }
            "r" => {
                let allow = self.settings.allow_log_download_while_armed;
                flightlog::request_flight_logs(&self.link, &mut st, allow);
                self.session.flight_log_index = 0;
                self.log_batch.selected.clear();
            }
            " " => {
                drop(st);
                self.toggle_log_selection();
            }
            "*" => {
                drop(st);
                self.toggle_all_logs();
            }
            "d" | "DELETE" if count > 0 => {
                drop(st);
                self.confirm_delete_local_logs();
            }
            "E" => {
                drop(st);
                self.confirm_erase_vehicle_logs();
            }
            "u" if !self.log_batch.selected.is_empty() => {
                drop(st);
                self.upload_marked_logs();
            }
            // Without marks these act on the last *completed* download, not
            // the cursor row: the point is to inspect a log already pulled
            // off the vehicle.
            "u" | "a" => {
                let path = (st.dl_status == "COMPLETE" && std::path::Path::new(&st.dl_path).is_file()).then(|| st.dl_path.clone());
                drop(st);
                self.upload_or_analyze(key == "u", path);
            }
            "v" => {
                let path = (st.dl_status == "COMPLETE" && std::path::Path::new(&st.dl_path).is_file()).then(|| st.dl_path.clone());
                drop(st);
                self.review_last_download(path);
            }
            "UP" if count > 0 => *i = (*i + count - 1) % count,
            "DOWN" if count > 0 => *i = (*i + 1) % count,
            "PGUP" => *i = i.saturating_sub(10),
            "PGDN" if count > 0 => *i = (*i + 10).min(count - 1),
            "HOME" => *i = 0,
            "END" if count > 0 => *i = count - 1,
            "ENTER" if count > 0 => {
                drop(st);
                self.download_logs();
            }
            _ => {}
        }
    }

    fn handle_parameter_key(&mut self, key: &str) {
        if let Some((name, buffer)) = self.session.param_edit.as_mut() {
            match key {
                "ESC" => self.session.param_edit = None,
                "BACKSPACE" => {
                    buffer.pop();
                }
                "ENTER" => {
                    let (name, buffer) = (name.clone(), buffer.clone());
                    self.submit_parameter_edit(&name, &buffer);
                }
                k if is_text(k)
                    && buffer.chars().count() < 64 => {
                        buffer.push_str(k);
                    }
                _ => {}
            }
            return;
        }

        let count = {
            let st = state::lock(&self.shared);
            params::visible_parameters(&st, self.session.param_changed_only).len()
        };
        let page = self.session.param_page.max(1);
        let i = &mut self.session.param_index;
        match key {
            "p" => self.session.screen = Screen::Dashboard,
            "ESC" => self.focus_sidebar(),
            "UP" if count > 0 => *i = (*i + count - 1) % count,
            "DOWN" if count > 0 => *i = (*i + 1) % count,
            "PGUP" => *i = i.saturating_sub(page),
            "PGDN" if count > 0 => *i = (*i + page).min(count - 1),
            "HOME" => *i = 0,
            "END" if count > 0 => *i = count - 1,
            "ENTER" => self.start_parameter_edit(),
            "v" => {
                self.session.param_changed_only = !self.session.param_changed_only;
                self.session.param_index = 0;
            }
            "r" => {
                params::request_parameters(&self.link, &mut state::lock(&self.shared));
                self.session.param_index = 0;
            }
            "b" => self.request_confirmation("REBOOT PX4? Vehicle will restart. Type YES", Action::Reboot),
            "D" => self.request_file(
                format!("Diff parameter file against the vehicle (typed: or two files A B; relative to {}):", self.settings.param_dir),
                InputKind::ParamDiff,
            ),
            "s" => {
                {
                    let mut st = state::lock(&self.shared);
                    if !st.parameters_complete {
                        st.warn("Save: wait for the full parameter list ([r] to request it)");
                        return;
                    }
                }
                let default = self.default_param_file();
                self.request_input(format!("Save parameters to (blank = {default}):"), InputKind::ParamSave);
            }
            "l" => {
                let mut st = state::lock(&self.shared);
                if !st.parameters_complete {
                    st.warn("Load: wait for the full parameter list ([r] to request it)");
                    return;
                }
                if params::param_load_active(&st) {
                    st.warn("A parameter load is already running");
                    return;
                }
                drop(st);
                self.request_file(
                    format!("Load parameters from (.params / NAME VALUE / NAME: VALUE yaml; relative to {}):", self.settings.param_dir),
                    InputKind::ParamLoad,
                );
            }
            _ => {}
        }
    }

    fn default_param_file(&self) -> String {
        let (sysid, _) = self.link.target();
        format!(
            "{}/params_sys{sysid}_{}.params",
            self.settings.param_dir.trim_end_matches('/'),
            chrono::Local::now().format("%Y%m%d_%H%M%S")
        )
    }

    /// `~/` expanded; a bare file name goes in --param-dir.
    pub(crate) fn resolve_param_path(&self, text: &str) -> std::path::PathBuf {
        let text = text.trim();
        if let Some(rest) = text.strip_prefix("~/") {
            return std::path::Path::new(&std::env::var("HOME").unwrap_or_default()).join(rest);
        }
        let path = std::path::PathBuf::from(text);
        if path.is_absolute() || text.starts_with("./") || text.starts_with("../") || path.exists() {
            path
        } else {
            std::path::Path::new(&self.settings.param_dir).join(path)
        }
    }

    pub(crate) fn param_save_submit(&mut self, text: &str) {
        let path = if text.trim().is_empty() {
            std::path::PathBuf::from(self.default_param_file())
        } else {
            self.resolve_param_path(text)
        };
        let target = self.link.target();
        let mut st = state::lock(&self.shared);
        match params::save_parameters(&st, &path, target) {
            Ok(n) => st.info(format!("Saved {n} parameters to {}", path.display())),
            Err(e) => st.error(format!("Parameter save failed: {e}")),
        }
    }

    pub(crate) fn param_load_submit(&mut self, text: &str) {
        if text.trim().is_empty() {
            return;
        }
        let path = self.resolve_param_path(text);
        let contents = match std::fs::read_to_string(&path) {
            Ok(c) => c,
            Err(e) => {
                state::lock(&self.shared).error(format!("Parameter load failed: {}: {e}", path.display()));
                return;
            }
        };
        let entries = params::parse_param_file(&contents);
        let plan = {
            let st = state::lock(&self.shared);
            params::plan_parameter_load(&st, &entries)
        };
        let file = path.file_name().unwrap_or_default().to_string_lossy().to_string();
        let mut st = state::lock(&self.shared);
        if entries.is_empty() {
            st.warn(format!("{file}: no NAME/value lines found"));
            return;
        }
        if !plan.unknown.is_empty() {
            st.warn(format!("{file}: not on this vehicle, skipped: {}", plan.unknown.join(" ")));
        }
        if !plan.invalid.is_empty() {
            st.warn(format!("{file}: invalid value for the param type, skipped: {}", plan.invalid.join(" ")));
        }
        if plan.changes.is_empty() {
            st.info(format!("{file}: all {} parameter(s) already match - nothing to set", plan.unchanged));
            return;
        }
        for (name, value) in &plan.changes {
            let old = st.parameters.get(name).map(params::format_value).unwrap_or_default();
            st.info(format!("  {name}: {old} -> {}", params::fmt_g(*value, 9)));
        }
        drop(st);
        let n = plan.changes.len();
        self.request_confirmation(
            format!(
                "Load {file}: set {n} changed parameter(s) ({} unchanged, {} skipped - see event log [g])? Type YES",
                plan.unchanged,
                plan.unknown.len() + plan.invalid.len()
            ),
            Action::LoadParams(plan.changes),
        );
    }

    fn start_parameter_edit(&mut self) {
        let mut st = state::lock(&self.shared);
        let visible = params::visible_parameters(&st, self.session.param_changed_only);
        if visible.is_empty() {
            return;
        }
        let p = visible[self.session.param_index.min(visible.len() - 1)];
        if params::param_load_active(&st) {
            st.warn("Wait for the running parameter load to finish");
            return;
        }
        if p.pending {
            let name = p.name.clone();
            st.warn(format!("{name} is already waiting for PX4 confirmation"));
            return;
        }
        self.session.param_edit = Some((p.name.clone(), params::format_value(p)));
    }

    pub(crate) fn submit_parameter_edit(&mut self, name: &str, buffer: &str) {
        let parsed = {
            let mut st = state::lock(&self.shared);
            let Some(p) = st.parameters.get(name) else {
                st.error(format!("Parameter disappeared: {name}"));
                self.session.param_edit = None;
                return;
            };
            match params::parse_value(buffer, p) {
                Ok(v) => v,
                Err(e) => {
                    st.error(format!("Invalid value for {name}: {e}"));
                    return;
                }
            }
        };
        self.session.param_edit = None;
        self.request_confirmation(
            format!("Set {name} to {}? Type YES", params::fmt_g(parsed, 12)),
            Action::SetParam(name.to_string(), parsed),
        );
    }
}

impl App {
    /// Where the [w] pane's relative names go: the configured / environment
    /// namespace (`[record] namespace`, `--namespace`, UAV_NAME...), else /.
    pub(crate) fn ros_targets(&self) -> Vec<crate::rospane::Target> {
        let configured = self.rec.cfg.namespace.trim().trim_matches('/');
        let ns = if configured.is_empty() { crate::record::env_namespace() } else { Some(configured.to_string()) };
        vec![crate::rospane::Target { label: "this vehicle".into(), ns }]
    }

    fn ros_pane_tick(&mut self) {
        self.ros_pane.poll();
        let new = crate::rospane::take_new_feedback(&self.ros_console, &mut self.ros_feedback_seen);
        if new.is_empty() {
            return;
        }
        let mut st = state::lock(&self.shared);
        for f in new {
            match f.ok {
                Some(false) => st.warn(format!("ROS {}", f.text)),
                _ => st.command(format!("ROS {}", f.text)),
            }
        }
    }

    fn handle_ros_key(&mut self, key: &str) {
        let targets = self.ros_targets();
        if self.ros_pane.key(key, &self.ros_console, &targets) {
            return;
        }
        match key {
            "w" => self.session.screen = Screen::Dashboard,
            "ESC" => self.focus_sidebar(),
            _ => {}
        }
    }
}

pub(crate) fn send_goto(link: &Link, st: &mut State, target: GotoTarget) -> bool {
    match target {
        GotoTarget::Body(f, r, d, y) => crate::mav::guided::goto_body(link, st, f, r, d, y, false),
        GotoTarget::Local(n, e, d, y) => crate::mav::guided::goto_local(link, st, n, e, d, y),
        GotoTarget::Global(la, lo, a, y) => crate::mav::guided::goto_global(link, st, la, lo, a, y),
        GotoTarget::Home(y) => crate::mav::guided::goto_home(link, st, y),
    }
}

/// The per-vehicle periodic work, shared with the fleet view: stream setup
/// on lock, request / upload timeouts, health latches and the trend
/// samples. Caller holds the state lock.
pub(crate) fn service_vehicle(link: &Arc<Link>, st: &mut State, settings: &Settings) {
    let t = now();
    // First lock (or a heartbeat recovery): announce ourselves and ask
    // for streams. Paced, so it runs on a helper thread.
    if st.vehicle_locked && !st.streams_configured {
        st.streams_configured = true;
        let link = link.clone();
        std::thread::spawn(move || {
            commands::send_gcs_heartbeat(&link);
            commands::configure_streams(&link);
            commands::request_estimator_params(&link);
        });
    }

    commands::check_pending_arm(st);
    params::check_parameter_request(st);
    params::check_pending_parameter(st);
    params::process_parameter_load(link, st);
    modes::check_available_modes_request(st);
    flightlog::check_flight_log_list(link, st);
    calibration::check_calibration(st);
    crate::mav::guided::check_fence_upload(st);
    crate::mav::mission::check_mission_upload(st);
    crate::mav::payload::check_actuator_timers(link, st);
    update_health(st, settings.battery_low, settings.battery_critical);
    if t - st.trends.last_sample >= 1.0 && st.vehicle_locked {
        st.trends.last_sample = t;
        let fresh = |last: f64, v: f64| if last > 0.0 && t - last < TELEMETRY_TIMEOUT { v } else { f64::NAN };
        let battery = if st.battery >= 0.0 { st.battery } else { f64::NAN };
        let altitude = fresh(st.last_local_pos, -st.local_z);
        let vibration = fresh(st.last_vibration, st.vibration_x.max(st.vibration_y).max(st.vibration_z));
        let rx = st.rx_rate;
        st.trends.sample(battery, altitude, vibration, rx);
    }
}

/// Latch link / telemetry / battery health and log only the transitions.
fn update_health(st: &mut State, battery_low: f64, battery_critical: f64) {
    let t = now();

    let heartbeat_stale = st.last_heartbeat > 0.0 && t - st.last_heartbeat > HEARTBEAT_TIMEOUT;
    if heartbeat_stale && !st.heartbeat_timeout_active {
        st.heartbeat_timeout_active = true;
        st.connected = false;
        st.alert("PX4 HEARTBEAT TIMEOUT - link lost");
    } else if !heartbeat_stale && st.heartbeat_timeout_active {
        st.heartbeat_timeout_active = false;
        st.connected = true;
        // PX4 may have rebooted: re-request streams on the next tick.
        st.streams_configured = false;
        st.info("PX4 HEARTBEAT recovered");
    }

    type Flag = fn(&mut State) -> &mut bool;
    let checks: [(Flag, f64, &str); 4] = [
        (|s| &mut s.position_timeout_active, st.last_position, "Position"),
        (|s| &mut s.gps_timeout_active, st.last_gps, "GPS"),
        (|s| &mut s.ekf_timeout_active, st.last_ekf, "EKF"),
        (|s| &mut s.rc_timeout_active, st.last_rc, "RC"),
    ];
    for (flag, last, name) in checks {
        let bad = last > 0.0 && t - last > TELEMETRY_TIMEOUT;
        let active = flag(st);
        if bad && !*active {
            *active = true;
            st.warn(format!("{name} telemetry timeout"));
        } else if !bad && *active {
            *active = false;
            st.info(format!("{name} telemetry recovered"));
        }
    }

    if !st.last_preflight_fail.is_empty() && t - st.last_preflight_fail_time > PREFLIGHT_FAIL_TIMEOUT {
        st.last_preflight_fail.clear();
        st.info("PREARM check cleared (PX4 stopped reporting it)");
    }

    // EKF: a red verdict always, a degraded one only in the air.
    let (verdict, color) = crate::ui::dashboard::ekf_summary(st.ekf_flags, st.est_is_estimator_status, &st.ekf_status);
    let bad = color == crate::ui::RED || (st.armed && color == crate::ui::YELLOW && verdict != "INITIALIZING");
    if bad && verdict != st.ekf_alert_verdict {
        st.alert(format!("EKF: {verdict}"));
        st.ekf_alert_verdict = verdict;
    } else if !bad && !st.ekf_alert_verdict.is_empty() {
        st.ekf_alert_verdict.clear();
        st.info(format!("EKF: {verdict}"));
    }

    if st.battery >= 0.0 {
        let battery = st.battery;
        if battery <= battery_critical {
            if !st.battery_critical_active {
                st.battery_critical_active = true;
                st.failsafe(format!("CRITICAL BATTERY: {battery:.0}%"));
            }
        } else if st.battery_critical_active {
            st.battery_critical_active = false;
            st.info("Battery recovered above critical threshold");
        }

        if battery <= battery_low && battery > battery_critical {
            if !st.battery_low_active {
                st.battery_low_active = true;
                st.warn(format!("LOW BATTERY: {battery:.0}%"));
            }
        } else if st.battery_low_active {
            st.battery_low_active = false;
            st.info("Battery recovered above low threshold");
        }
    }
}

/// Which remembered browser directory a file prompt starts from.
fn picker_group(kind: InputKind) -> &'static str {
    match kind {
        InputKind::Kml => "kml",
        InputKind::ReviewLog => "ulog",
        _ => "params",
    }
}

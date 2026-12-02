//! The `?` popup: the keys of the screen underneath, then the global ones.

use ratatui::Frame;
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Modifier, Style};
use ratatui::text::{Line, Span};
use ratatui::widgets::{Block, BorderType, Clear, Paragraph};

use super::{GREEN, base_style};
use crate::app::Screen;

type Keys = &'static [(&'static str, &'static str)];

const FLIGHT: Keys = &[
    ("a / d", "arm / disarm"),
    ("T / L / R / h", "takeoff / land / RTL / hold"),
    ("F", "offboard on / off"),
    ("K", "kill (flight termination)"),
    ("H / G / E", "set home / geofence action / EKF reset"),
];

const GLOBAL: Keys = &[
    (":", "command line (:help lists the commands)"),
    ("?", "this help"),
    ("A", "acknowledge the alert banner"),
    ("TAB / ESC", "focus the panel list"),
    ("j k / Ctrl-D Ctrl-U", "scroll / page"),
    ("q / Ctrl-C", "quit"),
];

fn screen_keys(screen: Screen) -> (Keys, bool) {
    // (keys, whether the flight commands work here too)
    let keys: Keys = match screen {
        Screen::Dashboard => &[
            ("m", "flight modes"),
            ("n", "mission map"),
            ("p", "parameters"),
            ("c / r", "control setpoints / RC, wind, outputs"),
            ("o", "payload: gimbal, camera, gripper, winch, actuators"),
            ("s", "sensor calibration"),
            ("l", "flight logs"),
            ("v", "flight review: plot a .ulg"),
            ("g", "event log"),
            ("t", "NSH shell"),
            ("u", "USB / network"),
            ("f", "flash firmware"),
            ("e", "record: tlog, tmux panes, rosbag, screen, markers"),
            ("w", "ROS: rosout, publish std_msgs, call std_srvs"),
            ("y", "preflight go / no-go"),
        ],
        Screen::Map => &[
            ("g", "goto: rel  10 0 -2 · local  l 5 -3 -10 · global  g lat lon alt · home  h"),
            ("x", "arm keyboard jog"),
            ("  k j / a d", "jog: forward, back / left, right"),
            ("  w s / h l", "jog: up, down / yaw"),
            ("  [ / ]", "jog: halve / double the step"),
            ("o / O", "browse for a .kml / QGC .plan / upload its fence"),
            ("M", "upload the .plan mission to PX4"),
            ("W / C", "fly KML waypoints / lawnmower coverage"),
            ("P", "publish position as NavSatFix"),
            ("i / I", "satellite snapshot (drawn under the map) / hide-show it"),
            ("p", "export the flown path: satellite PNG + KML + JSON"),
            ("arrows", "pan"),
            ("+ / - / 0", "zoom in / out / reset"),
            ("u / f", "follow vehicle / fit to KML"),
            ("v / V / < >", "plan · 3D · 3D chase view / tilt 30-45-60° / rotate 45°"),
            ("t / c", "trail on/off / clear trail"),
            ("r", "re-request streams"),
            ("n", "back"),
        ],
        Screen::ModeSelect => &[("↑↓ / j k", "select"), ("ENTER", "set mode"), ("r", "re-request modes"), ("/ n N", "search"), ("m", "back")],
        Screen::Parameters => &[
            ("ENTER", "edit the selected parameter"),
            ("v", "all / changed from default"),
            ("r", "reload from PX4"),
            ("s / l", "save to / load from a file"),
            ("D", "diff a saved file against the vehicle"),
            ("b", "reboot PX4"),
            ("/ n N", "search"),
            ("p", "back"),
        ],
        Screen::Log => &[("↑↓ PGUP PGDN", "scroll"), ("c", "clear"), ("/ n N", "search"), ("g", "back")],
        Screen::Review => &[
            ("ENTER", "plot the selected log (list) / enlarge the plot"),
            ("o", "browse for any .ulg"),
            ("r", "rescan the log folder (list)"),
            ("[ ] / 1-9", "previous / next page, page by number"),
            ("j k / ↑ ↓", "focus a plot"),
            ("h l / ← →", "move the tracker (H L: ten times further)"),
            ("+ - / 0", "zoom in / out around the tracker, whole log"),
            ("< >", "pan the time window"),
            ("n N", "tracker to the next / previous log message"),
            ("m", "message list"),
            ("x", "close the log"),
            ("v", "back"),
        ],
        Screen::FlightLogs => &[
            ("SPACE", "mark / unmark a log"),
            ("*", "mark all / clear the marks"),
            ("ENTER", "download the marked logs (or the cursor row)"),
            ("u", "upload the marked logs (downloading first), else the last download"),
            ("d / DEL", "delete the local copies of the marked logs (or the cursor row)"),
            ("E", "erase ALL logs on the vehicle (LOG_ERASE)"),
            ("a", "ecl_ekf check of the last download"),
            ("v", "plot the last download in FLIGHT REVIEW"),
            ("r", "refresh the list"),
            ("x / ESC", "cancel a transfer; x also drops the queue"),
            ("/ n N", "search"),
            ("l", "back"),
        ],
        Screen::Shell => &[
            ("ENTER", "run"),
            ("↑↓", "history"),
            ("PGUP / PGDN", "scroll"),
            ("Ctrl-C", "interrupt"),
            ("Ctrl-L", "clear"),
            ("ESC", "back to the panel list (shell stays open)"),
        ],
        Screen::Host => &[("i", "speed test"), ("u", "back")],
        Screen::Control => &[("r", "re-request streams"), ("c", "back")],
        Screen::Payload => &[
            ("← → / ↑ ↓", "gimbal yaw / pitch by one step"),
            ("[ / ]", "halve / double the step"),
            ("0 / N", "gimbal center / point straight down"),
            ("Y", "yaw follows the vehicle / locked to North"),
            ("I", "region of interest: lat lon [alt], or none"),
            ("c", "take gimbal control (automatic on the first command)"),
            ("p / i / v", "photo / interval capture / video start-stop"),
            ("g / w", "gripper / winch (type YES)"),
            ("s", "Actuator Set N to a value, optionally for N seconds (type YES)"),
            ("r", "re-request gimbal / camera / winch status"),
            ("j k", "scroll"),
            ("o", "back"),
        ],
        Screen::Calibration => &[
            ("g / a / l", "gyro / accel / level horizon"),
            ("c / b", "compass / baro"),
            ("x / ESC", "cancel a running calibration"),
            ("r", "re-request streams"),
            ("s", "back"),
        ],
        Screen::Firmware => &[("↑↓", "firmware file"), ("←→", "serial port"), ("ENTER", "flash"), ("r", "refresh"), ("f", "back")],
        Screen::Preflight => &[("y", "back")],
        Screen::Record => &[
            ("R", "record all: open a run (<dir>/<date>_<time>/), start every included recorder"),
            ("S", "stop all"),
            ("F", "finish: stop, parameters, manifest.json + summary.md, name the run"),
            ("j k / ENTER", "select / start-stop one recorder"),
            ("i / SPACE", "include / leave out a recorder from R"),
            ("1-9 / M", "quick marker / marker with a note (label: note)"),
            ("V", "start / stop the screen recording"),
            ("p", "download the newest PX4 log into <run>/px4/"),
            ("u / x", "upload it to Flight Review / cancel"),
            ("E / Y", "rename the run / copy its path"),
            ("e", "back"),
        ],
        Screen::Ros => &[
            ("j k / PGUP PGDN", "scroll /rosout (pauses it) · G / END follow again"),
            ("/", "filter: space-separated case-insensitive regex/text words on node + message; shows lines matching any word, !word hides (e.g. nav ctrl !debug)"),
            ("L", "minimum level: DEBUG INFO WARN ERROR FATAL"),
            ("v", "only lines from this vehicle's namespace"),
            ("c", "clear the log"),
            ("[ ]", "select an action"),
            ("ENTER", "send it (asks for the value if it has none)"),
            ("t / f", "publish true / false (Bool topic) or call SetBool"),
            ("p", "publish: TOPIC [TYPE] VALUE   (bool int32 float64 string empty, pkg/msg/T + JSON)"),
            ("s", "call: SERVICE [TYPE] [ARG]   (trigger setbool empty; no type: Trigger, or SetBool for true/false)"),
            ("l", "browse the topics / services in the graph; ENTER adds one as an action"),
            ("x", "remove a session action"),
            ("", "relative names go under the namespace, /absolute ones are used as is"),
            ("", "[ros] confirm = false skips the YES; presets: [[ros.action]] in lazypx4.toml"),
            ("w", "back"),
        ],
        Screen::About => &[("← →", "alert sound: mute, ring, or a spoken language")],
    };
    (keys, matches!(screen, Screen::Dashboard | Screen::Map))
}

fn section(lines: &mut Vec<Line<'static>>, title: &str, keys: Keys) {
    if keys.is_empty() {
        return;
    }
    lines.push(Line::styled(format!(" {title}"), Style::new().fg(GREEN).add_modifier(Modifier::BOLD)));
    for (k, what) in keys {
        lines.push(Line::from(vec![
            Span::styled(format!("   {k:<22}"), Style::new().add_modifier(Modifier::BOLD)),
            Span::raw(what.to_string()),
        ]));
    }
    lines.push(Line::raw(""));
}

pub fn lines(screen: Screen) -> Vec<Line<'static>> {
    let (keys, flight) = screen_keys(screen);
    let mut lines = Vec::new();
    section(&mut lines, screen.title(), keys);
    if flight {
        section(&mut lines, "FLIGHT (type YES to confirm)", FLIGHT);
    }
    section(&mut lines, "EVERYWHERE", GLOBAL);
    lines
}

/// Centered over `area`; `scroll` is clamped here.
pub fn draw(frame: &mut Frame, area: Rect, screen: Screen, scroll: &mut usize) {
    let lines = lines(screen);
    let width = 84.min(area.width.saturating_sub(4));
    let height = (lines.len() as u16 + 2).min(area.height.saturating_sub(2));
    let [_, mid, _] = Layout::horizontal([Constraint::Fill(1), Constraint::Length(width), Constraint::Fill(1)]).areas(area);
    let [_, popup, _] = Layout::vertical([Constraint::Fill(1), Constraint::Length(height), Constraint::Fill(1)]).areas(mid);
    let visible = height.saturating_sub(2) as usize;
    *scroll = (*scroll).min(lines.len().saturating_sub(visible));
    let more = if lines.len() > visible { " j/k scroll ·" } else { "" };
    frame.render_widget(Clear, popup);
    frame.render_widget(
        Paragraph::new(lines).style(base_style()).scroll((*scroll as u16, 0)).block(
            Block::bordered()
                .border_type(BorderType::Rounded)
                .border_style(Style::new().fg(GREEN))
                .title(" KEYS ")
                .title_bottom(Line::from(format!("{more} any key closes ")).right_aligned()),
        ),
        popup,
    );
}

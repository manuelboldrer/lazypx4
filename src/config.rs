//! Tunables, protocol constants and lookup tables.
//!
//! Nothing in here talks to MAVLink or touches shared state. Values the
//! command line can override live on [`Settings`]; everything else is a fixed
//! constant. Mirrors `lazypx4/config.py`.

use std::time::Duration;

/// User-overridable settings, populated once at start-up (see `main.rs`).
#[derive(Debug, Clone)]
pub struct Settings {
    /// UDP port to listen on for the PX4 MAVLink connection.
    pub port: u16,
    /// Directory downloaded `.ulg` flight logs are written to.
    pub log_dir: String,
    /// Optional PX4 `parameters.json` - enables the "changed from default"
    /// view and replaces the bundled parameter descriptions.
    pub param_defaults_file: Option<String>,
    /// Default directory for [s] saved / [l] loaded parameter files.
    pub param_dir: String,
    /// Refuse to start a flight-log transfer while armed unless set.
    pub allow_log_download_while_armed: bool,
    /// Directory satellite-image snapshots are written to.
    pub map_dir: String,
    /// Filesystem whose usage the dashboard HOST line shows.
    pub disk_path: String,
    /// Directory scanned for .px4 files on the flash-firmware screen.
    pub firmware_dir: String,
    /// px_uploader.py / ecl_ekf live here.
    pub tools_dir: String,
    /// [f] over a companion UART (ttyTHS* / ttyAMA*): bootloader baud, and
    /// the flight-stack baud(s) px_uploader tries its own reboot at.
    pub flash_baud_bootloader: u32,
    pub flash_baud_flightstack: String,
    /// Flight Review v2 server [u] uploads .ulg logs to.
    pub ulog_upload_server: String,
    /// .kml to load as the map overlay at start-up (like pressing [o]).
    pub kml_path: Option<String>,
    /// Follow /clock for the dashboard's ROS clock (`--features ros`).
    #[cfg_attr(not(feature = "ros"), allow(dead_code))]
    pub use_sim_time: bool,
    /// [w] ROS pane: confirm publishes / calls, and the preset actions.
    pub ros_confirm: bool,
    pub ros_actions: Vec<crate::rospane::ActionCfg>,
    /// Battery % thresholds for the yellow warning / red failsafe colour.
    pub battery_low: f64,
    pub battery_critical: f64,
    /// `:` command-line aliases: name -> command it expands to.
    pub aliases: std::collections::BTreeMap<String, String>,
    /// Directory the session .tlog goes to; None = don't record.
    pub tlog_dir: Option<String>,
    /// `--replay FILE` at this speed instead of listening on UDP.
    pub replay: Option<(String, f64)>,
    /// The KEY PARAMETERS panel: columns of (heading, parameter names).
    pub key_params: KeyParamColumns,
    /// Key remaps (pressed key -> key it acts as; "" disables the key).
    pub keys: std::collections::BTreeMap<String, String>,
    /// Ring the terminal bell on an alert (tmux flags the window).
    pub alert_bell: bool,
    /// Played on an alert: "beep", a sound file, or "" (terminal bell only).
    pub alert_sound: String,
    /// How many times the alert sound repeats.
    pub alert_repeat: u32,
    /// The [e] RECORD pane's settings ([record]).
    pub record: crate::record::RecordConfig,
    /// The lazypx4.toml that was loaded, if any.
    pub config_path: Option<String>,
}

/// `lazypx4.toml`. Every field is optional; a command-line flag beats the
/// file, the file beats the built-in default.
#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FileConfig {
    pub link: LinkFile,
    pub paths: PathsFile,
    pub ros: RosFile,
    pub safety: SafetyFile,
    pub alerts: AlertsFile,
    pub fleet: FleetFile,
    pub upload: UploadFile,
    pub flash: FlashFile,
    /// The [e] RECORD pane.
    pub record: crate::record::RecordConfig,
    /// heading -> parameter names, in file order.
    pub key_params: Option<toml::Table>,
    pub keys: std::collections::BTreeMap<String, String>,
    pub aliases: std::collections::BTreeMap<String, String>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LinkFile {
    pub port: Option<u16>,
    /// Record every session to a .tlog (default false; --tlog turns it on).
    pub record_tlog: Option<bool>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PathsFile {
    pub log_dir: Option<String>,
    pub param_dir: Option<String>,
    pub param_defaults: Option<String>,
    pub map_dir: Option<String>,
    pub firmware_dir: Option<String>,
    pub tools_dir: Option<String>,
    pub disk_path: Option<String>,
    pub kml: Option<String>,
    pub tlog_dir: Option<String>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RosFile {
    pub use_sim_time: Option<bool>,
    /// The [w] ROS pane asks "type YES" before a publish / call.
    pub confirm: Option<bool>,
    /// The [w] ROS pane's preset publishes / service calls.
    pub action: Vec<crate::rospane::ActionCfg>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SafetyFile {
    pub allow_log_download_while_armed: Option<bool>,
    pub battery_low: Option<f64>,
    pub battery_critical: Option<f64>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct UploadFile {
    /// Flight Review v2 base URL ([u] posts to `<server>/api/upload`).
    pub server: Option<String>,
}

/// [f] flashing over a companion UART instead of USB.
#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FlashFile {
    /// Baud the FC bootloader listens at on its serial interface.
    pub baud_bootloader: Option<u32>,
    /// Comma-separated MAVLink baud(s) of that UART, for px_uploader's reboot.
    pub baud_flightstack: Option<String>,
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct AlertsFile {
    pub bell: Option<bool>,
    pub sound: Option<String>,
    pub repeat: Option<u32>,
}

pub use crate::record::RecordConfig;

pub const DEFAULT_ALERT_REPEAT: u32 = 5;
/// Pixhawk 6X (FMUv6X) bootloader: UART5 = TELEM2 at 1.5 Mbaud.
pub const DEFAULT_FLASH_BAUD_BOOTLOADER: u32 = 1_500_000;
pub const DEFAULT_FLASH_BAUD_FLIGHTSTACK: &str = "57600,921600";

/// KEY PARAMETERS panel columns of (heading, parameter names).
pub type KeyParamColumns = Vec<Vec<(String, Vec<String>)>>;

/// The built-in KEY PARAMETERS layout, owned.
pub fn default_key_params() -> KeyParamColumns {
    KEY_PARAMETER_COLUMNS
        .iter()
        .map(|col| col.iter().map(|(h, names)| (h.to_string(), names.iter().map(|n| n.to_string()).collect())).collect())
        .collect()
}

/// `[key_params]` groups, split into two columns of about equal height.
pub fn key_params_from_table(table: &toml::Table) -> Result<KeyParamColumns, String> {
    let mut groups = Vec::new();
    for (heading, value) in table {
        let names = value
            .as_array()
            .and_then(|a| a.iter().map(|v| v.as_str().map(|s| s.to_uppercase())).collect::<Option<Vec<_>>>())
            .ok_or_else(|| format!("key_params.{heading}: expected a list of parameter names"))?;
        groups.push((heading.to_uppercase(), names));
    }
    // Each group costs its rows plus a heading and a spacer.
    let total: usize = groups.iter().map(|(_, n)| n.len() + 2).sum();
    let mut columns = vec![Vec::new(), Vec::new()];
    let mut used = 0;
    for g in groups {
        let col = usize::from(used >= total.div_ceil(2) && !columns[0].is_empty());
        used += g.1.len() + 2;
        columns[col].push(g);
    }
    columns.retain(|c| !c.is_empty());
    Ok(columns)
}

#[derive(Debug, Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FleetFile {
    /// Ports `--fleet` (without a list) watches.
    pub ports: Vec<u16>,
}

pub const CONFIG_FILE_NAME: &str = "lazypx4.toml";

/// `--config`, else `./lazypx4.toml`, else the one in the checkout the
/// binary was built from (like the Tools/ lookup). An explicit `--config`
/// must exist; the implicit ones are optional.
pub fn load_file_config(explicit: Option<&str>) -> Result<(FileConfig, Option<String>), String> {
    let path = match explicit {
        Some(p) => Some(p.to_string()),
        None => [CONFIG_FILE_NAME.to_string(), format!("{}/{CONFIG_FILE_NAME}", env!("CARGO_MANIFEST_DIR"))]
            .into_iter()
            .find(|p| std::path::Path::new(p).is_file()),
    };
    let Some(path) = path else { return Ok((FileConfig::default(), None)) };
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{path}: {e}"))?;
    let config: FileConfig = toml::from_str(&text).map_err(|e| format!("{path}: {e}"))?;
    Ok((config, Some(path)))
}

pub const HEARTBEAT_TIMEOUT: f64 = 5.0;
pub const TELEMETRY_TIMEOUT: f64 = 5.0;

/// A "Preflight Fail" / "PREARM" STATUSTEXT is latched onto the dashboard.
/// PX4 re-broadcasts it (~1 Hz) while the check is still failing, so if none
/// has repeated within this long the banner clears.
pub const PREFLIGHT_FAIL_TIMEOUT: f64 = 5.0;

pub const FRAME_PERIOD: Duration = Duration::from_millis(100);

pub const MIN_TERMINAL_COLS: u16 = 60;
pub const MIN_TERMINAL_ROWS: u16 = 16;

pub const ARM_CONFIRM_TIMEOUT: f64 = 5.0;

pub const MAX_LOG_EVENTS: usize = 500;
pub const MAX_ALERTS: usize = 20;

/// Sparkline history, one sample a second.
pub const TREND_SAMPLES: usize = 240;

/// A mode change this long after our last command counts as "not
/// commanded from lazypx4".
pub const MODE_CHANGE_COMMAND_WINDOW: f64 = 5.0;

pub const DEFAULT_BATTERY_LOW: f64 = 30.0;
pub const DEFAULT_BATTERY_CRITICAL: f64 = 15.0;

// Dashboard health-colour thresholds: (GOOD, OK).
pub const GPS_HDOP_GOOD: f64 = 1.5;
pub const GPS_HDOP_OK: f64 = 3.0;
pub const GPS_SATS_GOOD: f64 = 15.0;
pub const GPS_SATS_OK: f64 = 10.0;
pub const POS_ACC_GOOD: f64 = 1.0;
pub const POS_ACC_OK: f64 = 3.0;
pub const RC_SIGNAL_GOOD: f64 = 70.0;
pub const RC_SIGNAL_OK: f64 = 30.0;
pub const RANGEFINDER_SIGNAL_GOOD: f64 = 70.0;
pub const RANGEFINDER_SIGNAL_OK: f64 = 30.0;
pub const RX_RATE_GOOD: f64 = 20.0;
pub const RX_RATE_OK: f64 = 5.0;
pub const VIBRATION_GOOD: f64 = 15.0;
pub const VIBRATION_OK: f64 = 30.0;

pub const RC_PWM_MIN: i32 = 1000;
pub const RC_PWM_CENTER: i32 = 1500;
pub const RC_PWM_MAX: i32 = 2000;
pub const RC_PWM_DISPLAY_MIN: i32 = 800;
pub const RC_PWM_DISPLAY_MAX: i32 = 2200;

/// DISTANCE_SENSOR orientation for a straight-down sensor
/// (MAV_SENSOR_ROTATION_PITCH_270) - the one PX4 fuses for HAGL.
pub const DISTANCE_SENSOR_ORIENTATION_DOWN: i32 = 25;

// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------

pub const PARAM_REQUEST_TIMEOUT: f64 = 15.0;
pub const PARAM_SET_TIMEOUT: f64 = 3.0;
pub const PARAM_VALUE_EPSILON: f64 = 1e-6;

/// The KEY PARAMETERS panel at the top of the parameter screen.
pub const KEY_PARAMETER_COLUMNS: &[&[(&str, &[&str])]] = &[
    &[
        (
            "FLIGHT",
            &["MIS_TAKEOFF_ALT", "RTL_RETURN_ALT", "MPC_XY_CRUISE", "MPC_XY_VEL_MAX", "MPC_LAND_SPEED"],
        ),
        ("FAILSAFE", &["GF_ACTION", "NAV_DLL_ACT", "NAV_RCL_ACT", "COM_LOW_BAT_ACT"]),
    ],
    &[
        (
            "ESTIMATOR",
            &[
                "EKF2_HGT_REF", "EKF2_RNG_CTRL", "EKF2_OF_CTRL", "EKF2_RNG_NOISE",
                "EKF2_GPS_CTRL", "EKF2_GPS_CHECK", "EKF2_BARO_CTRL", "EKF2_MAG_TYPE",
            ],
        ),
        ("ROS 2 / DDS", &["UXRCE_DDS_DOM_ID", "UXRCE_DDS_KEY", "UXRCE_DDS_NS_IDX"]),
    ],
];

pub fn param_type_name(t: u8) -> String {
    match t {
        1 => "UINT8".into(),
        2 => "INT8".into(),
        3 => "UINT16".into(),
        4 => "INT16".into(),
        5 => "UINT32".into(),
        6 => "INT32".into(),
        7 => "UINT64".into(),
        8 => "INT64".into(),
        9 => "REAL32".into(),
        10 => "REAL64".into(),
        _ => format!("TYPE_{t}"),
    }
}

// ---------------------------------------------------------------------------
// Flight modes (Standard Modes Protocol)
// ---------------------------------------------------------------------------

pub const MAVLINK_MSG_ID_AVAILABLE_MODES: f32 = 435.0;
pub const AVAILABLE_MODES_TIMEOUT: f64 = 5.0;
pub const MODE_PAGE_SIZE: usize = 18;

// ---------------------------------------------------------------------------
// MAVLink shell / flight logs
// ---------------------------------------------------------------------------

pub const SHELL_MAX_LINES: usize = 1000;

pub const LOG_LIST_TIMEOUT: f64 = 5.0;
pub const LOG_LIST_QUIET_PERIOD: f64 = 0.60;
pub const LOG_CHUNK_SIZE: usize = 90;
/// Bytes asked for per LOG_REQUEST_DATA. Large, so PX4 streams without
/// waiting on a round-trip every few packets.
pub const LOG_REQUEST_SIZE: u32 = 1 << 20;
/// Wait for the first packet after a request (PX4 may be opening the file).
pub const LOG_CHUNK_TIMEOUT: f64 = 5.0;
/// Silence mid-stream after which the missing tail is re-requested.
pub const LOG_STALL_TIMEOUT: f64 = 0.3;
/// Consecutive requests without progress before giving up.
pub const LOG_CHUNK_RETRIES: u32 = 5;

pub const POSITION_TRAIL_MIN_SPACING_M: f64 = 0.2;
pub const POSITION_TRAIL_MAXLEN: usize = 1000;
/// The GPS track kept for the [p] path export (~20 km at 1 m spacing).
pub const GLOBAL_TRACK_MIN_SPACING_M: f64 = 1.0;
pub const GLOBAL_TRACK_MAXLEN: usize = 20000;

// ---------------------------------------------------------------------------
// Estimation / sensor stream setup
// ---------------------------------------------------------------------------

/// (message id, interval in microseconds) requested at connect.
pub const STREAM_MESSAGE_INTERVALS: &[(u32, u32)] = &[
    (2, 1_000_000),  // SYSTEM_TIME                1 Hz
    (30, 100_000),   // ATTITUDE                  10 Hz
    (32, 100_000),   // LOCAL_POSITION_NED        10 Hz
    (33, 200_000),   // GLOBAL_POSITION_INT        5 Hz
    (24, 200_000),   // GPS_RAW_INT                5 Hz
    (124, 500_000),  // GPS2_RAW                   2 Hz
    (127, 500_000),  // GPS_RTK                    2 Hz
    (128, 1_000_000), // GPS2_RTK                  1 Hz
    (29, 500_000),   // SCALED_PRESSURE            2 Hz
    (74, 200_000),   // VFR_HUD                    5 Hz
    (132, 200_000),  // DISTANCE_SENSOR            5 Hz
    (141, 200_000),  // ALTITUDE                   5 Hz
    (230, 400_000),  // ESTIMATOR_STATUS         2.5 Hz
    (62, 200_000),   // NAV_CONTROLLER_OUTPUT      5 Hz
    (83, 200_000),   // ATTITUDE_TARGET            5 Hz
    (85, 200_000),   // POSITION_TARGET_LOCAL_NED  5 Hz
    (241, 500_000),  // VIBRATION                  2 Hz
    (231, 1_000_000), // WIND_COV                  1 Hz
    (36, 200_000),   // SERVO_OUTPUT_RAW           5 Hz
    (162, 1_000_000), // FENCE_STATUS              1 Hz
];

/// Delay between the ~25 commands of `configure_streams`, so they don't
/// saturate a low-baud serial link behind the companion computer.
pub const CONFIGURE_STREAMS_PACING: Duration = Duration::from_millis(20);

// ---------------------------------------------------------------------------
// Payload ([o])
// ---------------------------------------------------------------------------

/// Asked for when the payload screen opens (rejected by a vehicle without
/// that payload, which is fine).
pub const PAYLOAD_MESSAGE_INTERVALS: &[(u32, u32)] = &[
    (285, 200_000),   // GIMBAL_DEVICE_ATTITUDE_STATUS  5 Hz
    (281, 1_000_000), // GIMBAL_MANAGER_STATUS          1 Hz
    (9005, 1_000_000), // WINCH_STATUS                  1 Hz
];
/// Arrow-key gimbal step: default and the [ / ] limits, degrees.
pub const GIMBAL_STEP_DEG: f64 = 5.0;
pub const GIMBAL_STEP_MIN_DEG: f64 = 1.0;
pub const GIMBAL_STEP_MAX_DEG: f64 = 45.0;
/// Re-send DO_GIMBAL_MANAGER_CONFIGURE at most this often while the
/// manager doesn't report us in control.
pub const GIMBAL_CONTROL_RETRY_S: f64 = 2.0;
/// CAMERA_CAPTURE_STATUS request period while the payload screen is open.
pub const CAMERA_STATUS_POLL_S: f64 = 2.0;
/// Longest `actuator N VALUE SECONDS` hold.
pub const ACTUATOR_TIMER_MAX_S: f64 = 3600.0;
/// A timed actuator's return command is repeated this often, this many
/// times, until PX4 acknowledges it.
pub const ACTUATOR_REVERT_RETRY_S: f64 = 1.0;
pub const ACTUATOR_REVERT_TRIES: u32 = 10;

pub const ESTIMATOR_PARAM_NAMES: &[&str] = &[
    "EKF2_HGT_REF",
    "EKF2_GPS_CTRL",
    "EKF2_BARO_CTRL",
    "EKF2_RNG_CTRL",
    "EKF2_EV_CTRL",
    "EKF2_OF_CTRL",
    "EKF2_AGP_CTRL",
    "EKF2_MAG_TYPE",
    "EKF2_MIN_RNG",
    "EKF2_RNG_A_HMAX",
];

pub fn ekf2_hgt_ref_name(v: i64) -> String {
    match v {
        0 => "BARO".into(),
        1 => "GPS".into(),
        2 => "RANGE".into(),
        3 => "EXT VISION".into(),
        _ => v.to_string(),
    }
}

// ---------------------------------------------------------------------------
// Geofence (GF_ACTION parameter)
// ---------------------------------------------------------------------------

pub fn gf_action_name(v: i64) -> &'static str {
    match v {
        0 => "NONE (disabled)",
        1 => "WARNING",
        2 => "HOLD",
        3 => "RETURN",
        4 => "TERMINATE",
        _ => "?",
    }
}

pub fn gf_action_from_letter(s: &str) -> Option<i64> {
    match s {
        "n" => Some(0),
        "w" => Some(1),
        "h" => Some(2),
        "r" => Some(3),
        "t" => Some(4),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Sensor calibration (MAV_CMD_PREFLIGHT_CALIBRATION)
// ---------------------------------------------------------------------------

pub fn calibration_params(kind: &str) -> Option<[f32; 7]> {
    Some(match kind {
        "gyro" => [1., 0., 0., 0., 0., 0., 0.],
        "mag" => [0., 1., 0., 0., 0., 0., 0.],
        "baro" => [0., 0., 1., 0., 0., 0., 0.],
        "accel" => [0., 0., 0., 0., 1., 0., 0.],
        "level" => [0., 0., 0., 0., 2., 0., 0.],
        _ => return None,
    })
}

pub fn calibration_label(kind: &str) -> &str {
    match kind {
        "gyro" => "gyroscope",
        "mag" => "magnetometer / compass",
        "baro" => "barometer",
        "accel" => "accelerometer",
        "level" => "level horizon",
        other => other,
    }
}

// ---------------------------------------------------------------------------
// COMMAND_ACK / GPS / EKF display tables
// ---------------------------------------------------------------------------

pub fn command_name(id: u32) -> String {
    match id {
        11 => "SET_MODE".into(),
        20 => "NAV_RETURN_TO_LAUNCH".into(),
        21 => "NAV_LAND".into(),
        22 => "NAV_TAKEOFF".into(),
        176 => "DO_SET_MODE".into(),
        179 => "DO_SET_HOME".into(),
        185 => "FLIGHT_TERMINATION".into(),
        187 => "DO_SET_ACTUATOR".into(),
        192 => "DO_REPOSITION".into(),
        193 => "DO_PAUSE_CONTINUE".into(),
        195 => "DO_SET_ROI_LOCATION".into(),
        197 => "DO_SET_ROI_NONE".into(),
        203 => "DO_DIGICAM_CONTROL".into(),
        211 => "DO_GRIPPER".into(),
        214 => "DO_SET_CAM_TRIGG_INTERVAL".into(),
        241 => "PREFLIGHT_CALIBRATION".into(),
        246 => "PREFLIGHT_REBOOT_SHUTDOWN".into(),
        262 => "DO_SET_STANDARD_MODE".into(),
        400 => "COMPONENT_ARM_DISARM".into(),
        511 => "SET_MESSAGE_INTERVAL".into(),
        512 => "REQUEST_MESSAGE".into(),
        1000 => "DO_GIMBAL_MANAGER_PITCHYAW".into(),
        1001 => "DO_GIMBAL_MANAGER_CONFIGURE".into(),
        2000 => "IMAGE_START_CAPTURE".into(),
        2001 => "IMAGE_STOP_CAPTURE".into(),
        2003 => "DO_TRIGGER_CONTROL".into(),
        2500 => "VIDEO_START_CAPTURE".into(),
        2501 => "VIDEO_STOP_CAPTURE".into(),
        42600 => "DO_WINCH".into(),
        _ => format!("COMMAND_{id}"),
    }
}

pub fn ack_name(result: u32) -> String {
    match result {
        0 => "ACCEPTED".into(),
        1 => "TEMPORARILY_REJECTED".into(),
        2 => "DENIED".into(),
        3 => "UNSUPPORTED".into(),
        4 => "FAILED".into(),
        5 => "IN_PROGRESS".into(),
        6 => "CANCELLED".into(),
        _ => format!("RESULT_{result}"),
    }
}

pub fn gps_fix_name(fix: i32) -> String {
    match fix {
        0 => "NO GPS".into(),
        1 => "NO FIX".into(),
        2 => "2D FIX".into(),
        3 => "3D FIX".into(),
        4 => "DGPS".into(),
        5 => "RTK FLOAT".into(),
        6 => "RTK FIXED".into(),
        7 => "STATIC".into(),
        8 => "PPP".into(),
        _ => format!("FIX {fix}"),
    }
}

pub fn distance_orientation_name(o: i32) -> String {
    match o {
        o if o < 0 => "?".into(),
        0 => "forward".into(),
        24 => "up".into(),
        25 => "down".into(),
        o => format!("rot {o}"),
    }
}

/// SYS_STATUS sensor bits relevant to a pre-flight arming check.
pub const SYS_STATUS_SENSOR_LABELS: &[(u32, &str)] = &[
    (1, "GYRO"),
    (2, "ACCEL"),
    (4, "MAG"),
    (8, "BARO"),
    (32, "GPS"),
    (64, "OPT_FLOW"),
    (1024, "RATE_CTRL"),
    (2048, "ATT_CTRL"),
    (4096, "YAW_POS"),
    (8192, "ALT_CTRL"),
    (16384, "POS_CTRL"),
    (32768, "MOTORS"),
    (65536, "RC"),
    (33554432, "BATTERY"),
];

pub fn firmware_version_type_name(v: u32) -> &'static str {
    match v {
        0 => "dev",
        64 => "alpha",
        128 => "beta",
        192 => "rc",
        255 => "release",
        _ => "?",
    }
}

pub fn pos_target_frame_name(f: u32) -> String {
    match f {
        1 => "LOCAL_NED".into(),
        7 => "LOCAL_OFFSET_NED".into(),
        8 => "BODY_NED".into(),
        9 => "BODY_OFFSET_NED".into(),
        20 => "LOCAL_FRD".into(),
        21 => "LOCAL_FLU".into(),
        _ => format!("FRAME {f}"),
    }
}

// ---------------------------------------------------------------------------
// Mission map, jog, waypoint queue, fence upload, satellite snapshot
// ---------------------------------------------------------------------------

/// Manual zoom cap, also bounding how far loaded KML geometry can push the
/// view (a shared Google Earth export can hold far-away unrelated sites).
pub const MAP_RANGE_MAX_M: f64 = 5000.0;

pub const JOG_STEP_M: f64 = 1.0;
pub const JOG_STEP_MIN_M: f64 = 0.25;
pub const JOG_STEP_MAX_M: f64 = 10.0;
pub const JOG_YAW_STEP_DEG: f64 = 15.0;
/// Minimum spacing between nudges, so a held key doesn't flood the link.
pub const JOG_MIN_INTERVAL: f64 = 0.12;

pub const WP_QUEUE_ARRIVAL_M: f64 = 1.0;
pub const WP_QUEUE_POLL_S: f64 = 0.5;
pub const WP_QUEUE_LEG_TIMEOUT_S: f64 = 120.0;
pub const WP_QUEUE_YAW_TOLERANCE_DEG: f64 = 8.0;
pub const WP_QUEUE_ROTATE_TIMEOUT_S: f64 = 20.0;

pub const FENCE_UPLOAD_TIMEOUT: f64 = 15.0;

pub const MAP_IMAGE_SIZE: u32 = 1024;
pub const MAP_IMAGE_MIN_SPAN_M: f64 = 120.0;
pub const MAP_IMAGE_PAD: f64 = 1.8;
pub const MAP_DOWNLOAD_TIMEOUT_S: u64 = 25;
/// The [p] path export: a bigger image (long paths), and a time gap that
/// splits the track into separate segments (reconnect, GPS dropout).
pub const PATH_IMAGE_SIZE: u32 = 2048;
pub const PATH_TRACK_GAP_S: f64 = 30.0;
/// Track points per vehicle drawn as the fleet map's trail.
pub const FLEET_MAP_TRAIL_POINTS: usize = 1500;


pub const WIFI_SIGNAL_GOOD: f64 = 60.0;
pub const WIFI_SIGNAL_OK: f64 = 30.0;

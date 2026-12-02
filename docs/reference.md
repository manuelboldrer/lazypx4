# lazypx4 reference

Full list of keys, commands and options. Press `?` inside lazypx4 to see the keys for the current screen.

## Keys (single vehicle)

| Key | Screen / action |
|-----|-----------------|
| (home) | Dashboard — GPS/RTK, EKF health, position, home/fence, RC, host & services |
| `a` / `d` | Arm / disarm |
| `T` / `L` / `R` / `h` | Takeoff / land / RTL / hold |
| `F` / `K` | Offboard on/off / kill (flight termination) |
| `H` / `G` / `E` | Set home / geofence action (`GF_ACTION`) / EKF reset |
| `y` | Preflight go / no-go — see below |
| `m` | Flight modes (legacy + PX4 v1.15+ Standard Modes) |
| `n` | Mission map — see below |
| `c` / `r` | Control setpoints / RC channels, wind, actuator outputs |
| `o` | Payload — gimbal, camera, gripper / winch, actuators — see below |
| `p` | Parameters — browse, search, edit, decoded values, key-parameter panel, `s` save / `l` load / `D` diff a param file |
| `s` | Sensor calibration |
| `l` | Flight logs — download `.ulg`, upload to flight review, `ecl_ekf` check, `v` review the last download |
| `v` | Flight review — plot a `.ulg` — see below |
| `g` | Event log |
| `t` | MAVLink shell (NuttShell) |
| `f` | Flash firmware (`px_uploader.py`) |
| `u` | USB / network check |
| `e` | Record — tlog, tmux panes, rosbag, screen, markers — see below |
| `:` | Command line — see below |
| `?` | Keys for the current screen |
| `A` | Acknowledge the alert banner |

Every state-changing action asks for a `type YES` confirmation. lazypx4 never
force-arms.

### Alerts

Link loss, critical battery, an EKF fault, any PX4 failsafe and an in-air
mode change that lazypx4 didn't command raise a flashing banner and ring
the terminal bell, so tmux flags the window even when you're looking at
another pane, and beep five times (`[alerts] sound` takes a sound file instead,
`""` for the bell only; `repeat` sets the count). `A` acknowledges.

The About screen picks the alert sound with `←` `→`, for this run: Mute (no
bell, sound or voice; the banner still flashes), Ring (the default; Mute if
`[alerts] bell = false`), or Italian, British, American or Dutch, which ring
once and then say what happened, fast. Fleet view always rings.

Speech uses [Piper](https://github.com/OHF-Voice/piper1-gpl) neural voices:
`uv tool install piper-tts`, then put `it_IT-paola-medium`, `en_GB-alba-medium`,
`en_US-lessac-medium` and `nl_NL-ronnie-medium` (`.onnx` and `.onnx.json`, from
[piper-voices](https://huggingface.co/rhasspy/piper-voices)) in
`~/.local/share/lazypx4/voices`. Without them it falls back to `spd-say`
(speech-dispatcher).

### Preflight (`y`)

One screen, one verdict (GO / GO with warnings / NO-GO): link, PX4's own
arming check, sensor health, calibration, GPS / RTK, EKF, home, battery,
vibration, RC, geofence, disk, CPU, DDS agent / Zenoh and rosbag. The `a`
confirmation shows the same verdict. The dashboard also has sparklines
of battery, altitude, vibration and link rate.

### Command line (`:`)

Vim-style: `TAB` completes commands, mode names, parameter names and file
paths; `↑`/`↓` walk the history; `:help` lists everything in the event log.
Flight commands still ask for `type YES`.

| Command | |
|---------|--|
| `:arm` `:disarm` `:land` `:rtl` `:hold` `:kill` | Same as the hotkeys |
| `:takeoff 5` · `:mode posctl` · `:offboard on` | Flight commands with arguments |
| `:goto l 5 -3 -10` · `:wp seq` · `:cover 5 90` · `:fence upload` | Map commands without opening the map |
| `:set MPC_XY_VEL_MAX 3` · `:get GF_ACTION` · `:param save` / `load FILE` | Parameters |
| `:nsh top once` | Run a line in the PX4 NSH shell |
| `:diff saved.params` · `:diff a.params b.params` | Parameter differences, vs the vehicle or between files |
| `:mission upload` · `:ack` · `:tlog` · `:replay speed 4` | Mission, alerts, recording, replay |
| `:gimbal -30 20` · `:gimbal nadir` · `:gimbal roi LAT LON [ALT]` · `:gimbal lock on` | Aim the gimbal |
| `:photo` · `:photo 2 10` · `:photo stop` · `:video` | Photo, interval capture (every 2 s, 10 images), video toggle |
| `:grip grab` · `:winch deliver` · `:actuator 2 0.5` · `:actuator 2 1 10 -1` | Gripper, winch, Peripheral via Actuator Set — optionally for 10 s, then -1 (type YES) |
| `:!cmd` · `:sh` | Run a command / open `$SHELL` on this computer |

`:!` and `:sh` leave the TUI while the command runs. lazypx4 keeps
sending its heartbeat and reading telemetry in the meantime, and asks for
`type YES` first if the vehicle is armed.

### Mission map (`n`)

Scale plan view with trail, home, EKF vs GNSS position and an altitude
cross-check. Flight keys work here too.

| Key | |
|-----|--|
| `g` | Goto — relative `10 0 -2`, local NED `l 5 -3 -10`, global `g lat lon alt`, or `h [yaw]` back over home (the takeoff position) at the current altitude |
| `x` | Keyboard jog (`k`/`j`/`a`/`d` move, `w`/`s` up/down, `h`/`l` yaw, `[`/`]` step) |
| `o` / `O` | Load a `.kml` or QGC `.plan` (fence + waypoints) / upload the fence to PX4 |
| `M` | Upload the loaded `.plan` mission to PX4 (`:mode mission` flies it) |
| `W` / `C` | Fly KML waypoints (`3`, `seq`, `rand 8`) / lawnmower coverage (`5 90`) |
| `i` / `I` | Download a satellite snapshot (saved, and drawn under the map grid: full resolution on kitty / Ghostty / WezTerm, half-blocks elsewhere or with `LAZYPX4_GRAPHICS=off`) / hide-show it |
| `p` | Export the flown path: a 2048 px satellite image framing the vehicle's recorded GPS track (one sample per metre, kept from start-up, not cleared by `c`), annotated with the path, start / end / home, the loaded KML / `.plan` overlay, a legend (length, duration, AMSL altitude range) and a scale bar. Saved to `--map-dir` as `px4_path_<time>.png` + `_raw.png`, a `.kml` (the 3D track at absolute altitude split at >30 s gaps, start / end / home placemarks with an info balloon, the overlay, the image as a hidden ground overlay) and a `.json` sidecar; the image also becomes the map background |
| arrows, `+`/`-`, `0`, `u`, `f` | Pan, zoom, reset, follow vehicle, fit to KML |
| `v`, `V`, `<`/`>` | Cycle plan / tilted 3D / 3D chase (behind the vehicle, follows it) view; tilt 30-45-60°; rotate the 3D camera 45°. In 3D the KML fence, waypoints, path, home and trail lie on a ground grid; the vehicle stands on a stalk over its ground shadow `×` |

### ROS (`w`)

Needs a ROS 2 build (`install/install.sh --ros`). The pane has its own node,
named `lazypx4_console_<pid>`, and three parts: actions, results and `/rosout`
(or the topic list / an echo in its place).

| Key | |
|-----|--|
| `j` / `k`, `PGUP` / `PGDN`, `G` | Scroll `/rosout` (pauses it) / follow again |
| `/` | Filter: case-insensitive regex (or plain text) on node + message; `!text` hides the matches |
| `L` / `v` / `c` | Minimum level (DEBUG … FATAL) / only this vehicle's namespace / clear |
| `[` / `]`, `ENTER` | Select an action / send it (asks for a value if it has none) |
| `t` / `f` | `true` / `false` to the selected `Bool` topic or `SetBool` service |
| `p` | Publish: `TOPIC [TYPE] VALUE`, e.g. `cmd/enable bool true`, `/speed float64 2.5`, `/note string hi`, `/ping empty`, `/x geometry_msgs/msg/Point {"x": 1}` (no type: taken from the graph) |
| `s` | Call: `SERVICE [TYPE] [ARG]`, e.g. `start` (Trigger), `arm true` (SetBool), `/reset empty`, `/x pkg/srv/T {...}` |
| `l` | Browse the topics / services in the graph (std_msgs / std_srvs; `a` all types); `ENTER` adds one as an action |
| `e` | Echo a topic: lists every topic in the graph (`/` filters, `ENTER` echoes). Also `e` on a topic in the `l` browser. The echo shows the latest message like `ros2 topic echo` (long arrays cut to 16 items), the message count, rate and age; `j` / `k`, `PGUP` / `PGDN` scroll, `p` pauses, `e` goes back |
| `x` | Remove a session action |

Short types are `bool`, `int8` to `int64`, `uint8` to `uint64`, `float32`,
`float64`, `string` and `empty` for topics, and `trigger`, `setbool` and
`empty` for services. A full `pkg/msg/Type` / `pkg/srv/Type` with a JSON
value works for any type the build generated bindings for.

Relative names go under the vehicle namespace: `[record] namespace` /
`--namespace` / `UAV_NAME` in the full UI, `uav_<sys>` per vehicle in the
fleet. `/absolute` names are used as they are. Each send asks for `YES`
unless `[ros] confirm = false` is set (or `confirm = false` on the action).
Presets live in `lazypx4.toml`:

```toml
[[ros.action]]
name = "enable"
topic = "cmd/enable"        # relative: /<ns>/cmd/enable
type = "bool"               # no value: t / f send true / false

[[ros.action]]
name = "start mission"
service = "start_mission"
type = "trigger"
confirm = false
```

A service that has not answered within 5 s is reported. A brand-new
publisher waits up to 1.5 s for its subscribers to be discovered before
sending.

### Payload (`o`)

Gimbal and camera commands act at once; the gripper, winch and actuators
ask for `YES`.

| Key | |
|-----|--|
| arrows, `[` / `]` | Gimbal pitch / yaw by one step, halve / double the step |
| `0` / `N` / `Y` | Center / point straight down / yaw follows the vehicle or locks to North |
| `I` / `c` | Region of interest (`lat lon [alt]`, or `none`) / take gimbal control |
| `p` / `i` / `v` | Photo / interval capture / video start-stop |
| `g` / `w` / `s` | Gripper / winch / Peripheral via Actuator Set N |

- **Gimbal** — Gimbal Protocol v2 through PX4's gimbal manager
  (`MNT_MODE_IN` = MAVLink gimbal v2). lazypx4 claims primary control on the
  first command.
- **Camera** — a MAVLink camera component (heartbeat) gets the Camera
  Protocol v2 commands; without one, stills and interval capture go through
  PX4's `camera_trigger` (`TRIG_MODE`, `TRIG_INTERFACE`). Video needs a
  MAVLink camera.
- **Gripper** — `MAV_CMD_DO_GRIPPER`, handled by PX4's `payload_deliverer`.
- **Winch** — `MAV_CMD_DO_WINCH` goes to a MAVLink winch component; PX4 has
  no winch driver of its own.
- **Actuators** — `MAV_CMD_DO_SET_ACTUATOR` drives the outputs assigned to
  "Peripheral via Actuator Set 1-6" in PX4's actuator setup. `N VALUE SECONDS
  [THEN]` holds VALUE for SECONDS, then sets THEN (default: the value lazypx4
  last set, else -1). PX4 has no timed set, so lazypx4 sends the second
  command itself and repeats it until PX4 acknowledges it — keep lazypx4
  running and the link up until it has.

### Flight review (`v`)

Plots a PX4 `.ulg` inside lazypx4: the Flight Review pages of
[lazyjagg](../../lazyjagg) (overview, failsafe flags, attitude, rates,
position, velocity, control, sensors, spectra, EV / estimator / innovations,
tracking errors, actuators, link, IMU, motors, battery, environment,
system), drawn in braille so they work over SSH and in tmux. A page or plot
only appears if the log has data for it.

The screen lists the `.ulg` files in the log directory (`--log-dir`, where
`l` downloads go), newest first; `ENTER` loads one, `o` browses for any
other file. On FLIGHT LOGS, `v` opens the last completed download directly.
Logs load in the background, telemetry keeps flowing.

| Key | |
|---|---|
| `[` `]` / `PGUP` `PGDN` · `1`-`9` | Previous / next page · page by number |
| `j` `k` / `↑` `↓` · `ENTER` / `z` | Focus a plot · enlarge it |
| `h` `l` / `←` `→` · `H` `L` | Tracker by 1% / 10% of the window; legends show values there |
| `+` `-` · `0` | Zoom around the tracker · whole log |
| `<` `>` | Pan the window |
| `n` `N` · `m` | Tracker to the next / previous log message (failsafe flags and mode changes included) · message list |
| `o` · `x` · `v` | Open another log · close it · back |

## Recording, replay and fleets

### Record (`e`)

lazyrec in a single pane. `R` opens a run, `<dir>/<date>_<time>_<namespace>/`
(default `~/logs`), and starts every recorder marked `[x]`. The namespace is
the UAV's (`uav_1`): `--namespace`, else `[record] namespace`, else
`$UAV_NAME` / `$PX4_UXRCE_DDS_NS`, else `uav_<system id>`. It also names
the tlog, `system_<namespace>.csv` and the saved parameters.

| Recorder | Output | |
|---|---|---|
| mavlink tlog | `mavlink/<namespace>.tlog` | written from lazypx4's own link, both directions; no extra mavlink-router endpoint needed |
| tmux panes | `tmux/window-N_<name>_pane-M.txt` | scrollback + live output of every pane (lazypx4's own pane is skipped); panes opened mid-run are picked up too |
| rosbag | `rosbag/bag/` | `ros2 bag record -a` minus `rosbag_exclude` and `rosbag_exclude_topics` (pick them with `t`); alert if the bag stops growing |
| system | `system_<namespace>.csv` | host CPU / RAM / disk + vehicle link, arm state, mode, battery, altitude, position, GPS, once a second |
| ping | `net/ping_<name>.log` | one per `ping` entry; alert after 5 lost replies in a row |
| screen | `screen/screen_<time>.mkv` | wf-recorder (sway / wlroots) or ffmpeg x11grab; `V` toggles it |
| your own | `<name>.log` | each `[[record.command]]`; optional alert regex |

| Key | |
|-----|--|
| `R` / `S` | Record all (new run if none is open) / stop all |
| `F` | Finish: stop, `px4/<namespace>_params_end.txt`, `manifest.json` + `summary.md`, then name the run (`<run>_<name>`) |
| `j` `k` / `ENTER` / `i` | Select / start-stop one recorder / include it in `R` |
| `1`–`9` / `M` | Quick marker (`[record] markers`) / marker with a note (`label: note`) -> `markers.csv`, `notes.md` |
| `p` / `u` | Download the newest PX4 log into `<run>/px4/` / upload it to Flight Review (link saved to `flight_review_link.txt`) |
| `E` / `Y` | Rename the run / copy its path |
| `t` | Rosbag topics: every topic `ros2 topic list` shows, `[x]` recorded, `[ ]` left out, `[-]` left out by a `rosbag_exclude` pattern. `SPACE` toggles one, `a` clears the excludes, `r` re-lists, `t` / `ESC` back. Applies from the next rosbag start (ENTER twice on rosbag restarts it); put them in `rosbag_exclude_topics` to keep them |

Arming, disarming, mode changes and alerts are also added as markers
automatically (`auto_markers`). The parameters are saved at the start and at the
end when they have been loaded. The sidebar shows `● REC` from every screen.
`:rec start|stop|finish|status|name X` and `:mark [label:] note` work from anywhere.
`q` asks before quitting a recording; quitting stops it cleanly (rosbag gets
Ctrl-C and time to close the bag), and the recorders get a signal if lazypx4
crashes. Inside tmux the run directory is also written to
`~/.tmux-recording/<session>`, so `px4-record.sh`, `rosbag-record.sh` & co.
write into the same run.

### Session tlog and replay

With `--tlog` (or `record_tlog = true` under `[link]` in the settings file)
the session is recorded to `./px4_tlogs/*.tlog` (both directions, the
standard format MAVExplorer / pymavlink / QGC read); `--tlog-dir DIR` records
there instead. Recording is off by default. Replay one without a vehicle — nothing is sent:

```bash
lazypx4 --replay px4_tlogs/lazypx4_20260930_163553_p14560.tlog --replay-speed 4
```

`--fleet 14560-14563` shows one row per vehicle port (link, arm, mode,
battery, GPS, altitude, last reply / warning; alerts flash the row), with
the selected vehicle's event log underneath. It keeps sending GCS
heartbeats to every vehicle the whole time.

| Key | |
|-----|--|
| `j` / `k`, `SPACE` / `ESC` | Select / mark, unmark — commands go to the marked vehicles, else the selected one |
| `v` | Mark every vehicle (again: unmark all) |
| `:` | Command line for the targets: `arm`, `disarm`, `takeoff [alt]`, `land`, `rtl`, `hold`, `kill`, `mode NAME`, `goto ...`, `offboard`, `sethome`, `ekfreset`, `reboot`, `ack` (TAB completes, ↑/↓ history, aliases work; each still asks for YES) |
| `a` `d` `T` `L` `R` `h` `K` | Arm (shows each vehicle's preflight verdict), disarm, takeoff, land, RTL, hold, kill |
| `y` | Selected vehicle's preflight checklist (shown beside its events on wide terminals) |
| `n` | Map of every vehicle with a GPS fix: heading arrow + sys id (red alert, cyan marked, green armed; selected reversed), homes `H`. `+` / `-` zoom, `0` fits them all again |
| `i` / `I` | Satellite snapshot framing every vehicle, drawn under the map (saved to `--map-dir`) / hide-show it |
| `p` / `t` | Export every vehicle's flown path overlaid on one satellite image + KML + JSON (`px4_fleet_path_<time>.*`, one colour and one KML folder per vehicle; same contents as the mission map's `p`) / show-hide those paths live on the fleet map, in the same colours |
| `m` / `F` / `H` / `E` / `b` | Mode (`posctl`, `hold`, `mission`, ...) / offboard toggle / set home / EKF reset / reboot |
| `g` / `x` | Goto (same syntax as the map) / keyboard jog on the targets. Relative goto and jog move each vehicle in its own body frame; a global goto `g lat lon alt` to several moves them as a formation (the group's centre goes there, each keeps its offset, altitude included); local `l` is single-vehicle only (each has its own origin) |
| `:kml FILE` | Load a `.kml` or QGC `.plan`: drawn on the map, and copied to every vehicle for the commands below (`--kml` does the same at start-up) |
| `:fence upload` / `:mission upload` | Upload its fence polygons / the `.plan`'s mission to the targets |
| `:wp <n>\|seq\|rand N [heading]` / `:cover SPACING [ANGLE] [heading]` / `:wp stop` | Fly its waypoints / a lawnmower over its first polygon - one vehicle at a time (several would share the same points); `:wp stop` stops the targets' queues |
| `e` | Record the selected vehicles (`SPACE` / `v` marks, else the row): one run `<dir>/<date>_<time>_<namespaces>/` (e.g. `..._uav_1_uav_2/`) with `mavlink/uav_<sys>.tlog` per selected vehicle (renamed once a vehicle that connects later is identified) plus tmux, rosbag, system, ping, screen, commands. `e` again while the run is open adds the newly selected vehicles to it. `:rec stop` / `:rec finish` end it (manifest + summary), `:rec name X` renames, quitting stops it cleanly |
| `w` | ROS pane (see [ROS](#ros-w)) for the targets: a relative name is published / called on every marked vehicle under `/uav_<sys>/`. `SPACE` marks, `J` / `K` move the selection, `:` and `A` still work; `n` puts the fleet map beside it (`+` / `-` / `0` zoom; opening `w` from the map keeps it); `w` / `ESC` closes it |
| `1`–`9` / `M` | Recording markers (auto markers per vehicle: `uav_1 armed`, mode changes, alerts) |
| `ENTER` | Full lazypx4 on that vehicle (the loaded KML goes with it; its tlog carries on when you come back); `q` there returns to the fleet |
| `A` / `q` | Acknowledge alerts / quit |

## Parameters

On the parameter screen `s` saves every parameter in QGroundControl's
`.params` format (to `--param-dir`, default `./px4_params`) and `l` loads one
back. `l` also accepts MAVProxy-style `NAME VALUE`, NSH `param set NAME VALUE`
and YAML `NAME: VALUE` files. It shows only the values that differ and, after
`type YES`, sets them one at a time, checking each value PX4 echoes back.

`v` toggles the `CHANGED` view: only the parameters that differ from their
default, each shown with that default (`def …`). The header counts them and
says where the defaults come from. Parameter descriptions and defaults come
from a bundled PX4 v1.17 `parameters.json`; pass
`--param-defaults <build>/parameters.json` to match your firmware exactly.
A parameter with no known default is marked `CHANGED*` when it differs from
the value first loaded.

## Settings file

Defaults can live in [`lazypx4.toml`](../lazypx4.toml) (`--config FILE`, else
`./lazypx4.toml`, else the one in the repo lazypx4 was built from):
port, directories, ROS pane presets, battery thresholds, alert bell, fleet ports,
the key-parameter panel, key remaps (`"K" = ""` disables the kill key) and
`:` aliases such as `agent = "!sudo systemctl restart micro-xrce-dds-agent"`.
Command-line flags override the file.

## Vendored tools

`Tools/` is a vendored copy of PX4's `px_uploader.py`, `upload_log.py` and
`ecl_ekf` (BSD-3-Clause); only `f` and the log upload/check need it.

## File browser

`o` (map, flight review), `l` and `D` (parameters) open a ranger-style browser instead of a
path prompt. It starts in the last directory you picked from (the parameter
dir / the loaded `.kml`'s dir the first time) and lists only matching files
(`.kml` `.plan`, `.ulg`, or `.params` `.param` `.txt` `.yaml` `.yml`).

| Key | |
|---|---|
| `j` `k` / `↑` `↓` · `g` `G` · `Ctrl-D` `Ctrl-U` | Move · top / bottom · page |
| `l` / `→` / `ENTER` | Enter the directory / pick the file |
| `h` / `←` / `BACKSPACE` | Parent directory |
| `/` | Filter as you type (`ENTER` on a single match picks it) |
| `.` · `a` · `~` | Hidden files · all files · home |
| `TAB` | Type a path instead (pre-filled with the current dir; `D` with two files `A B`) |
| `ESC` / `q` | Cancel |

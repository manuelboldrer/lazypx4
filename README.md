# lazypx4

Fly and monitor PX4 drones from a terminal — no mouse, no GUI, works over SSH.

![lazypx4 demo](docs/demo.gif)

![lazypx4 rbl demo](docs/demo_rbl.gif)

## Why

lazypx4 is built for a faster workflow. Everything is one keypress away in a
clean, good-looking terminal interface — no mouse, no clicking through menus.
It's light enough to run one per robot, so going from one drone to a whole
fleet is just another terminal pane.

It's a small program in the spirit of [lazygit](https://github.com/jesseduffield/lazygit)
and [lazydocker](https://github.com/jesseduffield/lazydocker), inspired by
[mrs_uav_status](https://github.com/ctu-mrs/mrs_uav_status.git).

## What it does

- **Dashboard** — GPS, battery, position, flight mode, and the health of the onboard computer, all on one screen
- **Flight control** — arm, take off, land, return home, change modes, fly to a point
- **Preflight check** — a single GO / NO-GO screen before you fly
- **Alerts** — flashing warning, a beep or a spoken message (Italian, British, American or Dutch, picked on the About screen) on link loss, low battery or failsafes
- **Mission map** — see where the drone is, load waypoints and geofences
- **Parameters, logs, calibration, firmware** — the usual setup tasks, without leaving the terminal
- **Flight review** — open a `.ulg` and page through Flight Review plots (attitude, rates, vibration, spectra, failsafes, EKF...) right in the terminal
- **Payload** — aim the gimbal, take photos / video, operate a gripper, winch or spare outputs
- **Fleet view** — watch and command several drones side by side, upload a KML / `.plan` fence or mission to them, and record the selected ones (`v` / `SPACE`, then `e`) into one folder named after their namespaces
- **Recording** — one pane (`e`) records the whole flight into one folder: MAVLink `.tlog`, every tmux pane, rosbag, screen, CPU / vehicle CSV, pings, your own commands, markers, and a manifest + summary at the end
- **Replay** — with `--tlog`, the session is saved and can be played back later
- **ROS 2 (optional)** — a `ROS` pane (`w`, in fleet mode too): `/rosout` with a filter, publish std_msgs (`t` / `f` for a Bool), call std_srvs (Trigger, SetBool, Empty), browse the graph, and list / echo any topic (`e`)

Everything is a single keypress away, with vim-style navigation. Anything that
changes the drone's state asks you to type `YES` first.

## Install

```bash
git clone https://github.com/manuelboldrer/lazypx4.git
cd lazypx4
install/install.sh
```

On Debian / Ubuntu the script lists the system packages that are missing
(the build tools, plus the optional helpers lazypx4 calls: tmux, ping, iw,
lm-sensors, ffmpeg / wf-recorder, speech-dispatcher, clipboard tools) and
asks before installing them with `sudo apt`. If Rust is missing it asks
before installing it with rustup. `--yes` skips the questions, `--no-deps`
skips the dependency step and only builds.

For ROS 2 support, run `source /opt/ros/jazzy/setup.bash` and then
`install/install.sh --ros`.

The result is a single small program you can copy to any companion computer.

## Run

```bash
lazypx4                  # connect to a drone sending MAVLink on port 14560
lazypx4 --port 14540     # PX4 simulator (SITL)
lazypx4 --fleet 14560-14563   # several drones at once
lazypx4 --help           # all options
```

On a real drone, tell PX4 where to send data by adding this line to
`etc/extras.txt` on its SD card:

```bash
mavlink start -u 14560 -o 14560 -t <your-computer-ip> -m onboard -r 4000000
```

## Most-used keys

| Key | Action |
|-----|--------|
| `a` / `d` | Arm / disarm |
| `T` / `L` / `R` / `h` | Take off / land / return home / hold |
| `y` | Preflight check |
| `n` | Map |
| `p` | Parameters |
| `l` | Flight logs |
| `v` | Flight review: plot a `.ulg` |
| `e` | Record: `R` start all, `S` stop, `F` finish, `1`–`9` markers |
| `w` | ROS: rosout + filter, `p` publish, `s` call a service, `t` / `f` true / false, `e` list / echo topics |
| `:` | Type a command (e.g. `:takeoff 5`) |
| `?` | Help for the current screen |
| `q` | Quit / go back |

The full list of keys, commands and settings is in
[docs/reference.md](docs/reference.md). Defaults can be changed in
[`lazypx4.toml`](lazypx4.toml).

## Status

Under active testing — feedback is welcome, please
[open an issue](https://github.com/manuelboldrer/lazypx4/issues) or send a PR.

## Author

[Manuel Boldrer](https://manuelboldrer.github.io/) - manuel.boldrer@gmail.com
Saxion University of Applied Sciences, [Smart Mechatronics and Robotics Group](https://www.saxion.edu/research/research-groups/smart-mechatronics-and-robotics).
Developed with assistance from Anthropic's Claude AI.

## License

MIT - see [LICENSE](LICENSE).

# L2 Viewer (Rust)

A cross-platform desktop app (Rust, wgpu, GPUI) for capturing and viewing point clouds from the
[Unitree 4D LiDAR L2](https://www.unitree.com/L2/). It runs on **macOS** (Metal) and **Linux**
(Vulkan).

This is a port of the Swift/SwiftUI/Metal app
[spatial-workshops/unitree-lidar-l2](https://github.com/spatial-workshops/unitree-lidar-l2).
It is built on the two-process template
[awmartin/3d-viewer-rs](https://github.com/awmartin/3d-viewer-rs). It has the same features as
the original:

- connects to the L2 over Ethernet (UDP), with no ROS and no Unitree C++ SDK needed
- shows a live preview of the incoming points
- runs a timed **static scan** (5–60 s) while the lidar stays still
- runs a **handheld scan** with motion correction: gyro integration, per-point deskew and
  KISS-ICP style scan matching build one level, consistent cloud while you walk (see §4)
- shows the cloud in an orbitable 3D view with **Turbo rainbow colour** by height, distance or
  intensity, with level of detail so clouds of tens of millions of points stay interactive
- exports scans to binary **PLY** (CloudCompare, MeshLab, Open3D and Blender can open it) and
  re-opens PLY files; exports the handheld trajectory as CSV
- includes `l2probe`, a command-line tool for testing the connection without the GUI
- **new:** includes `l2sim`, a simulated L2 that streams realistic packets over UDP, so you can
  try the whole app, including handheld scanning, without the hardware

![A handheld scan of l2sim's virtual room, seen from below, with the sensor path in yellow](docs/screenshot.png)

---

## 1. Connect the lidar

### What you need

| Item | Purpose |
|---|---|
| L2 lidar + its cable harness | The harness splits into a **DC barrel (3.5 × 1.35 mm) power plug**, an **RJ45 Ethernet** plug and a 4‑pin serial plug |
| 12 V DC power adapter (included) | Powers the lidar. The Ethernet and serial lines **do not** carry power |
| Ethernet port | Many laptops need a **USB‑C to Ethernet adapter** |
| Ethernet cable | Use a direct cable from the lidar to the computer. You don't need a switch |

From the factory the L2 runs in **Ethernet mode**, with these settings:

| | IP address | UDP port |
|---|---|---|
| Lidar | `192.168.1.62` | `6101` (receives commands) |
| Host computer | `192.168.1.2` | `6201` (receives point / IMU data) |

The lidar **sends its data to 192.168.1.2:6201**, so your Ethernet adapter must use that address.

### Steps

1. **Plug in the hardware.** Connect the harness's RJ45 plug to the computer, then plug the
   12 V adapter into the harness's DC jack. The lidar starts spinning within a few seconds.
2. **Give the Ethernet adapter the static address `192.168.1.2/24`** (no router/gateway).
   - **macOS:** *System Settings › Network ›* your Ethernet adapter *› Details… › TCP/IP*. Set
     *Configure IPv4* to **Manually**, IP `192.168.1.2`, subnet mask `255.255.255.0`, router
     empty. Or in Terminal (use the service name the first command lists):
     ```bash
     networksetup -listallnetworkservices
     ```
     ```bash
     sudo networksetup -setmanual "USB 10/100/1000 LAN" 192.168.1.2 255.255.255.0
     ```
   - **Linux (NetworkManager):** find the interface with `nmcli device`, then (replace `enp3s0`):
     ```bash
     sudo nmcli connection add type ethernet ifname enp3s0 con-name l2-lidar ipv4.method manual ipv4.addresses 192.168.1.2/24
     ```
     ```bash
     sudo nmcli connection up l2-lidar
     ```
     Without NetworkManager, use `sudo ip addr add 192.168.1.2/24 dev enp3s0` (not persistent).

   Wi‑Fi can stay on for internet access, as long as your Wi‑Fi network is **not** also
   192.168.1.x (see *Troubleshooting*).
3. **Check that the lidar responds:**
   ```bash
   ping 192.168.1.62
   ```
4. **Check that data arrives** with the command-line probe (it builds on the first run):
   ```bash
   scripts/probe.sh
   ```
   It prints one line per second, `[  1s] datagrams … point pkts … imu pkts … points …`. Expect
   about 216 point packets (≈ 64 k points) and 250 IMU packets per second, plus a few sample
   XYZ points.
5. **Allow network access.**
   - macOS asks whether the app (or Terminal, for `l2probe`) may access devices on your local
     network. Click **Allow**. If you missed the prompt, turn it on in *System Settings › Privacy
     & Security › Local Network*.
   - On Linux, if a firewall is on, allow UDP port 6201 in, for example
     `sudo ufw allow 6201/udp`.

> **Serial / USB mode.** The L2 can also stream over its 4‑pin UART plug. This app only supports
> **Ethernet**, which is the factory default and the faster link. If your unit was switched to
> serial mode, switch it back with Unitree's *Unilidar 2* software
> ([manual](https://oss-global-cdn.unitree.com/static/Unilidar%202%20User%20Manual.pdf)).

---

## 2. Build and run

### Prerequisites

- **Rust 1.88 or later**: install with [rustup](https://rustup.rs).
- **macOS 11 or later**, with the Xcode Command Line Tools (`xcode-select --install`).
  GPUI compiles its Metal shaders with the full **Xcode** if it is installed; the Command Line
  Tools are enough otherwise.
- **Linux (X11 or Wayland):** a Vulkan driver plus the development packages GPUI and winit link
  against. On Debian/Ubuntu:
  ```bash
  sudo apt install build-essential pkg-config libxkbcommon-dev libxkbcommon-x11-dev libwayland-dev libx11-dev libx11-xcb-dev libxcb1-dev libfontconfig-dev libfreetype-dev libssl-dev libvulkan1 mesa-vulkan-drivers
  ```
  On Fedora:
  ```bash
  sudo dnf install gcc pkgconf libxkbcommon-devel libxkbcommon-x11-devel wayland-devel libX11-devel libxcb-devel fontconfig-devel freetype-devel openssl-devel vulkan-loader mesa-vulkan-drivers
  ```
  NVIDIA users should use the proprietary driver, which includes Vulkan. Open/Save dialogs use
  the XDG desktop portal (`xdg-desktop-portal` plus your desktop's backend, which most desktops
  install by default).

### Build

```bash
scripts/build.sh
```
```bash
scripts/run.sh
```

| Script | What it does |
|---|---|
| `scripts/build.sh [release\|debug]` | `cargo build` of every binary. On macOS it also assembles and ad‑hoc signs `build/L2Viewer.app`; on Linux it copies the binaries to `build/` |
| `scripts/run.sh [--no-build] [--sim [--handheld]]` | Builds, then runs the viewer in the foreground (logs appear in the terminal). `--sim` also starts the fake lidar |
| `scripts/probe.sh [args]` | Command-line connection test (`--help` for options) |
| `scripts/sim.sh [--handheld]` | Runs the fake lidar on 127.0.0.1 |
| `scripts/test.sh` | Runs all tests in release mode (the odometry simulations are slow in debug) |
| `scripts/clean.sh` | Deletes `target/` and `build/` |

During development you can also use cargo directly. Build the renderer first, because the
controls window starts it from the same folder:

```bash
cargo build --release --workspace && ./target/release/l2-viewer
```

The first build takes several minutes (GPUI is large). Set `RUST_LOG=debug` for more logging.

The macOS app is ad‑hoc signed and not notarized. If you copy it to another Mac, right-click ›
Open the first time you launch it.

### Try it without the lidar

```bash
scripts/run.sh --sim
```

Then set **Lidar IP** to `127.0.0.1` in the sidebar and click **Connect**. The simulator
ray-casts a furnished 8 × 6 × 3 m room at the L2's real packet rates and answers motor and
version commands. With `scripts/run.sh --sim --handheld`, the virtual sensor stays still for 3 s
and then moves along a slow loop, which is good for trying **Handheld** scans. **Files › Load
Demo Cloud** (no network at all) shows a static synthetic room.

---

## 3. Using the app

The app opens two windows side by side: the **controls sidebar** on the left and the **3D view**
on the right. Closing the controls window quits the app. If you close the 3D window, click
**Reopen 3D window** (⌘3 / Ctrl+3) to bring it back.

1. Click **Connect** in the *Connection* section. The defaults match the factory settings, and
   any changes you make are remembered. The status dot turns green ("Streaming") and the live
   preview fills in. *Device* shows the firmware version, packet and point rates, and APD
   temperature. **Start motor / Stop motor** wakes the lidar from standby or parks it.
2. Put the lidar somewhere stable, choose a **Duration** and click **Start Scan** (⇧⌘S /
   Shift+Ctrl+S). The L2 has a non‑repetitive scan pattern, so a longer scan gives a denser cloud
   (about 64 k points/s, so a 10 s scan is about 640 k points).
3. When the scan finishes, the view switches to **Scan**. Use the *View › Live / Scan* control
   to switch between the live view and the scan.
4. **Navigate the 3D view:**
   - drag to orbit
   - right‑drag, middle‑drag, ⌥/Alt‑drag or ⇧‑drag to pan
   - scroll or pinch to zoom
   - double‑click, **F** or **R** (or ⌘0 / Ctrl+0 from the sidebar) to frame the whole cloud
5. **Display** settings:
   - *Colour by* height, distance or intensity (Turbo rainbow colour map, with the range clipped
     to the 2nd–98th percentile)
   - point size
   - a 1 m ground grid, the axes (X red, Y green, Z blue) and, for handheld scans, the sensor path
   - the *Range filter* discards returns closer or farther than the limits you set. Use it to
     remove hits on the mount or far‑away clutter
6. **Files:**
   - **Export PLY…** (⌘E / Ctrl+E) saves the scan as a binary PLY with float `x y z intensity`,
     in metres, in the lidar frame
   - **Open PLY…** (⌘O / Ctrl+O)
   - **Export Trajectory CSV…** writes the handheld sensor path
   - **Load Demo Cloud** shows a synthetic room

**Coordinate frame** (from Unitree's SDK): the origin is the centre of the lidar's bottom
mounting face, **+X points away from the cable outlet**, +Y is 90° counter‑clockwise from X, and
**+Z is up**.

**Large clouds.** While you orbit a cloud of more than 2 M points, the renderer draws an even 2 M
point subsample. It draws the full cloud again a quarter of a second after you stop.

---

## 4. Handheld scanning (motion correction)

Choose **Mode › Handheld** in the *Scan* section, pick a maximum duration and click **Start Scan**.

1. **Hold the lidar still for about 1 second** ("Hold still — calibrating…"). The app measures
   gravity, so the map comes out level with +Z up, and the gyro's bias.
2. **Walk slowly** and keep the lidar fairly level. The map builds up live, and the sensor's path
   is drawn in yellow. Click **Finish** when you're done.
3. Export the finished cloud and path with **Export PLY…** and **Export Trajectory CSV…**.

How it works (`crates/lidar-kit/src/odometry/`):

| Step | What happens |
|---|---|
| Timestamps | Every point gets its own time (packet stamp + per-sample time step). IMU samples use the same lidar clock. |
| Gyro integration | Angular rate minus the estimated bias is integrated into an orientation history (`gyro.rs`). |
| Deskew | Points are collected in 0.1 s frames. Each point is rotated (and shifted by the predicted velocity) into the sensor pose at the end of its frame, which removes the smear from moving during the sweep. |
| Prediction | The next pose comes from the gyro rotation plus a constant-velocity translation. |
| Registration | Robust point-to-point ICP (Gauss-Newton on SE(3), Geman-McClure kernel, adaptive threshold, KISS-ICP style, parallelised with rayon) against a voxel map corrects the drift (`icp.rs`, `voxel_map.rs`). |
| Mapping | Registered frames go into the voxel map (for tracking) and the full-resolution output cloud. A worker thread (`mapper.rs`) does this off the UI path and publishes previews. |

**Limits.** Translation comes only from scan matching, so tracking can slip in geometrically
featureless places (long blank corridors, open fields) or when you turn very fast. The sidebar
shows *frames not registered* when this happens. The accelerometer is used only for initial
levelling. There is no loop closure, so expect a few centimetres of drift on long walks. Turning
off *Use IMU* gives lidar-only tracking, which is useful as a comparison.

The tests check the pipeline end to end:
- `crates/lidar-kit/tests/odometry.rs` ray-casts a room from a sensor waved along a known path
  with a biased gyro, and checks the recovered path and the map sharpness.
- `crates/lidar-kit/tests/sim.rs` sends `l2sim`'s encoded packets through the framer, decoder
  and odometry.

---

## 5. Architecture

```text
┌──────────────────────────┐   JSON commands (stdin)   ┌───────────────────────────────┐
│  l2-viewer               │ ────────────────────────▶ │  l2-viewer-renderer           │
│  controls window (GPUI)  │                           │  3D window (winit + wgpu)     │
│                          │   JSON events (stdout)    │                               │
│  • sidebar sections      │ ◀──────────────────────── │  • lidar session: UDP link,   │
│  • file dialogs, menus   │   state snapshots ≤10 Hz  │    capture buffer, scans,     │
│  • settings persistence  │                           │    handheld mapper, PLY I/O   │
│                          │      logs (stderr)        │  • instanced point renderer,  │
│                          │                           │    orbit camera, LOD          │
└──────────────────────────┘                           └───────────────────────────────┘
```

**Why two processes?** On macOS both GPUI (AppKit) and winit need the main thread, so their event
loops cannot share a process. The controls window starts the renderer as a child process.

**Where the data lives.** The renderer process owns the lidar session, so point clouds (often
millions of points) never cross the process boundary. They go straight from the UDP thread to
the GPU. The controls window only sends small commands and receives state snapshots. A snapshot
covers connection status, device stats, scan progress, handheld status, the current cloud's
point count and colour ranges, and so on.

**Lifecycle.** Closing the controls window sends `quit` and closes the pipe; the renderer exits
on EOF, so no processes are left behind. Closing the 3D window exits just the renderer (and
disconnects the lidar); **Reopen 3D window** starts a new one and re-applies your settings.

### IPC protocol (`crates/ipc`)

One JSON object per line. Commands are tagged by `cmd`:

| Command | Fields |
|---|---|
| `connect` | `lidar_ip`, `lidar_port`, `local_port` |
| `disconnect`, `start_motor`, `stop_motor` | — |
| `start_scan` | `mode` (`static`\|`handheld`), `duration` (s), `use_imu` |
| `finish_scan` | — (ends a handheld scan early) |
| `set_source` | `source` (`live`\|`scan`) |
| `display` | `settings`: `color_field`, `point_size`, `show_grid`, `show_axes`, `show_trajectory` |
| `range_filter` | `min`, `max` (m) |
| `reset_view`, `load_demo`, `raise`, `quit` | — |
| `open_ply`, `export_ply`, `export_trajectory` | `path` |

Commands without fields may also be sent as a bare word, which is handy for testing the renderer
on its own:

```bash
echo load_demo | ./target/release/l2-viewer-renderer
```

Events are tagged by `event`: `ready` (GPU adapter and backend), `state` (the full
`EngineState`, sent only when it changes), `notice`, and `error` (`title`, `message`).

### Project layout

```
Cargo.toml                    Workspace (members below), shared dependency versions
crates/lidar-kit/             Device + data layer, no GUI dependencies (reusable)
  src/protocol.rs             L2 wire protocol: framing constants, CRC, packet decoding, polar→XYZ
  src/framer.rs               Splits a byte stream into validated packets
  src/connection.rs           UDP socket, receive thread, commands (start/stop motor…)
  src/capture.rs              Thread-safe live ring buffer + scan accumulation + stats
  src/cloud.rs                Point / cloud types, bounds, colour-range statistics
  src/ply.rs                  PLY export / import
  src/demo.rs                 Synthetic demo cloud
  src/sim.rs                  Simulated L2: ray-cast scene → real point/IMU/version/ACK packets
  src/odometry/               Handheld motion correction: gyro integration, voxel map,
                              ICP, HandheldOdometry (core), HandheldMapper (threaded)
  tests/                      Protocol, odometry and simulator tests
crates/ipc/                   Command / Event types shared by the two processes
crates/renderer/              l2-viewer-renderer: winit + wgpu window
  src/main.rs                 Event loop, input, LOD, stdin bridge
  src/session.rs              Lidar session (port of the original LidarSession)
  src/gpu.rs                  wgpu pipelines and buffers
  src/camera.rs               Z-up orbit camera
  src/shader.wgsl             Point billboards + Turbo colour map, lines
crates/chrome/                l2-viewer: GPUI controls window
  src/main.rs                 Sidebar sections, text fields, slider, menus, key bindings
  src/widgets.rs              Small styled components (cards, buttons, segmented controls…)
  src/renderer_process.rs     Spawns the renderer and reads its events
  src/prefs.rs                Settings saved between launches
crates/l2probe/               Command-line connection tester
crates/l2sim/                 Fake lidar for testing without hardware
third_party/xattr/            Patched copy of xattr 0.2.3 (see below)
resources/Info.plist          macOS app bundle Info.plist template
scripts/                      build / run / probe / sim / test / clean
docs/protocol.md              Notes on the L2 packet format
.github/workflows/ci.yml      CI: build, test and package on Linux and macOS
```

Settings are stored in `~/Library/Application Support/l2-viewer/settings.json` on macOS and
`~/.config/l2-viewer/settings.json` on Linux.

### Changes from the template

Beyond replacing the demo UI with the L2 app, these template issues were fixed:

- **Linux build failure.** `gpui` pulls in `xattr 0.2.3`, which uses `libc::ENOATTR`. Current
  `libc` no longer exports that constant on Linux, so the template doesn't compile there. The
  workspace patches in a copy that uses `ENODATA` on Linux (`third_party/xattr`).
- **wgpu 31 API.** `RequestAdapterOptions` needed `..Default::default()`, and frames are now
  presented with `Queue::present`.
- **Missing Linux dependencies** (`libxkbcommon-x11-dev`, `libwayland-dev`, Vulkan) are listed
  above.
- **Colours.** The swap chain uses a non-sRGB view so colours match the original app.
- **Rendering.** Lines render with alpha blending. The axes no longer z-fight the grid. Large
  clouds are split across several GPU buffers, so their size is not limited by
  `max_buffer_size`.
- **Event loop.** The renderer redraws only when something changed, instead of continuously.
- **Communication.** Communication is now two-way, so the controls window shows renderer state.
  The 3D window can be reopened after you close it.

---

## 6. Troubleshooting

| Symptom | Fix |
|---|---|
| "Waiting for data" / probe prints zeros | Is the lidar powered and spinning? Is the Ethernet adapter set to `192.168.1.2/24`? Does `ping 192.168.1.62` work? Is Local Network permission granted (macOS) or UDP 6201 allowed through the firewall (Linux)? |
| `cannot bind UDP port 6201` | Another program is already using the port: a second viewer, `l2probe`, `l2sim`'s viewer, or Unitree's tools. Quit it and retry. |
| Your home/office network is also `192.168.1.x` | Turn Wi‑Fi off while you use the lidar, or use Unilidar 2 to change the lidar's IP to another subnet (for example lidar `192.168.123.62`, host `192.168.123.2`). Then give your computer the new host IP and enter the new lidar IP in the sidebar. |
| Lidar isn't spinning but is powered | It may have been left in standby. Click **Start motor**, or run `scripts/probe.sh --start`. |
| Cloud looks sparse | Scan for longer. The pattern fills in over time. |
| "Renderer not found" | The controls window looks for `l2-viewer-renderer` next to its own binary. Build the whole workspace, or set `L2_VIEWER_RENDERER=/path/to/l2-viewer-renderer`. |
| Linux: renderer fails with no adapter | Install a Vulkan driver (`vulkaninfo --summary` should list your GPU). As a fallback, run with `WGPU_BACKEND=gl`. |
| Linux: build fails with `cannot find -lxkbcommon` (or wayland, fontconfig…) | Install the packages listed under *Prerequisites*. |

---

## 7. Continuous integration

`.github/workflows/ci.yml` runs on every push, on `ubuntu-latest` and `macos-latest`:
- checks formatting
- builds every crate
- runs the tests in release mode
- packages the binaries (and `L2Viewer.app` on macOS) as downloadable artifacts (*Actions › run
  › Artifacts*)

## 8. Ideas for next iterations

- Tighter LiDAR-inertial fusion (an error-state Kalman filter using the accelerometer too) and
  loop closure for long walks
- Record raw packets during a scan for later reprocessing, and replay them through `l2sim`
- Voxel down‑sampling, outlier removal, ground‑plane fitting and measurements
- Work‑mode configuration (wide 192° FOV, 2D mode, power‑on standby) and IP configuration from the app
- Exporting to LAS/LAZ and E57

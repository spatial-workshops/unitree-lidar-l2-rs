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
- runs a **handheld scan** with motion correction: gyro-aided scan matching with per-point
  deskew (as in the original app) builds one level cloud while you walk; an experimental
  lidar-inertial Kalman filter (in the style of Unitree's Point-LIO / FAST-LIO2) can be turned
  on instead (see §4)
- shows the cloud in an orbitable 3D view with **Turbo rainbow colour** by height, distance or
  intensity, with level of detail so clouds of tens of millions of points stay interactive
- exports scans to binary **PLY** (CloudCompare, MeshLab, Open3D and Blender can open it) and
  re-opens PLY files; exports the handheld trajectory as CSV
- includes `l2probe`, a command-line tool for testing the connection without the GUI
- **new:** includes `l2sim`, a simulated L2 that streams realistic packets over UDP, so you can
  try the whole app, including handheld scanning, without the hardware
- **new:** records the lidar's raw packets (`.l2raw`) so a session can be replayed through
  `l2sim` or reprocessed offline with `l2replay`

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
   about 216 point packets (≈ 64 k points) and about 1000 IMU packets per second (older firmware: 250), plus a few sample
   XYZ points. If `imu pkts` stays at 0, the IMU is switched off in the lidar's stored work
   mode. Handheld scans need it, so turn it back on with `scripts/probe.sh --work-mode 0` (the
   factory setting) or with *Device › Lidar settings* in the app (see §3).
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
| `scripts/sim.sh [--handheld \| --replay FILE.l2raw [--loop]] [--sideways] [--work-mode N]` | Runs the fake lidar on 127.0.0.1, optionally replaying a recording. `--sideways` mounts it on its side, cable up; `--work-mode 4` starts it with the IMU off, like a misconfigured L2 |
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
and is then carried around the room at walking pace (with bobbing, looking around and hand
tremor, plus realistic range, gyro and accelerometer noise and bias), which is good for trying
**Handheld** scans. **Files › Load
Demo Cloud** (no network at all) shows a static synthetic room.

---

## 3. Using the app

The app opens two windows side by side: the **controls sidebar** on the left and the **3D view**
on the right. Closing the controls window quits the app. If you close the 3D window, click
**Reopen 3D window** (⌘3 / Ctrl+3) to bring it back.

1. Click **Connect** in the *Connection* section. The defaults match the factory settings, and
   any changes you make are remembered. The status dot turns green ("Streaming") and the live
   preview fills in. *Device* shows the firmware version, packet, point and IMU rates, and APD
   temperature. **Start motor / Stop motor** wakes the lidar from standby or parks it.
   *Lidar settings* writes the lidar's stored work mode: **Send IMU data** (needed for
   handheld scans), **Wide field of view (192°)** and **Spin up on power-on**. Click **Apply
   to Lidar** to save them; the lidar restarts, and data pauses for a few seconds. If the lidar
   is streaming points without IMU data, *Device* says so in orange.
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
   - point size, and how many points to draw while you move the view (see *Large clouds*)
   - a 1 m ground grid, the axes (X red, Y green, Z blue) and, for handheld scans, the sensor path
   - **Level with gravity (IMU)** (on by default) rotates the live view and static scans so that
     gravity, measured by the lidar's IMU, points down −Z and the floor is the XY plane,
     however the lidar is mounted or held (for example on its side with the cable up). The
     live view follows a gravity estimate averaged over about half a second; a static scan is
     levelled when it finishes, from the mean gravity during the scan, and exports that way.
     Handheld scans are always levelled (the filter measures gravity in the still second).
     Heading (rotation about Z) is left as the lidar sees it. An accelerometer bias of
     0.05 m/s² tilts the result by about 0.3°. Without IMU data, points stay in the lidar's
     own frame.
   - the *Range filter* discards returns closer or farther than the limits you set. Use it to
     remove hits on the mount or far‑away clutter
6. **Clean-up filters** sharpen a finished scan without touching it: see below.
7. **Files:**
   - **Export PLY…** (⌘E / Ctrl+E) saves the scan as a binary PLY with float `x y z intensity`,
     in metres, in the lidar frame. When the filtered version is on screen, it saves that
     instead (*Export Filtered PLY…*)
   - **Open PLY…** (⌘O / Ctrl+O)
   - **Export Trajectory CSV…** writes the handheld sensor path
   - **Load Demo Cloud** shows a synthetic room

### Clean-up filters

A finished scan (or an opened file) is always shown **as captured** first. The filters run in
the background on a copy, and the *Show: Original / Filtered* switch in the *Clean-up filters*
section, or **C** in the 3D window, flips between the two with the camera and colours
unchanged, so you can compare. Changing a setting reruns the filters (a few seconds for a
2-minute handheld scan). Settings are remembered.

| Filter | What it does | Cost |
|---|---|---|
| **Drop stray points** (on) | Removes points with fewer than 3 others within 5 cm (widening to 15 cm at long range): edge "ghosts" where the beam half-hit an edge, dust, reflections. Optionally also returns weaker than an intensity cutoff (0 keeps all; skipped if it would remove most of the cloud, e.g. with the lidar's grayscale output off). | Isolated real detail (a thin cable seen once) |
| **Prefer close measurements** (off) | Where a spot was measured more than once (handheld scans), keeps only the views from closest and most head-on (cost = range ÷ cos incidence, within 1.5× or 30 cm of the best, at least 8 points per 10 cm cell). Needs to know where the lidar was, which scans made in the app record and files don't. | Thins the cloud |
| **Surface smoothing** (on, 5 cm) | Moves each point onto the plane fitted to its neighbourhood (3, 5 or 10 cm), blended between neighbouring patches so there are no seams. Near edges and corners each point snaps to the surface it lies on, so corners stay square. Small or rounded objects with no flat fit stay as captured. | Thin parts (a table top's two faces) can merge; fine detail under the radius is flattened |
| **Voxel averaging** (off, 2 cm) | Replaces the points in each 1, 2 or 5 cm cube with their average: an even density and a much smaller file. | Resolution; on its own it removes little noise (cells are as thin as the noise) |

**What to expect.** On the simulated handheld walk (40 s, L2-like noise, error measured
against the true surfaces), surface smoothing at 5 cm brings the error from 12 mm RMS (7.4 mm
median) to 3.5 mm RMS (1.3 mm median, 7 mm at the 99th percentile); at 10 cm the median is
similar but the tail is longer. 3 cm is too small for that density. Within a couple of
centimetres of a corner, it can't tell which wall a point belongs to, so those points stay
about as noisy as captured. The simulator's noise barely depends on range or angle, so there
*prefer close* only thins the cloud. Real sensors are noisier far away and at glancing
angles, so try it on your own scans. `l2replay --filters` (below) measures each filter on a
recording.

**Coordinate frame** (from Unitree's SDK): the origin is the centre of the lidar's bottom
mounting face, **+X points away from the cable outlet**, +Y is 90° counter‑clockwise from X, and
**+Z is up**.

**Large clouds.** While you orbit, pan or zoom a cloud bigger than the point budget, the
renderer draws an even subsample of that many points. It draws the full cloud again a quarter
of a second after you stop. *Display › Fewer points while moving the view* turns this on or
off, and its slider sets the budget from 1 M to 10 M points (default 2 M). A fast GPU can
afford more; turn it off to always draw every point.

---

## 4. Handheld scanning (motion correction)

Choose **Mode › Handheld** in the *Scan* section, pick a maximum duration and click **Start Scan**.

**Which tracker.** By default the app tracks with **gyro-aided scan matching**
(`icp_odometry.rs`, ported from the original app): the gyro predicts and deskews each 0.1 s
frame's rotation, and KISS-ICP-style point-to-point ICP against a local voxel map finds the
pose. It never integrates the accelerometer, so it can't build up a false speed, and its speed
is capped at 3 m/s. **Lidar-inertial tracking (experimental)**, under *Use IMU*, switches to
the Kalman filter described below. It is sharper in simulation and on two
real scans (over 2 minutes each) of a furnished studio with the lidar held on its side. An earlier
version ran far outside the room on them because it trusted the L2's gyro too much (see
*Gyro drift* below). It stays off by default until it has been checked on more real scans. If
you try it, record the raw data (*Files › Record Raw Data*) so a failing scan can be replayed
with `l2replay --compare`.

1. **Hold the lidar still for about 1 second** ("Hold still — calibrating…"). The app measures
   gravity, so the map comes out level with +Z up, and the gyro's bias.
2. **Walk slowly** and keep the lidar **upright, dome up**. The L2 sees the hemisphere above
   its base, so upright it sees the whole ring of walls on every sweep; on its side it sees
   only one side of the room, and tracking is noticeably weaker (in simulation, about 3–4×
   the trajectory error). The app shows a tip if it starts tilted more than 45°. The map
   builds up live, and the sensor's path is drawn in yellow. Click **Finish** when you're done.
3. Export the finished cloud and path with **Export PLY…** and **Export Trajectory CSV…**.

How the lidar-inertial filter works (`crates/lidar-kit/src/odometry/lio.rs`). The design follows Unitree's
[point_lio_unilidar](https://github.com/unitreerobotics/point_lio_unilidar) and FAST-LIO2:

| Step | What happens |
|---|---|
| Timestamps | Every point gets its own time (packet stamp + per-sample time step, as in the Unitree SDK). IMU samples use the same lidar clock. |
| Initialization | During the still second, the mean accelerometer reading gives gravity (the map's +Z) and the mean gyro reading gives the gyro bias. Any orientation works, including holding the lidar on its side. If the sensor was actually moving, the app says so and lets the filter settle before points are kept. Motion is judged from 0.1 s averages of the gyro, because the L2's IMU (1 kHz on current firmware) picks up strong vibration from the lidar's motor: about 0.06 rad/s and 0.6 m/s² per sample even at rest. |
| IMU propagation | An iterated error-state Kalman filter carries orientation, position, velocity and both IMU biases. Each IMU sample (1 kHz on current firmware) propagates the state and its covariance. |
| Deskew | Points are collected in 0.1 s frames. The IMU-propagated pose history moves every point to where the sensor was when that point was measured, which removes the smear from walking and turning during the sweep. |
| Update | Each frame is thinned to 20 cm voxel centroids. Every centroid is matched to a plane fitted to its 5 nearest map points, and the point-to-plane distances correct the state over a few iterations (rayon-parallel). |
| Extrinsics | The L2's IMU-to-lidar offset (7.7, 14.7, −6.7 mm) is built in, so rotation doesn't show up as a false translation. |
| Mapping | Registered frames go into a voxel map (for matching) and the full-resolution output cloud. A worker thread (`mapper.rs`) does this off the UI path and publishes previews. |

Turning off *Use IMU* (or a lidar that sends no IMU data) runs scan matching without the gyro. **Check that
*Device › IMU samples / s* reads about 250 before a handheld scan.** Some L2s have the IMU
switched off in their stored work mode; turn it on under *Device › Lidar settings*.

**How sharp?** The benchmark (`cargo run --release -p lidar-kit --example odometry_bench`)
simulates a walk with the L2's real scan pattern (one elevation sweep per packet, 216 per
second, while the head turns at 5.55 Hz, so a 0.1 s frame sees only about half the circle)
and an IMU matched to a real unit (1 kHz, with motor vibration of about 0.06 rad/s and
0.6 m/s² per sample at rest: `IMU_HZ=1000 NOISE=l2real`). Held upright, the filter's
trajectory error is about 7 mm RMS and walls come out as thick as the range noise allows
(about 11.6 / 14 mm median / 90th percentile). Scan matching alone, as before, drifts by
tens of centimetres on that scan pattern (walls 15 / 25 mm). Held on its side (`SIDEWAYS=1`),
the filter's error is about 25 mm and walls 13.4 / 20 mm. The L2's range accuracy is
specified as ≤2 cm, so some fuzz is the sensor itself; `l2replay --static` (below) measures
it for your room.

**Gyro drift.** On two real scans, the L2's gyro reported turning up to about 1 rad/s faster or
slower than the lidar points showed, with the error building up over a few seconds as the
lidar was turned. At the end of one scan, with the lidar at rest, it read 0.6 rad/s and then
snapped back to zero. The cause inside the lidar isn't known. The filter used to treat the
gyro's error as nearly constant, so the gyro pulled it off the map. It now lets the lidar
points correct that error continuously (`gyro_bias_cov` in `LioTuning`). The full story is in
[docs/handheld-tracking-fixes.md](docs/handheld-tracking-fixes.md).

**Limits.** Tracking can still slip in geometrically featureless places (long blank corridors,
open fields), where the sidebar shows *frames not registered*. There is no loop closure, so
expect slow drift on long walks.

**Tracking lost (lidar-inertial filter).** A knock, a jolt or a glitch in the accelerometer can throw the speed estimate
off; the filter then leaves the map and, left alone, coasts off in a straight line at that
speed, smearing copies of the scan far outside the room. The filter now treats a speed above
3 m/s, or a frame that cannot be matched, as *tracking lost*: it goes back to the last pose
that matched, stops, and adds nothing to the scan until a frame matches the map again
(with at least a quarter of its points). The sidebar shows **● Tracking lost**. Walk back to a
spot that is already in the scan, within about 30 cm, and hold still for a moment to recover.
IMU gaps longer than 50 ms are bridged as "no acceleration" rather than by stretching the last
reading.

### Recording and reprocessing raw data

**Files › Record Raw Data…** (while connected) saves every UDP datagram from the lidar to a
`.l2raw` file, about 15 MB per minute, until you click **Stop Recording**. Start recording
before you start a handheld scan, and hold still for a second at the start, as for a live scan.
Then:

```bash
# reprocess offline: frame count, travelled distance and a wall-sharpness figure
./target/release/l2replay scan.l2raw --ply scan.ply
# compare lidar-only ICP, gyro + ICP (the app's default) and the lidar-inertial filter
# (--engine gyro|lio|icp picks one)
./target/release/l2replay scan.l2raw --compare
# check the IMU stream: rate, clocks, readings at rest, and the gyro against lidar-only
# tracking (units, axis order and sign, time offset)
./target/release/l2replay scan.l2raw --inspect
# find the IMU-to-point time offset that gives the sharpest walls
./target/release/l2replay scan.l2raw --sweep-imu-offset -10:10:2
# what each clean-up filter does to the sharpness (and --ply writes the filtered cloud)
./target/release/l2replay scan.l2raw --filters strays,close,smooth=0.05,voxel=0.02
# replay it into the app, as if the lidar were connected (lidar IP 127.0.0.1)
scripts/sim.sh --replay scan.l2raw
```

To see how much of the fuzz is the sensor itself, record a few seconds with the lidar
**standing still** and run `l2replay still.l2raw --static`: it measures wall thickness of the
raw points with no tracking at all. A handheld scan of the same room can't be sharper, before
clean-up filters (add `--filters all` to see what they make of it).

`l2replay --help` lists further options (`--tune key=value` for filter parameters, `--skip`,
`--duration`, `--max-range`). The *surface thickness* it prints is the median and 90th
percentile RMS distance of points to the best-fit plane, over flat 40 cm patches of the
finished cloud. Lower is sharper.

The tests check the pipeline end to end:
- `crates/lidar-kit/tests/odometry.rs` ray-casts a room from a sensor waved along a known path
  with a biased gyro, and checks the recovered path and the map sharpness.
- `crates/lidar-kit/tests/sim.rs` sends `l2sim`'s encoded packets through the framer, decoder
  and odometry: a noisy simulated walk must keep walls under 16 mm thick (90th percentile),
  the default tracker must stay in the room on a 30 s sideways walk with a knock and a 10 %
  accelerometer scale error, a stream without IMU data must fall back to lidar-only tracking, a start on the move must
  be detected, and a half-second accelerometer jolt must not make the scan run away.
- `crates/lidar-kit/examples/odometry_bench.rs` is the benchmark used to tune the filter. It
  compares engines on the simulated walk (`ENGINES=icp,lio`), models a real unit's IMU
  (`IMU_HZ=1000 NOISE=l2real`) or a lidar held on its side (`SIDEWAYS=1`), can turn individual
  noise sources off (`NOISE=ideal`, …), overrides filter settings (`LIO=key=value,…`,
  `FRAME=seconds`), scores the clean-up filters against the true surfaces
  (`FILTERS=all,voxel` or `FILTERS=strays,close,smooth=0.05,voxel=0.02`), can walk a bare
  15 × 5 × 5 m hall instead of the furnished room (`CORRIDOR=1`, a made-up stress test, not a
  model of a real scan), add an accelerometer scale
  error (`ACCEL_SCALE=1.08,1,1`), injects faults
  (`KNOCK=t0:seconds:m/s²` adds an accelerometer jolt, `BLACKOUT=t0:seconds` blinds the lidar,
  `IMU_DROP=t0:seconds` cuts the IMU stream), and can dump the
  stream as a `.l2raw` file (`DUMP=walk.l2raw`).
- `crates/lidar-kit/src/filters.rs` has unit tests for each clean-up filter (a noisy wall
  flattened to under 4 mm, corners kept square, strays removed, far views dropped).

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
| `display` | `settings`: `color_field`, `point_size`, `show_grid`, `show_axes`, `show_trajectory`, `level_with_gravity`, `limit_points_while_moving`, `interactive_point_budget` |
| `range_filter` | `min`, `max` (m) |
| `set_filters` | `settings`: `drop_strays`, `min_intensity`, `prefer_close`, `smooth`, `smooth_radius` (m), `voxel`, `voxel_size` (m) |
| `show_filtered` | `on` (show the filtered scan, and export it) |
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
  src/cloud.rs                Point / cloud types, viewpoints, bounds, colour-range statistics
  src/filters.rs              Clean-up filters: strays, prefer close, smoothing, voxel average
  src/ply.rs                  PLY export / import
  src/demo.rs                 Synthetic demo cloud
  src/sim.rs                  Simulated L2: ray-cast scene → real point/IMU/version/ACK packets
  src/recording.rs            .l2raw raw-packet recording format (writer and reader)
  src/odometry/               Handheld motion correction:
    lio.rs                    Lidar-inertial iterated error-state Kalman filter (default)
    icp_odometry.rs           Lidar-only ICP pipeline (fallback without IMU)
    handheld.rs               HandheldOdometry: picks an engine, shared config/status
    mapper.rs                 HandheldMapper: runs the odometry on a worker thread
    voxel_map.rs, icp.rs      Voxel map with k-nearest search; point-to-point ICP
    linalg.rs, gyro.rs, pose.rs   Small fixed-size linear algebra, gyro integration, poses
    quality.rs                Surface-thickness (wall sharpness) metric
  examples/odometry_bench.rs  Simulated-walk benchmark for the odometry engines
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
crates/l2sim/                 Fake lidar for testing without hardware (also replays .l2raw)
  src/bin/l2replay.rs         Offline reprocessing of .l2raw recordings
third_party/xattr/            Patched copy of xattr 0.2.3 (see below)
resources/Info.plist          macOS app bundle Info.plist template
scripts/                      build / run / probe / sim / test / clean
docs/protocol.md              Notes on the L2 packet format
docs/handheld-tracking-fixes.md  Why real handheld scans failed, and the fixes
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
| *IMU samples / s* is 0, or `l2replay` reports "0 IMU samples" | The lidar's IMU is switched off in its work mode, and handheld scans fall back to lidar-only tracking. Tick **Send IMU data** under *Device › Lidar settings* and click **Apply to Lidar**, or run `scripts/probe.sh --work-mode 0`. |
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

- Loop closure and pose-graph optimisation for long walks
- Online estimation of the IMU-to-lidar time offset and extrinsic calibration
- Ground‑plane fitting and measurements
- Saving per-point viewpoints in PLY files, so *prefer close* works on reopened scans
- 2D mode and IP configuration from the app
- Exporting to LAS/LAZ and E57

---
marp: true
theme: default
paginate: true
---

# Micromouse Physics & Maze-Solving Simulator
### High-Fidelity Cornering Dynamics, 3D CAD Chassis & Multi-Language Solver Studio

- **Desktop GUI (`mmsim-gui`)**: Clean Linux-native Rust GUI (`eframe`/`egui`)
- **Companion CLI (`mmsim`)**: Headless batch runs, parameter sweeps, CAD & maze tools
- **Multi-Language SDK**: Write solvers natively in **C**, **C++**, or **Rust**

---

## 1. How the Simulation Loop Works

- **Physics Engine (`1000 Hz`, $\Delta t = 1\text{ ms}$)**:
  - Integrates 2D rigid-body pose $(x, y, \theta)$ and body velocities $(v_x, v_y, \omega)$
  - Evaluates static ($\mu_s$) vs. kinetic ($\mu_k$) friction circle & tire load sensitivity
  - Resolves exact 2D convex-hull collisions from your **3D CAD mesh** against walls & `12 mm` posts
- **Sensor & Solver Loop (`50 Hz` default, configurable `20–200 Hz`)**:
  - Casts 5 ToF/IR range rays: `front`, `front_left (+45°)`, `front_right (-45°)`, `left (+90°)`, `right (-90°)`
  - Packages IMU (`gyro_yaw_rad`, `gyro_yaw_rate_rps`, accelerations) + wheel encoders
  - Invokes your C / C++ / Rust `mm_step()` function and applies the returned `MmCommand`

---

## 2. Using the Desktop GUI (`mmsim-gui`)

Launch from `simulation/`:
```bash
cargo run --release -p mm-gui
# or directly: ./target/release/mmsim-gui
```

**Four Focused Sidebar Cards:**
1. **Maze**: Pick a preset, generate a random `16x16`, or click **Edit Walls** to toggle walls directly on the 2D canvas.
2. **Robot (3D CAD & Grip)**: Load `.stl` / `.obj` CAD meshes and tune **Weight (`g`)**, **Tire Grip ($\mu$)**, and **Sensor Rate (`Hz`)**.
3. **Solver (C / C++ / Rust)**: Pick or load any `.c`, `.cpp`, `Cargo.toml`, or `.so` — auto-compiled in one click!
4. **Live Telemetry**: Track time, speed, lateral cornering G's, tire grip load bar, and trail color mode.

**Playback Bar & Shortcuts:**
- `Space`: Play / Pause | `R`: Reset | `Step`: Single sensor tick
- Speed buttons (`0.25x`, `0.5x`, `1x`, `2x`, `5x`, `10x`) + **Timeline Scrubber** to inspect any corner!

---

## 3. Reading the 2D View & Gradient Color Trails

- **Run Progress Trail**: Smooth cyan $\rightarrow$ emerald $\rightarrow$ gold $\rightarrow$ coral $\rightarrow$ magenta gradient showing chronological path progression from Start (`S`) to Goal (`G`).
- **Speed & Grip Trail**: Cool blue (slow) $\rightarrow$ green/yellow (fast) $\rightarrow$ **bright red-orange** at exact points where cornering demand exceeds $\mu_s F_N$ and the tires drift!

![16x16 Run Progress Trail](images/trail_progress_16x16.png)

---

## 4. Customizing Your 3D CAD Chassis & Traction

Export your Micromouse assembly from SolidWorks, Fusion 360, Onshape, FreeCAD, or KiCad as **`.stl`** (Binary or ASCII) or **`.obj`**:

- **Automatic Geometric & Inertial Extraction**:
  - Bounding dimensions ($L \times W \times H$, auto-detecting `mm` vs `m`)
  - Signed mesh volume, Center of Mass offset, and rotational inertia $I_{zz}$
  - Top-down shaded 3D triangles + 2D convex hull for wall collision physics
- **Robot Profile (`.toml`)** or Live Sliders:
  ```toml
  name = "Featherweight Silicone Racer (58g)"
  cad_file = "featherweight_racer.stl"
  mass_kg = 0.058
  mu_static = 1.20
  mu_kinetic = 0.88
  ```

---

## 5. Implementing Solvers in C, C++, or Rust

All three languages use the same zero-overhead C ABI (`sdk/c/micromouse_api.h`):

- **C (`my_solver.c`)**:
  ```c
  #include "micromouse_api.h"
  void mm_init(const MmConfig* cfg) { /* setup map */ }
  MmCommand mm_step(const MmSensorReading* s) {
      // Accelerate at +20 deg relative steering angle toward 0.90 m/s
      if (!s->wall_left) return mm_cmd_vector(20.0f, 0.90f, 5.0f, "Left Arc");
      return mm_cmd_vector(0.0f, 1.20f, 6.0f, "Straight");
  }
  ```
- **C++20 (`my_solver.cpp`)**: Subclass `mm::Solver` + `MM_EXPORT_CPP_SOLVER(MySolver)`
- **Rust (`src/lib.rs`)**: Implement `MicromouseSolver` + `export_solver!(MySolver::new())`
- **Three Actuation Modes**:
  1. `mm_cmd_vector(angle_deg, speed_mps, accel_mps2, status)` — steered arc vector
  2. `mm_cmd_twist(speed_mps, yaw_rate_dps, accel_mps2, status)` — linear + angular velocity
  3. `mm_cmd_wheels(left_mps, right_mps, accel_mps2, status)` — dual H-bridge wheel speeds

---

## 6. Configuring Mazes (GUI & CLI)

- **Interactive GUI Wall Editor**: Toggle **Edit Walls**, click any cell border to add/remove walls, and click **Save...** to export `.maze`.
- **Human-Readable ASCII `.maze` Files**:
  ```text
  +---+---+---+---+
  |       | G   G |
  +   +---+   +   +
  | S |       |   |
  +---+---+---+---+
  ```
- **CLI Maze Commands**:
  ```bash
  mmsim maze list
  mmsim maze generate --width 16 --height 16 --seed 2026 -o custom.maze
  mmsim maze set-wall custom.maze --col 0 --row 1 --dir east --present true
  mmsim maze show custom.maze
  ```

---

## 7. Powerhouse CLI Workflows (`mmsim`)

Everything in the GUI — plus automated sweeps, scaffolding, and headless exports:

```bash
# 1. Scaffold a new solver from the examples/ templates
./target/release/mmsim algo init --lang <c|cpp|rust> ./my_solver

# 2. Run headless + export 2D PNG, SVG, CSV telemetry, and JSON replay
./target/release/mmsim run \
  --maze apec_classic_16x16 \
  --algo /path/to/your_solver.c \
  --mass-g 95 --mu-static 0.85 \
  --render-png run.png --export-csv telemetry.csv

# 3. Sweep Mass x Tire Friction across 9 configurations in one command
./target/release/mmsim sweep \
  --maze cornering_benchmark_12x12 \
  --algo /path/to/your_solver.c \
  --masses-g "58,95,168" --mu-statics "0.40,0.85,1.25"
```

No maze solvers are included on purpose: micromouse contestants are expected to write their own. Start from the `examples/` templates, and keep any private solvers in a sibling `../algorithms/` folder, which `mmsim-gui` discovers automatically.

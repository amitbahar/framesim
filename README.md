# framesim — a 2D classical mechanics sandbox

A small, elegant C++ program for exploring Newtonian mechanics in 2D. You create
point masses, attach forces to them, and watch them move. You can also define
**non-inertial reference frames** that move along prescribed paths, switch the
camera into any of them, and click a particle to see every force acting on it,
including the **fictitious forces** that appear in that frame.

Target platform: **Linux** (should also build on macOS/Windows with minor changes).

---

## Goals

- **Correct physics, simple core.** One integrator, one inertial world, no special cases.
- **Frames are views, not simulations.** Non-inertial frames never change the dynamics.
  They only change how the state is shown.
- **Inspectable.** Every force on a selected particle is shown as a labeled vector,
  with a numerical check that the forces add up to the observed acceleration.
- **Pure C++.** Physics and rendering in one language, one build.

## Features

### v0.1 — minimum viable sandbox
- [ ] Create, move, and delete point masses (mass, initial position, initial velocity)
- [ ] Attach forces per particle: constant force, uniform gravity field, linear drag
- [ ] Fixed-timestep simulation with pause / step / speed control
- [ ] Inertial ("lab") view with pan and zoom
- [ ] Particle trails

### v0.2 — reference frames
- [ ] Define frames with a prescribed origin path `R(t)` and orientation `θ(t)`
- [ ] Preset motions: stationary, constant velocity, constant acceleration,
      uniform rotation, circular orbit, oscillation (combinable)
- [ ] Switch the camera between the lab frame and any user frame
- [ ] Trails drawn in the active frame's coordinates
- [ ] Draw the active frame's axes and the other frames' origins

### v0.3 — force inspector
- [ ] Click a particle to select it
- [ ] Panel listing real forces and (in a non-inertial frame) fictitious forces
- [ ] Force vectors drawn on the particle, color-coded by type
- [ ] Consistency check: `ΣF` vs. `m·a′` measured in the frame

### v0.4 — interactions
- [x] Springs between two particles, or between a particle and a fixed point
- [x] Mutual gravity between every pair of particles

### Later
- [ ] Rigid rods between particles
- [ ] Energy / momentum plots (ImPlot)
- [ ] Save / load scenes (JSON)
- [ ] Scripted scenario presets (Foucault-style rotating table, merry-go-round, accelerating elevator)

---

## Physics model

### State and integration

The world is a single **inertial frame**. Each particle has mass `m`, position `r`,
and velocity `v` in world coordinates. At each fixed step `dt`:

```
a = (Σ real forces) / m
(r, v) ← integrate(r, v, a, dt)
```

The default integrator is **RK4**, because forces may depend on velocity (drag).
**Velocity Verlet** is available as an option for conservative systems, since it
conserves energy well over long runs.

The simulation uses a fixed timestep with an accumulator, so physics stays
independent of the frame rate:

```cpp
accumulator += frameTime * timeScale;
while (accumulator >= dt) { world.step(dt); accumulator -= dt; }
```

### Interactions

Besides the per-particle forces, two kinds of real force couple the particles:

- **Springs.** A Hooke spring with stiffness `k` and rest length `L` joins
  particle `a` to particle `b`, or to a fixed world point. With `d` the vector
  from the particle to the other end, the force on it is `k·(|d| − L)·d/|d|`.
- **Mutual gravity.** When switched on, every pair attracts with
  `G·m₁·m₂·d / (|d|² + ε²)^(3/2)`. The softening length `ε` keeps the force
  finite when two particles pass close to each other; `ε = 0` is exact Newtonian gravity.

Because these forces depend on other particles, all particles are advanced
together in one integrator step. Both appear in the inspector as real forces.

### Reference frames

A frame `F` is defined by:

| Quantity | Meaning |
|---|---|
| `R(t)` | position of the frame origin in world coordinates |
| `θ(t)` | orientation of the frame's axes relative to the world axes |
| `V = Ṙ`, `A = R̈` | origin velocity and acceleration |
| `ω = θ̇`, `α = θ̈` | angular velocity and angular acceleration (scalars in 2D) |

Derivatives come analytically from the motion presets. Finite differences are
used only as a fallback for arbitrary user-defined paths.

Let `Q(θ)` be the 2D rotation matrix. A world-frame state transforms into frame `F` as

```
r′ = Qᵀ(θ) · (r − R)
v′ = Qᵀ(θ) · (v − V) − ω × r′
```

where, in 2D, `ω × (x, y) = ω · (−y, x)`.

### Fictitious forces (shown in the inspector)

All of these are expressed in frame coordinates, for a particle with mass `m`,
position `r′`, and velocity `v′` in frame `F`:

| Force | Formula | 2D form |
|---|---|---|
| Translational | `−m·A′`, where `A′ = Qᵀ(θ)·A` | `−m·A′` |
| Euler | `−m·α × r′` | `−m·α·(−y′, x′)` |
| Coriolis | `−2m·ω × v′` | `−2m·ω·(−v′ᵧ, v′ₓ)` |
| Centrifugal | `−m·ω × (ω × r′)` | `+m·ω²·r′` |

Real forces are rotated into the frame with `Qᵀ(θ)`.

**Consistency check:** the sum of real and fictitious forces should equal `m·a′`,
where `a′` is the particle's acceleration measured in the frame. The inspector shows
both and the residual, which is a built-in test of the whole pipeline.

### Trails in a moving frame

Trails store **world-frame samples with timestamps** `(tᵢ, rᵢ)`. When drawing in
frame `F`, each sample is transformed with that frame's pose *at its own time*:

```
r′ᵢ = Qᵀ(θ(tᵢ)) · (rᵢ − R(tᵢ))
```

That way, switching frames instantly redraws the full history correctly. A straight
inertial path becomes the familiar curved path in a rotating frame.

---

## Architecture

```
framesim/
├── CMakeLists.txt
├── README.md
├── src/
│   ├── main.cpp              # window, main loop, wiring
│   ├── core/                 # pure physics, no graphics dependencies
│   │   ├── Vec2.hpp          # small 2D vector type
│   │   ├── Particle.hpp      # mass, position, velocity, attached force ids
│   │   ├── Force.hpp         # Force interface + implementations, Spring
│   │   ├── Integrator.hpp    # RK4, velocity Verlet
│   │   ├── Frame.hpp         # prescribed motion, transforms, fictitious forces
│   │   ├── Motion.hpp        # motion presets with analytic derivatives
│   │   └── World.hpp/.cpp    # owns particles, forces, frames; step(dt)
│   └── app/                  # everything that touches raylib / ImGui
│       ├── Camera.hpp        # pan/zoom, world<->screen, active frame
│       ├── Renderer.hpp/.cpp # particles, trails, axes, force arrows
│       ├── Picking.hpp       # click → nearest particle in active view
│       └── Panels.hpp/.cpp   # ImGui: scene editor, frame list, inspector
└── tests/
    └── core_tests.cpp        # physics tests (no graphics)
```

**Rule:** `core/` must never include raylib or ImGui. This keeps the physics
testable on its own and reusable later, for example with a pybind11 module.

### Core interfaces (sketch)

```cpp
struct Force {
    virtual ~Force() = default;
    virtual Vec2 eval(const Particle& p, double t) const = 0;
    virtual std::string_view name() const = 0;
};

struct Motion {                        // prescribed frame motion
    virtual Vec2   R(double t) const = 0;
    virtual Vec2   V(double t) const = 0;
    virtual Vec2   A(double t) const = 0;
    virtual double theta(double t) const = 0;
    virtual double omega(double t) const = 0;
    virtual double alpha(double t) const = 0;
};

struct ForceReport {                   // what the inspector shows
    std::vector<std::pair<std::string, Vec2>> real;
    std::vector<std::pair<std::string, Vec2>> fictitious;
    Vec2 sum, measuredMA;              // for the consistency check
};

class Frame {
public:
    Vec2 toFramePos(Vec2 r, double t) const;
    Vec2 toFrameVel(Vec2 r, Vec2 v, double t) const;
    ForceReport report(const Particle& p, const World& w, double t) const;
};
```

---

## Dependencies

| Library | Purpose | How it's obtained |
|---|---|---|
| [raylib](https://github.com/raysan5/raylib) | window, 2D drawing, input | CMake `FetchContent` |
| [Dear ImGui](https://github.com/ocornut/imgui) | UI panels | CMake `FetchContent` |
| [rlImGui](https://github.com/raylib-extras/rlImGui) | ImGui ↔ raylib bridge | CMake `FetchContent` |
| [ImPlot](https://github.com/epezent/implot) *(optional, later)* | live plots | CMake `FetchContent` |

The physics core uses only the C++ standard library.

### System packages (Ubuntu / Debian)

```bash
sudo apt install build-essential cmake git \
    libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev \
    libxcursor-dev libxi-dev
```

On Fedora:

```bash
sudo dnf install gcc-c++ cmake git mesa-libGL-devel libX11-devel \
    libXrandr-devel libXinerama-devel libXcursor-devel libXi-devel
```

For a native Wayland build, also install `wayland-devel` / `libwayland-dev` and
`libxkbcommon-dev`, and configure raylib with `-DGLFW_BUILD_WAYLAND=ON`.

---

## Build

```bash
git clone <repo-url> framesim
cd framesim
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/framesim
```

### CMakeLists.txt (outline)

ImGui and rlImGui don't ship CMake targets, so they are compiled as a small
static library from their sources.

```cmake
cmake_minimum_required(VERSION 3.20)
project(framesim CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)

# Pin each GIT_TAG to a specific release/commit for reproducible builds.
FetchContent_Declare(raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG        master)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)

FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        master)

FetchContent_Declare(rlimgui
    GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git
    GIT_TAG        main)

FetchContent_MakeAvailable(raylib imgui rlimgui)

add_library(imgui_rl STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${rlimgui_SOURCE_DIR}/rlImGui.cpp)
target_include_directories(imgui_rl PUBLIC ${imgui_SOURCE_DIR} ${rlimgui_SOURCE_DIR})
target_link_libraries(imgui_rl PUBLIC raylib)

# Physics core: no graphics dependencies
add_library(framesim_core INTERFACE)
target_include_directories(framesim_core INTERFACE src)

add_executable(framesim
    src/main.cpp
    src/core/World.cpp
    src/app/Renderer.cpp
    src/app/Panels.cpp)
target_link_libraries(framesim PRIVATE framesim_core imgui_rl)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(framesim PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Tests
enable_testing()
add_executable(core_tests tests/core_tests.cpp)
target_link_libraries(core_tests PRIVATE framesim_core)
add_test(NAME core_tests COMMAND core_tests)
```

---

## Controls (planned)

| Input | Action |
|---|---|
| Left click | select particle → opens inspector |
| Right drag / middle drag | pan |
| Mouse wheel | zoom |
| `Space` | pause / resume |
| `→` | single step (while paused) |
| `[` / `]` | slow down / speed up time |
| `1`…`9` | switch view to frame *n* (`0` = lab frame) |
| `T` | toggle trails |
| `F` | toggle force arrows on selected particle |

## Visual conventions

| Element | Style |
|---|---|
| Real forces | solid arrows |
| Fictitious forces | dashed arrows, distinct color per type (translational, Euler, Coriolis, centrifugal) |
| Net force | thicker arrow |
| Active frame axes | drawn at frame origin; other frames shown as small markers |
| Arrow scaling | one global "force → pixels" scale, adjustable in the UI |

---

## Tests (core only)

1. **Free particle, lab frame:** moves in a straight line at constant velocity.
2. **Uniform gravity:** matches the analytic parabola to integrator tolerance.
3. **Rotating frame, free particle:** the frame-observed path matches the analytic
   transform, and `ΣF_fictitious ≈ m·a′`.
4. **Uniformly accelerating frame:** the translational force equals `−m·A′`; other
   fictitious forces are zero.
5. **Energy:** with Verlet and a conservative force, energy drift stays bounded over
   10⁶ steps.
6. **Springs:** an anchored spring matches the harmonic oscillator; two joined
   particles oscillate with the reduced mass while their centre of mass moves uniformly.
7. **Mutual gravity:** a two-body circular orbit matches the analytic one, conserves
   momentum and energy, and is at rest in the co-rotating frame.

---

## Glossary

- **Point mass:** a particle with mass but no size or orientation.
- **Inertial frame:** a frame where Newton's second law holds with real forces only.
- **Non-inertial frame:** an accelerating and/or rotating frame. In it, Newton's
  law holds only once fictitious forces are added.

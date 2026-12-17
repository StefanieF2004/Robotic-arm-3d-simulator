# OmArm Robot Arm — 3D Simulator (Three.js)

A web-based simulator of the **OmArm** robot arm (5 servo joints + servo gripper), built with **Three.js**.
The scene is made **exclusively from the original STL parts** in `public/models/`, with no cylinders, boxes or other
drawn stand-ins. The position of every part was obtained by measuring the geometry of the STL files themselves.

The simulator includes forward kinematics (Denavit–Hartenberg), inverse kinematics with multiple solutions,
the Jacobian and singularities, a workspace that stops motion at its boundary, a moving gripper, trajectory export,
and a REST + WebSocket API.

### ▶ [Live demo — try the arm in your browser](https://stefanief2004.github.io/Robotic-arm-3d-simulator/)

The live demo runs entirely in the browser (no installation). The REST/WebSocket API is available only when the
project is run locally with `npm start`.

> The user interface and the detailed project notes (`CALIBRATION-GUIDE-MK.md`, `SPECIFICATION-CHECKLIST-MK.md`)
> are in Macedonian. UI labels are quoted below in Macedonian with their English meaning.

![Simulator overview: forward kinematics in the home pose](docs/images/01-forward-kinematics-home-pose.png)

---

## Contents

1. [Features](#features)
2. [Quick start](#quick-start)
3. [Interface overview](#interface-overview)
4. [Feature walkthrough with screenshots](#feature-walkthrough-with-screenshots)
   1. [Forward kinematics — joint sliders](#1-forward-kinematics--joint-sliders)
   2. [Workspace boundary — motion stops](#2-workspace-boundary--motion-stops)
   3. [Singularity warning](#3-singularity-warning)
   4. [Gripper control](#4-gripper-control)
   5. [Inverse kinematics — position sliders and 3D target](#5-inverse-kinematics--position-sliders-and-3d-target)
   6. [Inverse kinematics — fixed orientation with live tracking](#6-inverse-kinematics--fixed-orientation-with-live-tracking)
   7. [Workspace envelope and reachable points](#7-workspace-envelope-and-reachable-points)
   8. [Inverse kinematics — position only, computed on demand](#8-inverse-kinematics--position-only-computed-on-demand)
   9. [Data — joint angles and TCP pose](#9-data--joint-angles-and-tcp-pose)
   10. [Data — Jacobian and singularities](#10-data--jacobian-and-singularities)
   11. [Data — Denavit–Hartenberg parameters](#11-data--denavithartenberg-parameters)
   12. [Export, JSON and integration](#12-export-json-and-integration)
5. [The robot: STL parts and joints](#the-robot-stl-parts-and-joints)
6. [Kinematics](#kinematics)
7. [Workspace and limits](#workspace-and-limits)
8. [Gripper mechanism](#gripper-mechanism)
9. [Configuration](#configuration)
10. [REST and WebSocket API](#rest-and-websocket-api)
11. [Tests and checks](#tests-and-checks)
12. [Live demo on GitHub Pages](#live-demo-on-github-pages)
13. [Project structure](#project-structure)
14. [Screenshot index](#screenshot-index)
15. [Measuring the STL parts](#measuring-the-stl-parts)
16. [Technologies](#technologies)
17. [STL model copyright](#stl-model-copyright)

---

## Features

| Area | What is implemented |
|---|---|
| 3D model | 12 STL files (15 parts in the scene; the links and spacers are reused copies), joint hierarchy, coordinate axes on every joint, TCP |
| Forward kinematics | DH parameters derived automatically from the measured axes; X, Y, Z position, Roll/Pitch/Yaw orientation and the 4×4 homogeneous matrix |
| Inverse kinematics | Numerical Levenberg–Marquardt / DLS with joint limits, multiple start points and **multiple solutions** (shoulder front/back, elbow +/−, wrist +/−) |
| Live IK | X/Y/Z and Roll/Pitch/Yaw sliders; the robot follows the target immediately; the target marker can be dragged or rotated with the mouse |
| Jacobian | 6×5 Jacobian, 5×5 "task" Jacobian, determinant, σmin, condition number κ |
| Singularities | Detection (stretched elbow, q₅ ≈ 0, wrist above the base axis) and warning |
| Workspace | Cloud of reachable points and envelope; collision with the floor and the base → motion **stops at the boundary** |
| Gripper | 1:1 gears + parallelogram links, 0–100 % opening, distance between the jaws in mm |
| Animation | Smooth motion between poses with adjustable speed, demo sequence (grab and lift), TCP trail |
| Export | Trajectory as CSV and JSON, copy of the whole state as JSON, loading a custom configuration or STL part |
| API | REST (Express) and WebSocket (`ws`) using the same kinematics core as the browser |

---

## Quick start

Requirements: [Node.js](https://nodejs.org) **18 or newer** (npm is included).

1. Download the project: on the GitHub page click **Code → Download ZIP** and unzip it
   (or, if you have Git, `git clone <repository-URL>`).
2. Open a terminal in the project folder and run:

```bash
npm install
npm start
```

`npm start` runs both at the same time:

* the web app at **http://localhost:5173** (open this address in the browser)
* the API at **http://localhost:3001** (WebSocket at `ws://localhost:3001/ws`)

> **Important:** `index.html` cannot be opened by double-clicking it (`file://`). Browsers do not allow loading
> STL files from disk that way, so the app must always run through a local server (`npm run dev` or `npm start`).

### All commands

| Command | What it does |
|---|---|
| `npm start` | Web app (Vite) + API server |
| `npm run dev` | Web app only, without the API |
| `npm run server` | API server only; also serves the `dist/` folder if it exists |
| `npm run build` | Production build into `dist/` |
| `npm run preview` | Preview of the build |
| `npm test` | Automated tests (17) |
| `npm run validate` | Static project check (84 checks) |

The API port can be changed with the `API_PORT` variable (for example `API_PORT=4000 npm run server`).

---

## Interface overview

The window has three areas:

* **Top bar** — project title, load status ("12 STL датотеки вчитани (15 делови)" = 12 STL files loaded, 15 parts),
  API badge ("API: WS ●" when the WebSocket is connected, "API: REST" when only REST works,
  "Без API (само прелистувач)" when there is no server, as on the live demo) and the reset button ("Ресетирај").
* **3D view ("3D приказ")** — the arm on a grid floor. Mouse: left button rotates, wheel zooms, right button pans.
  Toolbar buttons: "Оски на зглобови" (joint axes), "Траг" (TCP trail), "Почетен поглед" (default view),
  "Горе" (top view), "Странично" (side view). The box in the top-left corner (HUD) always shows the TCP position
  X/Y/Z in mm, the orientation Roll/Pitch/Yaw, the gripper opening in % and mm, and warnings. The legend in the
  bottom-left explains the marker colours: green "достижна" (reachable), orange "само позицијата" (position only),
  red "недостижна" (unreachable) and cyan "траг на TCP" (TCP trail). The frame rate is shown in the bottom-right.
* **Side panel** with four tabs: "Зглобови" (joints), "Инверзна" (inverse kinematics), "Податоци" (data)
  and "Експорт" (export).

---

## Feature walkthrough with screenshots

### 1. Forward kinematics — joint sliders

![Forward kinematics in the home pose](docs/images/01-forward-kinematics-home-pose.png)

The **Joints** tab ("Зглобови", "Контрола на зглобови") has one slider and one number field per actuator:

| Slider | Joint | Range |
|---|---|---|
| "Основа" (base, Z axis) | J1 — base rotation, full circle | −180° … 180° |
| "Рамо" (shoulder, Y axis) | J2 — upper arm tilt, MG996R | −90° … 90° |
| "Лакот" (elbow, Y axis) | J3 — elbow bend, MG996R | −90° … 90° |
| "Зглоб 1" (wrist 1, Z axis) | J4 — forearm roll, SG90 | −90° … 90° |
| "Зглоб 2" (wrist 2, Y axis) | J5 — gripper pitch, SG90 | −90° … 90° |
| "Зглоб 3 · Грипер" (wrist 3 · gripper) | gripper opening, SG90 | 0 … 100 % |

Moving a slider (or typing a value) moves the STL parts immediately and recomputes forward kinematics.
The screenshot shows the **home pose** `[0, 30, 60, 0, 60]`: the HUD reads TCP X 223.7, Y −26.0, Z 107.9 mm and
RPY −180°, 30°, −180°. The thin coloured lines are the joint coordinate axes, and the red/green/blue arrows with
the small green cube are the IK target marker, which follows the TCP. A slider value turns orange when the joint
reaches its limit.

### 2. Workspace boundary — motion stops

![Motion stopped at the workspace boundary](docs/images/02-workspace-boundary-stop.png)

The arm is not allowed to go **below the floor or into the base**. Here the shoulder was pushed down while the elbow
and wrist were bent, so the gripper would have gone through the floor. The simulator stopped the motion at the last
allowed pose (shoulder 53.8°, TCP Z = 6.9 mm, just above the floor) and showed the red banner
"Граница на работниот простор: судир со подот (подлактица). Движењето е запрено." — *workspace boundary: collision
with the floor (forearm), the motion is stopped*. The same check protects inverse kinematics, animations, the demo
and the API (see [Workspace and limits](#workspace-and-limits)). The cyan curves are the TCP trail.

### 3. Singularity warning

![Singularity warning with a stretched elbow](docs/images/03-singularity-warning.png)

With the elbow almost straight (J3 = 1.4°) the arm is close to a **singular configuration**: some directions of
motion are lost and small target changes would need large joint changes. The HUD shows
"⚠ близу сингуларитет" (*near singularity*). The details (determinant, σmin, κ and the type of singularity) are on
the Data tab, see [section 10](#10-data--jacobian-and-singularities).

### 4. Gripper control

![Gripper control at 43 %](docs/images/04-gripper-control.png)

The sixth slider "Зглоб 3 · Грипер" opens the gripper from 0 % (closed) to 100 % (open). Below the joint sliders are
the buttons "Нулта позиција" (zero position, arm straight up), "Работна поза" (home pose) and "Демо движење"
(demo motion: turn, lower to an object, grab, lift). The panel "Грипер — паралелни прсти (SG90 + запченици)"
shows the opening ("Отворање", here 43 %) and the distance between the jaws ("Растојание меѓу челустите", here 16.4 mm),
and has open / 50 % / close buttons.

In the 3D view all gripper parts move as in the real mechanism: the SG90 turns the right gear, the left gear turns
the opposite way, and the white links keep the red fingers parallel (see [Gripper mechanism](#gripper-mechanism)).
In this screenshot J5 is at its 90° limit, so its value is shown in orange.

### 5. Inverse kinematics — position sliders and 3D target

![Inverse kinematics position sliders and target marker](docs/images/05-ik-position-sliders.png)

The **Inverse** tab ("Инверзна") sets a target for the TCP instead of joint angles.
"Инверзна кинематика – Позиција" has X and Y sliders (−400 … 400 mm) and Z (0 … 500 mm), and
"Инверзна кинематика – Ориентација" has Roll, Pitch and Yaw (−180° … 180°).
The target is also shown in 3D as a marker with a move gizmo (the yellow arrows appear while the marker is grabbed
with the mouse): dragging it updates the sliders. Here the target is X −70, Y −166, Z 180 mm and the arm reaches it
exactly. The orientation sliders are greyed out because the "position only" mode is active, so they just display the
resulting orientation.

### 6. Inverse kinematics — fixed orientation with live tracking

![Fixed orientation mode with live tracking](docs/images/06-ik-fixed-orientation-live.png)

"Контроли за инверзна кинематика" (IK controls):

* "Фиксирана ориентација (позиција + насока на прстите од Roll/Pitch/Yaw)" — **fixed orientation**: the solver
  reaches the position *and* points the fingers in the direction given by Roll/Pitch/Yaw.
* "Само позиција (ориентацијата е слободна)" — **position only**: orientation is free, so more poses are reachable.
* "Живо следење додека ги влечам лизгачите" — **live tracking**: the arm moves while a slider is dragged.
* "Прикажи достижливи точки" / "Прикажи workspace (работен простор)" — show reachable points / the workspace envelope.
* "Пресметај" (compute) and "Ресетирај" (reset).

In this screenshot fixed orientation and live tracking are on, and Roll −108°, Pitch −103°, Yaw 94° tilt the gripper
sideways while the TCP stays on target. The arm has 5 joints, so it can match the position and the finger direction;
rotation around the finger axis itself is set by the construction, and the status text says how far it differs.

### 7. Workspace envelope and reachable points

![Workspace envelope and reachable points](docs/images/07-workspace-envelope-reachable-points.png)

With both checkboxes on, the simulator samples thousands of random joint configurations and draws:

* **reachable points** — small dots where the TCP can be (only poses without floor/base collision are kept);
* **workspace envelope** — the blue wireframe dome around them (the outer limit of the reach, ≈ 358 mm from the shoulder).

The buttons under "Пресметај" control the marker: "Маркер: помести" (move), "Маркер: ротирај" (rotate) and
"Од тековната" (set the target to the current TCP). The help text explains the colours (green = reachable,
orange = position reachable but not the direction, red = outside the workspace), and
"Брзина на анимација („Пресметај“)" sets the animation speed for computed motions (10 … 240 °/s, default 60 °/s).

### 8. Inverse kinematics — position only, computed on demand

![Position-only target before computing](docs/images/08-ik-position-only-target.png)

![The arm after reaching the computed solution](docs/images/09-ik-solution-reached.png)

With **live tracking off**, the target marker can be moved freely (first image, yellow gizmo) while the arm stays
still. Pressing "Пресметај" runs the solver from many start points, lists every different solution
(shoulder front/back, elbow +/−, wrist +/−) and animates the arm to the one closest to the current pose
(second image, target X −136, Y 10, Z 261 mm reached). If the target cannot be reached, the status explains why
and "Најблиска" moves the arm to the closest possible pose.

### 9. Data — joint angles and TCP pose

![Data tab: joint angles and TCP](docs/images/10-data-angles-and-tcp.png)

The **Data** tab ("Податоци"), panel "Агли и крајна точка (TCP)", lists every joint angle in degrees and radians
plus the gripper (% and mm), and shows the TCP position X/Y/Z (mm) and orientation Roll/Pitch/Yaw (°) in large tiles.
"Хомогена матрица T₀,TCP (4×4)" opens the full homogeneous transformation from the base to the TCP.
All values update in real time with every motion. The values in the screenshot belong to the solution from section 8
(J2 at its −90° limit).

### 10. Data — Jacobian and singularities

![Jacobian and singularities](docs/images/11-jacobian-and-singularities.png)

"Јакобијан и сингуларности" shows the 6×5 geometric Jacobian in world coordinates: the first three rows are linear
velocity (mm/rad) and the last three angular velocity (rad/rad), one column per joint. Because the arm has 5 joints,
the determinant, σ and κ are computed on the square 5×5 **task Jacobian** (position + the two rotations that change
the finger direction, scaled ×100 mm):

| Value | Meaning | In the screenshot |
|---|---|---|
| det(J задачен 5×5) | determinant of the task Jacobian; close to 0 = singular | 2.545e+10 |
| Најмала сингуларна вредност σmin | smallest singular value | 3.190e+1 |
| Број на условеност κ | σmax/σmin; large = near singularity | 9.59 |
| Состојба | state | "Нормална состојба" (normal) |

When the arm is close to a singularity the state turns into a warning and the type is listed (stretched elbow q₃ ≈ 0,
q₅ ≈ 0, or wrist centre above the base axis).

### 11. Data — Denavit–Hartenberg parameters

![Denavit–Hartenberg parameters](docs/images/12-dh-parameters.png)

"Денавит–Хартенберг параметри" shows the DH table for the current pose: a (mm), α (°), d (mm) and θ = q + offset (°)
for each joint, plus the constant `T_base` (world → frame 0) and `T_tool` (frame 5 → TCP). The parameters are derived
automatically from the axes measured on the STL parts (see [Kinematics](#kinematics)). The line
"Отстапување DH ↔ 3D сцена" compares the DH result with the 3D scene hierarchy: 5.7e-14 mm means they are identical.

### 12. Export, JSON and integration

![Export tab and API summary](docs/images/13-export-and-api.png)

The **Export** tab ("Експорт", "Експорт, JSON и интеграција"):

* **CSV** and **"JSON траекторија"** — download the recorded trajectory (time, joint angles, gripper, X/Y/Z, RPY, σmin, κ);
  **"Исчисти"** clears it. The counter shows how many samples are recorded ("Траекторија: 941 примероци").
* **"Копирај состојба JSON"** — copies the whole current state to the clipboard.
* **"JSON конфигурација (димензии и граници)"** — load another `robot-config.json` (dimensions and limits) without changing code.
* **"Замени STL дел"** — replace any STL part (choose the part, then the file).
* The box at the bottom summarises the REST endpoints and the WebSocket address (see [REST and WebSocket API](#rest-and-websocket-api)).

---

## The robot: STL parts and joints

### Joints

| Joint | Slider | Axis | Motor | Range | Moves |
|---|---|---|---|---|---|
| J1 | Base ("Основа") | Z (vertical) | in `base_link` | **±180° (full turn)** | `base_link_upper` and everything above it |
| J2 | Shoulder ("Рамо") | Y | MG996R | ±90° | `arm_link_1` (upper arm) |
| J3 | Elbow ("Лакот") | Y | MG996R | ±90° | `arm_link_2` (forearm) |
| J4 | Wrist 1 ("Зглоб 1") | forearm axis (roll) | SG90 | ±90° | `arm_link_3` |
| J5 | Wrist 2 ("Зглоб 2") | Y (pitch) | SG90 | ±90° | gripper |
| 6th | Wrist 3 · Gripper ("Зглоб 3 · Грипер") | — | SG90 | 0–100 % | gears → links → fingers |

The zero pose (all angles = 0) is the **arm pointing straight up**. Home pose: `[0, 30, 60, 0, 60]`.

The real model has 5 arm joints and 1 gripper servo, so the sixth slider is the gripper. Rotation of the gripper
around its own axis (J6 on industrial robots) does not exist in these parts and was not invented.

### STL files (`public/models/`)

| File | Part | Attached to |
|---|---|---|
| `base_link.stl` | Fixed base | floor |
| `base_link_upper.stl` | Rotating plate + shoulder housing | J1 |
| `arm_link_1.stl` | Upper arm | J2 |
| `arm_link_2.stl` | Forearm | J3 |
| `arm_link_3.stl` | Wrist | J4 |
| `gripper_base.stl` | Gripper plate with SG90 | J5 |
| `gripper_gear_right.stl` | Driving gear (on the SG90 shaft) | gripper plate |
| `gripper_gear_left.stl` | Driven gear | gripper plate |
| `gripper_part_left.stl`, `gripper_part_right.stl` | Fingers | gear arms + links |
| `gripper_link.stl` ×2 | Links (parallelogram) | plate pins → fingers |
| `gripper_sleeve.stl` ×3 | Spacers | under the left gear and under both links |

### Main dimensions (mm)

| Dimension | Value |
|---|---|
| Base axis → shoulder axis | 23.145 horizontal, 39.725 vertical |
| Shoulder height above the floor | 90.7 |
| Shoulder → elbow | 113.12 |
| Elbow → wrist centre | 126.3 |
| Lateral offset of the forearm | 15.25 |
| Wrist centre → TCP (between the fingertips) | (−15, −10.8, 102) |
| TCP in the zero pose | (−38.15, −26.05, 432.14) |
| Maximum reach from the shoulder | ≈ 358 |

---

## Kinematics

The whole kinematics core is in `src/kinematics/Math3D.js` and does not depend on Three.js, so the same code is used
by the browser, the server and the tests.

### Forward kinematics (DH)

Classic DH convention:

```
Aᵢ = Rz(θᵢ) · Tz(dᵢ) · Tx(aᵢ) · Rx(αᵢ),     θᵢ = qᵢ + offsetᵢ
T₀,TCP = T_base · A₁ · A₂ · A₃ · A₄ · A₅ · T_tool
```

The parameters are **derived automatically** from the joint axes (common normal between neighbouring axes, function
`deriveDH`), so any change to the configuration immediately produces a correct DH table:

| i | a (mm) | α (°) | d (mm) | θ offset (°) |
|---|---|---|---|---|
| 1 | 23.145 | 90 | 39.725 | 0 |
| 2 | 113.12 | 0 | 0 | 90 |
| 3 | 0 | 90 | −15.25 | 90 |
| 4 | 0 | 90 | 126.3 | 180 |
| 5 | 15.0 | −90 | −10.8 | 0 |

`T_base` places frame 0 at a height of 51 mm on the base axis, and `T_tool` is the constant transform from frame 5
to the TCP. Orientation is given as Roll/Pitch/Yaw (`R = Rz(yaw) · Ry(pitch) · Rx(roll)`).
The DH model is compared with the 3D hierarchy (`fkChain`) in the interface and in the tests on 500 random poses.

### Inverse kinematics

The arm has offsets (the shoulder is 23 mm behind the base axis, the forearm and gripper are offset sideways),
so it has no spherical wrist and no closed-form solution. The IK is therefore numerical:

```
Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e         (Levenberg–Marquardt / Damped Least Squares, adaptive λ)
```

* joint limits are applied at every step;
* a grid of start points + random start points → **different solutions** with labels (shoulder front/back, elbow +/−, wrist +/−);
* solutions are sorted by distance from the current pose;
* only solutions without collision with the floor and the base are accepted.

With 5 joints the TCP reaches the **position and the finger direction** (the tool z axis). Rotation around the
finger axis itself is fixed by the construction, so the interface shows the difference instead of hiding it.
When a target is unreachable, the reason is given (too far, below the floor, orientation not possible) along with the closest pose.

### Jacobian and singularities

* Geometric 6×5 Jacobian (linear + angular velocity).
* Square 5×5 "task" Jacobian (position + the two rotations of the finger direction) for det(J).
* σmin and κ = σmax/σmin from the singular values.
* Geometric types: stretched elbow (q₃ ≈ 0), q₅ ≈ 0, wrist centre above the base axis.

---

## Workspace and limits

The arm **cannot go below the floor (Z < 0) or into the base.**

* For every link, bounding points were measured from its STL parts (`collision.points` in the configuration).
* Before every motion (sliders, IK, animation, demo, API) the simulator checks whether any point would go below the
  floor or into the base box (`collision.baseKeepOut`).
* If it would, the motion **stops at the last allowed pose** (binary search between the current and the requested
  pose) and a red warning appears (screenshot in [section 2](#2-workspace-boundary--motion-stops)).
* IK solutions and the workspace point cloud contain only allowed poses.
* The API rejects such a pose (`POST /api/joints` returns HTTP 422, the WebSocket returns `{ "type": "error" }`).

**Joint ranges.** The base turns a full circle (±180°). The other joints are ±90°, because the MG996R and SG90 are
180° servos. A full turn of the real base needs a 360° servo or a stepper motor.
All limits can be changed in `joints[].min/max`.

---

## Gripper mechanism

* The SG90 turns the right gear, and the left gear turns the opposite way (24 teeth, 1:1 ratio).
* Each gear has an arm (31.1 mm) to the rear hole of its finger.
* The link (31 mm) goes from the pin on the plate to the front hole of the finger.
* Gear arm, finger and link form a parallelogram, so the fingers move in parallel without rotating.
* Height layout above the plate: spacers 3–5.5 mm, gear arms and links 5.5–9.5 mm, fingers 9.5–15 mm.
* 0 % = closed (≈ 0 mm), 100 % = open (≈ 32.5 mm). The width is computed in `GripperKinematics.js`.

---

## Configuration

`src/robot/robot-config.json` describes the whole arm and is generated with `tools/stl-measure/make_config.py`.

| Key | Contents |
|---|---|
| `joints[]` | name, axis (`z`/`y`), `origin` (mm, in the previous joint's frame), `min`/`max` (°), colour |
| `tcp` | TCP position in the last joint's frame |
| `home` | home pose (°) |
| `parts[]` | STL file, `link` (0 = base, 1–5 = joint), `position`, `quaternion`, colour, role in the gripper |
| `gripper` | gripper mechanism points, closed/open angles, height layout |
| `collision` | `floorZ`, base box `baseKeepOut`, collision points per link |
| `workspaceSliders` | range of the IK X/Y/Z sliders |

Another configuration can be loaded from the Export tab without changing the code.

---

## REST and WebSocket API

The server (`server.js`) uses the same functions as the browser. Angles are in degrees, lengths in mm.

| Method | Path | Body | Response |
|---|---|---|---|
| GET | `/api/health` | — | server status |
| GET | `/api/config` | — | the whole configuration |
| GET | `/api/state` | — | last state sent by the simulator |
| POST | `/api/state` | `{ "angles": [...], ... }` | stores the state |
| GET | `/api/command` | — | last command for the robot |
| POST | `/api/joints` | `{ "angles": [q1..q5], "gripper": 0-100 }` | sends the command (422 if outside the workspace) |
| POST | `/api/fk` | `{ "angles": [q1..q5] }` | `position`, `rpy`, `matrix`, `inWorkspace` |
| POST | `/api/ik` | `{ "position": [x,y,z], "rpy": [r,p,y], "positionOnly": false, "apply": false }` | `reachable`, `solutions[]`, `reason`, `closest` |

Examples:

```bash
curl http://localhost:3001/api/health
curl -X POST http://localhost:3001/api/fk -H "Content-Type: application/json" -d '{"angles":[0,30,60,0,60]}'
curl -X POST http://localhost:3001/api/ik -H "Content-Type: application/json" -d '{"position":[180,120,150],"positionOnly":true}'
curl -X POST http://localhost:3001/api/joints -H "Content-Type: application/json" -d '{"angles":[45,20,70,0,80],"gripper":50}'
```

**WebSocket** `ws://localhost:3001/ws`, JSON messages:

| Message | Direction | Meaning |
|---|---|---|
| `{ "type": "joints", "angles": [...], "gripper": 50 }` | client → server → all | set angles |
| `{ "type": "target", ... }` | client → all | new IK target |
| `{ "type": "gripper", "value": 0-100 }` | client → all | gripper opening |
| `{ "type": "state", ... }` | simulator → server | current state |
| `{ "type": "error", "error": "..." }` | server → client | rejected command |

Server messages are in Macedonian. The simulator connects automatically when the API is running
(badge "API: WS ●"). Vite forwards `/api` and `/ws` to port 3001.

---

## Tests and checks

```bash
npm test            # 17 tests (node:test)
npm run validate    # 84 static checks
```

The tests cover: the assembly uses only existing STL files; 5 joints + gripper structure; rejection of an invalid
configuration; DH = 3D hierarchy; FK in the zero pose; RPY ↔ matrix; Jacobian = numerical derivative;
IK on random reachable poses; multiple IK solutions; unreachable target; continuous live IK; singularity; workspace;
gripper (width, monotonic opening, symmetry, link lengths); floor collision and stopping at the boundary.

GitHub Actions (`.github/workflows/deploy.yml`) runs the tests, builds the app and publishes it to GitHub Pages on
every push to `main` (see [Live demo on GitHub Pages](#live-demo-on-github-pages)).

---

## Live demo on GitHub Pages

The app is published at **https://stefanief2004.github.io/Robotic-arm-3d-simulator/**.

* `.github/workflows/deploy.yml` installs the dependencies, runs the tests, builds with Vite and deploys `dist/`.
* `vite.config.js` uses `base: './'`, so the scripts and the STL files load correctly from the
  `/Robotic-arm-3d-simulator/` sub-path.
* On GitHub Pages there is no API server. The simulator detects this and shows "Без API (само прелистувач)"
  (*no API, browser only*) in the top bar; every other feature works the same.
* One-time setup: **Settings → Pages → Build and deployment → Source: GitHub Actions**.

---

## Project structure

```
.
├── index.html                    # interface (tabs, sliders, 3D view)
├── server.js                     # REST + WebSocket API
├── vite.config.js
├── package.json
├── public/models/                # 12 STL parts
├── src/
│   ├── main.js                   # scene, UI, IK, animation, workspace, export, WebSocket client
│   ├── ui.js                     # tabs
│   ├── style.css
│   ├── core/events.js            # event bus (UI ↔ 3D scene ↔ API)
│   ├── kinematics/Math3D.js      # matrices, DH, FK, Jacobian, IK, singularities, collision, workspace
│   └── robot/
│       ├── RobotArm.js           # STL parts in the joint hierarchy, moving gripper
│       ├── GripperKinematics.js  # gripper mechanism
│       ├── RobotConfig.js        # loading and validating the configuration
│       └── robot-config.json     # arm configuration
├── tests/kinematics.test.mjs
├── scripts/validate-project.mjs
├── tools/stl-measure/            # Python scripts that measure the STL parts
├── .github/workflows/deploy.yml   # tests + build + deploy to GitHub Pages
├── docs/images/                  # the 13 screenshots used in this README
├── CALIBRATION-GUIDE-MK.md       # measurements, assumptions and calibration (Macedonian)
└── SPECIFICATION-CHECKLIST-MK.md # requirement-by-requirement checklist (Macedonian)
```

---

## Screenshot index

All images are in `docs/images/`:

| File | Shows | Section |
|---|---|---|
| `01-forward-kinematics-home-pose.png` | Joint sliders, home pose, HUD, joint axes | [1](#1-forward-kinematics--joint-sliders) |
| `02-workspace-boundary-stop.png` | Motion stopped above the floor, red warning | [2](#2-workspace-boundary--motion-stops) |
| `03-singularity-warning.png` | Stretched elbow, "near singularity" warning | [3](#3-singularity-warning) |
| `04-gripper-control.png` | Gripper slider and panel, 43 % / 16.4 mm | [4](#4-gripper-control) |
| `05-ik-position-sliders.png` | IK X/Y/Z sliders and the 3D target marker | [5](#5-inverse-kinematics--position-sliders-and-3d-target) |
| `06-ik-fixed-orientation-live.png` | Fixed orientation with live tracking | [6](#6-inverse-kinematics--fixed-orientation-with-live-tracking) |
| `07-workspace-envelope-reachable-points.png` | Workspace dome and reachable points | [7](#7-workspace-envelope-and-reachable-points) |
| `08-ik-position-only-target.png` | Position-only target before computing | [8](#8-inverse-kinematics--position-only-computed-on-demand) |
| `09-ik-solution-reached.png` | Arm after reaching the computed solution | [8](#8-inverse-kinematics--position-only-computed-on-demand) |
| `10-data-angles-and-tcp.png` | Joint angles, TCP position and orientation | [9](#9-data--joint-angles-and-tcp-pose) |
| `11-jacobian-and-singularities.png` | Jacobian, det, σmin, κ, state | [10](#10-data--jacobian-and-singularities) |
| `12-dh-parameters.png` | DH table and DH ↔ 3D check | [11](#11-data--denavithartenberg-parameters) |
| `13-export-and-api.png` | Export buttons, config/STL loading, API summary | [12](#12-export-json-and-integration) |

---

## Measuring the STL parts

Part positions were obtained with Python scripts (`tools/stl-measure/`, requires `numpy`): centres of the servo horn
holes, bearing rings, pin holes and motor pockets.

```bash
pip install numpy
cd tools/stl-measure
python make_config.py ../../src/robot/robot-config.json
```

What was measured and what was estimated (servo zero position, small axial gaps, height layout in the gripper) is
described in [CALIBRATION-GUIDE-MK.md](CALIBRATION-GUIDE-MK.md). How each requirement of the specification is met is
in [SPECIFICATION-CHECKLIST-MK.md](SPECIFICATION-CHECKLIST-MK.md).

---

## Technologies

* [Three.js](https://threejs.org) 0.170 (`STLLoader`, `OrbitControls`, `TransformControls`)
* [Vite](https://vitejs.dev) 6
* [Express](https://expressjs.com) 4 and [ws](https://github.com/websockets/ws) 8
* Node.js `node:test` for tests
* Python + numpy for STL measurement

---

## STL model copyright

The STL parts come from the **OmArm** robot arm by OmArTronics. Before making this repository public, check the
licence of the original models and credit the source page. If the licence does not allow redistribution, keep the
`public/models/` folder out of the repository and explain where the parts can be downloaded.

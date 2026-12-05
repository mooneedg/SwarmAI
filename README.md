# SwarmAI

Local multi-robot simulation and research dashboard. Python owns a fixed-step 2D ground-plane world; React and Three.js show it in 3D. Robots can sense nearby geometry, exchange range-limited messages, plan local routes, and complete missions. Headless workers run training and paired experiments without rendering. No external API, cloud service, dataset, or physical robot is required at runtime.

## SwarmAI Demonstration

https://github.com/user-attachments/assets/b625e440-d0c4-43e1-9fa9-4710905443d1


**Status:** MIT-licensed research prototype. Classical mission control is the default. Trained PPO policies did not generalize in the recorded held-out tests.

## Project overview

SwarmAI separates world physics, robot decisions, evaluation, and display. The simulator applies 1/60 s physics steps and checks contacts. FastAPI streams authoritative snapshots over WebSockets. The browser interpolates robot poses between snapshots; it never changes simulation time. The app supports interactive runs and repeatable headless experiments.

## Application demonstration

1. Start the app and open **http://127.0.0.1:8000/**.
2. In **Simulation → Quick scenario**, choose **Warehouse logistics**. The selection loads fixed dimensions, robots, tasks, obstacles, and seed. Select **Start simulation** to watch routes and measured task progress.
3. In **World Builder**, place an obstacle, select **Remove all objects** if needed, enter a map name, and select **Save map**. The map appears in Simulation under **My saved maps**.
4. In **Experiments**, configure paired algorithms and seeds. Run the batch without 3D rendering, then inspect its graph and local JSON/CSV files.

The [demonstration video](assets/videos/swarm-demo.mp4) shows the application. The [rendering screenshot](assets/screenshots/rendering-before.webp) records the crowded communication view before selective display was added.

## Key features

| Area | Implemented behavior |
| --- | --- |
| Simulation | Seeded robot placement; fixed steps; planar movement; static and moving obstacles; boundary and contact handling |
| Swarm | Independent and Boids modes with adjustable separation, alignment, cohesion, and local avoidance |
| Communication | Range-limited robot packets, task messages, packet loss, blackout periods, and payload counters |
| Navigation | Local-grid A*, waypoints, route replanning, peer avoidance, and bounded deadlock recovery |
| Missions | Destination, warehouse logistics, resource collection, line/V/circle formation, search and rescue, collective exploration |
| Recovery | Robot disable/repair, unfinished-task reassignment, target discovery, map sharing, and moving-obstacle responses |
| Worlds | Seven generated layouts, 19 fixed quick scenarios, and validated custom maps with local save/import/export |
| Research | Headless PyTorch PPO training, checkpoint selection, held-out evaluation, paired batches, CSV/JSON export |
| Display | 3D orbit/zoom/top view, routes, paths, sensors, selective radio links, task panels, live metrics and graphs |

All robot decisions use permitted observations and communication. The dashboard can show global evaluation data; controllers do not receive it.

## Development roadmap

| Phase | Delivered work |
| --- | --- |
| 1 | Fixed-step 2D simulation, collisions, WebSocket service, and 3D dashboard |
| 2 | Local Boids steering, range-limited radio, and swarm metrics |
| 3 | A* navigation, task bidding, logistics, collection, and formations |
| 4 | Headless parameter-sharing PPO, checkpoints, and held-out evaluation |
| 5 | Moving obstacles, robot failures, radio disruption, rescue, and exploration |
| 6 | Matched headless experiments, exports, training changes, and rescue recovery work |
| 7 | World Builder, inspection panels, and measured rendering and simulation optimizations |
| 8 | Public documentation, diagrams, media, reproducible records, and licensing |

## System architecture

```mermaid
flowchart LR
  UI[React dashboard and Three.js] <-->|HTTP API, WebSocket commands and state| API[FastAPI]
  API --> SIM[Authoritative fixed-step simulator]
  SIM --> OBS[Per-robot sensor and radio gateway]
  OBS --> CTRL[Boids, A*, mission agents, or PPO actor]
  CTRL --> SIM
  SIM --> MET[Evaluation metrics]
  MET --> API
  UI --> JOB[Local headless training and experiment workers]
  JOB --> RUN[(Local runs and checkpoints)]
```

The [architecture guide](docs/architecture.md) has module and tick diagrams. The [algorithm guide](docs/algorithms.md) shows navigation and PPO data flow. The WebSocket world is shared between browser tabs. Headless jobs use separate simulator instances.

## Technology stack

| Layer | Software |
| --- | --- |
| Frontend | React 19, TypeScript 5.7, Vite 6, Tailwind CSS 4, Three.js, React Three Fiber, Drei |
| Backend | Python 3.11–3.13, FastAPI 0.115.12, Uvicorn 0.34.2, WebSockets |
| Computation | NumPy 2.2.6; optional PyTorch CPU 2.15.0+cpu for training, policy execution, and PPO comparison |
| Validation | pytest, HTTPX, Node test runner, TypeScript compiler |

See [requirements.txt](requirements.txt), [requirements-marl.txt](requirements-marl.txt), [requirements.lock.txt](requirements.lock.txt), and [frontend/package-lock.json](frontend/package-lock.json). The lock file records the tested Windows CPU environment. SciPy is **not** a current runtime dependency; the code does not import it. PyTorch wheel choice can differ on macOS and Linux.

## Algorithms and reinforcement learning

Classical navigation uses a 0.5 m, four-connected occupancy grid with robot clearance, Manhattan A*, local observations, waypoint following, and replanning after observed blocks. Task agents offer work over simulated local radio; robots bid using local route cost. A task resource grants one owner. This is not robot-only consensus. Collision checks remain authoritative after every movement action.

The optional PPO trainer shares one categorical actor between robots and uses a centralized critic during training. The actor sees 51 local features: own motion, goal information, local surface sectors, and up to four permitted peers. It has nine legacy actions or 17 fine actions, held for six physics steps. Curriculum stages, separate validation seeds, and untouched test seeds are supported. The actor receives no privileged critic input during execution. The [algorithm guide](docs/algorithms.md) gives diagrams and constraints.

**Checkpoint compatibility:** The loader accepts format version 1 with 51 actor inputs, the current critic size, observation versions 1–3, and either 9 or 17 actions. It rejects incompatible schema and non-finite weights. Checkpoints are local `.pt` files inside `runs/`. Models are excluded from the public source set. Train a model locally or import a compatible checkpoint before selecting learned execution. Existing checkpoints do not prove mission reliability.

## Engineering challenges and solutions

### Rendering lag and communication clutter

![Crowded robot communication links before selective visualization](assets/screenshots/rendering-before.webp)

Dense radio links hid robots and routes. At 80 robots, a complete network can contain 3,160 undirected links. The measured baseline also used many draw calls even with links hidden, so scene object count was a major source of render work; link density was the clear source of visual clutter and added line updates.

Communication display now defaults to **Off**. **Selected Robot** shows one robot's links, **Nearby** caps short links at 40 and three per robot, and **All** shows every active link. Link geometry is batched into one line layer. Typed position buffers grow only when needed and are reused between frames. Robot meshes are instanced. These changes affect display only; radio delivery and robot decisions are unchanged.

In one 80-robot browser replay, the combined optimized renderer changed mean draw calls from **646.7 to 14.0** and mean render CPU time from **4.93 to 0.47 ms** in All mode. The 95th-percentile frame interval changed from **23.3 to 17.1 ms**. Both runs stayed near **60 FPS**, so this record does not show an FPS increase or isolate the effect of communication filtering alone. Conditions and all modes are in [the rendering record](results/rendering-comparison.json).

### Navigation and pathfinding

A seeded mission exposed a robot that had a visible A* route but stopped moving. Peer avoidance had displaced it from its waypoint. The follower then tried to cut diagonally into a blocked neighboring cell and returned zero velocity every step. It now replans if the next waypoint is no longer cardinally adjacent to its current grid cell. If the proposed step is blocked, it first tries to return to the center of the free current cell. Completed goals clear stale routes. A seeded regression test covers the stopped-with-route case in [test_navigation.py](tests/test_navigation.py).

Newly observed obstacles trigger route recalculation. Local yielding, detours, and backtracking address some robot-to-robot deadlocks. Plans still use each robot's partial local map, so an unexpected change can make a mission unreachable. Physical collision checks stay active.

### Other engineering work

| Problem | Implemented response | Evidence or limit |
| --- | --- | --- |
| Repeated occupancy work slowed rescue steps | Cache static occupancy until geometry changes | Matched 300-step profile: 6.25 to 14.09 steps per CPU second; peak traced memory 3.01 to 3.09 MB |
| The browser link refused connections after the service stopped | Windows background launcher, readiness probe, reopen, and explicit stop | Windows startup integration tests and live HTTP checks |
| PPO learned training stages but failed held-out missions | Added finer actions, local distance scaling, waypoint features, longer curriculum, and validation selection | Held-out success remained 0/8 in the final recorded test; classical stayed the default |

The in-app browser has intermittently reported a React `removeChild` error during scene transitions. Fresh reload and switch checks did not reproduce it consistently. The next workspace remained usable. This issue is still open.

## Actual experimental results

The source records are in [results/](results/README.md). All counts below include failed or unfinished runs.

| Matched disturbance matrix | Rescue success | Exploration success | Limit |
| --- | ---: | ---: | ---: |
| Original | 2/12 | 10/12 | 2,400 physics steps |
| First frontier change | 2/12 | 12/12 | 2,400 physics steps |
| Final matched replay | 3/12 | 12/12 | 2,400 physics steps |
| Separate longer run | 8/12 | 12/12 | 4,800 physics steps |

The 24-case matrix used two and four robots; open, warehouse, and random layouts; seeds 7 and 19; one moving obstacle; R01 failure at 3 s; 20% packet loss; and a two-second blackout every ten seconds. The longer run changes only the limit and is **not** part of the matched improvement claim. Rescue remains unreliable under these disturbances.

The final waypoint PPO checkpoint succeeded in **0/8** untouched test missions; paired classical control succeeded in **6/8**. The 180-update training run recorded 60/88 successes across curriculum stages, but best validation was **0/8**. A separate two-seed destination batch measured independent **1/2**, classical **1/2**, and PPO **0/2**. These small samples do not establish general superiority. Do not use PPO as the default controller.

## Installation and usage

Requirements: Python 3.11–3.13, Node.js 22 or later, npm, a WebGL-capable browser, and network access for the first dependency install. Runtime is local and can operate offline. The verified clean install used Windows, Python 3.13.9, Node.js 24.16.0, and the pinned CPU PyTorch package. macOS and Linux startup scripts are provided but have not been run on those operating systems.

**Windows (PowerShell):**

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip install -r requirements-marl.txt  # optional PPO
cd frontend
npm ci
npm run build
cd ..
.\start.cmd
```

`start.cmd` opens **http://127.0.0.1:8000/** and leaves the service active. Run `stop.cmd` to stop it. Re-run `start.cmd` to reopen a healthy instance. For a foreground session, run `powershell -NoProfile -ExecutionPolicy Bypass -File .\start.ps1` and press Q or Ctrl+C to stop.

**macOS or Linux (POSIX shell):**

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
# For PPO, install a PyTorch build that matches this OS and Python version.
cd frontend
npm ci
npm run build
cd ..
sh start.sh
```

`start.sh` runs in the foreground, checks readiness, opens the local URL with the system browser, and stops its server child on Ctrl+C. On a headless machine, open the printed URL manually. The script is unverified on macOS and Linux. The optional pinned `+cpu` PyTorch wheel in `requirements-marl.txt` was verified on Windows only; use [PyTorch installation guidance](https://pytorch.org/get-started/locally/) for other systems. Do not install CUDA packages unless you intend to use a compatible local GPU.

For research reproduction on the tested Windows CPU platform, use `requirements.lock.txt` and `npm ci` instead of the two Python requirement files. The lock contains the pinned PyTorch CPU build. Stop the app before startup tests because they require port 8000.

**Headless examples:**

```sh
python -m backend.experiment --steps 600 --seed 42 --robots 4 --layout warehouse --width 12 --depth 12 --obstacles 2 --mode mission --mission destination --tasks 3 --sensor-range 4 --communication-range 8
python -m backend.science --config examples/paired-experiment.json --output runs/release-example
python -m backend.scenario_experiment --steps 2400 --output runs/disturbance-replay.json
```

On Windows, replace `python` with `.\.venv\Scripts\python.exe`; on macOS/Linux, use `.venv/bin/python`. The paired example runs independent and classical control without a checkpoint. To add PPO, install PyTorch, add `"ppo"` to `algorithms`, and set `checkpoint` to a compatible path under `runs/`. The recorded paired batch used `train-phase41-180/checkpoints/latest.pt`; that generated file is not included. Import [examples/custom-destination.json](examples/custom-destination.json) in World Builder for a validated custom layout. Output under `runs/` is local and ignored by Git.

**Validation:**

```sh
python -m pytest -q
cd frontend && npm test && npm run build
```

On Windows, run `stop.cmd` first so startup tests can use port 8000. Tests for the Windows launcher are skipped on other systems. An HTTP readiness check is available at `/api/health`; the live state is at `/api/state`. The simulation WebSocket is `/ws`.

**Final validation:** 219 Python tests and 9 frontend tests passed. A clean Windows install completed for the core and optional CPU PyTorch dependencies. A separate clean `npm ci` passed the frontend tests and production build. The documented four-case headless batch completed in both a full and a core-only Python environment. The application returned HTTP 200 at `http://127.0.0.1:8000/`; browser checks opened Simulation, Training, Experiments, and World Builder without a console error in that pass. The Python suite reported one upstream Starlette/AnyIO deprecation warning.

## Known limitations

- The physics model is planar and kinematic. Sensors are ideal and unoccluded; radio has no real latency or bandwidth contention.
- A* plans with each robot's discovered local grid. Dynamic obstacles, tight passages, or failed robots can still delay or block missions. Rescue success was 3/12 in the matched disturbed matrix.
- PPO held-out success was 0/8 in the final recorded evaluation. It has no recurrent map memory and is not a reliable mission controller.
- The app has one authoritative interactive world and one FastAPI worker. High robot counts or training load can slow simulation time. The Three.js bundle is large.
- macOS/Linux launch behavior and CUDA training were not verified on those platforms. The intermittent browser scene error remains open.

## Future improvements

Test Unix startup on native macOS/Linux; resolve the scene-transition error; profile large teams; improve rescue reliability; and add policy memory and broader held-out training. Run matched tests before any performance or learning claim.

## License

SwarmAI is licensed under the [MIT License](LICENSE). Copyright © 2026 Edgar Moonemalle.

## Repository layout

```text
backend/             Simulation, missions, API, headless jobs, PPO
frontend/            React dashboard, Three.js renderer, frontend tests
tests/               Python unit and integration tests
docs/                Architecture and algorithm diagrams
examples/            Reproducible batch and custom-world inputs
results/             Selected measured records with public-safe paths
assets/              Demonstration video and rendering screenshot
start.cmd, start.ps1  Windows launcher
start.sh              macOS/Linux foreground launcher
requirements*.txt     Python dependency lists
LICENSE               MIT terms
```

Generated `runs/`, `.runtime/`, virtual environments, caches, compiled frontend files, and models are excluded by `.gitignore`.

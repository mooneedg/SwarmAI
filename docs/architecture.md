# System architecture

SwarmAI runs on one computer. FastAPI owns the interactive simulation. Browser rendering reads state but does not advance physics.

```mermaid
flowchart LR
  subgraph Browser[React dashboard]
    UI[Simulation, training, experiments, World Builder]
    R3F[React Three Fiber scene]
  end
  subgraph API[FastAPI process]
    WS[WebSocket commands and 20 Hz snapshots]
    SIM[Authoritative 60 Hz fixed-step simulation]
    OBS[Local sensor and radio gateway]
    NAV[Classical navigation and mission agents]
    MET[Evaluation metrics]
  end
  subgraph Jobs[Local headless workers]
    PPO[PyTorch PPO trainer and evaluator]
    BATCH[Paired experiment runner]
  end
  FILES[(Local runs and checkpoints)]
  UI -->|commands| WS --> SIM
  SIM --> OBS --> NAV --> SIM
  SIM --> MET --> WS -->|state| UI
  UI --> R3F
  UI -->|local API| PPO
  UI -->|local API| BATCH
  PPO --> FILES
  BATCH --> FILES
```

## Information boundary

The simulator checks ranges and builds a separate observation for each robot. A robot controller receives its own pose, permitted local sensor data, recent in-range radio packets, and task data delivered by local offers or grants. It does not receive the global obstacle map, other robots' routes, or evaluation metrics. The PPO critic uses global context during training only; the actor receives local features at execution.

## Module map

| Area | Source | Responsibility |
| --- | --- | --- |
| World | `backend/simulation.py`, `geometry.py`, `environments.py` | Fixed-step motion, placement, obstacles, contact handling |
| Local decisions | `backend/observations.py`, `algorithms.py`, `communication.py` | Sensing, Boids steering, range-limited radio |
| Missions | `backend/navigation.py`, `missions.py`, `scenarios.py` | A*, task auctions, recovery, dynamic events |
| Learning | `backend/marl/` | PPO observations, actor, critic, training, checkpoints, evaluation |
| Experiments | `backend/science.py`, `scenario_experiment.py`, `evaluation.py` | Headless comparisons and measured results |
| Service | `backend/main.py`, `custom_api.py`, `presets.py` | HTTP, WebSocket, custom worlds, fixed scenarios |
| Interface | `frontend/src/` | Dashboard, World Builder, Three.js scene, graphs |

## Interactive tick

```mermaid
sequenceDiagram
  participant B as Browser
  participant A as FastAPI
  participant S as Simulation
  participant G as Sensor/radio gateway
  participant C as Robot controllers
  B->>A: start, pause, reset, or tune
  loop Fixed 1/60 s step
    A->>S: step()
    S->>G: deliver permitted packets and observations
    G->>C: local data per robot
    C-->>S: movement actions
    S->>S: apply motion and contact checks
  end
  A-->>B: state snapshot, target 20 Hz
  B->>B: interpolate 3D view between snapshots
```

The dashboard can open in several tabs, but all tabs share one live Python world. Headless jobs create isolated simulation instances. Logs, custom worlds, models, and results stay in `runs/`, which is ignored by Git.

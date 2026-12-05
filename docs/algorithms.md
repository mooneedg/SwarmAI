# Algorithms and evaluation

## Classical mission control

Each robot plans on a 0.5 m, four-connected occupancy grid. The grid inflates obstacles by the robot radius and a cell-corner margin. A* uses a Manhattan heuristic and deterministic tie breaking. Waypoints follow the robot's observed local map. Newly observed blocks cause replanning. Local peer avoidance yields to prevent direct conflicts. Stalled robots try a detour or backtrack. Collision checks remain active for every controller.

```mermaid
flowchart TD
  S[Local sensor and radio observation] --> T{Task grant?}
  T -- No --> B[Bid on a nearby offered task or explore]
  T -- Yes --> G[Choose pickup, delivery, or destination]
  B --> S
  G --> P[A* on the robot's local grid]
  P --> W[Follow next waypoint]
  W --> O{New block or stalled progress?}
  O -- Yes --> P
  O -- No --> C[Local peer avoidance and bounded velocity]
  C --> V[Authoritative contact and mission validation]
  V --> S
```

The task resource serializes grants, which prevents duplicate ownership. This is simulated distributed bidding with an authoritative task resource, not robot-only consensus.

## Swarm steering

Independent mode uses baseline movement. Swarm mode combines separation, alignment, cohesion, and obstacle avoidance from in-range observations. Weights are adjustable. Radio data is limited to peers within communication range. The simulator applies contact response after steering.

## PPO

Parameter-sharing PPO uses one categorical actor for all robots. Its 51-value input encodes own motion, goal direction and distance, mission flags, eight local surface sectors, and up to four permitted peers. The optional fine action table has 17 actions, including eight slow directions; the legacy table has nine. Actions repeat for six physics steps. The centralized critic adds team context during training. Execution uses the actor alone. Training runs headless on CPU or CUDA when available. Separate validation seeds select a checkpoint; untouched test seeds measure final behavior.

```mermaid
flowchart LR
  L[Local robot features] --> A[Shared actor]
  A --> X[Discrete movement action]
  X --> E[Headless world]
  E --> L
  E --> R[Reward and termination]
  E --> C[Central training context]
  C --> V[Critic value]
  R --> U[Clipped PPO update with GAE]
  V --> U
  A --> U
  U --> A
  U --> V
```

The actor has no recurrent memory or full map. The measured held-out results in the root README show that the saved policies are not reliable mission controllers. Classical control is the default.

## Fair comparisons

The batch runner applies the same configuration, random seed, and step limit to independent navigation, classical control, and a selected PPO checkpoint. It includes failed and unfinished cases. It records contact events, deadlocks, completion time when defined, travel distance, throughput, communication payload bytes, and recovery time when defined. Means, sample standard deviations, and 95% normal intervals are descriptive. Small binary samples can produce intervals outside 0–1.

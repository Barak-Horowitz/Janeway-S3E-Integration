# Interfaces: every endpoint, telemetry message and ROS topic

This is the reference for how Janeway's services talk to each other and to the robot side.
It lists every HTTP endpoint, every telemetry message type and every ROS topic, with the
caller, the payload and what happens when it fails. Everything here is read from the code.
For the full dispatcher ↔ agent contract see [DISPATCHER_AGENT_INTERFACE.md](DISPATCHER_AGENT_INTERFACE.md);
for the user-facing API with request examples see the "API" section of [README.md](README.md).

## The model in one paragraph

Inside the container, services call each other's HTTP endpoints. Out of the container there
is one path: a service POSTs a message to telemetry's `/events`, telemetry pushes it to every
WebSocket client on `/ws`, and the ROS bridge (one of those clients, in [Janeway_ROS_Nodes](https://github.com/Barak-Horowitz/Janeway_ROS_Nodes)) republishes
it on `/eaas/events` (and a `state_plan` also on the latched `/eaas/plan`). Into the container
there is one path too: the bridge subscribes to `/eaas/execution_reports` and
`/eaas/state_updates` and turns each message into a direct HTTP call to the dispatcher or the
monitor. Telemetry is not involved on the way in. The bridge serves nothing; Janeway never calls
it. **The four `/eaas/*` topics are the robot-side contract:** a new robot, sensor or
environment implements them and needs no Janeway change.

```
 container                                                     ROS 2 side
 server.py ──state_plan──┐
                         ├─▶ telemetry POST /events ─▶ WS /ws ─▶ bridge ─▶ /eaas/events, /eaas/plan
 dispatcher ─plan,exec───┤                     │
 local agent ─command────┘                     └─▶ monitor (execution only), visualizers
 dispatcher ◀── POST /executions ───────────────────── bridge ◀── /eaas/execution_reports
 monitor    ◀── POST /observe-state-update ─────────── bridge ◀── /eaas/state_updates
```

## 1. HTTP endpoints, by service

Ports are the defaults; each is set by the env var in brackets. "Fatal" means a failed call
stops the operation that made it.

### server.py, `:8000` (`SERVER_PORT`)

| Endpoint | Called by | Payload → response | Notes |
|---|---|---|---|
| `POST /execute` | you | RMPL program (text, JSON `{"rmpl"}`, or multipart) → plan summary | Kirk plans, then the plan goes out as in `/execute-state-plan` |
| `POST /execute-pddl` | you | multipart `domain`, `problem`, `plan` / `plan_file` → plan summary | pddl_to_sp converts, then as `/execute-state-plan` |
| `POST /execute-state-plan` | you | state plan JSON (or multipart `state_plan`) → plan summary | Distributes the plan: monitor `/initialize-state-plan` → oracle `/plan` (dev) → telemetry `state_plan` → plan vis `/load` → dispatcher `/plans`. Only the dispatcher call is fatal |
| `POST /resume` | you | state plan JSON → plan summary | Like `/execute-state-plan`, but the monitor keeps its observed state (`/resume-state-plan`) and the dispatcher resets (`?reset_dispatch_state=1`) |
| `GET /state` | you | → monitor's `/current-state` (`{"assignments": {var: {variable, value}}}`) | Proxy |
| `POST /state-update` | you, an external executive | `{var: value}` → monitor's answer | Proxy to the monitor's `/observe-state-update` |
| `POST /violations` | monitor, dispatcher | violation `{timestamp, source, violations[], details[]}`; or dispatcher status `{status: "completed"\|"fail"\|"replan-requested", ...}` | A violation or `replan-requested` starts a replan (halt with `ENABLE_REPLANNING=0`). Every payload is re-published on `GET /violations`. The dispatcher finds it through `MISSION_STATUS_CALLBACK_URL` |
| `GET /violations` | you, CI | → SSE stream | Every violation, replan summary and mission status |
| `POST /replan` | you | → replan summary | Manual replan; 409 if impossible, 422 if Kirk finds no plan |
| `GET /replan` | you | → `{enabled, max_replans, replans, in_progress, halted, last}` | |
| `GET /health` | you | → `{status, services}` | Checks Kirk, dispatcher, agent, monitor, plan vis, oracle (dev), telemetry |

server.py also calls, during a replan: dispatcher `POST /pause` → (settle) → `GET /history`
→ monitor `/current-state` → Kirk `/replan` → monitor `/resume-state-plan` → oracle `/plan?resume=1`
(dev) → telemetry `state_plan` (`resume: true`) → dispatcher `/plans`.

### Dispatcher, `:9000` (`DISPATCHER_PORT`), bound to `0.0.0.0`

| Endpoint | Called by | Payload → response | Notes |
|---|---|---|---|
| `POST /plans` | server.py | state plan JSON, optional `?reset_dispatch_state=1` → `{detail, reset_dispatch_state}` | 422 if the plan can't be processed |
| `POST /executions` | local agent, oracle (dev), ROS bridge, drone vis | `{"executions": [{event, execution_time, is_controllable}]}` → `{detail, count}` | Every confirmation and every observed uncontrollable end. A duplicate raises inside the dispatcher after the 200 has gone back |
| `POST /pause` | server.py (replan) | `{reason}` → `{detail, reason}` | 409 if the mission already ended. Reports are still recorded |
| `POST /halt` | server.py | `{reason}` → `{detail, reason}` | Cancels every pending dispatch |
| `GET /history` | server.py (replan) | → `{status, start_event, start_time, now, executed[], dispatched[]}` | Times relative to the start event |
| `GET /dispatchable-form` | plan vis | → eSTNU as JSON | |

The dispatcher calls: local agent `POST /commands`; oracle `/contingent-links` and
`/executions` (dev only); telemetry `POST /events` (`plan`, `execution`); server.py
`POST /violations` (status, replan requests).

### Local agent, `:9001` (`LOCAL_AGENT_PORT`), bound to `127.0.0.1`

| Endpoint | Called by | Payload → response | Notes |
|---|---|---|---|
| `POST /commands` | dispatcher | `{"commands": [{event, dispatch_time, activity_name, activity_args: [{name, value}]}]}` → `{detail, count}` | One command per start and per controllable end |

What it does with a command depends on `AGENT_MODE` / `AGENT_MAX_DELAY`:
- default (`PerfectExecutionAgent`): POSTs the confirmation to dispatcher `/executions` at once;
- `AGENT_MAX_DELAY > 0` (`DelayedExecutionAgent`): the same, after a random delay;
- `AGENT_MODE=forward` (`ForwardExecutionAgent`): POSTs a `command` message to telemetry
  `/events` and never confirms. The robot confirms on `/eaas/execution_reports`.

### Local oracle, `:9002` (`LOCAL_ORACLE_PORT`), dev only (`ENABLE_ORACLE=1`)

| Endpoint | Called by | Payload → response | Notes |
|---|---|---|---|
| `POST /plan` | server.py | state plan JSON, optional `?resume=1` → `{detail, causal_link_events, resume}` | Builds the state updates to post at each event. Failure only logged |
| `POST /contingent-links` | dispatcher | `{"links": [{source, target, lb, ub, type}]}` → `{detail, count}` | Uncontrollable durations to sample |
| `POST /executions` | dispatcher | same shape as dispatcher `/executions` → `{detail, count}` | Each confirmed controllable execution |

The oracle calls: dispatcher `POST /executions` (uncontrollable ends it sampled); monitor
`POST /observe-state-update` (the plan's expected values, plus injected faults).

### Monitor, `:9003` (`MONITOR_PORT`), bound to `0.0.0.0`

| Endpoint | Called by | Payload → response | Notes |
|---|---|---|---|
| `POST /initialize-state-plan` | server.py | state plan JSON → `{status}` | Fresh monitor. Failure only logged |
| `POST /resume-state-plan` | server.py | `{plan, executedEvents: [{event, time}]}` or a bare plan → `{status, replayed_events, active_links}` | Keeps observed state; replays executed events |
| `POST /observe-state-update` | ROS bridge, oracle (dev), server.py `/state-update` | `{var: value}` (keys case-insensitive) → `{status, success, conflicts[]}` | Stores every value; a contradiction of an active link is a violation |
| `POST /observe-event` | drone vis | `{action_name, timing: "START"\|"END"}` → `{status, success, conflicts[]}` | |
| `GET /current-state` | server.py `/state` | → `{assignments}` | |
| `GET /active-links` | you | → `{active_links}` | |
| `POST /initialize-full-plan` | (legacy) | Kirk full plan JSON | Not used by server.py |

The monitor also listens on telemetry `/ws` and acts on `execution` messages only (an END
activates links, then re-checks them after `LINK_VERIFY_DELAY`). It calls server.py
`POST /violations` and plan vis `POST /monitor-event`.

### Telemetry, `:8002` (`TELEMETRY_PORT`), always started

| Endpoint | Called by | Payload → response | Notes |
|---|---|---|---|
| `POST /events` | server.py, dispatcher, local agent (forward mode) | `{type, source, data}` → `{status}` | Broadcast as-is to every `/ws` client, with a `timestamp` added |
| `WS /ws` | ROS bridge, monitor, drone vis (browser) | ← every message | Clients only listen |
| `GET /health` | | → status | |

### Plan visualization, `:9004` (`PLAN_VIS_PORT`)

| Endpoint | Called by | Notes |
|---|---|---|
| `POST /load` | server.py | Plan + schedule to draw. Failure only logged |
| `POST /monitor-event` | monitor | Each state update with its conflicts |
| `GET /graph`, `GET /dispatchable-form`, `WS /ws`, `GET /` | the page | |

### Outside the container

The ROS 2 side is in [Janeway_ROS_Nodes](https://github.com/Barak-Horowitz/Janeway_ROS_Nodes). In [JANEWAY_ENVIRONMENT_STACK](https://github.com/Barak-Horowitz/JANEWAY_ENVIRONMENT_STACK) it
runs as its own container and reaches Janeway by the compose service name: `ws://eaas:8002/ws`,
`http://eaas:9000`, `http://eaas:9003` and `http://eaas:8000`. The stack's `CONTRACTS.md`
states what each container sends and expects.

- **ROS bridge**: serves nothing. Opens the telemetry WebSocket and calls dispatcher
  `/executions` and monitor `/observe-state-update`.
- **belief_view** (`:8090`): `GET /` (page) and `GET /snapshot` (JSON), plus it reads
  server.py `GET /violations`. Sim only.

## 2. Telemetry message types

Envelope on `/ws`: `{"type", "timestamp", "source", "data"}`.

| Type | Sent by, when | `data` | Used by |
|---|---|---|---|
| `state_plan` | server.py, at plan start and after every replan | `{resume, executedEvents: [{event, time}], features: [{variable, values, initial}], plan}` | ROS bridge → `/eaas/events` and latched `/eaas/plan`. The monitor ignores it |
| `plan` | dispatcher, when it loads a plan | `{agent_id, node_count, edge_count}` | Visualizers |
| `execution` | dispatcher, after each confirmed or observed event | `{agent_id, event, verb, time, controllable, activity_name, activity_args, plan_version, cycle_seq, batch_index}` | Monitor (links), bridge → `/eaas/events` (world sim, sensor, belief view), drone vis |
| `command` | local agent, `AGENT_MODE=forward` only, once per dispatched command | `{event, verb, dispatch_time, activity_name, activity_args}` | Bridge → `/eaas/events` → the robot (robot_sim). The monitor ignores it on purpose: a command is a request, not a fact |
| `links` | nobody | `{count}` | Defined in `websocket_manager.py`, never sent |

`source` is `janeway` for `state_plan`, `dispatcher` for `plan`, `agent`/`oracle` for
`execution` (controllable/uncontrollable), `agent` for `command`.

## 3. ROS topics

All carry `std_msgs/String` holding JSON. Times are wall-clock epoch seconds (`time.time()`),
the dispatcher's clock.

### The robot-side contract (`/eaas/*`)

| Topic | Publisher | Subscribers | JSON |
|---|---|---|---|
| `/eaas/events` | bridge (every telemetry message) | robot_adapter or robot_sim, s3e_node, belief_view, world_sim | the telemetry envelope above |
| `/eaas/plan` (transient-local, latched) | bridge (`state_plan` only) | robot_adapter, s3e_node, belief_view, world_sim; in simulation, the environment's truth node | the `state_plan` envelope |
| `/eaas/execution_reports` | s3e_node (uncontrollable ends), robot_adapter or robot_sim (starts, controllable ends) | bridge → dispatcher `POST /executions` | `{event, execution_time, is_controllable}` |
| `/eaas/state_updates` | s3e_node | bridge → monitor `POST /observe-state-update`; belief_view | `{var: value}`, changed values only |

What each side must do:
- **A robot** acts on `command` messages on `/eaas/events` and reports each start and each
  controllable end, once, on `/eaas/execution_reports` with `is_controllable: true`.
  Needs `AGENT_MODE=forward`.
- **A sensor** reads `/eaas/plan` for the features, posts changed values on
  `/eaas/state_updates`, and reports each uncontrollable end on `/eaas/execution_reports` with
  `is_controllable: false`. Needs `ENABLE_ORACLE=0`.

### Sim-only topics (`s3e_ros`, Janeway_ROS_Nodes)

| Topic | Publisher | Subscribers | JSON |
|---|---|---|---|
| `/sim/truth` | world_sim (on change and at 10 Hz), or the environment's truth node | s3e_node, belief_view | `{time, state: {var: value}}` |
| `/sim/disturb` | you (`ros2 topic pub`) | world_sim | `{var: value}` edits the truth |
| `/s3e/belief` | s3e_node (every frame) | belief_view | `{capture_time, probability_distribution: {var: [[value, p], ...] \| null}}` |

## 4. Settings that change the wiring

| Setting | Effect |
|---|---|
| `ENABLE_ORACLE=1` (dev) | Oracle runs: it gets the plan, links and controllable executions, and posts uncontrollable ends and state itself. `ENABLE_ORACLE=0`: no oracle; a sensor (or the drone vis) must report uncontrollable ends and state |
| `AGENT_MODE=forward` | The agent forwards commands to telemetry and never confirms; a robot must confirm |
| `AGENT_MAX_DELAY>0` | The default agent confirms late (ignored in forward mode) |
| `ENABLE_VIS=1` | Starts the drone visualization, a telemetry client that also posts ends and events |
| `robot_sim:=true` (`s3e_ros` `sim.launch.py`) | Starts robot_sim, the simulated robot |

Valid combinations: each event must have exactly one confirmer.

| Setup | `ENABLE_ORACLE` | `AGENT_MODE` | ROS side |
|---|---|---|---|
| All in the container | 1 | unset | none |
| Simulated sensor, agent confirms | 0 | unset | bridge + `sim.launch.py` |
| Simulated sensor and robot | 0 | `forward` | bridge + `sim.launch.py robot_sim:=true` |
| Real robot / other environment | 0 | `forward` | bridge + the robot's nodes + a sensor |

`robot_sim:=true` with the default agent confirms every event twice; `AGENT_MODE=forward`
without a robot stalls at the first command (the dispatcher has no dispatch timeout).

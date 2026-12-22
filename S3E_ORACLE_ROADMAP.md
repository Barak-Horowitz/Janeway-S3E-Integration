# Roadmap: S3E as Janeway's oracle (sorting task)

Working plan for replacing Janeway's local oracle with S3E, on a two-item
sort-into-bins task with a UR5e. Scope: the swap only. S3E's output is
collapsed to the most likely value per variable, so the monitor and the
dispatcher see exactly the messages the local oracle sends today. Passing
probabilities on, and Bayesian filtering, come later and are out of scope.

## Decisions so far

| Topic | Decision |
|---|---|
| Task | A UR5e sorts 2 blocks (red, blue) from a tray into matching bins |
| Robot | UR5e (lab), cameras (lab) |
| Dev images | MuJoCo simulation |
| Real images | Lab camera |
| VLM backend | Local GPU first; OpenAI if too slow. Swappable through S3E's `vlm=` argument (`VLMBackend`) |
| Collapse | Argmax per variable |
| Integration | S3E bridge takes the local oracle's place (same routes); extend later |
| S3E rate | Fixed rate |
| `sort(item, bin)` | Uncontrollable, [5, 15] s: motion planning decides how long it takes |
| Plan | sort(red, red_bin) → sort(blue, blue_bin) |
| Deadline | Whole mission within 40 s (worst case ≈ 0.5 + 15 + 15 = 30.5 s) |

Because `sort` is uncontrollable, Janeway's dispatcher chooses only when each
sort **starts**. The S3E bridge reports when each sort **ends**, from a state
change: `sort(red, red_bin)` has ended when S3E's most likely answer to "is the
red block in the red bin?" flips to true. The local oracle does the same job
today: it reports every uncontrollable end.

## What the oracle has to do (from the code)

Inputs (the local oracle's routes, `pykirk/src/pykirk/dispatch/api/local/oracle/routes.py`):

- `POST /plan`: the server sends the Kirk plan at setup (`?resume=true` after a replan).
  The local oracle extracts, per event, the state it should report (`oracle.py: load_plan`).
- `POST /contingent-links`: the dispatcher sends the uncontrollable durations
  (`{links: [{source, target, lb, ub, type}]}`), dev mode only.
- `POST /executions`: the dispatcher forwards every executed event
  (`{executions: [{event, execution_time, is_controllable}]}`), dev mode only.
  This is how the oracle knows a sort has started.

Outputs:

- To the dispatcher: `POST :9000/executions` with
  `{executions: [{event: "sort_2_end", execution_time: <epoch s>, is_controllable: false}]}`.
  Event names must match the plan's.
- To the monitor: `POST :9003/observe-state-update` with flat values, e.g.
  `{"RED.IN-BIN": "red_bin"}` (pddl_to_sp's variable names).

Wiring facts that matter:

- `ENABLE_ORACLE=0` puts the dispatcher in prod mode: no plan and no
  contingent links or executions go to any oracle.
- With `ENABLE_ORACLE=1`, the server starts its own oracle and binds it to
  127.0.0.1 inside the container (`server.py`, around line 215). The dispatcher
  finds it through `HOST` and `LOCAL_ORACLE_PORT`
  (`pykirk/src/pykirk/shared/config/model.py`, `LocalOracleConfig`).
- The local agent has the same problem: it is started by the server and bound
  to 127.0.0.1. The UR5e (or the simulation) has to receive the
  `sort_*_start` commands.

---

## M0 · Model the task, run it with the existing local oracle

Goal: the sorting task works in Janeway end to end before anything new exists.

Build:
- `examples/pddl/sort_domain.pddl`, `sort_problem.pddl`, `sort_plan.txt`. Suggested shape:
  - predicates: `(on-tray ?i)`, `(in-bin ?i ?b)`, `(matches ?i ?b)` (static)
  - `;uncontrollable sort(?i ?b)` [5, 15]: needs `on-tray ?i` and `matches ?i ?b`
    at start; removes `on-tray` at start; gives `in-bin ?i ?b` at end
  - init: both blocks on the tray, plus the two `matches` facts
  - goal: `(in-bin red red_bin)`, `(in-bin blue blue_bin)`
- The 40 s deadline: run through `pddl_to_sp`, add a `start → end-goal [0, 40]`
  constraint to the state plan, and submit with `/execute-state-plan`, as in the
  earlier deadline runs.

Done when:
- Kirk accepts the plan.
- The mission completes with the local oracle.
- You've written down the exact variable names pddl_to_sp produces. `in-bin` has
  two arguments, so expect one multi-valued variable per block (e.g.
  `RED.IN-BIN = "red_bin"`). The bridge must emit exactly these names.
- Both failure demos work by hand (`ENABLE_ORACLE=0`, you act as the world):
  - **State:** post "blue not on tray" while sort(blue) is still pending →
    violation, replan, outcome.
  - **Timing:** report sort(red)'s end after its 15 s bound. Record what the
    dispatcher does. Past runs only had uncontrollable ends inside their bounds,
    so this is unverified.

## M1 · MuJoCo scene (the dev world)

Goal: a simulated version of the lab setup that renders camera images and
knows the true state.

Build:
- A scene with the UR5e (e.g. MuJoCo Menagerie's `universal_robots_ur5e`), a table,
  a tray, two bins, a red and a blue block, and one camera roughly where the lab
  camera will be.
- A scripted **sort(item, bin)**: the arm picks the block from the tray and drops it
  in the bin. Its duration varies with the motion; allow forcing it slow, past
  15 s, for the timing demo.
- `render() → image` and `ground_truth() → {predicate: bool}`, computed from object
  poses (block inside the tray's or a bin's volume).
- Disturbance hooks for the state demos: "nudge the blue block off the tray", and
  "red block falls out of its bin".
- Run the simulation in real time, so its clock is wall-clock seconds. The
  dispatcher's times are epoch seconds.

Done when:
- A script runs both sorts and saves each frame with its ground truth.

## M2 · Janeway hooks for an external agent and oracle

Goal: the sim (later, the UR5e) and the S3E bridge can run outside the
container, with the dev wiring kept.

Build (a small change to `server.py` and pykirk's config):
- Settings such as `EXTERNAL_AGENT_URL` and `EXTERNAL_ORACLE_URL`. When set:
  - keep `ENVIRONMENT=dev`, so the plan, contingent links and executions still flow
  - don't start the local agent (or oracle) process
  - point the dispatcher's agent (oracle) host and port, and the server's
    `_load_oracle_plan`, at that URL
- `LocalOracleConfig.host` currently comes from `HOST`, which is also the
  dispatcher's own host. It needs its own variable. Check the agent's config the
  same way.
- From Docker Desktop, the external services are reachable as `host.docker.internal`.

Done when:
- A stub agent outside the container receives `/commands`.
- A stub oracle receives `/plan`, `/contingent-links` and `/executions` during a mission.

## M3 · Sim agent + ground-truth oracle (no S3E yet)

Goal: the whole loop works against the simulation, with perfect state. This
separates wiring bugs from S3E errors.

Build:
- **Sim agent**: serves `POST /commands` like the local agent. On `sort_*_start` it
  starts the arm's sort in the simulation and reports the start to the dispatcher's
  `/executions`. (`start`, `end-goal` and `end` are controllable bookkeeping events:
  acknowledge them immediately.)
- **Bridge** (this becomes the S3E bridge in M5): serves the oracle's three
  routes, and runs a fixed-rate loop:
  1. read `ground_truth()`
  2. map it to Janeway variable names (M0's list)
  3. post the variables that changed to the monitor
  4. for each sort that has started but not ended, check whether its end effect
     (from `/plan`, e.g. `RED.IN-BIN = red_bin`) is now true; if it is, post
     `sort_*_end` to the dispatcher
- Reuse the local oracle's plan parsing (`oracle.py: load_plan`) rather than
  rewriting it.

Done when:
- The mission completes in the simulation.
- The disturbance hooks reproduce the deck's behaviour:
  - blue block nudged off the tray before its sort → violation, replan
  - forced-slow sort → whatever M0 recorded

## M4 · S3E offline, on simulated frames

Goal: know how accurate and how fast S3E is before it drives anything.

Build:
- `SemanticStateEstimator.from_pddl(domain, problem, vlm=<from config>,
  translator=TemplateTranslator({...}))`, with questions such as "Is the red block
  on the tray?" and "Is the red block in the red bin?".
- Ask only the predicates the bridge needs (`estimate(predicates=[...])`); skip
  the static `matches`. For 2 blocks and 2 bins that is 6 questions per frame.
- Run it on M1's saved frames and compare with ground truth.

Done when you have, for one or two local models (and OpenAI if needed):
- accuracy per predicate
- seconds per estimate (this sets the smallest fixed period you can run at)
- optionally, a Platt calibrator fitted on simulated labels (`s3e.calibration`)

## M5 · The S3E bridge

Goal: S3E replaces ground truth in M3's bridge. Nothing else changes.

Build:
- Frame source: the sim camera (later, the lab camera).
- Collapse (argmax):
  - `ON-TRAY`: true if P(true) ≥ 0.5
  - `IN-BIN` (multi-valued): the bin with the highest P(in-bin)
- Name mapping: S3E's `in-bin(red,red_bin)` → Janeway's `RED.IN-BIN = "red_bin"`.
- Action ends: as in M3, but on the collapsed state.
- Times: report the capture time of the frame in which the value flipped, not the
  time the estimate finished.
- Log, per frame: S3E's probabilities, the collapsed values, ground truth, and
  what was sent.

Done when:
- The mission completes in the simulation with S3E in the loop.
- The failure demos run, and the logs count false alarms and missed changes.

## M6 · Real world

Goal: the same bridge, on hardware.

Build:
- Frame source: the lab camera.
- Agent: drives the UR5e (e.g. through ROS 2; Janeway_ROS_Nodes' `ros_bridge` shows the
  message shapes Janeway expects).
- Disturbances done by hand (nudge a block off the tray).

Done when:
- The mission runs on the UR5e.
- The state failure demo runs.

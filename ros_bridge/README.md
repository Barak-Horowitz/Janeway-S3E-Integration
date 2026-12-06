# Testing `state_plan` propagation

This checks that a plan submitted to Janeway reaches ROS 2 as a `state_plan`
message: Janeway → telemetry (`:8002`) → `ros_bridge` → `/eaas/plan` (latched)
and `/eaas/events`. The message format is in the [main README](../README.md),
under "ROS 2 Bridge → Receiving the plan (sensors)".

Run every command from the repository root unless a step says otherwise. You
need three terminals: **T1** for the bridge, **T2** for the listener, **T3** for
Docker and curl. The commands assume a ROS 2 install in `/opt/ros/<distro>`; set
`ROS_DISTRO_DIR` to yours in each terminal:

```bash
export ROS_DISTRO_DIR=/opt/ros/<distro>    # e.g. /opt/ros/jazzy
```

**Deactivate any Python virtualenv** in T1 and T2 (`deactivate`; editors often
activate the project's venv, e.g. `pykirk/.venv`, in new terminals). ROS is built
for the system Python, and a venv's `python3` fails with `No module named rclpy`
or `rclpy._rclpy_pybind11`. `which python3` should print `/usr/bin/python3`.

## 1. Build and start the container (T3)

```bash
docker build -t eaas .
docker run -d --name eaas \
  -p 8000:8000 -p 9000:9000 -p 9003:9003 -p 8002:8002 -p 9004:9004 \
  -e ENABLE_ORACLE=0 \
  -v $(pwd)/generated_plans:/app/generated_plans eaas
sleep 10 && curl -s localhost:8000/health
```

- `-p 8002:8002` publishes the telemetry server, which the bridge connects to.
- `ENABLE_ORACLE=0` stops the in-container oracle from reporting action ends.
  With nothing on ROS reporting them yet, the mission will stall after the first
  start. That's expected here: this test is only about the plan message.

## 2. Host Python dependencies (once)

The bridge needs `websockets` and `aiohttp`, in the system Python that ROS uses
(run the check below with no venv active).
On Ubuntu:

```bash
sudo apt install python3-websockets python3-aiohttp
python3 -c "import websockets, aiohttp; print('ok')"
```

## 3. Build the bridge in a colcon workspace (once)

Run this from the repository root, so `$(pwd)` is the repo:

```bash
mkdir -p ~/eaas_ws/src
ln -sfn "$(pwd)/ros_bridge" ~/eaas_ws/src/ros_bridge
(cd ~/eaas_ws && source $ROS_DISTRO_DIR/setup.bash && \
 colcon build --symlink-install --packages-select ros_bridge)
```

Check that colcon found the package: the build must end with
`Summary: 1 package finished`. If it says nothing was built, the symlink is
dangling (the `ln` ran outside the repo root); `ls ~/eaas_ws/src/ros_bridge/package.xml`
must succeed.

With `--symlink-install`, later edits to `bridge_node.py` take effect without
rebuilding. Edits to `setup.py` or the launch file still need a rebuild.

## 4. Start the bridge (T1)

```bash
source $ROS_DISTRO_DIR/setup.bash && source ~/eaas_ws/install/setup.bash
ros2 launch ros_bridge bridge.launch.py
```

Expect `... plan: /eaas/plan` in the startup line, then `WebSocket connected`.

## 5. Listen on the plan topic (T2)

```bash
source $ROS_DISTRO_DIR/setup.bash && source ~/eaas_ws/install/setup.bash
ros2 topic echo --qos-durability transient_local /eaas/plan
```

`--qos-durability transient_local` is what makes the topic latched for this
subscriber. Without it, you only see messages published after you subscribed.
The `data` string is truncated at 128 characters, which is enough to see that
a message arrived.

To read the message rather than just see it arrive, use this summary instead.
It prints the header, features and each episode's effects:

```bash
python3 - <<'EOF'
import json, rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String

def show(msg):
    m = json.loads(msg.data); d = m["data"]
    print(f"type={m['type']} source={m['source']} ts={m['timestamp']}")
    print(f"resume={d['resume']} executedEvents={d['executedEvents']}")
    for f in d["features"]:
        print(f"  feature {f['variable']:<26} values={f['values']} initial={f['initial']!r}")
    for ep in d["plan"].get("valueEpisodes", []):
        eff = lambda k: {c["expression"]["left"]["stateVar"]: c["expression"]["right"] for c in ep.get(k, [])}
        dur = ep["duration"]
        print(f"  {ep['startEvent']} [{dur['lowerBound']},{dur['upperBound']}] {dur['$type']}")
        print(f"      start effects {eff('startConstraints')}")
        print(f"      end effects   {eff('endConstraints')}")
    print()

rclpy.init()
n = rclpy.create_node("plan_peek")
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(String, "/eaas/plan", show, qos)
rclpy.spin(n)
EOF
```

## 6. Submit the sort task (T3)

```bash
curl -s -X POST localhost:8000/execute-pddl \
  -F domain=@examples/pddl/sort_domain.pddl \
  -F problem=@examples/pddl/sort_problem.pddl \
  -F plan_file=@examples/pddl/sort_plan.txt
```

Any other plan works too, through `/execute-pddl` or `/execute-state-plan`.
If Kirk rejects a plan (a 422 `No feasible plan`), nothing is broadcast.

## 7. What you should see

For the sort task, T2 shows one message with:

- `type=state_plan source=janeway`, `resume=False`, `executedEvents=[]`
- 6 features, e.g.
  - `robot1.holding  values=['red-block', 'blue-block'] initial=False`
  - `robot1.empty    values=[False, True] initial=True`
  - `red-block.on-table values=['table1'] initial='table1'`
- 4 episodes, each `[5,15] simpleContingentDuration`. False must be normalised:
  the `pick-up-from-table_2` start effects are
  `{'blue-block.on-table': False, 'robot1.empty': False}`, **not** `[]`.

In T1: `Published state_plan (resume=False, 6 features, 0 executed events)`.

**Latching check:** stop the listener in T2 (Ctrl-C) and start it again. It
should print the same message immediately, without resubmitting.

**Also on `/eaas/events`:** `ros2 topic echo /eaas/events` shows the
`state_plan`, followed by the `command`/`execution` messages for the first
start. Plain `/eaas/events` isn't latched, so start the echo before submitting.

## 8. If nothing arrives, check each hop

| Hop | Where to look | Expect |
|-----|---------------|--------|
| Janeway sent it | `generated_plans/janeway.log` | `Broadcasting state_plan on telemetry (resume=False, 6 features)`, with no `Could not broadcast state_plan` warning |
| Kirk accepted the plan | same log, and the curl response | No 422 `No feasible plan`. If Kirk rejects the plan, Janeway never reaches the broadcast. |
| Telemetry received it | `generated_plans/telemetry.log` | `Received event: state_plan from janeway` (the line is long: it logs the whole plan) |
| Bridge connected | T1 | `WebSocket connected`. `Connection refused` means port 8002 isn't published or the container isn't up. |
| Bridge published it | T1 | `Published state_plan (...)` |
| Listener QoS | T2 | If you see it on `/eaas/events` but not on `/eaas/plan`, check `--qos-durability transient_local`. |
| Container image | `docker exec eaas grep -c _broadcast_plan /app/server.py` | A non-zero count. `0` means the container runs an image built before this change. |

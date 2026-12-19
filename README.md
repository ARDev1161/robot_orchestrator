# Robot Orchestrator Workspace Bundle

This folder aggregates the core packages required to run the robot LLM planner stack on CM3588 and companion hosts. It is intentionally not a ROS package; it is a curated bundle of related packages that are built together in the same workspace.

## Contents

- `robot_planner` - Planning, PDDL aggregation, and PlanSys2 integration (goal gateway + action nodes).
- `ros2_rknn_llm` - RKLLM-based ROS 2 node that turns user requests into structured actions.
- `robot_llm_orchestrator` - Launch orchestration for planner + LLM.
- `mapannotator` - Provides `/pddl/map` (problem template) used by `pddl_aggregator`.
- `rc_agent` - Auxiliary robot agent utilities.
- `plansys2_upf_plugin` - PlanSys2 plugin dependencies.
- `gscam2`, `ros-gst-bridge` - Optional vision streaming components.

## Build

From the workspace root:

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

If you only want the core stack:

```bash
colcon build --packages-select robot_planner ros2_rknn_llm robot_llm_orchestrator
```

## Run

Launch the full stack (planner + PlanSys2 + LLM):

```bash
ros2 launch robot_llm_orchestrator robot_llm_orchestrator.launch.py \
  model_path:=$HOME/qwen3-vl-4b-instruct_w8a8_rk3588.rkllm
```

Key topics:

- `/rkllm_node/user_text` - User input text
- `/rkllm_node/assistant_text` - Structured JSON replies
- `/pddl/problem` - Aggregated problem PDDL
- `/robot_planner/goal` - Goals pushed to PlanSys2
- `/robot_planner/goal_status` - Goal accept/reject status

## Troubleshooting

- If `/pddl/problem` is empty, ensure `mapannotator` publishes `/pddl/map`.
- If PlanSys2 fails with PDDL parse errors, check the domain requirements (e.g., `:numeric-fluents`).
- If RKLLM fails to allocate NPU memory, ensure no stale `rkllm_node` processes are running.

## Notes

- This folder is a convenience bundle, not a standalone ROS package.
- Use consistent `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` across machines for DDS discovery.

## Node Interaction Graph

![flow](docs/flow.png)

## CMCR observer (experimental, disabled in the normal launch)

This branch pins the upstream `cmcr` Python project. The usual planner/LLM launch
is unchanged. CMCR consumes replay features or observes ROS topics and **cannot
send goals, velocity, or actuator commands**. It is an untrained multilayer
transport smoke based on the upstream continuous reservoir; it is not yet a
spiking robot controller or the final thick-shell geometry.

```bash
git submodule update --init cmcr
python3 -m venv --system-site-packages .cmcr-venv
source .cmcr-venv/bin/activate
pip install -e ./cmcr
export OMP_NUM_THREADS=1
python3 robot_llm_orchestrator/cmcr_shadow/cmcr_bridge.py \
  --replay robot_llm_orchestrator/cmcr_shadow/demo.jsonl
PYTHONPATH=robot_llm_orchestrator/cmcr_shadow python3 -m unittest discover -s tests -v
```

In a ROS 2 Jazzy workspace, build the existing launch package, source the install,
and run the optional observer separately. The ROS Python process must be able to
import the installed `cmcr` module and its dependencies; use the same Python
ABI as the ROS installation. Use a separate DDS domain for simulator work.

```bash
colcon build --packages-select robot_llm_orchestrator
source install/setup.bash
ROS_DOMAIN_ID=77 ros2 run robot_llm_orchestrator cmcr_shadow_node
```

- Observes `/pddl/problem`, published by the existing planner, as bounded
  structural features only. No semantic parse, object store, or goal output.
- Accepts `std_msgs/String` JSON on `/cmcr_shadow/features`: `audio` (64
  numbers) and/or `vision` (128), each in [-1,1]. The observer takes the latest
  pending frame per modality once per tick; silence does not repeat stale data.
- Publishes only numeric activity summaries at `/cmcr_shadow/state`. The fourth
  tetrahedral patch has no encoder or readout.

### Offline readout training smoke

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 \
  robot_llm_orchestrator/cmcr_shadow/reflex_replay.py
```

Train a three-class linear readout on latent states from 24 synthetic approach
scenes and evaluate without retraining on 12 held-out scenes. Synthetic ground
truth stopping distance labels `clear/slow/stop`; camera measurements add noise
and drop out for 100–240 ms. The proposed action is never executed. Report
overall and dropout accuracy and, separately, missed critical stop frames.
Compare both with an immediate camera rule and a 150 ms last-observation hold.
In the first x86 replay the learned readout classified 93.1% of frames vs 96.9%
for depth+hold and missed 12 stop frames vs 4. **Do not use it for motion.**
This replay is not a BeerBot/Gazebo run, and has no trained audio or PDDL head.

### Gazebo depth transport smoke

The experimental branch can also test Gazebo Harmonic → ROS 2 depth →
128 spatial features → CMCR state. The included world is a stationary camera
looking at a box 2 m away, **not the BeerBot model**, not a driving demo,
and never publishes to a motor or planning topic. Run from a ROS Jazzy
environment with ros_gz installed, after the Python setup above:

```bash
bash sim/run_depth_smoke.sh
```

The smoke asserts depth, feature width, reservoir activity throughout its
layers, and absence of drive/goal topics on its isolated DDS domain.

### Multimodal binding and veto (synthetic)

```bash
python3 robot_llm_orchestrator/cmcr_shadow/cross_modal_replay.py
```

Audio request, visual indicator and planning context arrive at different
times. The output is a proposed intention: none, switch off, or seek a safe
path. Each modality is removed in a separate held-out test. The independent
veto blocks approach when heat is detected or unknown without clearing the
intention. Compare with a model given raw history and with an explicit
buffer/rule; a nonlinear readout of distributed port states is not proof
that the reservoir itself fused the inputs. All events are synthetic;
there are no tools, motor commands or PDDL goals emitted by this program.

### Starter episodes for spoken goals

`sim/task_episodes.jsonl`: 36 synthetic episodes for going to a zone, finding
a mug. Closed passages are a scene condition, never an extra user
instruction: the same navigation request can require a detour or a blocked reply.
The test map and its phrasings are held out. The expected decision and route
are symbolic labels, not execution results. Rebuild using
`python3 sim/task_episodes.py > sim/task_episodes.jsonl`.

The pinned robot_planner domain accepts `at` and `found` goal shapes, but
its `move` precondition does **not** enforce connectivity and its sample
`search` effect must not be treated as camera confirmation. Here reachability
is labeled using an independent graph with closed edges, mugs use an example
`target`, and no goals are emitted. A real integration must validate live
target types, connectivity, and perception feedback separately.

### Read-only route and goal preview

```bash
python3 robot_llm_orchestrator/cmcr_shadow/goal_preview.py sim/task_episodes.jsonl
# Separately under ROS Jazzy:
ROS_DOMAIN_ID=77 ros2 run robot_llm_orchestrator goal_preview_node
```

This gate uses a trusted, externally supplied undirected navigation graph
(simulated in the smoke), a map ID/revision, and current closures. Candidate
intents carry the matching map ID/revision. It previews a typed location
goal on `/cmcr_shadow/goal_preview`, proposes a detour if one is available,
and withholds a goal if all approaches are blocked or the snapshot is stale.
A last sighting only proposes a trip to inspect the area; it does not publish
`found`. Snapshot inputs are `/cmcr_shadow/nav_snapshot` and
`/cmcr_shadow/intent` JSON strings; the node is not part of the normal launch.
No raw PDDL input is executed, no goals are sent to PlanSys2, and no live
BeerBot snapshot adapter is supplied. Approve a real rollout separately.

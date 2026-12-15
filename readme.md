# cpp_control

modular, multi-robot, multi-workflow C++ controller deployment for ROS2
(humble). design, figures and rationale: [docs/ethos.md](docs/ethos.md).

## install

1. workflow setup, incl. the python venv:
   [workflows/unitree.md](workflows/unitree.md) /
   [workflows/drcl_deploy.md](workflows/drcl_deploy.md)
2. onnxruntime — [pre-built v1.22](https://github.com/microsoft/onnxruntime/releases/tag/v1.22.0),
   symlinked under [thirdparty](./thirdparty/):
   ```bash
   ln -s /PATH/TO/onnxruntime-linux-x64-gpu-1.22.0 ./cpp_control/thirdparty/onnxruntime
   ```
3. `colcon build --symlink-install --packages-select cpp_control`
4. CLI shims (`publish-motion`), one-time:
   `uv pip install -e cyclonedds_ws/src/cpp_control --python venv/bin/python`

> [!NOTE]
> For the [ViBe](https://lok-i.github.io/vibe-control/) tracker, follow the
> [vibe_ws](https://github.com/drcl-deploy/vibe_ws) workflow.

## usage

```bash
# G1 locomotion
ros2 launch cpp_control g1_locomotion.launch.py

# G1 SONIC tracker (exported vibe policy, manifest-driven)
ros2 launch cpp_control g1_sonic_tracker.launch.py \
    onnx_path:=/path/to/policy.onnx motion_path:=/path/to/motion.npz

# G1 ViBe SONIC tracker
ros2 launch cpp_control g1_vibe_sonic.launch.py \
    policy_path:="/path/to/policy.onnx" \
    encoder_path:="/path/to/vision_encoder.onnx" \
    motion_path:="/path/to/motion.npz"

# hardware workflow (sonic + vibe-sonic): controller never dies —
# boot with no clip (stand), stream motions, L1 preps and A starts each one
ros2 launch cpp_control g1_sonic_tracker.launch.py motion_path:=''
publish-motion /path/to/motion.npz     # stage -> RB -> L1 prep -> A track -> RB -> repeat

# deploy infra self-test (+ optional smoke of a real export)
./build/cpp_control/deploy_selftest [policy.onnx [policy.manifest.json]]

# MiniPi
ros2 launch cpp_control mini_pi_locomotion.launch.py
ros2 launch cpp_control mini_pi_dive.launch.py
```

buttons (joy / unitree gamepad): `X` nominal pose · `A` policy · `B` zeroing ·
`Y` damping · `RB/R1` stand.

**keyframe PD**: hold any frame of any BeyondMimic motion.npz (IsaacLab joint order) on the G1, joints nudged live — no policy involved.

```bash
pip install viser mujoco               # one-time, viewer deps
ros2 launch cpp_control g1_keyframe_pd.launch.py motion:=/path/to/motion.npz
#   offset:='left_wrist_roll_joint=-15' # deg on top of the clip; every joint also has a live slider
#   interp_time:=5.0                    # ramp seconds after A
```

1. `X` nominal pose
2. viser (`localhost:8080`): scrub frames, nudge joint offsets (+ jump 4-contact holds, if the npz has `contact`)
3. `Commit & push`: node stages the 29 targets (clamped 0.05 rad inside limits)
4. `A`: smoothstep from the measured pose to the keyframe, then hold (locomotion kps/kds)
5. push another frame + `A` to move on · `B` zeroing · `Y` damping

**stand mode**: set `stand_onnx_path` in any g1 config yaml to a base-SONIC
export and `RB/R1` runs an actively-balancing SONIC stand
(`ControlMode::STAND`) instead of a task-owned one — no task code involved.

## docs

| doc | what |
|---|---|
| [docs/ethos.md](docs/ethos.md) | design: backends, three levels, control modes, structure, how to extend |
| [docs/onnx_policies.md](docs/onnx_policies.md) | the two ONNX serving stacks (legacy vs manifest) and when to use which |
| [docs/motion.md](docs/motion.md) | `g1::Motion` — the one reference-motion class |
| [docs/trackers/custom_sonic.md](docs/trackers/custom_sonic.md) | vibe.onnx.v1 manifest contract, export flow, tracker usage |

## acknowledgements

this package deploys policies trained with, and stands on the ideas of:

- [beyondmimic](https://github.com/HybridRobotics/motion_tracking_controller) — motion tracking controller
- [textop-tracker](https://github.com/TeleHuman/Textop) — text-conditioned whole-body tracking
- [SONIC](https://github.com/NVlabs/GR00T-WholeBodyControl) — whole-body control

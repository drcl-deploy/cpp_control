#!/usr/bin/env python3
"""Scrub a motion.npz in viser, then push one frame's joint targets to g1_keyframe_pd_node.

Columns resolve by name through map.json, else a full-width clip is motor order; pushes all 29 as JointState.
Usage: readme.md (keyframe PD).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import threading
from pathlib import Path

import mujoco
import numpy as np
import rclpy
import viser
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

MARGIN = 0.05  # rad kept clear of every joint limit
ON, OFF = (60, 200, 90), (150, 150, 150)  # anchor colour: limb in contact / free
SPAN = 90.0  # deg, max |offset| per joint


def limb(n: str) -> str:
    """Slider folder for a joint: 'left_knee_joint' -> 'left leg', 'waist_yaw_joint' -> 'waist'."""
    return 'waist' if n.startswith('waist') else n.split('_')[0] + (' leg' if re.search('hip|knee|ankle', n) else ' arm')


class Clip:
    """motion.npz (+ map.json) -> per-frame targets over the model's hinge joints (motor order)."""

    def __init__(self, npz: str, spec_path: str, model: mujoco.MjModel, offset: dict | None = None):
        z, spec = np.load(npz), json.loads(Path(spec_path).read_text()) if spec_path else {}
        self.fps, self.jp = float(np.ravel(z['fps'])[0]), z['joint_pos']
        self.root_pos, self.root_quat = z['body_pos_w'][:, 0], z['body_quat_w'][:, 0]  # wxyz
        ids = [i for i in range(model.njnt) if model.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
        self.names = [model.joint(i).name for i in ids]

        if spec:
            cols = {j['name']: j['id'] for j in spec['joints']}
        elif self.jp.shape[1] == len(self.names):  # no map: standard clip, motor order (docs/motion.md)
            cols = {n: i for i, n in enumerate(self.names)}
        else:
            sys.exit(f'{npz}: {self.jp.shape[1]} columns, model has {len(self.names)} joints; pass --map')
        held = set(spec.get('sdk_held_at_zero', {}).values())
        if len(cols) != self.jp.shape[1]:
            sys.exit(f'{spec_path}: {len(cols)} joints, npz has {self.jp.shape[1]} columns')
        orphan = [n for n in self.names if n not in cols and n not in held]
        if orphan:
            sys.exit(f'{spec_path}: neither mapped nor held at zero: {orphan}')
        self.col = np.array([cols.get(n, -1) for n in self.names])
        self.qadr = model.jnt_qposadr[ids]
        rng = np.where(model.jnt_limited[ids, None], model.jnt_range[ids], [[-np.inf, np.inf]])
        self.lo, self.hi = rng[:, 0] + MARGIN, rng[:, 1] - MARGIN
        # per-joint offset (rad) on top of the clip, for authoring slips (hook wrist roll/yaw);
        # joints the clip doesn't drive read 0, so there the offset IS the target
        offset = offset or {}
        bad = sorted(n for n, v in offset.items() if n not in self.names or abs(v) > SPAN)
        if bad:
            sys.exit(f'--offset: unknown joint or |deg| > {SPAN}: {bad}')
        self.offset = np.radians([offset.get(n, 0.0) for n in self.names])

        # optional crux extras: limb contacts, foothold anchors, bodies the model lacks (hooks)
        self.contact = z['contact'] if 'contact' in z.files else None
        self.anchor = z['anchor'] if 'anchor' in z.files else None
        self.limbs = list(z['limbs']) if 'limbs' in z.files else []
        self.extra = {b: k for k, b in enumerate(spec.get('bodies', []))
                      if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, b) < 0}
        self.body_pos = z['body_pos_w']
        holds = self.contact.all(1) if self.contact is not None else np.zeros(len(self.jp), bool)
        self.holds = np.flatnonzero(np.diff(np.r_[0, holds.astype(int)]) == 1)  # 4-contact starts

    def __len__(self):
        return len(self.jp)

    def raw(self, f: int) -> np.ndarray:
        return np.where(self.col >= 0, self.jp[f, self.col.clip(0)], 0.0) + self.offset

    def target(self, f: int):
        """Joint targets for frame f, clamped MARGIN inside the limits, plus what got clamped."""
        raw = self.raw(f)
        q = np.clip(raw, self.lo, self.hi)
        return q, [(n, a, b) for n, a, b in zip(self.names, raw, q) if abs(a - b) > 1e-9]


class Viewer:
    def __init__(self, clip: Clip, model: mujoco.MjModel, port: int, publish):
        self.clip, self.model, self.data, self.publish = clip, model, mujoco.MjData(model), publish
        self.lock = threading.Lock()
        s = self.server = viser.ViserServer(port=port)
        s.scene.add_grid('/grid', width=4.0, height=4.0)

        self.frames = [s.scene.add_frame(f'/robot/{model.body(b).name}', show_axes=False)
                       for b in range(model.nbody)]
        for g in range(model.ngeom):  # visual meshes only (group 1)
            if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or model.geom_group[g] != 1:
                continue
            m = model.geom_dataid[g]
            v0, nv, f0, nf = (model.mesh_vertadr[m], model.mesh_vertnum[m],
                              model.mesh_faceadr[m], model.mesh_facenum[m])
            s.scene.add_mesh_simple(
                f'/robot/{model.body(model.geom_bodyid[g]).name}/geom{g}',
                model.mesh_vert[v0:v0 + nv], model.mesh_face[f0:f0 + nf],
                color=tuple(int(255 * c) for c in model.geom_rgba[g][:3]),
                position=model.geom_pos[g], wxyz=model.geom_quat[g])
        self.anchors = [s.scene.add_icosphere(f'/anchor/{n}', radius=0.04, color=OFF)
                        for n in (clip.limbs if clip.anchor is not None else [])]
        self.extras = {b: s.scene.add_icosphere(f'/extra/{b}', radius=0.03, color=(255, 140, 0))
                       for b in clip.extra}

        start = int(clip.holds[0]) if len(clip.holds) else 0
        self.slider = s.gui.add_slider('frame', min=0, max=len(clip) - 1, step=1, initial_value=start)
        if len(clip.holds):
            s.gui.add_button('◀ prev 4-contact hold').on_click(lambda _: self.jump(-1))
            s.gui.add_button('next 4-contact hold ▶').on_click(lambda _: self.jump(+1))
        self.info = s.gui.add_markdown('')
        self.sliders = []
        with s.gui.add_folder('joint offsets (deg)'):  # one slider per joint, by limb; open if offset set
            for g in dict.fromkeys(map(limb, clip.names)):
                idx = [i for i, n in enumerate(clip.names) if limb(n) == g]
                with s.gui.add_folder(g, expand_by_default=bool(clip.offset[idx].any())):
                    for i in idx:
                        h = s.gui.add_slider(re.sub(r'^(left|right)_|_joint$', '', clip.names[i]),
                                             min=-SPAN, max=SPAN, step=0.5,
                                             initial_value=float(np.degrees(clip.offset[i])))
                        h.on_update(lambda e, i=i: self.nudge(i, e.target.value))
                        self.sliders.append(h)
            s.gui.add_button('zero offsets').on_click(lambda _: self.zero())
        s.gui.add_button('Commit & push').on_click(lambda _: self.push())
        self.status = s.gui.add_markdown('_nothing pushed yet_')
        self.slider.on_update(lambda _: self.render())
        self.render()

    def jump(self, step: int):
        f, h = self.slider.value, self.clip.holds
        nxt = h[h > f] if step > 0 else h[h < f]
        if len(nxt):
            self.slider.value = int(nxt[0] if step > 0 else nxt[-1])

    def nudge(self, i: int, deg: float):
        self.clip.offset[i] = np.radians(deg)
        self.render()

    def zero(self):
        for h in self.sliders:
            h.value = 0.0

    def render(self):
        c, f = self.clip, int(self.slider.value)
        with self.lock:
            d = self.data
            d.qpos[:3], d.qpos[3:7] = c.root_pos[f], c.root_quat[f]
            d.qpos[c.qadr] = c.raw(f)
            mujoco.mj_kinematics(self.model, d)
            with self.server.atomic():
                for b, h in enumerate(self.frames):
                    h.position, h.wxyz = d.xpos[b], d.xquat[b]
                for k, h in enumerate(self.anchors):
                    h.position, h.color = c.anchor[f, k], ON if c.contact[f, k] else OFF
                for b, h in self.extras.items():
                    h.position = c.body_pos[f, c.extra[b]]
        touch = ' · '.join(f"{n} {'●' if c.contact[f, k] else '○'}" for k, n in enumerate(c.limbs)) \
            if c.contact is not None else ''
        _, clamped = c.target(f)
        warn = ''.join(f'\n- clamped `{n}` {a:+.3f} → {b:+.3f}' for n, a, b in clamped)
        self.info.content = f'**frame {f}** · t {f / c.fps:.2f}s  \n{touch}{warn}'

    def push(self):
        f = int(self.slider.value)
        q, clamped = self.clip.target(f)
        self.publish(self.clip.names, q)
        off = ', '.join(f'{n} {np.degrees(v):+.1f}°' for n, v in zip(self.clip.names, self.clip.offset) if v)
        self.status.content = (f'**pushed frame {f}** ({len(clamped)} clamped) → press A on the robot'
                               + (f'  \noffsets: {off}' if off else ''))


def main():
    root = os.environ.get('UNITREE_ROS2_ROOT', '')
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('motion', help='motion.npz')
    ap.add_argument('--map', default='', help='joint map json (default: map.json beside the npz, else motor order)')
    ap.add_argument('--model', default=f'{root}/unitree_mujoco/unitree_robots/g1/g1_29dof.xml')
    ap.add_argument('--topic', default='/keyframe/target')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--offset', default='', help="deg on top of the clip, e.g. 'left_wrist_yaw_joint=90,right_wrist_roll_joint=-10'")
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])

    beside = Path(args.motion).with_name('map.json')
    spec = args.map or (str(beside) if beside.is_file() else '')
    for p in filter(None, (args.motion, spec, args.model)):
        if not Path(p).is_file():
            sys.exit(f'keyframe_viewer: missing {p}')
    model = mujoco.MjModel.from_xml_path(args.model)
    offset = {k: float(v) for k, v in (kv.split('=') for kv in args.offset.replace(' ', ',').split(',') if kv)}
    clip = Clip(args.motion, spec, model, offset)

    rclpy.init()
    node = rclpy.create_node('keyframe_viewer')
    pub = node.create_publisher(JointState, args.topic, 1)

    def publish(names, q):
        msg = JointState(name=list(names), position=[float(v) for v in q])
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        node.get_logger().info(f'pushed keyframe on {args.topic}')

    Viewer(clip, model, args.port, publish)
    node.get_logger().info(f'{len(clip)} frames, {len(clip.holds)} 4-contact holds · http://localhost:{args.port}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

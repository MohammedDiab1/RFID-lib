#!/usr/bin/env python3
"""KUKA LBR iiwa 14 scanning a table with a simulated UHF RFID reader antenna.

The antenna is fixed to the iiwa flange. Four objects on a table each carry a
simulated tag. The robot

  1. sweeps the antenna over the table and calls the ReadTag service for the
     target EPC at 20 Hz,
  2. localises the target tag from the RSSI samples and decides which object
     carries it,
  3. moves the antenna above that object,
  4. reads the tag's user memory, writes an updated record, reads it back,
  5. changes the tag's EPC and reads the tag under the new EPC.

The reader is simulated (sim_rfid.py); see README.md.

Usage:
    python run.py                      # headless, prints PASS/FAIL
    python run.py --record out.mp4     # also writes a video
    mjpython run.py --view             # interactive viewer (macOS: mjpython)
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim_rfid as rf  # noqa: E402

# ---------------------------------------------------------------- scene ---
TABLE_TOP_Z = 0.20
SCAN_Z = 0.40            # antenna height during the sweep [m]
READ_Z = 0.35            # antenna height for memory access [m]
SCAN_X = (0.38, 0.68)    # sweep area on the table [m]
SCAN_Y = (-0.26, 0.26)
ROW_SPACING = 0.06
SCAN_SPEED = 0.20        # [m/s]
MOVE_SPEED = 0.25
READ_RATE_HZ = 20.0
HOME_Q = np.array([0.0, 0.5, 0.0, -1.4, 0.0, 1.2416, 0.0])   # flange down

# name, shape, half-sizes [m], colour, nominal xy
OBJECTS = [
    ("box_red", "box", (0.035, 0.035, 0.030), (0.80, 0.20, 0.20, 1), (0.46, -0.18)),
    ("can_blue", "cylinder", (0.032, 0.045), (0.20, 0.35, 0.80, 1), (0.61, -0.06)),
    ("box_green", "box", (0.045, 0.030, 0.025), (0.20, 0.65, 0.30, 1), (0.46, 0.06)),
    ("can_yellow", "cylinder", (0.035, 0.035), (0.85, 0.70, 0.15, 1), (0.61, 0.18)),
]

# EPC (96 bit) and the 12-character record stored in user memory (6 words).
TAGS = [
    ("E2000017221101441890A001", "BOLTS;ST=NEW"),
    ("E2000017221101441890A002", "NUTS ;ST=NEW"),
    ("E2000017221101441890A003", "SCREW;ST=NEW"),
    ("E2000017221101441890A004", "RIVET;ST=NEW"),
]
TARGET_EPC = "E2000017221101441890A003"
NEW_RECORD = "SCREW;ST=CHK"
NEW_EPC = "E2000017221101441890B003"

TAG_IDLE_RGBA = np.array([0.95, 0.95, 0.95, 1.0])
TAG_READ_RGBA = np.array([0.10, 0.95, 0.20, 1.0])


def build_scene(seed: int):
    """iiwa 14 from robot_descriptions plus table, objects, tags and antenna."""
    from robot_descriptions import iiwa14_mj_description

    rng = np.random.default_rng(seed)
    spec = mujoco.MjSpec.from_file(iiwa14_mj_description.MJCF_PATH)
    for key in list(spec.keys):          # keyframe size no longer matches
        spec.delete(key)

    world = spec.worldbody
    world.add_light(pos=[0.4, 0.0, 2.0], dir=[0, 0, -1], diffuse=[0.8, 0.8, 0.8])
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE,
                   size=[2, 2, 0.05], rgba=[0.75, 0.77, 0.80, 1])
    world.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                   pos=[0.54, 0.0, TABLE_TOP_Z / 2],
                   size=[0.24, 0.40, TABLE_TOP_Z / 2],
                   rgba=[0.55, 0.42, 0.30, 1])

    # Antenna: a thin plate fixed to the flange (link7). Site z axis
    # (= flange z axis) is the antenna boresight.
    flange = spec.body("link7")
    flange.add_geom(name="antenna_mount", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                    pos=[0, 0, 0.055], size=[0.02, 0.010],
                    rgba=[0.5, 0.5, 0.5, 1], mass=0.02,
                    contype=0, conaffinity=0)
    flange.add_geom(name="antenna_plate", type=mujoco.mjtGeom.mjGEOM_BOX,
                    pos=[0, 0, 0.069], size=[0.045, 0.045, 0.004],
                    rgba=[0.15, 0.15, 0.15, 1], mass=0.05,
                    contype=0, conaffinity=0)
    flange.add_site(name="rfid_antenna", pos=[0, 0, 0.073], size=[0.004] * 3,
                    rgba=[1, 0.5, 0, 1])

    order = rng.permutation(len(OBJECTS))    # which tag goes on which object
    layout = []
    for i, (name, shape, size, rgba, xy) in enumerate(OBJECTS):
        xy = np.array(xy) + rng.uniform(-0.015, 0.015, size=2)
        half_h = size[-1]
        body = world.add_body(name=name,
                              pos=[xy[0], xy[1], TABLE_TOP_Z + half_h + 0.002])
        body.add_freejoint()
        gtype = (mujoco.mjtGeom.mjGEOM_BOX if shape == "box"
                 else mujoco.mjtGeom.mjGEOM_CYLINDER)
        body.add_geom(name=name + "_geom", type=gtype, size=list(size),
                      rgba=list(rgba), mass=0.2)
        # Tag: a label on the top face. Site z axis is the tag normal.
        body.add_geom(name=name + "_tag", type=mujoco.mjtGeom.mjGEOM_BOX,
                      pos=[0, 0, half_h + 0.001], size=[0.022, 0.008, 0.001],
                      rgba=list(TAG_IDLE_RGBA), mass=0.001,
                      contype=0, conaffinity=0)
        body.add_site(name=name + "_tagsite", pos=[0, 0, half_h + 0.002],
                      size=[0.002] * 3)
        layout.append((name, TAGS[order[i]]))

    model = spec.compile()
    data = mujoco.MjData(model)
    data.qpos[:7] = HOME_Q
    data.ctrl[:7] = HOME_Q
    mujoco.mj_forward(model, data)
    return model, data, layout


# ------------------------------------------------------------ robot ctrl ---
class AntennaController:
    """Resolved-rate IK for the antenna site, executed by the iiwa's
    position actuators. The orientation is held at its start value (antenna
    facing down)."""

    def __init__(self, model, data):
        self.model, self.data = model, data
        self.site = model.site("rfid_antenna").id
        self.kin = mujoco.MjData(model)          # kinematic reference copy
        self.kin.qpos[:] = data.qpos
        mujoco.mj_forward(model, self.kin)
        self.q_ref = data.qpos[:7].copy()
        self.R_ref = self.kin.site_xmat[self.site].reshape(3, 3).copy()
        self.target = self.kin.site_xpos[self.site].copy()
        self.lo = model.jnt_range[:7, 0] + 0.02
        self.hi = model.jnt_range[:7, 1] - 0.02
        self.kp = model.actuator_gainprm[:7, 0].copy()
        self.jacp = np.zeros((3, model.nv))
        self.jacr = np.zeros((3, model.nv))

    def update(self):
        """One IK iteration towards self.target; writes actuator targets."""
        m, k = self.model, self.kin
        k.qpos[:7] = self.q_ref
        mujoco.mj_kinematics(m, k)
        mujoco.mj_comPos(m, k)
        mujoco.mj_jacSite(m, k, self.jacp, self.jacr, self.site)
        R = k.site_xmat[self.site].reshape(3, 3)
        e_pos = self.target - k.site_xpos[self.site]
        e_rot = 0.5 * sum(np.cross(R[:, i], self.R_ref[:, i]) for i in range(3))
        J = np.vstack([self.jacp[:, :7], self.jacr[:, :7]])
        err = np.concatenate([e_pos, e_rot])
        JJt = J @ J.T + 1e-4 * np.eye(6)
        dq = J.T @ np.linalg.solve(JJt, err)
        # null-space pull towards the home posture
        N = np.eye(7) - J.T @ np.linalg.solve(JJt, J)
        dq += N @ (0.02 * (HOME_Q - self.q_ref))
        self.q_ref = np.clip(self.q_ref + dq, self.lo, self.hi)
        # Position actuators (kp) plus gravity feedforward, so the arm does
        # not sag under its own weight.
        self.data.ctrl[:7] = self.q_ref + self.data.qfrc_bias[:7] / self.kp

    def antenna_pose(self):
        """True antenna pose from the physics state: (position, boresight)."""
        d = self.data
        return (d.site_xpos[self.site].copy(),
                d.site_xmat[self.site].reshape(3, 3)[:, 2].copy())


# ------------------------------------------------------------- run loop ---
class Sim:
    """Steps physics and feeds the optional viewer / video writer."""

    def __init__(self, model, data, ctrl, view=False, record=None):
        self.model, self.data, self.ctrl = model, data, ctrl
        self.status = ""            # text overlay for the video
        self.detail = ""
        self.markers = []           # (position, rgba, radius)
        self.reader = None
        self.tag_geoms = []         # (tag object, geom id)
        self.viewer = None
        self.writer = None
        self.renderer = None
        self.frame_dt = 0.1         # sim time between video frames (2x speed)
        self.next_frame = 0.0
        if view:
            from mujoco import viewer as mj_viewer
            self.viewer = mj_viewer.launch_passive(model, data)
            self.viewer.cam.lookat[:] = [0.45, 0.0, 0.30]
            self.viewer.cam.distance = 1.7
            self.viewer.cam.azimuth = 140
            self.viewer.cam.elevation = -30
            self.wall0 = time.time()
        if record:
            import imageio
            self.renderer = mujoco.Renderer(model, 480, 640)
            self.cam = mujoco.MjvCamera()
            self.cam.lookat[:] = [0.42, 0.0, 0.33]
            self.cam.distance = 1.55
            self.cam.azimuth = 140
            self.cam.elevation = -32
            self.writer = imageio.get_writer(record, fps=20, codec="libx264",
                                             quality=None, macro_block_size=1,
                                             output_params=["-crf", "30"])

    def _draw_markers(self, scn):
        for pos, rgba, radius in self.markers:
            if scn.ngeom >= scn.maxgeom:
                break
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom],
                                mujoco.mjtGeom.mjGEOM_SPHERE,
                                np.array([radius, 0, 0]), np.asarray(pos, float),
                                np.eye(3).flatten(),
                                np.asarray(rgba, np.float32))
            scn.ngeom += 1

    def _colour_tags(self):
        if self.reader is None:
            return
        for tag, gid in self.tag_geoms:
            powered = self.reader._powered(tag) is not None
            self.model.geom_rgba[gid] = TAG_READ_RGBA if powered else TAG_IDLE_RGBA

    def step(self):
        self.ctrl.update()
        mujoco.mj_step(self.model, self.data)
        if self.viewer is not None and self.data.time >= self.next_frame:
            self.next_frame = self.data.time + 1.0 / 60.0
            self._colour_tags()
            self.viewer.user_scn.ngeom = 0
            self._draw_markers(self.viewer.user_scn)
            self.viewer.sync()
            lag = self.data.time - (time.time() - self.wall0)
            if lag > 0:
                time.sleep(lag)
        if self.writer is not None and self.data.time >= self.next_frame:
            self.next_frame = self.data.time + self.frame_dt
            self._colour_tags()
            self.renderer.update_scene(self.data, self.cam)
            self._draw_markers(self.renderer.scene)
            img = self.renderer.render().copy()
            import cv2
            for i, text in enumerate((self.status, self.detail)):
                cv2.putText(img, text, (10, 24 + 22 * i),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3,
                            cv2.LINE_AA)
                cv2.putText(img, text, (10, 24 + 22 * i),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1,
                            cv2.LINE_AA)
            self.writer.append_data(img)

    def wait(self, seconds, callback=None):
        t_end = self.data.time + seconds
        while self.data.time < t_end:
            self.step()
            if callback:
                callback()

    def move_to(self, goal, speed, callback=None):
        """Move the antenna reference in a straight line to ``goal``."""
        start = self.ctrl.target.copy()
        goal = np.asarray(goal, float)
        dist = np.linalg.norm(goal - start)
        n = max(1, int(dist / speed / self.model.opt.timestep))
        for i in range(1, n + 1):
            self.ctrl.target = start + (goal - start) * i / n
            self.step()
            if callback:
                callback()

    def close(self):
        if self.writer is not None:
            self.writer.close()
        if self.renderer is not None:
            self.renderer.close()
        if self.viewer is not None:
            self.viewer.close()


def localise_from_rssi(samples):
    """Tag xy estimate from (antenna_xy, rssi_dBm) samples.

    The antenna faces straight down, so the RSSI peaks when it is above the
    tag. The estimate is the centroid of the samples within 6 dB of the
    strongest one, weighted by received power in mW.
    """
    xy = np.array([s[0] for s in samples])
    rssi = np.array([s[1] for s in samples], float)
    keep = rssi >= rssi.max() - 6.0
    w = 10.0 ** (rssi[keep] / 10.0)
    return (xy[keep] * w[:, None]).sum(0) / w.sum(), rssi.max(), int(keep.sum())


# ------------------------------------------------------------------ main ---
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--view", action="store_true",
                    help="interactive viewer (on macOS start with mjpython)")
    ap.add_argument("--record", metavar="OUT.mp4", help="write a video")
    ap.add_argument("--seed", type=int, default=0,
                    help="object jitter, tag assignment and RSSI noise")
    ap.add_argument("--tolerance", type=float, default=0.04,
                    help="allowed localisation error [m]")
    args = ap.parse_args()
    wall_start = time.time()

    model, data, layout = build_scene(args.seed)
    ctrl = AntennaController(model, data)
    sim = Sim(model, data, ctrl, view=args.view, record=args.record)

    # Simulated tags, attached to the tag sites of the MuJoCo objects.
    def site_pose_fn(site_id):
        return lambda: (data.site_xpos[site_id].copy(),
                        data.site_xmat[site_id].reshape(3, 3)[:, 2].copy())

    tags = []
    for name, (epc, record) in layout:
        tag = rf.SimTag(epc=epc, label=name,
                        pose_fn=site_pose_fn(model.site(name + "_tagsite").id))
        tag.user[:6] = rf.parse_words(rf.text_to_words(record))
        tags.append(tag)
        sim.tag_geoms.append((tag, model.geom(name + "_tag").id))
    reader = rf.SimulatedRFID(ctrl.antenna_pose, tags, seed=args.seed)
    sim.reader = reader
    srv = rf.RFIDServices(reader)

    target_filter = "EPC:" + TARGET_EPC
    p = reader.params
    print("RFID-lib MuJoCo example: KUKA LBR iiwa 14 + simulated UHF RFID reader")
    print(f"  link model: {p.frequency_khz / 1000:.1f} MHz, tx {p.tx_power_dbm:.0f} dBm, "
          f"antenna {p.reader_gain_dbi:.0f} dBi, tag sensitivity "
          f"{p.tag_sensitivity_dbm:.0f} dBm, RSSI noise {p.rssi_noise_db:.0f} dB")
    print(f"  target EPC: {TARGET_EPC}")

    sim.status = "settling"
    sim.wait(0.5)

    # 0. connect ---------------------------------------------------------
    res = srv.srvRFIDSetUp(rf.AccessReaderRequest(2, "tmr:///dev/ttyACM0"))
    print(f"[RFID/RFIDSetUp]   addressRFID=tmr:///dev/ttyACM0 -> status={res.status}")
    setup_ok = res.status

    # Memory read from the start pose; fails when the tag is out of range.
    far = srv.srvMemoryInfo(rf.MemoryInfoRequest(rf.BANK_USER, 0, 6, target_filter))
    target_tag = next(t for t in tags if t.epc == TARGET_EPC)
    d_far = np.linalg.norm(ctrl.antenna_pose()[0] - target_tag.pose_fn()[0])
    print(f"[RFID/ReadMemory]  from start pose, {d_far:.2f} m from the tag -> "
          f"status={far.status} (informational)")

    # 1. sweep -----------------------------------------------------------
    samples = []            # (antenna xy, rssi) of the target EPC
    seen = {}               # epc -> number of reads, all tags
    next_read = [data.time]

    def scan_read():
        if data.time < next_read[0]:
            return
        next_read[0] += 1.0 / READ_RATE_HZ
        r = srv.srvInfoTag(rf.InfoTagRequest(epc=target_filter))
        if r.status:
            samples.append((ctrl.antenna_pose()[0][:2], r.rssi))
            sim.detail = f"ReadTag {TARGET_EPC[-4:]}: rssi={r.rssi} dBm phase={r.Phase}"
        else:
            sim.detail = f"ReadTag {TARGET_EPC[-4:]}: no reply"
        for epc, _ in reader.inventory():
            seen[epc] = seen.get(epc, 0) + 1

    xs = np.arange(SCAN_X[0], SCAN_X[1] + 1e-9, ROW_SPACING)
    sim.status = "move to sweep start"
    sim.move_to([xs[0], SCAN_Y[0], SCAN_Z], MOVE_SPEED)
    sim.wait(0.3)
    sim.status = "1/4 sweep: ReadTag at 20 Hz"
    next_read[0] = data.time
    for i, x in enumerate(xs):
        y0, y1 = SCAN_Y if i % 2 == 0 else SCAN_Y[::-1]
        sim.move_to([x, y0, SCAN_Z], SCAN_SPEED, scan_read)
        sim.move_to([x, y1, SCAN_Z], SCAN_SPEED, scan_read)
    print(f"[RFID/ReadTag]     sweep: {srv.calls['RFID/ReadTag']} calls, "
          f"{len(samples)} replies from target, {len(seen)}/{len(tags)} tags seen")

    # 2. localise --------------------------------------------------------
    if not samples:
        print("FAIL: target EPC was never read during the sweep")
        sim.close()
        return 1
    est_xy, peak, n_used = localise_from_rssi(samples)
    # Object positions stand in for a perception system; the RSSI estimate
    # decides which of them carries the target tag.
    obj_xy = {name: data.body(name).xpos[:2].copy() for name, _ in layout}
    identified = min(obj_xy, key=lambda n: np.linalg.norm(obj_xy[n] - est_xy))
    print(f"  RSSI peak {peak:.0f} dBm, estimate from {n_used} samples: "
          f"x={est_xy[0]:.3f} y={est_xy[1]:.3f} -> object '{identified}'")
    sim.markers.append(([est_xy[0], est_xy[1], TABLE_TOP_Z + 0.12],
                        [1, 0, 0, 0.9], 0.012))

    # Ground truth from MuJoCo: body that owns the tag site with target EPC.
    true_tag = next(t for t in tags if t.epc == TARGET_EPC)
    true_site = model.site(true_tag.label + "_tagsite").id
    true_body = model.body(model.site_bodyid[true_site]).name
    true_xy = data.site_xpos[true_site][:2].copy()
    loc_err = float(np.linalg.norm(est_xy - true_xy))

    # 3. go there ----------------------------------------------------------
    sim.status = f"2/4 move above estimate ('{identified}')"
    sim.detail = f"estimate x={est_xy[0]:.3f} y={est_xy[1]:.3f}"
    sim.move_to([est_xy[0], est_xy[1], SCAN_Z], MOVE_SPEED)
    sim.move_to([est_xy[0], est_xy[1], READ_Z], MOVE_SPEED)
    sim.wait(0.5)
    track_err = float(np.linalg.norm(ctrl.antenna_pose()[0] - ctrl.target))
    info = srv.srvInfoTag(rf.InfoTagRequest(epc=target_filter))
    print(f"[RFID/ReadTag]     above object -> status={info.status} rssi={info.rssi} "
          f"Antenna={info.Antenna} Frequency={info.Frequency} Phase={info.Phase} "
          f"Protocol={info.Protocol}")

    # 4. memory ------------------------------------------------------------
    sim.status = "3/4 ReadMemory / WriteMemory / ReadMemory"
    before = srv.srvMemoryInfo(rf.MemoryInfoRequest(rf.BANK_USER, 0, 6, target_filter))
    print(f"[RFID/ReadMemory]  bank=3 address=0 count=6 -> status={before.status} "
          f"memInfo='{before.memInfo}'")
    sim.detail = f"memInfo='{before.memInfo}'"
    sim.wait(1.0)
    data_arg = rf.text_to_words(NEW_RECORD)
    upd = srv.srvMemoryUpdate(rf.MemoryUpdateRequest(rf.BANK_USER, 0, data_arg, target_filter))
    print(f"[RFID/WriteMemory] bank=3 address=0 Data={data_arg} -> "
          f"status={upd.status} memUpdate={upd.memUpdate}")
    sim.detail = f"wrote '{NEW_RECORD}'"
    sim.wait(1.0)
    after = srv.srvMemoryInfo(rf.MemoryInfoRequest(rf.BANK_USER, 0, 6, target_filter))
    print(f"[RFID/ReadMemory]  bank=3 address=0 count=6 -> status={after.status} "
          f"memInfo='{after.memInfo}'")
    sim.detail = f"memInfo='{after.memInfo}'"
    sim.wait(1.0)

    # 5. EPC ---------------------------------------------------------------
    sim.status = "4/4 ChangeEPC + ReadTag"
    ch = srv.srvepcUpdate(rf.epcUpdateRequest(epc=target_filter, NewEPC="EPC:" + NEW_EPC))
    new_info = srv.srvInfoTag(rf.InfoTagRequest(epc="EPC:" + NEW_EPC))
    old_info = srv.srvInfoTag(rf.InfoTagRequest(epc=target_filter))
    print(f"[RFID/ChangeEPC]   NewEPC={NEW_EPC} -> status={ch.status} epcUpdate={ch.epcUpdate}")
    print(f"[RFID/ReadTag]     new EPC -> status={new_info.status} rssi={new_info.rssi}; "
          f"old EPC -> status={old_info.status}")
    sim.detail = f"EPC ...{TARGET_EPC[-4:]} -> ...{NEW_EPC[-4:]}"
    sim.wait(1.0)

    sim.status = "done"
    sim.move_to([est_xy[0], est_xy[1], SCAN_Z + 0.08], MOVE_SPEED)
    sim.wait(0.5)
    sim.close()

    # ------------------------------------------------------------ checks ---
    others_untouched = all(
        rf.words_to_text(t.user[:6]) == rec
        for t, (_, (epc, rec)) in zip(tags, layout) if t is not true_tag)
    checks = [
        ("reader setup", setup_ok),
        (f"identified object '{identified}' == object carrying the tag in "
         f"MuJoCo '{true_body}'", identified == true_body),
        (f"localisation error {loc_err * 100:.1f} cm <= "
         f"{args.tolerance * 100:.1f} cm", loc_err <= args.tolerance),
        (f"memory before write '{before.memInfo}' == initial record",
         before.status and before.memInfo == dict(TAGS)[TARGET_EPC]),
        (f"memory read back '{after.memInfo}' == written '{NEW_RECORD}'",
         upd.status and after.status and after.memInfo == NEW_RECORD),
        ("EPC change: new EPC answers, old EPC does not",
         ch.status and new_info.status and not old_info.status),
        ("memory of the other tags unchanged", others_untouched),
    ]
    print("\nChecks (ground truth from MuJoCo state and tag contents):")
    print(f"  true tag position x={true_xy[0]:.3f} y={true_xy[1]:.3f}, "
          f"RSSI estimate x={est_xy[0]:.3f} y={est_xy[1]:.3f}")
    print(f"  antenna tracking error at read pose: {track_err * 1000:.1f} mm")
    for text, ok in checks:
        print(f"  [{'ok' if ok else 'FAILED'}] {text}")
    passed = all(ok for _, ok in checks)
    print(f"  simulated time {data.time:.1f} s, wall time "
          f"{time.time() - wall_start:.1f} s")
    print("RESULT: PASS" if passed else "RESULT: FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())

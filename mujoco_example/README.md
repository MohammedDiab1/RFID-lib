# MuJoCo example: KUKA LBR iiwa 14 scanning a table with a simulated RFID reader

A KUKA LBR iiwa 14 (model from `robot_descriptions`, MuJoCo Menagerie)
carries a reader antenna on its flange. Four objects on a table each carry a tag with a
96-bit EPC and a 12-character record in user memory. The robot:

1. sweeps the antenna over the table in six rows and calls `RFID/ReadTag`
   for the target EPC at 20 Hz;
2. estimates the tag position from the RSSI samples (power-weighted centroid
   of the samples within 6 dB of the peak) and picks the object nearest to
   that estimate;
3. moves the antenna above the estimate;
4. calls `RFID/ReadMemory`, `RFID/WriteMemory` with an updated record, and
   `RFID/ReadMemory` again;
5. calls `RFID/ChangeEPC` and reads the tag under its new EPC.

At the end it compares the result with the MuJoCo state and prints
`RESULT: PASS` or `RESULT: FAIL` (exit code 0 or 1).

Recording: [demo.mp4](demo.mp4)

## The reader is simulated

The library in this repository drives a ThingMagic reader through the
Mercury API and is exposed as a ROS 1 node. None of that can be connected to
a simulator, and this example does not need ROS, the Mercury API or a
reader. **No code from `src/` or `include/` is compiled or executed by this
example.** A check of the sources showed that every translation unit depends
on the Mercury API headers (`mwlib.c`, `rfid.cpp`) or on ROS (`mrfid.cpp`),
and `RSSI.cpp` / `RSSI.h` contain no active code, so there is no
hardware-independent part that could be built and called on its own.

What `sim_rfid.py` does instead is mirror the interface:

| Repository | `sim_rfid.py` |
|---|---|
| `class rfid` (`include/mrfid/rfid.h`): `RFID_Setup`, `read_Tag`, `read_Memory`, `write_Memory`, `change_Epc` | `SimulatedRFID` with the same method names and argument order; outputs are returned instead of written through pointers |
| `srv/AccessReader.srv`, `InfoTag.srv`, `MemoryInfo.srv`, `MemoryUpdate.srv`, `epcUpdate.srv` | `*Request` / `*Response` dataclasses with the same field names |
| handlers and service names in `src/mrfid.cpp` (`srvRFIDSetUp` -> `RFID/RFIDSetUp`, `srvInfoTag` -> `RFID/ReadTag`, `srvMemoryInfo` -> `RFID/ReadMemory`, `srvMemoryUpdate` -> `RFID/WriteMemory`, `srvepcUpdate` -> `RFID/ChangeEPC`) | `RFIDServices` with the same handler names, called as plain Python methods |
| argument formats parsed in `src/mwlib/mwlib.c`: `EPC:<hex>` tag filter, `words:<hex>` data, bank numbers 0-3 (Reserved, EPC, TID, User) | same formats, re-implemented in `parse_epc`, `parse_words` |
| `memInfo`: words converted to an ASCII string in `srvMemoryInfo` | same conversion in `words_to_text` |

Where the simulated reader behaves differently from the C code:

- `read_Tag` uses its `epc` argument to select the tag (`NULL` gives the
  strongest tag). The C function `readTag` does not use the argument and
  returns the first tag the reader reports.
- `read_Memory` reads `count` words. The C function `readMemory` always
  reads 6 words.
- `change_Epc(epc, NewEPC)` selects the tag with `epc` and writes `NewEPC`,
  as the names in `rfid.h` and `epcUpdate.srv` say. In `changeEpc` in
  `mwlib.c` the first argument is parsed as the EPC to write and the second
  as the tag filter.
- `write_Memory` and `change_Epc` return 1 on success. The C functions have
  no return statement on the success path.
- `Frequency` is in kHz and `Protocol` is 5 (GEN2), as the Mercury API
  reports them; `Phase` is 0-180 degrees computed from the distance.
- `inventory()` (all tags in range) is an addition used for the tag
  highlighting and for counting the tags seen; `class rfid` has no such
  method.

## Radio model

Free-space, far-field link budget, evaluated from the antenna site and tag
site poses in MuJoCo each time a service is called:

```
PL(d)  = 20 log10(4 pi d / lambda)
G_r(a) = G_reader + 10 n_r log10(cos a)     a: angle off antenna boresight
G_t(b) = G_tag    + 10 n_t log10(cos b)     b: angle off tag normal
P_tag  = P_tx + G_r + G_t - L_pol - PL                  (forward link)
RSSI   = P_tx + 2 G_r + 2 G_t - 2 L_pol - 2 PL + noise  (rounded to int dBm)
```

A tag answers if `P_tag >= tag sensitivity` and both angles are below 90
degrees. Writing (memory or EPC) needs 3 dB more than reading. Defaults
(`LinkParams`): 865.7 MHz, `P_tx` 8 dBm, `G_reader` 6 dBi with `n_r` 2,
`G_tag` 0 dBi with `n_t` 1, `L_pol` 3 dB, sensitivity -10 dBm, Gaussian RSSI
noise with 1 dB standard deviation. With these numbers the read range on
boresight is about 0.31 m and the write range about 0.22 m; the transmit
power is set low on purpose so that the range is small compared with the
table. The model ignores near-field coupling, multipath, detuning by the
tagged object and collisions between tags, all of which matter for a real
reader at these distances. It is meant to give a plausible RSSI-versus-pose
signal, not to predict real RSSI values.

## Run

```
pip install -r mujoco_example/requirements.txt
python mujoco_example/run.py                    # headless, about 2 s
python mujoco_example/run.py --record out.mp4   # also write a video
mjpython mujoco_example/run.py --view           # interactive viewer
```

On macOS the viewer needs `mjpython` (installed with the `mujoco` package)
instead of `python`. Other options: `--seed N` changes the object positions
(+-1.5 cm), which object carries which tag, and the RSSI noise;
`--tolerance` sets the allowed localisation error in metres (default 0.04).

## Expected output

`python mujoco_example/run.py` (seed 0; the wall time varies):

```
RFID-lib MuJoCo example: KUKA LBR iiwa 14 + simulated UHF RFID reader
  link model: 865.7 MHz, tx 8 dBm, antenna 6 dBi, tag sensitivity -10 dBm, RSSI noise 1 dB
  target EPC: E2000017221101441890A003
[RFID/RFIDSetUp]   addressRFID=tmr:///dev/ttyACM0 -> status=True
[RFID/ReadMemory]  from start pose, 0.30 m from the tag -> status=False (informational)
[RFID/ReadTag]     sweep: 342 calls, 77 replies from target, 4/4 tags seen
  RSSI peak -14 dBm, estimate from 41 samples: x=0.451 y=-0.202 -> object 'box_red'
[RFID/ReadTag]     above object -> status=True rssi=-8 Antenna=1 Frequency=865700 Phase=4 Protocol=5
[RFID/ReadMemory]  bank=3 address=0 count=6 -> status=True memInfo='SCREW;ST=NEW'
[RFID/WriteMemory] bank=3 address=0 Data=words:53435245573B53543D43484B -> status=True memUpdate=1
[RFID/ReadMemory]  bank=3 address=0 count=6 -> status=True memInfo='SCREW;ST=CHK'
[RFID/ChangeEPC]   NewEPC=E2000017221101441890B003 -> status=True epcUpdate=1
[RFID/ReadTag]     new EPC -> status=True rssi=-4; old EPC -> status=False

Checks (ground truth from MuJoCo state and tag contents):
  true tag position x=0.446 y=-0.195, RSSI estimate x=0.451 y=-0.202
  antenna tracking error at read pose: 0.1 mm
  [ok] reader setup
  [ok] identified object 'box_red' == object carrying the tag in MuJoCo 'box_red'
  [ok] localisation error 0.9 cm <= 4.0 cm
  [ok] memory before write 'SCREW;ST=NEW' == initial record
  [ok] memory read back 'SCREW;ST=CHK' == written 'SCREW;ST=CHK'
  [ok] EPC change: new EPC answers, old EPC does not
  [ok] memory of the other tags unchanged
  simulated time 25.9 s, wall time 1.0 s
RESULT: PASS
```

## Notes

- The object positions used to decide which object is nearest to the RSSI
  estimate are read from the MuJoCo state; they stand in for a perception
  system. The tag position estimate itself uses only antenna positions and
  RSSI values.
- The arm is driven through the iiwa position actuators with joint targets
  from a damped least-squares inverse kinematics on the antenna site, plus a
  gravity feedforward term; the antenna is kept facing down. The model has
  no gripper; the antenna is a plate fixed to the flange (`link7`)
  without collision geometry.
- The link-budget calls use the true antenna pose from the physics state,
  not the commanded one.

## Files

- `run.py` - scene, robot motion, task and checks
- `sim_rfid.py` - simulated reader and tags
- `demo.mp4` - recording of `run.py --record` (2x speed)

# RFID-lib

A C/C++ library and ROS 1 service node for a ThingMagic UHF RFID reader, built on the Mercury API. It can read tags, change a tag's EPC, write to tag memory and read from tag memory. It is intended for robotics setups in which a ROS system needs to query and update RFID tags on objects.

## Quick start

The repository includes a MuJoCo example that runs without a reader, the Mercury API or ROS. A KUKA LBR iiwa 14 carries a simulated reader antenna on its flange, sweeps it over a table with four tagged objects, finds the object with a given EPC from the RSSI, then reads and writes the tag's user memory and changes its EPC. The reader in the example is a Python stand-in that mirrors the method names of `class rfid` and the fields of the services in `srv/`; it does not run the C/C++ code of this library.

From a fresh clone:

```
python3 -m venv .venv && source .venv/bin/activate
pip install -r mujoco_example/requirements.txt
python mujoco_example/run.py
```

The script runs headless in a few seconds. It prints each simulated service call with its response, then a list of checks against the MuJoCo state (object identified, localisation error, memory read back after the write, EPC change), and ends with `RESULT: PASS` or `RESULT: FAIL` (exit code 0 or 1). The last lines of a run with the default seed:

```
  [ok] identified object 'box_red' == object carrying the tag in MuJoCo 'box_red'
  [ok] localisation error 0.9 cm <= 4.0 cm
  [ok] memory before write 'SCREW;ST=NEW' == initial record
  [ok] memory read back 'SCREW;ST=CHK' == written 'SCREW;ST=CHK'
  [ok] EPC change: new EPC answers, old EPC does not
  [ok] memory of the other tags unchanged
  simulated time 25.9 s, wall time 1.0 s
RESULT: PASS
```

A recording is in [mujoco_example/demo.mp4](mujoco_example/demo.mp4). The radio model, the options (`--record`, `--view`, `--seed`) and the mapping between the simulated reader and this library are described in [mujoco_example/README.md](mujoco_example/README.md).

## Overview

This library has the ability to read tags, change the EPC, write to the memory, and read from the memory.

It is organised in three layers:

- **`mwlib`** (C, `src/mwlib/mwlib.c`): reader access through the ThingMagic Mercury API. It contains the command parsing and printing helpers of a Mercury API command-line demo program, plus five functions added for this library: `RFID` (connect to the reader), `readTag`, `readMemory`, `writeMemory` and `changeEpc`.
- **`class rfid`** (C++, `include/mrfid/rfid.h`, `src/rfid.cpp`): a thin wrapper around those functions with the methods `RFID_Setup`, `read_Tag`, `read_Memory`, `write_Memory` and `change_Epc`.
- **ROS node** (C++, `src/mrfid.cpp`): a node named `RFIDServices` that owns one `rfid` object and offers one ROS service per operation.

The ROS package name is `mercuryrfid`.

## Repository layout

| Path | Content |
|---|---|
| `CMakeLists.txt`, `package.xml` | catkin package `mercuryrfid` (version 0.0.1) |
| `cmake-modules/` | `FindMercuryAPI.cmake`, `FindReadline.cmake` |
| `include/mrfid/rfid.h` | declaration of `class rfid` |
| `include/mrfid/RSSI.h`, `src/RSSI.cpp` | placeholders; no active code |
| `include/mwlib/mwlib.h` | declarations for `mwlib` |
| `src/mwlib/mwlib.c` | Mercury API access (C) |
| `src/rfid.cpp` | implementation of `class rfid` |
| `src/mrfid.cpp` | ROS service node |
| `src/CMakeLists.txt`, `src/mwlib/CMakeLists.txt` | build rules for the two shared libraries |
| `srv/` | service definitions (see below) |
| `msg/Num.msg` | message file, not used by the build |
| `mujoco_example/` | MuJoCo example with a simulated reader (`run.py`, `sim_rfid.py`, `README.md`, `requirements.txt`, `demo.mp4`) |
| `README.txt` | original short note on the package |

## Original system

### Requirements

As far as the files in this repository show:

- ROS 1 with catkin. `package.xml` lists `roscpp`, `rospy`, `std_msgs`, `message_generation` and `message_runtime`. The ROS distribution is not stated; `CMakeLists.txt` requires CMake 2.8.12 or newer.
- The ThingMagic Mercury API (C), installed so that `tm_reader.h` is found in `/usr/include`, `/usr/include/mercuryapi` or `/user/local/include`, and the `mercuryapi` library in `/usr/lib`, `/usr/local/lib` or `/user/local/lib` (the search paths in `cmake-modules/FindMercuryAPI.cmake`). The API version is not stated.
- GNU Readline and ncurses development files (`cmake-modules/FindReadline.cmake`).
- A ThingMagic reader supported by the Mercury API, addressed by a reader URI such as `tmr:///dev/ttyACM0`.

### Build

The package is laid out for a catkin workspace: place the repository in the `src` folder of a workspace and build with `catkin_make`. With the build files as they are:

- Two shared libraries are built: `mwlib` (from `src/mwlib/mwlib.c`) and `mercuryrfid` (from `src/rfid.cpp`), both linked against the Mercury API and Readline.
- Service code is generated for `MemoryInfo.srv`, `epcUpdate.srv`, `InfoTag.srv` and `MemoryUpdate.srv`. `AccessReader.srv` is not listed in `add_service_files`.
- No executable target is defined for the node in `src/mrfid.cpp`; the `add_executable` lines in `src/CMakeLists.txt` are commented out. To run the node, add `AccessReader.srv` to `add_service_files` and add an executable target for `mrfid.cpp` that links `mercuryrfid`, `mwlib` and `${catkin_LIBRARIES}`.
- The install rule refers to `scripts/talker.py` and `scripts/listener.py`, which are not in the repository; remove that rule before running an install step.

There are no launch files.

### ROS services

The node `RFIDServices` advertises five services. Types are in the package `mercuryrfid`.

| Service name | Type (`srv/`) | Request | Response |
|---|---|---|---|
| `RFID/RFIDSetUp` | `AccessReader` | `int64 argcRFID`, `string addressRFID` | `bool status` |
| `RFID/ReadTag` | `InfoTag` | `string epc` | `int64 rssi`, `int64 Antenna`, `int64 Frequency`, `int64 Phase`, `int64 Protocol`, `bool status` |
| `RFID/ReadMemory` | `MemoryInfo` | `int64 bank`, `int64 address`, `int64 count`, `string epc` | `string memInfo`, `bool status` |
| `RFID/WriteMemory` | `MemoryUpdate` | `int64 bank`, `int64 address`, `string Data`, `string epc` | `int64 memUpdate`, `bool status` |
| `RFID/ChangeEPC` | `epcUpdate` | `string epc`, `string NewEPC` | `int64 epcUpdate`, `bool status` |

Argument formats, as parsed in `src/mwlib/mwlib.c`:

| Argument | Format |
|---|---|
| `addressRFID` | Mercury API reader URI, for example `tmr:///dev/ttyACM0` |
| `epc`, `NewEPC` | `EPC:<hex digits>`; where a tag filter is expected, `NULL` and `Gen2.Select:...` are also accepted |
| `Data` | `words:<hex digits>`, four hex digits per 16-bit word |
| `bank` | 0 Reserved, 1 EPC, 2 TID, 3 User |
| `address` | word address within the bank |

`RFID/RFIDSetUp` must be called first; the other operations return 0 until the reader has been registered.

## Status and limitations

- The MuJoCo example was verified on 1 December 2026 from a fresh clone in a clean virtual environment (macOS arm64, Python 3.11, mujoco 4.1.0, installed from `mujoco_example/requirements.txt`): the headless run and the `--record` run both pass. With the viewer (`mjpython mujoco_example/run.py --view`) it was run once and passed.
- This is research code written in 2017 for ROS 1. In preparing this README it was not built or run: ROS, the Mercury API and a reader were not available. Only the MuJoCo example was run (macOS, Python 3.11, MuJoCo 4.0.1), and it uses a simulated reader.
- The build files need the edits listed under "Build" before the ROS node can be built.
- If connecting to the reader fails, `RFID` in `mwlib.c` reports the error and exits the process.
- `readTag` performs a 1000 ms read and returns the data of the first tag reported by the reader. The `epc` field of the `RFID/ReadTag` request is not used to select a tag.
- `readMemory` reads 6 words. The `count` field of the `RFID/ReadMemory` request is not used. `memInfo` is the word data converted to a character string.
- `changeEpc(epc, NewEPC)` parses its first argument as the EPC to be written and its second argument as the filter that selects the tag.
- The handler for `RFID/RFIDSetUp` always passes an argument count of 2; the `argcRFID` request field is not used.
- The handlers for `RFID/WriteMemory` and `RFID/ChangeEPC` fill `memUpdate` / `epcUpdate` from the return value of `writeMemory` / `changeEpc`, which is set explicitly only on the failure paths; `status` is not set by these two handlers.
- `mrfidLib/mrfid` is recorded in the git index as a submodule link without a `.gitmodules` file, so it is an empty directory in a clone. `src/CMakeLists.txt.user` is a Qt Creator settings file with build paths from the original development machine.
- The simulated reader in `mujoco_example/` differs from the C code in a few places (for example, it selects the tag by `epc` in `read_Tag` and honours `count`); these are listed in [mujoco_example/README.md](mujoco_example/README.md).

## License

There is no LICENSE file. `package.xml` declares the licence as MIT.

## Author

[Mohammed Diab](https://github.com/MohammedDiab1)

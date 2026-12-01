# RFID-lib This library has ability to read tags, change EPC, write on the memory, and read from memory.

## MuJoCo example

`mujoco_example/` contains a simulation that needs no reader, no Mercury API and no ROS: a KUKA LBR iiwa 14 in MuJoCo carries a simulated reader antenna, sweeps a table, finds the object with a given EPC from the RSSI, then reads and writes its tag memory and changes its EPC. The reader is a Python stand-in that mirrors the method names of `class rfid` and the fields of the services in `srv/`; it does not run the code of this library. See [mujoco_example/README.md](mujoco_example/README.md).

```
pip install -r mujoco_example/requirements.txt
python mujoco_example/run.py
```

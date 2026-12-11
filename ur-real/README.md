# UR5e palletizing cell on the real UR controller software

The browser simulator (`../index.html`) is my own model of a robot. This folder runs the same job on the
**official Universal Robots controller software (URSim 5.26, UR5e)**. It's the same software that runs
inside a real UR control box, and the program here would run on a real robot after the points are re-taught.

## Start

Double-click **`Start UR cell.cmd`**. It:

1. starts URSim in Docker inside Ubuntu (WSL); the first start takes 2–3 minutes
2. opens PolyScope, the robot's teach pendant screen, in the browser (Move tab = 3D view)
3. runs the cell controller. Press Ctrl+C to stop the robot.
4. opens the **live 3D view** at http://localhost:8765/: the simulator page, now moved only by the real
   controller's data (joint angles, vacuum, box count, cycle time), with boxes stacking on the pallet.

Options: `Start UR cell.cmd --pallets 2` stops after two pallets; `--feed 4` makes the conveyor slower;
`--fault vacuum` makes the vacuum switch fail on box 3, to test the error handling; `--no-live` skips the live view.

Stop URSim: `wsl -d Ubuntu-24.04 -u root -- bash ursim.sh stop` (run in this folder).

## What is in here

| File | What it does |
|---|---|
| `palletize.script` | **The robot program** (URScript). It picks boxes from the conveyor end and stacks 8 on the pallet (2 × 2, 2 layers): MoveJ through free space, MoveL for the last 150 mm, vacuum check with timeout, a part-taken handshake, then waits for an empty pallet. |
| `gen-script.mjs` | Writes `palletize.script` from the simulator's layout, so the points and pattern match the simulator. |
| `cell-controller.mjs` | **The PLC side.** Powers the robot on, uploads and starts the program, simulates the conveyor, photo-eye and vacuum switch, swaps the pallet, checks where each box went down, writes `cycle-log.csv`. |
| `live.mjs` | Serves the live 3D view and streams the robot's state to it 25 times a second. |
| `ur.mjs` | Clients for the three UR interfaces: Dashboard (29999), secondary script port (30002), RTDE real-time data (30004). Plain Node, no packages. |
| `probe.mjs` | Checks the simulator's kinematics against the controller. |
| `ursim.sh` | Starts, stops and checks the URSim container. |

## Signals between robot and cell controller

| Signal | Direction | Meaning |
|---|---|---|
| input bool register 64 | controller → robot | part ready at the conveyor end (photo-eye) |
| input bool register 65 | controller → robot | vacuum switch: the cup holds a part |
| input bool register 66 | controller → robot | an empty pallet is in place |
| digital output 0 | robot → controller | vacuum valve |
| output bool register 64 | robot → controller | part taken (the conveyor may send the next one) |
| output bool register 65 | robot → controller | pallet full |
| output int register 24 | robot → controller | box number on this pallet |

On a real cell the photo-eye and vacuum switch would be wired to the robot's digital inputs, or come from a PLC over
PROFINET or EtherNet/IP. The registers here play the same role over RTDE.

## Results (11 Dec 2026, URSim 5.26.3, UR5e)

- **Model check** (`probe.mjs`): in three joint poses, the simulator's forward kinematics and the controller's
  reported tool position agree to 0.01 mm. The base frames are the same, so the simulator's coordinates are valid on the UR.
- **One full pallet**: 8 boxes, each put down 0.004 mm from its target (that's the controller's own
  position control, not real-world accuracy). 8.3 s per box, about 436 boxes per hour, with the conveyor
  needing 2.5 s per box.
- **Link loss, both ways**: the robot program runs an RTDE watchdog on the controller's inputs, which the
  controller refreshes 10 times a second. When I killed the controller mid-cycle, the robot program stopped 1.4 s
  later with a protective stop. The next start clears the protective stop by itself. In the other direction, the controller stops the robot
  if no data comes for 1.5 s. Before this, a dropped link left both sides waiting silently.
- **Restart after "pallet full"**: robot outputs keep their value when a program stops, so a pallet-full left
  from the last run looked like a new one. The controller now acts on signal changes only after the new program
  has reset its outputs.
- **Live view**: recorded the controller's stream for one pallet and replayed it to the page. All 8 boxes stacked
  in the right slots, and box count, cycle time and robot state matched the controller.
- **Limit of this PC**: URSim's virtual machine and a browser drawing 3D in software (no graphics card) are too much for
  4 cores: the link then pauses for over 1.5 s and the safety checks stop the robot, as they should.
  A normal browser draws on the graphics card and doesn't cause this.
- **Vacuum fault test**: on box 3 the robot waited 1.0 s, switched the vacuum off, showed "No vacuum at the
  pick" on the pendant and halted; the controller saw the stop and ended cleanly.

## Before a real robot

Re-teach `qPick` and `qPlace` with the real gripper; set the real TCP and payload; wire the I/O; check the
safety configuration and risk assessment (ISO 10218, ISO/TS 15066 for collaborative use); and run first at
low speed in PolyScope.

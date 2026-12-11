# Robot cell simulator: a UR5e palletizing cell

A six-axis cobot with a vacuum gripper takes boxes off a conveyor and stacks them on a pallet (2 × 2, 2 layers).
The project has two parts:

1. **A 3D simulator in the browser** with a teach pendant: jog, teach points, write a MoveJ / MoveL program, run it,
   and read the same program as URScript, KUKA KRL or ABB RAPID.
2. **The same job on the official Universal Robots controller software** (URSim, UR5e): a real URScript program, plus
   a cell controller on the PC that plays the PLC role over RTDE. The simulator page can mirror the real robot live.

![Simulator running the palletizing program](docs/simulator.png)

## 1. Simulator (`index.html`)

Open `index.html` in a browser; it needs no build or install. It has four tabs:

- **Jog & teach**: joint sliders, Cartesian jog in the base or tool frame, tool position as a UR rotation vector and as KUKA A/B/C angles,
  a singularity margin, vacuum and I/O, and teaching named points.
- **Program**: MoveJ, MoveL, vacuum, wait, wait for part, and loop, with Run, Step, Rewind, speed override, undo and the pallet pattern.
  The tool path is drawn in blue for MoveJ and orange for MoveL.
- **Code**: the program generated as URScript, KUKA KRL (.src/.dat) and ABB RAPID.
- **Learn**: MoveJ vs MoveL, singularities, the maths, exercises, and German robot terms.

How it works:

- `kin.js`: Denavit–Hartenberg forward kinematics with UR5e-class parameters, the geometric Jacobian, damped
  least-squares inverse kinematics, and the manipulability measure √det(J·Jᵀ).
- `cell.js`: cell layout, the default program, MoveL path planning (inverse kinematics sampled every 4 mm, refused at
  singularities or wrist flips) and the three code generators. It has no DOM, so it runs under Node for testing.

## 2. Real controller (`ur-real/`)

Runs on URSim e-series (Docker) and would run on a real UR after re-teaching the points. See [`ur-real/README.md`](ur-real/README.md).

- `palletize.script`: the URScript program, with approach and depart moves, a vacuum check with timeout, a part-taken handshake,
  pallet-full handling and an RTDE watchdog.
- `cell-controller.mjs`: powers on the robot, uploads and starts the program, simulates the conveyor, photo-eye and vacuum switch,
  supervises the link, checks every placement and logs to CSV.
- `ur.mjs`: dependency-free Node clients for the Dashboard server (29999), the secondary interface (30002) and RTDE (30004).
- `live.mjs`: serves the simulator at `http://localhost:8765` and streams the robot's state to it.

Measured on URSim 5.26.3 (UR5e):

| Check | Result |
|---|---|
| Simulator kinematics vs controller | TCP agrees to 0.01 mm in 3 poses, same base frame |
| One pallet (8 boxes) | each box 0.004 mm from target in simulation; 8.1 s per box, about 440 boxes/h |
| Vacuum fault on box 3 | robot drops the vacuum, shows an error on the pendant, halts |
| Cell controller killed mid-cycle | robot program stops 1.4 s later (RTDE watchdog) |

## Requirements

- Simulator: any modern browser (it loads Three.js r128 from a CDN).
- Real controller: Windows with WSL (Ubuntu) and Docker, and Node.js 18 or later. Start with `ur-real/Start UR cell.cmd`.

No collisions, payload dynamics or safety functions are simulated. A real cobot cell also needs a risk assessment
(ISO 10218, ISO/TS 15066) and commissioning at reduced speed.

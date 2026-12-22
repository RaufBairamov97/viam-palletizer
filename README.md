# Viam Palletizing Cell

A simulated robot arm that picks boxes from a station and stacks eight of them on a pallet, in two layers of four. It is written in Python with the [Viam](https://www.viam.com) SDK and runs entirely in simulation, with no hardware.

The project covers the core of a Viam machine: components and services, the frame system, motion planning, and runtime obstacles.

<!-- Add a screenshot or GIF of the finished pallet here:
![Palletizing cell](docs/demo.gif)
-->

## How it works

For each box, the program:

1. Moves the gripper to a home pose above the pick station.
2. Lowers it onto the box, pressing 10 mm past the box top so the suction cups seat.
3. Grabs the box, attaches it to the gripper in the scene, and lifts back to home.
4. Moves to the box's slot on the pallet, with the tool pointing straight down.
5. Releases the box and records where it was placed.

<img width="1907" height="833" alt="Screenshot 2026-12-18 013207" src="https://github.com/user-attachments/assets/be9f00df-f4ee-462f-9850-2122ebd2c15f" />



https://github.com/user-attachments/assets/6251b27f-e1a5-4cb1-87e7-e6d95aa85173







### Stacking pattern

Boxes are 200 × 150 × 100 mm (W × L × H). Each layer is a 2 × 2 grid centered on the pallet, so the finished stack is 400 × 300 × 200 mm.

| Box (layer 1 / layer 2) | X from pallet center | Y from pallet center |
|---|---|---|
| 0 / 4 | -100 mm | -75 mm |
| 1 / 5 | +100 mm | -75 mm |
| 2 / 6 | -100 mm | +75 mm |
| 3 / 7 | +100 mm | +75 mm |

The gripper tip releases at 100 mm above the pallet for layer 1 and 200 mm for layer 2.

## Viam concepts used

| Concept | Where it appears |
|---|---|
| **Components** | `Arm` for direct joint moves (`wave`, `zero`) and `Gripper` for `grab()` and `open()` |
| **Services** | `MotionClient` plans and executes every gripper move |
| **Frame system** | Targets are `PoseInFrame` values in the `world` frame. The code says where the *gripper* should go, and Viam works out the arm joints |
| **Motion planning** | `move_gripper()` sends a target pose to the motion service and retries through a helper |
| **Runtime obstacles** | `move_gripper()` accepts an `obstacles` world state and forwards it to the planner (see [Limitations](#limitations)) |

## Project structure

```text
.
├── palletizer.py   # Palletizer class and command-line entry point
├── helpers.py      # Connection, resource names, poses, and scene helpers
└── README.md
```

## Setup

You need Python 3, a Viam account, and a running Viam machine configured with the simulated cell: an arm named `arm-1`, a gripper, the pick station, and the pallet. The gripper and motion service names must match `GRIPPER` and `MOTION` in `helpers.py`.

1. **Create and activate a virtual environment.**

   ```bash
   python3 -m venv .venv
   source .venv/bin/activate      # Windows: .venv\Scripts\activate
   ```

   You should see `(.venv)` at the start of your prompt. If `python3` is not found, install Python or try `python`.

2. **Install the Viam SDK.**

   ```bash
   pip install viam-sdk
   ```

   You should see `Successfully installed` with `viam-sdk` in the list. If it fails, run `pip install --upgrade pip` and try again.

3. **Add your machine credentials.** Copy the machine address and API key from the Viam app to wherever `connect()` in `helpers.py` reads them. Never commit them to Git.

4. **Test the connection.** This command does not move the arm.

   ```bash
   python palletizer.py resources
   ```

   You should see a list of resource names that includes `arm-1`. If it fails to connect, check that the machine is online in the Viam app and that the address and API key are correct.

## Usage

```bash
python palletizer.py <step>
```

| Step | What it does |
|---|---|
| `resources` | Lists the machine's resources |
| `wave` | Moves the arm to a preset joint position |
| `zero` | Sets all joints to 0, leaving the arm outstretched |
| `move` | Sends the gripper to a fixed pose, pointing down |
| `pick` | Picks one box and lifts it |
| `place` | Picks one box and places it in the first pallet slot |
| `run` | Clears the scene and packs all eight boxes |

With no step, the program defaults to `run`, which finishes with:

```text
packed 8 boxes
```

## Limitations

- **Placed boxes are not passed to the planner.** Their positions are recorded in `self.placed`, but `palletizer.py` does not yet turn them into obstacles for later moves.
- **Grabs are not verified.** The result of `gripper.grab()` is not checked, so a missed pick would still count as a packed box.
- **Boxes sit edge to edge.** The grid leaves no gap, so a real cell would need some clearance.

## Acknowledgments

Built while following Viam's free [Viam 101](https://www.viam.com/viam-101) course.<img width="1907" height="833" alt="Screenshot 2026-12-18 013207" src="https://github.com/user-attachments/assets/8ce54222-b5fd-42de-bf04-2074449a3438" />



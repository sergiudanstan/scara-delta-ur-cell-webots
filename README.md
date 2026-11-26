# Clavel Delta + Epson SCARA T6 + UR5e kitting & palletizing cell (Webots R2025a)

An industrial three-robot line where a high-speed parallel **Delta**, a **SCARA**, and a **UR5e** cobot collaborate in real time:
- A wide **3-lane vision conveyor (`CONV1`)** carries anodised cylindrical parts under an overhead smart-camera bridge to a stop (`B1`).
- An overhead **3-RRR Clavel Delta** robot hanging in an 80 × 80 extruded-aluminium portal frame singulates parts from all three lanes onto a **transfer conveyor (`CONV2`, `B2`)**.
- An **Epson SCARA T6-602S** picks singulated parts at the transfer stop (`B3`) and kits four parts (`2 × 2`) into each tray at the kitting station (`B4`).
- A **Universal Robots UR5e** cobot swaps each full tray onto a **2 × 2 × 2 outfeed pallet cart (`B7`)** and loads a fresh empty tray from the **magazine**.
- Because `CONV2` decouples singulation from kitting, the **Delta runs concurrently** with both the SCARA and the UR5e tray swap. When the pallet cart holds 8 trays (32 parts), it leaves through the scanner-guarded south gate, is unloaded/refilled, and docks again.

![One cycle: Delta singulates 3 lanes, SCARA kits trays, UR5e palletizes onto the cart](docs/cycle.gif)

| Overhead 3-RRR Delta singulating parts | Epson SCARA T6 kitting a 4-pocket tray |
|---|---|
| ![Delta](docs/delta_sort.jpg) | ![SCARA](docs/scara_place.jpg) |
| **UR5e swapping a full tray** | **Palletizing onto the 2 × 2 × 2 outfeed cart** |
| ![UR5e](docs/ur_swap.jpg) | ![Cart](docs/ur_cart.jpg) |
| **Cell overview** | **Operator in the scanner fields: protective stop** |
| ![Overview](docs/overview.jpg) | ![Operator](docs/operator.jpg) |

## Run it

```sh
webots worlds/scara_delta_ur_cell.wbt
```

All controllers are plain Python 3 with zero external dependencies. Webots loads `UR5e` and `Pedestrian` from the official R2025a library and `DeltaCell` / `ScaraT6Cell` from [`protos/`](protos/). Interactive 3D HTML5 export is generated in [`site/cell.html`](site/cell.html).

## Layout

![Top view](docs/top.jpg)

Every coordinate and dimension lives in [`lib/layout.py`](lib/layout.py), which is shared by the world generator, the PLC supervisor, all three robot controllers, and the test suite. After editing [`lib/layout.py`](lib/layout.py), regenerate the world with:

```sh
python3 tools/gen_world.py
```

| Item | Model |
|---|---|
| **Delta** | `DeltaCell` ([`protos/DeltaCell.proto`](protos/DeltaCell.proto)): 3-RRR Clavel rotary delta (`R = 200 mm`, `r = 60 mm`, `L1 = 380 mm`, `L2 = 900 mm`) suspended inside an 80 × 80 aluminium portal frame. Three `RotationalMotor`s + `PositionSensor`s drive the upper arms; the six carbon-fibre parallelogram forearm rods, tension springs, and vacuum effector are posed from measured joint angles via exact 3-sphere trilateration so every closed loop closes to `< 0.01 mm` in both Webots and HTML5 export. |
| **SCARA** | `ScaraT6Cell` ([`protos/ScaraT6Cell.proto`](protos/ScaraT6Cell.proto)): Cyberbotics R2025a Epson T6-602S with datasheet `J1/J2` limits (`±132° / ±150°`) and a bellows vacuum cup. |
| **Cobot** | Official Webots R2025a `UR5e` equipped with a parallel tray gripper driven by two `LinearMotor` fingers. |
| **Parts / trays** | Ø48 × 36 mm anodised parts (3 colours fed across 3 lanes) and 240 × 160 × 50 mm 4-pocket trays (`2 × 2`), pre-allocated in pools for HTML5 `w3d` export compatibility. |
| **Conveyors & cell** | 3-lane primary vision belt `CONV1` with upstream feeder and smart-camera bridge, singulated transfer belt `CONV2`, aluminium work table, 8-tray magazine, wheeled outfeed pallet cart, perimeter mesh guard fence with ISO 13857 entry tunnel and interlocked door, HMI console, 3-tier stack light, and area laser scanner. |

## Cycle & Sensors

1. **`CONV1` (vision infeed, 0.34 m/s)** feeds parts across three lateral lanes (`-65 / 0 / +65 mm`) under the vision arch to stop **B1**. **B5** pauses the feeder when accumulation is full.
2. **Delta** (when **B1** sees a part at the stop and **B2** / **B6** confirm the `CONV2` drop zone and buffer are clear) picks the part at its lane offset and places it onto the centreline of **`CONV2`**.
3. **`CONV2` (transfer belt, 0.34 m/s)** advances singulated parts to stop **B3**.
4. **Epson SCARA T6** (when **B3** detects a part, **B4** confirms a tray at the station, and the UR5e is clear) kits 4 parts into the tray pockets and waits above `CONV2` so the station stays clear.
5. **UR5e** (when 4 parts are kitted, **B7** confirms the cart is docked, and the SCARA is clear) runs the tray swap: `station -> cart slot k (0..7) -> magazine top -> station -> home`.
6. When all **8 tray slots (`2 × 2 × 2`)** on the pallet cart are filled, the cart exits through the south gate, unloads and refills the magazine, and docks back.

## Safety

| Device | Effect |
|---|---|
| Guard fence + door interlock (`D`) | Opening the maintenance door stops belts and cart, holds all 3 robots under servo, and latches `GUARD DOOR OPEN`. Close the door and press `R` to reset. |
| Conveyor entry tunnel | Polycarbonate tunnel over `CONV1` prevents reaching into the Delta/SCARA zone through the belt opening (ISO 13857). |
| Emergency stop (`E`) | Holds all 3 robots, stops both belts and the cart, flashes red on the stack light, and latches `EMERGENCY STOP`. `R` is refused while `E` remains pressed. |
| Area laser scanner (`P`) | Half-disc warning (`1.6 m`, yellow) and protective (`0.9 m`, red) fields outside the cart gate. Warning field slows the UR5e to 25 % and Delta/SCARA to 50 %; protective field holds all 3 robots (Cat. 2 stop) and automatically resumes 1.5 s after the zone clears. |
| Stack light | Green = automatic, amber = scanner warning / protective stop / cycle stop, flashing red = latched fault. |

## Keys (click inside the 3D view first)

| Key | Action |
|---|---|
| `E` | Press / release emergency stop |
| `D` | Open / close interlocked guard door |
| `R` | Fault reset |
| `P` | Operator walks into the scanner warning & protective fields and back |
| `S` | End-of-cycle stop / restart |

## Project Structure

```
lib/layout.py                     single source of truth for cell geometry & coordinates
lib/motion.py                     quintic joint/linear motion executor, Cat. 2 hold, kinematic carrier
protos/DeltaCell.proto            3-RRR Clavel Delta robot PROTO
protos/ScaraT6Cell.proto          Epson SCARA T6-602S PROTO with datasheet joint limits
controllers/cell_plc/             PLC supervisor (sensor-driven control + simulated belts/cart/door)
controllers/delta_robot/          Delta controller + delta_kin.py (closed-form IK, 3-sphere FK, rod poses)
controllers/scara_robot/          SCARA controller + scara_kin.py (analytic IK/FK)
controllers/ur_robot/             UR5e controller + ur5e_kin.py (PROTO-chain FK + damped least-squares IK)
controllers/operator/             walking operator (Pedestrian PROTO)
controllers/animation_recorder/   Webots HTML5 3D export
controllers/media_recorder/       automated camera stills & MP4 recording
tools/gen_world.py                generates worlds/scara_delta_ur_cell.wbt
tools/build_media.sh              renders docs/*.jpg, cycle MP4 and docs/cycle.gif
tools/build_site.sh               builds standalone HTML5 3D viewer in site/
tests/test_kinematics.py          offline IK/FK, Delta loop closure (< 1 nm), reachability & motion replay
tests/run_smoke.sh                headless Webots run verifying full 8-tray cycle, FK accuracy & safety
```

Radio channels (JSON over Webots `Emitter`/`Receiver`): `1/2` Delta, `3/4` SCARA, `5/6` UR5e, `7` operator.

## Tests

```sh
python3 tests/test_kinematics.py        # offline kinematics, loop closure & full motion replay
tests/run_smoke.sh                      # headless Webots end-to-end cycle + safety verification
```

## Credits

- Architecture inspired by [NicolasBrochen/palletizer-cell-webots](https://github.com/NicolasBrochen/palletizer-cell-webots) and [sergiudanstan/ur-scara-cell-webots](https://github.com/sergiudanstan/ur-scara-cell-webots): parametric world generation, PLC supervisor separating sensor-based control from process simulation, closed-form/numeric kinematics verified against simulator TCPs, and HTML5 3D scene export.
- `UR5e`, `Pedestrian`, and `ScaraT6Cell` (derived from `ScaraT6.proto`) use the Cyberbotics Webots R2025a library (Apache License 2.0). `DeltaCell.proto` is an original procedural VRML model.

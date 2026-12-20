<div align="center">

<img src="docs/banner.svg" alt="Radar Delay Optimization for agricultural drones" width="100%"/>

<br/>

![C++](https://img.shields.io/badge/C%2B%2B-ArduPilot-2f7d1f?style=for-the-badge&logo=cplusplus&logoColor=white)
![Flight controller](https://img.shields.io/badge/FC-Cube%20Orange%2B-5a8a1e?style=for-the-badge)
![Sensors](https://img.shields.io/badge/Radar-NRA24%20%C2%B7%20MR72-b45309?style=for-the-badge)
![Interface](https://img.shields.io/badge/Interface-UART-8b5a2b?style=for-the-badge)
![Base](https://img.shields.io/badge/ArduCopter-4.8.0--dev-3d6b22?style=for-the-badge)

**Marut Drones · Software Engineering Internship · Summer 2026**

</div>

---

## The problem

Marut's crop-spraying drones fly at 4–8 m/s and carry two radars:

| Radar | Job | Symptom |
|---|---|---|
| **NRA24** (pointing down) | Terrain following: hold a fixed height above the crop | Reacted late to height changes |
| **MR72** (pointing forward) | Obstacle avoidance: stop before trees, poles, wires | Saw obstacles late, so the drone stopped late |

I traced the delay to two separate causes: **geometry** (where the radars were looking) and **software** (what the drivers did with buffered data).

## Fix 1: mounting geometry

<img src="docs/mounting_geometry.svg" alt="Radar mounting angles compensating for 15 degree forward pitch" width="100%"/>

In forward flight the airframe pitches about 15° nose-down. With the radars mounted square to the frame, the NRA24 ends up looking *behind* the drone at terrain it has already passed, and the MR72 tips down toward the ground. Pre-tilting each radar by the same 15° makes both beams point where they should at cruise speed:

- **NRA24:** tilted 15° forward, so it is vertical in forward flight. Its wide field of view runs nose-to-tail so pitch changes don't lose the ground.
- **MR72:** tilted 15° up, so it is level in forward flight and stays off the ground.

## Fix 2: newest packet wins (driver changes)

<img src="docs/newest_packet.svg" alt="Averaging buffered packets versus returning only the newest" width="100%"/>

Both radars stream UART packets faster than the flight controller reads them, so several packets wait in the serial buffer between reads.

**NRA24: [`AP_RangeFinder_USD1_Serial.cpp`](libraries/AP_RangeFinder/AP_RangeFinder_USD1_Serial.cpp)**
The stock driver **averaged** every packet in the buffer, so each reading was partly old data. Now the buffer is still drained and every packet is still checksum-validated, but each valid packet *overwrites* the last one and only the newest is returned:

```diff
-    sum += _linebuf[3]*256 + _linebuf[2];
-    count++;
+    latest_reading = _linebuf[3]*256 + _linebuf[2];   // overwrite, don't accumulate
+    valid_packets_found++;
 ...
-    reading_m = (sum * 0.01) / count;
+    reading_m = latest_reading * 0.01;                 // newest packet only
```

**MR72: [`AP_Proximity_TeraRangerTowerEvo.cpp`](libraries/AP_Proximity/AP_Proximity_TeraRangerTowerEvo.cpp)**
On this airframe the MR72's UART stream goes through ArduPilot's TeraRanger Tower Evo proximity driver. The stock driver pushed **every** buffered packet into the obstacle database one after another, so avoidance worked through a backlog of old obstacle positions. Now the 8 sector distances from each CRC-valid packet go into a local array, and once the buffer is empty the database is updated **once**, with the newest set:

```cpp
// inside the read loop: cache, don't publish
latest_distances[0] = UINT16_VALUE(buffer[2], buffer[3]);   // ...through [7]
packet_is_valid = true;

// after the buffer is drained: publish only the newest packet
if (packet_is_valid) {
    update_sector_data(0,   latest_distances[0]);
    // ... 45°, 90° ... 315°
}
```

Neither change touches the wire protocol or checksum checks, and nothing downstream (EKF, avoidance, logging) changes.

## Fix 3: parameters

Also in [`params/radar_delay_optimization.param`](params/radar_delay_optimization.param), ready to load in Mission Planner.

| Parameter | Value | Why |
|---|---|---|
| `RNGFND1_MAX_RATE` | 50 | Use the radar's full update rate instead of dropping packets |
| `RNGFND1_DELAY_MS` | 0 | Remove the intentional software delay |
| `RNGFND1_ORIENT` | 25 (Down) | Correct tilt compensation |
| `EK3_RNG_USE_SPD` | 8 | Let the EKF keep trusting the terrain radar up to 8 m/s |
| `PRX1_MIN` / `PRX1_MAX` | 0.2 / 40 m | Ignore near-field junk and use the MR72's full range |
| `AVOID_ENABLE` | 2 | Stop when an obstacle is detected |
| `SERIALx_BAUD` | 115 | 115200 baud to match both radars |

## Data path

```mermaid
flowchart LR
    subgraph NRA24["NRA24 terrain radar"]
    A1[UART packets] --> A2["AP_RangeFinder_USD1_Serial<br/><b>newest packet only</b>"] --> A3[RangeFinder] --> A4[EKF3] --> A5[Altitude controller]
    end
    subgraph MR72["MR72 obstacle radar"]
    B1[UART packets] --> B2["AP_Proximity_TeraRangerTowerEvo<br/><b>one update per read</b>"] --> B3[Obstacle database] --> B4[Avoidance]
    end
    A5 --> M[Motors]
    B4 --> M
```

The drivers are the first code to touch the radar data, so removing the delay there helps everything downstream.

## What's in this repo

This is **not** a full ArduPilot checkout. It holds only the files I changed, at the same paths they have inside ArduPilot, so you can drop them in or apply the patch.

```
DelayOptimization/
├── libraries/
│   ├── AP_RangeFinder/AP_RangeFinder_USD1_Serial.cpp     ← NRA24 driver (modified)
│   └── AP_Proximity/AP_Proximity_TeraRangerTowerEvo.cpp  ← MR72 path driver (modified)
├── patches/radar_delay_optimization.patch                ← both changes as one git patch
├── params/radar_delay_optimization.param                 ← tuned parameters
├── docs/                                                 ← diagrams
└── COPYING.txt                                           ← ArduPilot GPLv3 licence
```

## Build and flash

The patch is based on ArduPilot `master` at commit [`4b0c2a2`](https://github.com/ArduPilot/ardupilot/commit/4b0c2a22e6280c4ac35078ee7059411e51433bb0) (ArduCopter 4.8.0-dev).

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout 4b0c2a2 && git submodule update --init --recursive
git apply /path/to/DelayOptimization/patches/radar_delay_optimization.patch

./waf configure --board CubeOrangePlus
./waf copter
# flash build/CubeOrangePlus/bin/arducopter.apj with Mission Planner → Install Firmware → Load custom firmware
```

The change is also on the [`delay-optimization`](https://github.com/theadarshbalaji/ardupilot/tree/delay-optimization) branch of my ArduPilot fork.

## Related work from the same internship

- **[Asymmetric Delay Filter](https://github.com/theadarshbalaji/Asymmetric_Delay_Filter)**: stops the drone diving into wells and crop gaps during terrain following

---

<sub>Adarsh Balaji · <a href="https://www.linkedin.com/in/theadarshbalaji/">LinkedIn</a> · Built on <a href="https://github.com/ArduPilot/ardupilot">ArduPilot</a>, licensed GPLv3 (see COPYING.txt).</sub>

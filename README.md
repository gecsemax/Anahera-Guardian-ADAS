# Anahera – Sudden-Object Alerting / AEB Demo Stack

**Version 0.3** · Author: Max Gecse · License: Apache 2.0

> ⚠️ **Experimental research and education code. Not safety-certified.**
> Do not use in real vehicles or any safety-critical system without full
> functional-safety (ISO 26262), SOTIF (ISO 21448) and cybersecurity
> (ISO/SAE 21434) engineering, validation and certification. All parameters
> are illustrative only.

Anahera is a compact, single-file C99 demo of an Automatic Emergency Braking
(AEB) function for a central ADAS ECU. It detects objects in the ego path,
detects objects that appear *suddenly*, and issues warning or brake
requests between **30 and 260 km/h**. The file also contains a sensor-fusion
stub, a longitudinal planner and a closed-loop simulation test harness.

```
 Fusion_GetEnvironment ──► Anahera_Task_FromFusion ──► LongiPlanner_Update ──► vehicle sim
   (objects, ego state,        (path check, TTC,          (AEB over ACC,          (brake lag,
    HD-map lane, health)        state machine)             jerk limiting)          ego speed)
          ▲                                                                            │
          └──────────────────────────── closed loop ───────────────────────────────────┘
```

## Quick start

```bash
gcc -std=c99 -Wall -Wextra -pedantic -O2 anahera_adas_demo.c -lm -o anahera
./anahera        # runs all scenarios and unit checks, exit code 0 = all passed
./anahera -v     # adds a trace line every 100 ms
```

No dependencies beyond the C standard library and `libm`.

## How it works

### 1. Path check
An object is relevant if it overlaps the ego path laterally. The path comes
from the **HD-map ego lane** (centerline polynomial
`y = c0 + c1·x + c2·x²` with symmetric or asymmetric half-widths). The full
object width counts, not only its center point.

If the map lane is invalid or implausible, Anahera **falls back to a
yaw-rate-predicted corridor** instead of switching off, and reports
`DEGRADED` with `lane_fallback = true`.

### 2. Time to collision
TTC uses relative speed **and** relative acceleration
(`d + v·t + ½·a·t² = 0`), so a braking lead vehicle is detected earlier.

| TTC | Raw level |
|---|---|
| ≤ 3.0 s | `WARNING` |
| ≤ 2.0 s | `BRAKE_SOFT` |
| ≤ 1.0 s | `BRAKE_HARD` |

### 3. Sudden-appearance detection
Every valid object gets a track entry with an age counter. An object that
reaches a braking level within its first `sudden_window_cycles` (100 ms)
is flagged **sudden** and brakes immediately. Other objects need
`confirm_cycles` of consistent detection first, and the driver is warned
while confirmation runs. Objects are aged regardless of lane membership,
so a pedestrian who walks in from the side is not treated as sudden.

### 4. Alert state machine
- **Escalation:** debounced, except for sudden objects or when already braking.
- **Brake latch:** once braking starts, it holds until the ego vehicle stops,
  the latched object stops closing in, or the object has been gone for
  `release_cycles`. The speed band only gates *activation*, so an active
  intervention is never dropped just because speed fell below 30 km/h.
- **De-escalation:** hysteresis of `release_cycles` for warnings.

### 5. Brake request
The deceleration needed to stop the closing motion with `safety_margin_m`
left, multiplied by `decel_gain`, with a floor per level and a cap:

```
request = −clamp( max(level_floor, gain · v_closing² / (2 · (gap − margin))), 0, max_decel )
```

### 6. Redundancy and diagnostics
A diverse secondary path (constant velocity, center point only) runs in
parallel. If its level differs from the primary by more than
`redundancy_max_level_diff`, the output is marked `redundancy_mismatch` and
`DEGRADED`.

| Status | Meaning | Brake output |
|---|---|---|
| `OK` | All inputs plausible | Normal |
| `DEGRADED` | Lane fallback, dropped implausible object, clamped list, or redundancy mismatch | Normal, flagged |
| `FAILED` | Not initialised, invalid config, implausible ego state or no perception sensor | None (safe state) |

NaN/Inf inputs are rejected. A single implausible object is dropped
instead of disabling the whole function. `watchdog_counter` increments on
every successful cycle.

## API

```c
bool Anahera_Init(const AnaheraConfig_t* cfg);   /* false if config invalid */
bool Anahera_ConfigureAndInit(void);             /* example calibration */

void Anahera_Update(const AnaheraObjectList_t* objs,
                    const AnaheraEgoState_t*   ego,
                    const AnaheraLaneModel_t*  lane,   /* may be NULL -> fallback */
                    AnaheraAlert_t*            outAlert);

void Anahera_Task_20ms(...);                     /* 20 ms task hook */
const AnaheraAlert_t* Anahera_GetLastAlert(void);
```

`Anahera_Update` must be called every 20 ms. Cycle counts in the config
assume that period.

### Coordinate conventions
- `x_m`: gap from the ego front bumper to the nearest edge of the object (m)
- `y_m`: lateral position of the object center, **left positive** (m)
- `vx_rel_mps`, `ax_rel_mps2`: object minus ego, **negative = closing in**
- `requested_decel_mps2`: **negative = braking**

## Calibration (example values)

| Parameter | Value | Note |
|---|---|---|
| `min_speed_mps` / `max_speed_mps` | 30 / 260 km/h | Activation band |
| `max_detection_distance_m` | 120 m | |
| `min_confidence` | 0.6 | |
| `ttc_warn_s` / `_soft_s` / `_hard_s` | 3.0 / 2.0 / 1.0 s | |
| `safety_margin_m` | 2.0 m | Target remaining gap |
| `soft_decel_min` / `hard_decel_min` / `max_decel` | 3.0 / 6.0 / 9.5 m/s² | |
| `decel_gain` | 1.2 | Safety factor |
| `confirm_cycles` / `release_cycles` | 2 / 5 | 40 / 100 ms |
| `sudden_window_cycles` | 5 | 100 ms |
| `redundancy_max_level_diff` | 1 | |

The planner adds jerk limits of 50 m/s³ (apply) and 20 m/s³ (release).

## Test scenarios

| Scenario | Expected | Result |
|---|---|---|
| Stationary car ahead, 50 km/h | Brake, no collision | Stops, 2.5 m gap |
| Sudden pedestrian 20 m ahead, 40 km/h | Immediate brake | Stops, 2.5 m gap |
| Lead at 160 km/h, ego at 220 km/h | Brake, no collision | Matches speed, 2.4 m min gap |
| Stationary car in adjacent lane, 70 km/h | No brake | Passes, no reaction |
| No HD map, 50 km/h | Brake via fallback | Stops, `DEGRADED` |
| Below range, 20 km/h | No brake (by design) | Collision |

Unit checks: NaN object handling, object-count clamping, invalid-config
rejection.

## Known limitations

- The required deceleration assumes the lead object keeps its speed. Lead
  braking only shows up through the TTC.
- Single-object, straight-road simulation with first-order brake lag. No
  sensor noise, latency, track loss or road friction.
- The 2.4 m minimum gap at 220 km/h would be too small in a real system.
  Calibration is not tuned for comfort or real-world performance.
- No crossing-path prediction (lateral velocity is not used for the path check).
- No driver override (accelerator or steering takes no priority over AEB).
- No ACC logic. The planner only has the arbitration slot for it.
- Not designed against MISRA C, although the style follows it loosely.

## Changes since v0.2

- **Fixed:** sudden-appearance detection never worked (flags were cleared every cycle).
- **Fixed:** test object never approached, and the simulation was open loop.
- **Fixed:** brake request dropped below 30 km/h or when TTC grew during braking.
- **Fixed:** possible buffer overflow (`count` not clamped), ID 0 collided
  with the empty-slot marker, alert struct left uninitialised on sensor failure.
- **New:** acceleration-aware TTC, required-decel brake request, brake latch,
  lane fallback, object-width overlap, config validation, diverse redundancy,
  jerk-limited planner, PASS/FAIL scenario harness.

## License

Apache License 2.0. See <http://www.apache.org/licenses/LICENSE-2.0>.

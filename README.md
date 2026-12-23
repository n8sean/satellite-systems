# satutil

`satutil` is a C++20 command-line utility for two-body orbital calculations and attitude kinematics. It builds a single executable with CMake and vendors [nlohmann/json](https://github.com/nlohmann/json) 3.12.0 for optional JSON output.

Implemented subcommands today:

- `orbit` — circular-orbit period, velocity, specific energy, mean motion, and escape velocity for Earth, Mars, or the Moon; optional Hohmann transfer Δv and time of flight
- `attitude` — quaternion / Euler / DCM math in the library; CLI modes for angular-rate propagation, attitude-error reports, and JSON dumps of parsed inputs

`telemetry` and `packet` are recognized subcommands and currently print a stub banner only.

## Build

Requires a C++20 compiler and CMake 3.16 or newer.

```bash
cmake -S . -B build
cmake --build build
```

The executable is `./build/satutil`.

## Test

```bash
ctest --test-dir build --output-on-failure
```

Unit tests cover orbital formulas, Hohmann transfer numbers, quaternion normalization, Euler/DCM round-trips, and attitude-error angle. CTest also smoke-runs representative CLI commands.

## Usage

```bash
./build/satutil
./build/satutil orbit --help
./build/satutil attitude --help
```

### Orbit

Altitude is in meters. `--body` accepts `earth` (default), `mars`, or `moon`. `--json` appends a JSON object after the text report.

```bash
./build/satutil orbit --body earth --alt 550000
```

```text
  Body				EARTH
  Body Radius			6378.14 km
  Sattelite Altitude		550.00 km
  Sattelite Radius		6928.14 km
  Semi-major Axis		6928.14 km
  ---------------		---------
  Period			95.65 min
  Velocity			7585.09 m/s
  Specific Mechanical Energy	-28.77 MJ/kg
  Mean Motion			0.001095 rad/s
  Escape Velocity		10.73 km/s
```

```bash
./build/satutil orbit --body mars --alt 400000 --json
```

JSON `Period` is in seconds; the text report prints minutes:

```json
{"Altitude":400000.0,"Body":"mars","Energy":-5650877.4244623305,"Escape Velocity":4754.3148505172985,"Mean Motion":0.0008871376885332337,"Period":7082.536779119387,"Radius":3789500.0,"SMA":3789500.0,"Velocity":3361.808270696689}
```

Hohmann radii `--r1` and `--r2` are orbital radii in meters, with `r1 < r2`. Pass `--alt` as well so the circular-orbit block has a defined semi-major axis:

```bash
./build/satutil orbit --body earth --alt 400000 --hohmann --r1 6778000 --r2 13216400
```

```text
  Hohmann Transfer Params		
    Transfer SMA		9997.20 km
    delta_v1 (at r1)		1148.66 m/s
    delta_v2 (at r2)		969.84 m/s
    Transfer Time		1.38 hr
```

`--help` also lists `--sma`. That flag is not parsed by the current CLI.

### Attitude

Angular-rate propagation starts from the identity quaternion:

```bash
./build/satutil attitude --omega 0.001 0.0 -0.0005 --dt 0.1
```

```text
=== Angular Rate Propagation ===
Input omega (rad/s)	[0.001, 0, -0.0005]
dt (seconds)		0.1
Updated Quaternion	[1, 5e-05, 0, -2.5e-05]
```

Attitude error needs two `--q w x y z` arguments (`q_ref`, then `q_meas`). The report includes error angle, error quaternion, PD torque, B-dot torque, multi-step propagation, `|H|`, stability margin, and actuator power. Default demo rates are used unless `--omega` / `--dt` are supplied **before** `--error`:

```bash
./build/satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071
```

```text
  Error Angle		90.0000 deg  (1.5708 rad)
  Small-Angle Norm	1.4142 rad
  Yaw   Error		90.0000 deg
  Error Quaternion	[0.7071, 0.0000, 0.0000, 0.7071]
```

```bash
./build/satutil attitude --omega 0.02 -0.01 0.005 --dt 0.05 --error --q 1 0 0 0 --q 0.7071 0 0 0.7071
```

`--json` on `attitude` dumps the parsed flags, not converted results:

```bash
./build/satutil attitude --q 0.7071 0.0 0.0 0.7071 --json
```

```json
{"dt":0.01,"help":false,"input_euler":{"pitch":0.0,"roll":0.0,"yaw":0.0},"input_q":{"w":0.7071067811865476,"x":0.0,"y":0.0,"z":0.7071067811865476},"input_q_meas":{"w":1.0,"x":0.0,"y":0.0,"z":0.0},"json_output":true,"mode":"","num_q":1,"str_help":"","use_deg":false,"wx":0.0,"wy":0.0,"wz":0.0}
```

`--euler roll pitch yaw` (radians, or degrees with `--deg`) and `--dcm` (nine row-major entries) parse and echo the input. Full conversion routines live in `include/satutil/attitude_utility.h` and are exercised by the unit tests.

More captured runs, including help text and stub subcommands, are in [`examples/sample_outputs.md`](examples/sample_outputs.md).

## Features

**Orbit**

- Central-body constants for Earth, Mars, and the Moon (`μ` and equatorial radius)
- Circular-orbit radius from body radius + `--alt`
- Period `T = 2π √(a³/μ)`, circular speed `√(μ/r)`, specific energy `-μ/(2a)`, mean motion, escape speed
- Hohmann transfer between two circular orbits: transfer SMA, both burns, and half-period flight time

**Attitude**

- Quaternion normalize, conjugate, multiply
- Euler (ZYX) ↔ quaternion, quaternion ↔ DCM
- First-order quaternion kinematics from body rates
- Attitude error quaternion and principal angle between two attitudes
- PD torque, B-dot torque, angular momentum, stability-margin, and power estimates used by `--error`

## Layout

```text
.
├── CMakeLists.txt
├── README.md
├── include/satutil/          # public headers
├── src/                      # CLI and implementations
├── tests/                    # assert-based CTest binaries
├── examples/sample_outputs.md
├── third_party/nlohmann/json.hpp
└── .github/workflows/ci.yml
```

## Roadmap

- Fill in the `telemetry` and `packet` subcommands, which currently print a stub banner only.

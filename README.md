# satutil

`satutil` is a C++20 command-line utility for two-body orbital calculations and attitude kinematics. It builds a single executable with CMake and vendors [nlohmann/json](https://github.com/nlohmann/json) 3.12.0 for optional JSON output.

Implemented subcommands:

- `orbit` — circular-orbit period, velocity, specific energy, mean motion, and escape velocity for Earth, Mars, or the Moon; optional Hohmann transfer Δv and time of flight
- `attitude` — quaternion, Euler, and DCM conversions; angular-rate propagation; attitude-error reports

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

Unit tests cover orbital formulas, Hohmann transfer numbers, quaternion normalization, Euler/DCM round-trips, and attitude-error angle. CLI tests check conversions, strictly parseable `--json` output, `--omega`/`--error` flag order, and missing `--alt` handling.

## Usage

```bash
./build/satutil
./build/satutil orbit --help
./build/satutil attitude --help
```

### Orbit

Provide `--alt` or `--sma` in meters. `--body` accepts `earth` (default), `mars`, or `moon`. `--json` writes a single JSON object and no text report.

```bash
./build/satutil orbit --body earth --alt 550000
```

```text
  Body				EARTH
  Body Radius			6378.14 km
  Satellite Altitude		550.00 km
  Satellite Radius		6928.14 km
  Semi-major Axis		6928.14 km
  ---------------		---------
  Period			95.65 min
  Velocity			7585.09 m/s
  Specific Mechanical Energy	-28.77 MJ/kg
  Mean Motion			0.001095 rad/s
  Escape Velocity		10.73 km/s
```

```bash
./build/satutil orbit --sma 6928137
```

This SMA is the same 550 km Earth orbit as the altitude example above.

```bash
./build/satutil orbit --body mars --alt 400000 --json
```

```json
{"altitude_m":400000.0,"body":"mars","body_radius_m":3389500.0,"energy_j_kg":-5650877.4244623305,"escape_velocity_m_s":4754.3148505172985,"mean_motion_rad_s":0.0008871376885332337,"period_s":7082.536779119387,"radius_m":3789500.0,"sma_m":3789500.0,"velocity_m_s":3361.808270696689}
```

Hohmann radii `--r1` and `--r2` are orbital radii in meters, with `r1 < r2`:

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

Missing `--alt`/`--sma` exits with status 1:

```text
ERROR: --alt <meters> or --sma <meters> is required
```

### Attitude

`--q`, `--euler`, and `--dcm` print the normalized quaternion plus equivalent Euler angles and DCM.

```bash
./build/satutil attitude --q 0.7071 0.0 0.0 0.7071
```

```text
Input Quaternion
Quaternion: [0.707107, 0.000000, 0.000000, 0.707107]
Euler Angles (rad): Roll=0.000000 Pitch=-0.000000 Yaw=1.570796
DCM:
		-0.000000 -1.000000 0.000000 
		1.000000 -0.000000 0.000000 
		0.000000 0.000000 1.000000 
```

```bash
./build/satutil attitude --euler 0.1 0.2 0.3 --deg
```

```text
Input Euler (deg): Roll=0.1 Pitch=0.2 Yaw=0.3
Quaternion: [0.999995, 0.000868, 0.001748, 0.002616]
Euler Angles (rad): Roll=0.001745 Pitch=0.003491 Yaw=0.005236
```

Angular-rate propagation starts from the identity quaternion unless `--q` is also given:

```bash
./build/satutil attitude --omega 0.001 0.0 -0.0005 --dt 0.1
```

```text
=== Angular Rate Propagation ===
Input omega (rad/s)	[0.001, 0, -0.0005]
dt (seconds)		0.1
Quaternion: [1.000000, 0.000050, 0.000000, -0.000025]
```

Attitude error needs two `--q w x y z` arguments (`q_ref`, then `q_meas`). `--omega` and `--dt` may appear in any order relative to `--error`. If they are omitted, the report uses demo rates `[0.01, 0.005, 0.002]` rad/s and `dt = 0.01` s.

```bash
./build/satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071
```

```text
  Error Angle		90.0000 deg  (1.5708 rad)
  Small-Angle Norm	1.4142 rad
  Yaw   Error		90.0000 deg
  Error Quaternion	[0.7071, 0.0000, 0.0000, 0.7071]

= B-dot Torque [uN*m]  ----------------------------------------|
  [-9.0000e-01, -7.8000e-01, 1.8000e-01]
```

```bash
./build/satutil attitude --q 0.7071 0.0 0.0 0.7071 --json
```

```json
{"dcm":[[-2.220446049250313e-16,-1.0000000000000002,0.0],[1.0000000000000002,-2.220446049250313e-16,0.0],[0.0,0.0,1.0]],"euler_rad":{"pitch":-0.0,"roll":0.0,"yaw":1.5707963267948968},"mode":"quaternion","quaternion":{"w":0.7071067811865476,"x":0.0,"y":0.0,"z":0.7071067811865476}}
```

More captured runs are in [`examples/sample_outputs.md`](examples/sample_outputs.md).

## Features

**Orbit**

- Central-body constants for Earth, Mars, and the Moon (`μ` and equatorial radius)
- Circular-orbit radius from `--alt` or `--sma`
- Period `T = 2π √(a³/μ)`, circular speed `√(μ/r)`, specific energy `-μ/(2a)`, mean motion, escape speed
- Hohmann transfer between two circular orbits: transfer SMA, both burns, and half-period flight time
- JSON output of computed SI values, including Hohmann results when requested

**Attitude**

- Quaternion normalize, conjugate, multiply
- Euler (ZYX) ↔ quaternion, quaternion ↔ DCM
- First-order quaternion kinematics from body rates
- Attitude error quaternion and principal angle between two attitudes
- PD torque, B-dot torque, angular momentum, stability-margin, and power estimates used by `--error`
- JSON output of computed conversions, propagation, and error metrics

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

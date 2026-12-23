# Sample CLI outputs

Captured from `./build/satutil` after:

```bash
cmake -S . -B build && cmake --build build
```

## Top-level usage

```text
$ ./build/satutil
Usage: ./build/satutil <subcommand> [options...]

  orbit		Orbital mechanics calculator
  attitude	Attitude representation & kinematics converter
  telemetry	Sensor telemetry statistics & validation processor
  packet	Space packet integrity & protocol utility
```

Exit status: `1`.

## Orbit: Earth, 550 km

```text
$ ./build/satutil orbit --body earth --alt 550000
===============================================================
-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-
===============================================================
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

## Orbit: Mars, 400 km, JSON

`--json` still prints the human-readable report, then a JSON object. Period is in seconds in JSON.

```text
$ ./build/satutil orbit --body mars --alt 400000 --json
===============================================================
-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-
===============================================================
  Body				MARS
  Body Radius			3389.5 km
  Sattelite Altitude		400.00 km
  Sattelite Radius		3789.50 km
  Semi-major Axis		3789.50 km
  ---------------		---------
  Period			118.04 min
  Velocity			3361.81 m/s
  Specific Mechanical Energy	-5.65 MJ/kg
  Mean Motion			0.000887 rad/s
  Escape Velocity		4.75 km/s
JSON Output:
{"Altitude":400000.0,"Body":"mars","Energy":-5650877.4244623305,"Escape Velocity":4754.3148505172985,"Mean Motion":0.0008871376885332337,"Period":7082.536779119387,"Radius":3789500.0,"SMA":3789500.0,"Velocity":3361.808270696689}
```

## Orbit: Hohmann transfer

```text
$ ./build/satutil orbit --body earth --alt 400000 --hohmann --r1 6778000 --r2 13216400
===============================================================
-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-
===============================================================
  Body				EARTH
  Body Radius			6378.14 km
  Sattelite Altitude		400.00 km
  Sattelite Radius		6778.14 km
  Semi-major Axis		6778.14 km
  ---------------		---------
  Period			92.56 min
  Velocity			7668.56 m/s
  Specific Mechanical Energy	-29.40 MJ/kg
  Mean Motion			0.001131 rad/s
  Escape Velocity		10.84 km/s
  ---------------		---------
  Hohmann Transfer Params		
    Transfer SMA		9997.20 km
    delta_v1 (at r1)		1148.66 m/s
    delta_v2 (at r2)		969.84 m/s
    Transfer Time		1.38 hr
```

## Orbit: Moon, 100 km

```text
$ ./build/satutil orbit --body moon --alt 100000
===============================================================
-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-
===============================================================
  Body				MOON
  Body Radius			1737.4 km
  Sattelite Altitude		100.00 km
  Sattelite Radius		1837.40 km
  Semi-major Axis		1837.40 km
  ---------------		---------
  Period			117.77 min
  Velocity			1633.85 m/s
  Specific Mechanical Energy	-1.33 MJ/kg
  Mean Motion			0.000889 rad/s
  Escape Velocity		2.31 km/s
```

## Attitude: angular-rate propagation

```text
$ ./build/satutil attitude --omega 0.001 0.0 -0.0005 --dt 0.1
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
=== Angular Rate Propagation ===
Input omega (rad/s)	[0.001, 0, -0.0005]
dt (seconds)		0.1
Updated Quaternion	[1, 5e-05, 0, -2.5e-05]
```

## Attitude: error report

```text
$ ./build/satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
=== Attitude Error Metrics (ADCS) ===
  q_ref  = [1.000000, 0.000000, 0.000000, 0.000000]
  q_meas = [0.707107, 0.000000, 0.000000, 0.707107]

= Attitude Error Report ---------------------------------------|
  Error Angle		90.0000 deg  (1.5708 rad)
  Small-Angle Norm	1.4142 rad
  Roll  Error		0.0000 deg
  Pitch Error		0.0000 deg
  Yaw   Error		90.0000 deg
  Error Quaternion	[0.7071, 0.0000, 0.0000, 0.7071]

= PD Control Torque [Nm]  -------------------------------------|
  [-0.2500, -0.1500, -9.0910]

= B-dot Torque [Nm]  ------------------------------------------|
  [-0.0000, -0.0000, 0.0000]

= Kinematic Propagation & Stability (Embedded ADCS)  ----------|

  Initial Quaternion  -----------------------------------------|
    [1.000000, 0.000000, 0.000000, 0.000000]

  Body Rates [rad/s]  -----------------------------------------|
    [0.010000, 0.005000, 0.002000]

  Quaternion Timestep, dt  ------------------------------------|
    0.010000 seconds | Steps: 10
    t=0.02s  q=[1.000000, 0.000100, 0.000050, 0.000020]
    t=0.04s  q=[1.000000, 0.000200, 0.000100, 0.000040]
    t=0.06s  q=[1.000000, 0.000300, 0.000150, 0.000060]
    t=0.08s  q=[1.000000, 0.000400, 0.000200, 0.000080]
    t=0.10s  q=[1.000000, 0.000500, 0.000250, 0.000100]

  Angular Momentum |H| [kg*m^2/s]  ----------------------------|
    0.1177

  Angular Acceleration, estimated [rad/s^2]  ------------------|
    [0.0000, 0.0000, 0.0000]

  Stability Margin (higher = more robust)  --------------------|
    0.54

= Bus Voltage [V]  --------------------------------------------|
    28.50

= Actuator Power, estimated [W]  ------------------------------|
    2.11
```

## Attitude: error report with supplied rates

`--omega` must appear before `--error`. If `--omega` is last, the parser sets mode to `omega` and the error report is skipped.

```text
$ ./build/satutil attitude --omega 0.02 -0.01 0.005 --dt 0.05 --error --q 1 0 0 0 --q 0.7071 0 0 0.7071
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
=== Attitude Error Metrics (ADCS) ===
  q_ref  = [1.000000, 0.000000, 0.000000, 0.000000]
  q_meas = [0.707107, 0.000000, 0.000000, 0.707107]

= Attitude Error Report ---------------------------------------|
  Error Angle		90.0000 deg  (1.5708 rad)
  Small-Angle Norm	1.4142 rad
  Roll  Error		0.0000 deg
  Pitch Error		0.0000 deg
  Yaw   Error		90.0000 deg
  Error Quaternion	[0.7071, 0.0000, 0.0000, 0.7071]

= PD Control Torque [Nm]  -------------------------------------|
  [-0.5000, 0.3000, -9.1510]

= B-dot Torque [Nm]  ------------------------------------------|
  [-0.0000, -0.0000, 0.0000]

= Kinematic Propagation & Stability (Embedded ADCS)  ----------|

  Initial Quaternion  -----------------------------------------|
    [1.000000, 0.000000, 0.000000, 0.000000]

  Body Rates [rad/s]  -----------------------------------------|
    [0.020000, -0.010000, 0.005000]

  Quaternion Timestep, dt  ------------------------------------|
    0.050000 seconds | Steps: 10
    t=0.10s  q=[0.999999, 0.001000, -0.000500, 0.000250]
    t=0.20s  q=[0.999997, 0.002000, -0.001000, 0.000500]
    t=0.30s  q=[0.999994, 0.003000, -0.001500, 0.000750]
    t=0.40s  q=[0.999990, 0.004000, -0.002000, 0.001000]
    t=0.50s  q=[0.999984, 0.005000, -0.002500, 0.001250]

  Angular Momentum |H| [kg*m^2/s]  ----------------------------|
    0.2366

  Angular Acceleration, estimated [rad/s^2]  ------------------|
    [0.0000, 0.0000, 0.0000]

  Stability Margin (higher = more robust)  --------------------|
    0.56

= Bus Voltage [V]  --------------------------------------------|
    28.50

= Actuator Power, estimated [W]  ------------------------------|
    2.23
```

## Attitude: JSON dump of parsed flags

Attitude `--json` prints the parsed CLI parameters. It does not emit converted Euler angles, DCMs, or error metrics.

```text
$ ./build/satutil attitude --q 0.7071 0.0 0.0 0.7071 --json
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
{"dt":0.01,"help":false,"input_euler":{"pitch":0.0,"roll":0.0,"yaw":0.0},"input_q":{"w":0.7071067811865476,"x":0.0,"y":0.0,"z":0.7071067811865476},"input_q_meas":{"w":1.0,"x":0.0,"y":0.0,"z":0.0},"json_output":true,"mode":"","num_q":1,"str_help":"","use_deg":false,"wx":0.0,"wy":0.0,"wz":0.0}
```

```text
$ ./build/satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071 --json
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
{"dt":0.01,"help":false,"input_euler":{"pitch":0.0,"roll":0.0,"yaw":0.0},"input_q":{"w":1.0,"x":0.0,"y":0.0,"z":0.0},"input_q_meas":{"w":0.7071067811865476,"x":0.0,"y":0.0,"z":0.7071067811865476},"json_output":true,"mode":"error","num_q":2,"str_help":"","use_deg":false,"wx":0.0,"wy":0.0,"wz":0.0}
```

## Attitude: Euler and DCM input echo

These modes currently echo the parsed input. Converted quaternion / Euler output is implemented in the library and covered by unit tests.

```text
$ ./build/satutil attitude --euler 0.1 0.2 0.3 --deg
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
Input Euler (deg): Roll=0.1 Pitch=0.2 Yaw=0.3
```

```text
$ ./build/satutil attitude --dcm 1 0 0  0 1 0  0 0 1
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
Input DCM parsed and converted to Quaternion
Input DCM:
		1.000000 0.000000 0.000000 
		0.000000 1.000000 0.000000 
		0.000000 0.000000 1.000000 
```

## Attitude: `--q` human-readable path

The quaternion is parsed (see the JSON capture above). The human-readable path currently prints the default identity quaternion:

```text
$ ./build/satutil attitude --q 0.7071 0.0 0.0 0.7071
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
Quaternion: [1, 0, 0, 0]
Euler Angles (rad): Roll=0 Pitch=-0 Yaw=0
```

## Stub subcommands

```text
$ ./build/satutil telemetry
---  Telemetry Statistics & Validation Processor  ---
```

```text
$ ./build/satutil packet
---  Packet & Protocol Utility  ---
```

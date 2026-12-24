# Sample CLI outputs

Captured from `./build/satutil` after:

```bash
cmake -S . -B build && cmake --build build
```

JSON commands print a single JSON object on stdout. Error messages go to stderr.

## Top-level usage

```text
$ ./build/satutil
Usage: ./build/satutil <subcommand> [options...]

  orbit		Orbital mechanics calculator
  attitude	Attitude representation & kinematics converter

Run './build/satutil orbit --help' or './build/satutil attitude --help' for details.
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

## Orbit: SMA input

`--sma 6928137` is equivalent to a 550 km circular Earth orbit.

```text
$ ./build/satutil orbit --sma 6928137
===============================================================
-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-
===============================================================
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

## Orbit: missing altitude

```text
$ ./build/satutil orbit --body earth
ERROR: --alt <meters> or --sma <meters> is required
```

Exit status: `1`.

## Orbit: Mars, 400 km, JSON

```text
$ ./build/satutil orbit --body mars --alt 400000 --json
{"altitude_m":400000.0,"body":"mars","body_radius_m":3389500.0,"energy_j_kg":-5650877.4244623305,"escape_velocity_m_s":4754.3148505172985,"mean_motion_rad_s":0.0008871376885332337,"period_s":7082.536779119387,"radius_m":3789500.0,"sma_m":3789500.0,"velocity_m_s":3361.808270696689}
```

## Orbit: Hohmann transfer

```text
$ ./build/satutil orbit --body earth --alt 400000 --hohmann --r1 6778000 --r2 13216400
===============================================================
-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-
===============================================================
  Body				EARTH
  Body Radius			6378.14 km
  Satellite Altitude		400.00 km
  Satellite Radius		6778.14 km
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

```text
$ ./build/satutil orbit --body earth --alt 400000 --hohmann --r1 6778000 --r2 13216400 --json
{"altitude_m":400000.0,"body":"earth","body_radius_m":6378137.0,"energy_j_kg":-29403392.24480119,"escape_velocity_m_s":10844.978975507733,"hohmann":{"delta_v1_m_s":1148.6619901619088,"delta_v2_m_s":969.8388996871709,"r1_m":6778000.0,"r2_m":13216400.0,"transfer_sma_m":9997200.0,"transfer_time_s":4973.917248596425},"mean_motion_rad_s":0.0011313666536110225,"period_s":5553.624271252228,"radius_m":6778137.0,"sma_m":6778137.0,"velocity_m_s":7668.558175407055}
```

## Orbit: Moon, 100 km

```text
$ ./build/satutil orbit --body moon --alt 100000
===============================================================
-=-+-=-+-=-+-=-  Orbital Mechanics Calculator  -=-+-=-+-=-+-=-
===============================================================
  Body				MOON
  Body Radius			1737.4 km
  Satellite Altitude		100.00 km
  Satellite Radius		1837.40 km
  Semi-major Axis		1837.40 km
  ---------------		---------
  Period			117.77 min
  Velocity			1633.85 m/s
  Specific Mechanical Energy	-1.33 MJ/kg
  Mean Motion			0.000889 rad/s
  Escape Velocity		2.31 km/s
```

## Attitude: quaternion conversion

```text
$ ./build/satutil attitude --q 0.7071 0.0 0.0 0.7071
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
Input Quaternion
Quaternion: [0.707107, 0.000000, 0.000000, 0.707107]
Euler Angles (rad): Roll=0.000000 Pitch=-0.000000 Yaw=1.570796
DCM:
		-0.000000 -1.000000 0.000000 
		1.000000 -0.000000 0.000000 
		0.000000 0.000000 1.000000 
```

```text
$ ./build/satutil attitude --q 0.7071 0.0 0.0 0.7071 --json
{"dcm":[[-2.220446049250313e-16,-1.0000000000000002,0.0],[1.0000000000000002,-2.220446049250313e-16,0.0],[0.0,0.0,1.0]],"euler_rad":{"pitch":-0.0,"roll":0.0,"yaw":1.5707963267948968},"mode":"quaternion","quaternion":{"w":0.7071067811865476,"x":0.0,"y":0.0,"z":0.7071067811865476}}
```

## Attitude: Euler and DCM conversion

```text
$ ./build/satutil attitude --euler 0.1 0.2 0.3 --deg
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
Input Euler (deg): Roll=0.1 Pitch=0.2 Yaw=0.3
Quaternion: [0.999995, 0.000868, 0.001748, 0.002616]
Euler Angles (rad): Roll=0.001745 Pitch=0.003491 Yaw=0.005236
DCM:
		0.999980 -0.005230 0.003500 
		0.005236 0.999985 -0.001727 
		-0.003491 0.001745 0.999992 
```

```text
$ ./build/satutil attitude --dcm 1 0 0  0 1 0  0 0 1
=================================================================
-=-+-=-+-=-+-=-       Attitude & Kinematics       -=-+-=-+-=-+-=-
=================================================================
Input DCM:
		1.000000 0.000000 0.000000 
		0.000000 1.000000 0.000000 
		0.000000 0.000000 1.000000 
Quaternion: [1.000000, 0.000000, 0.000000, 0.000000]
Euler Angles (rad): Roll=0.000000 Pitch=-0.000000 Yaw=0.000000
DCM:
		1.000000 0.000000 0.000000 
		0.000000 1.000000 0.000000 
		0.000000 0.000000 1.000000 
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
Quaternion: [1.000000, 0.000050, 0.000000, -0.000025]
Euler Angles (rad): Roll=0.000100 Pitch=0.000000 Yaw=-0.000050
DCM:
		1.000000 0.000050 -0.000000 
		-0.000050 1.000000 -0.000100 
		-0.000000 0.000100 1.000000 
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

= B-dot Torque [uN*m]  ----------------------------------------|
  [-9.0000e-01, -7.8000e-01, 1.8000e-01]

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

`--omega` may appear before or after `--error`:

```text
$ ./build/satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071 --omega 0.02 -0.01 0.005 --dt 0.05
```

This run uses body rates `[0.020000, -0.010000, 0.005000]`, `dt = 0.050000`, PD torque `[-0.5000, 0.3000, -9.1510]`, and actuator power `2.23` W. The B-dot line is unchanged because it uses the built-in demo magnetic field.

## Attitude: error JSON

```text
$ ./build/satutil attitude --error --q 1 0 0 0 --q 0.7071 0 0 0.7071 --json
{"actuator_power_w":2.114785131405648,"angular_acceleration_rad_s2":[0.0,0.0,0.0],"angular_momentum":0.11771151175649729,"bdot_torque_nm":[-9.000000000000003e-07,-7.800000000000002e-07,1.7999999999999997e-07],"dt_s":0.01,"error_angle_deg":90.0,"error_angle_rad":1.5707963267948966,"error_quaternion":{"w":0.7071067811865476,"x":0.0,"y":0.0,"z":0.7071067811865476},"mode":"error","omega_rad_s":[0.01,0.005,0.002],"pd_torque_nm":[-0.25,-0.15000000000000002,-9.09096679918781],"pitch_error_deg":0.0,"propagation":[{"quaternion":{"w":0.9999999935500001,"x":9.999999967750003e-05,"y":4.9999999838750015e-05,"z":1.9999999935500008e-05},"t_s":0.02},{"quaternion":{"w":0.9999999742000002,"x":0.00019999999806500005,"y":9.999999903250003e-05,"z":3.9999999613000014e-05},"t_s":0.04},{"quaternion":{"w":0.9999999419500007,"x":0.0002999999938725001,"y":0.00014999999693625005,"z":5.999999877450002e-05},"t_s":0.06},{"quaternion":{"w":0.9999998968000019,"x":0.0003999999858100002,"y":0.0001999999929050001,"z":7.999999716200004e-05},"t_s":0.08},{"quaternion":{"w":0.9999998387500046,"x":0.0004999999725875005,"y":0.0002499999862937503,"z":9.999999451750013e-05},"t_s":0.1}],"q_meas":{"w":0.7071067811865476,"x":0.0,"y":0.0,"z":0.7071067811865476},"q_ref":{"w":1.0,"x":0.0,"y":0.0,"z":0.0},"roll_error_deg":0.0,"small_angle_norm_rad":1.4142135623730951,"stability_margin":0.5410706256275439,"yaw_error_deg":90.00000000000001}
```

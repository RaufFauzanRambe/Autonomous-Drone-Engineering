# Coordinate Reference

Single source of truth for frames and conventions used across the project.

## Frames

| Frame | Axes | Used by |
| --- | --- | --- |
| **LLA** | latitude/longitude (WGS-84), altitude above ellipsoid | GPS, mission definitions |
| **ECEF** | origin at Earth centre, z along rotation axis | intermediate, geodetic math |
| **NED** | x North, y East, z Down (local tangent at reference) | world/vehicle position, velocity |
| **FRD** | x Front, y Right, z Down (body) | IMU, motor axes, body rates |

## Transform chain

```
LLA --lla_to_ecef--> ECEF --ecef_to_ned(ref)--> NED
      <-ecef_to_lla-      <-ned_to_ecef(ref)-
body(FRD) --rotation(attitude)--> world(NED)
```

## Attitude

* Euler order: roll (x, FRD), pitch (y), yaw (z, NED heading), intrinsic
  ZYX. `euler_to_quaternion(roll, pitch, yaw)` follows this convention.
* Quaternions: Hamilton convention, `[w, x, y, z]`, norm 1, body-to-world.
* Yaw/heading wraps to [-180, 180] deg (or [-pi, pi] rad internally).

## Units and sign conventions

| Quantity | Unit / convention | Note |
| --- | --- | --- |
| Angles | rad in code, deg at interfaces | convert at the boundary |
| Accelerometer (level) | (0, 0, -9.80665) m/s^2 | FRD: reaction is up = -z |
| GPS altitude | m above WGS-84 ellipsoid; MSL = ellipsoid - geoid undulation (N ~ 43 m in NL) | mission files use MSL |
| Vertical velocity | m/s, positive down (NED) | baro/EKF fusion |
| Motor numbering | 1 FR, 2 BR, 3 BL, 4 FL (viewed from above) | matches `hardware_profile.json` |

## Small-angle helpers

For offsets under ~10 km, `local_lla_offset` applies the flat-earth
approximation (1 deg latitude = 111,320 m; longitude scaled by cos(lat)).
Use the full ECEF chain beyond that.

## Common pitfalls

1. Swapping ENU and NED: this project is **NED only**. Gazebo-style ENU
   assets (from `simulation/`) are converted at import.
2. Forgetting the geoid: GPS altitude is ellipsoidal; barometric altitude
   is MSL. The EKF estimates the baro offset online.
3. Quaternion order `[x,y,z,w]` (ROS/TF style): **not here** - always
   `[w,x,y,z]`.

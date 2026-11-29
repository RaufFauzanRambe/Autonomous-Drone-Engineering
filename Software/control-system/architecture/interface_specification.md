# Interface Specification

Contracts between the control modules. All units SI: m, m/s, rad, rad/s,
N, N*m. Frames: NED world, FRD body, quaternion Hamilton convention
`[w, x, y, z]`.

## Module contracts

### PositionController
```python
update(position_sp_ned: ndarray(3), position_ned: ndarray(3),
       velocity_ned: ndarray(3), dt: float) -> VelocitySetpoint
```
* Input: position setpoint [m], measured position [m], velocity [m/s].
* Output: velocity setpoint [m/s], saturated at `limits.max_speed_mps`
  (3.0 m/s horizontal, 2.0 m/s vertical).

### AttitudeController
```python
update(attitude_sp_euler: ndarray(3), attitude_euler: ndarray(3), dt: float)
  -> RateSetpoint   # rad/s, saturates at limits.max_rate_rads (8.0)
```
* Euler order: roll (x), pitch (y), yaw (z), wrapped to [-pi, pi].
* Error on yaw wraps across +/-pi (shortest arc).

### RateController
```python
update(rate_sp: ndarray(3), rate_body: ndarray(3), thrust: float, dt: float)
  -> ndarray(3)   # normalised torque commands [-1, 1] per axis
```
* Input: rate setpoint and measured body rates [rad/s]; collective thrust
  passthrough (0..1 of max thrust).
* Output: normalised torque commands, later mixed with thrust.

### QuadrotorModel (models/system_model.py)
```python
solve_allocation(thrust_n: float, torque_ned_body: ndarray(3)) -> ndarray(4)  # rad/s
thrust_and_torque(motor_omegas: ndarray(4)) -> (float, ndarray(3))
derivatives(state: QuadrotorState, motor_omegas: ndarray(4)) -> QuadrotorState
```
* Allocation inverts the 4x4 X-configuration matrix; outputs are clipped
  to `[0, max_motor_omega]`.

### C++ controller interface (`algorithms/controller_interface.hpp`)
```cpp
class IController {
  virtual ControlOutput update(const ControlReference& ref,
                               const VehicleState& state, float dt) = 0;
};
```
* Pure virtual; implemented by the firmware-side cascade. Host stubs mirror
  the Python semantics 1:1 (same gain defaults) so SIL tests can compare.

## Timing contract

* `dt` is mandatory and must equal the scheduler cycle; controllers do not
  measure time internally.
* Controllers are stateless across `reset()`; all persistent state is
  integral/derivative memory only.

## Validation hooks

Every controller exposes `last_terms()` returning P/I/D contributions for
telemetry (`software/telemetry/protocols/data_dictionary.csv`, fields
`ctrl.roll_p/i/d` and friends).

# Conventions

These conventions apply everywhere in Flukt: in the C++ code, in configuration files and in outputs. Each one is checked by a test, in `tests/unit/test_conventions.cpp` unless said otherwise.

## Units

SI units and radians, without exception. Angles in configuration files are in radians. A table whose axes are in other units, such as degrees, can declare a scale factor that is applied once when the table is loaded.

## Frames

| Frame | Axes |
|---|---|
| Body | x forward (out of the nose), y to the right, z down |
| Local north-east-down (NED) | x north, y east, z down, at a point on or above the central body |
| Flat Earth | A fixed north-east-down frame at the origin of the flat Earth. It is inertial. |
| Earth-centred inertial | With the `frozen` and `full` Earth orientation: the GCRS, centred on the Earth with the axes of the ICRS. With `simple`: z along the Earth's rotation axis, x along the Earth-fixed x axis at Earth rotation angle zero. See `frames_and_time.md`. |
| Earth-centred Earth-fixed | The ITRS: z towards the reference pole, x through latitude 0 and longitude 0 |
| J2000 (EME2000) | The mean equator and equinox of J2000.0, centred on the Earth. It differs from the GCRS by the frame bias, about 23 milliarcseconds. Used only for initial states (`"frame": "j2000"`). |
| Inertial frame of another central body | Centred on the body. With the `frozen` and `full` orientations: the axes of the ICRS. With `simple`: z along the body's pole at the epoch. See `orbits.md`. |
| Local orbit frame (LVLH) | z towards the centre of the central body, y against the orbit's angular momentum (position x inertial velocity), x completing the right-handed set: along the velocity in a circular orbit |

Geodetic latitude and longitude refer to the WGS84 ellipsoid. Altitude is the height above the ellipsoid, or above the plane for the flat Earth.

## Rotations

A direction cosine matrix is written `c_ab`. It maps the components of a vector in frame b to its components in frame a:

```
v_a = c_ab * v_b        c_ac = c_ab * c_bc        c_ba = transpose(c_ab)
```

So `c_ab` also describes the orientation of frame b relative to frame a: its columns are the axes of frame b, expressed in frame a.

The basic frame rotations `frame_rotation_x/y/z(angle)` (R1, R2 and R3 in aerospace texts) return `c_ba` for a frame b that is frame a rotated by `angle`, right-handed, about the named axis. For example:

```
frame_rotation_z(a) = [  cos a   sin a   0 ]
                      [ -sin a   cos a   0 ]
                      [    0       0     1 ]
```

## Quaternions

- Scalar first: `q = (w, x, y, z) = w + x i + y j + z k`.
- The Hamilton product, with `i j = k`.
- An attitude quaternion `q_ab` corresponds to the matrix `c_ab`: `v_a = q_ab * v_b * conj(q_ab)`, and `q_ac = q_ab * q_bc`.
- Kinematics: `dq_ab/dt = 0.5 * q_ab * (0, omega_b)`, where `omega_b` is the angular velocity of frame b relative to frame a, in frame b components.
- Attitude quaternions are kept normalised, with any sign. `from_matrix` returns the one with `w >= 0`.

## Euler angles

Yaw, pitch and roll in the 3-2-1 sequence, from the local north-east-down frame n to the body frame b:

```
c_bn = R1(roll) * R2(pitch) * R3(yaw)
```

That is: first yaw about the down axis, then pitch about the new y axis, then roll about the new x axis.

- Positive yaw turns the nose from north towards east.
- Positive pitch raises the nose.
- Positive roll lowers the right wing.
- Pitch is in [-pi/2, pi/2]; yaw and roll are in (-pi, pi].

The same angles relative to the local orbit frame or the inertial frame, in place of north-east-down, are `body.lvlh_yaw`, `body.lvlh_pitch`, `body.lvlh_roll` and `body.inertial_yaw`, `body.inertial_pitch`, `body.inertial_roll`. An initial attitude relative to these frames may also be given in the 1-2-3 sequence (`"sequence": "123"`): roll first, then pitch, then yaw, `c_bn = R3(yaw) * R2(pitch) * R1(roll)`.

## Launch direction

- Azimuth is measured clockwise from north, towards east.
- Elevation is measured up from the local horizontal.
- The direction in north-east-down components is `(cos(el) cos(az), cos(el) sin(az), -sin(el))`.
- `launch.downrange` is measured along the line that leaves the launch point at `launch.azimuth`, positive ahead; `launch.crossrange` across it, positive to the right (east of a line that runs north).

## Aerodynamic angles

With the air-relative velocity in body components `(u, v, w)` and airspeed `V`:

| Angle | Definition | Positive when |
|---|---|---|
| Angle of attack | `alpha = atan2(w, u)` | The air comes from below the nose |
| Sideslip | `beta = asin(v / V)` | The air comes from the right |
| Total angle of attack | `alpha_t = acos(u / V)`, in [0, pi] | Always non-negative |
| Aerodynamic roll angle | `phi_a = atan2(v, w)` | Measured from the body z axis towards the body y axis |

Axisymmetric bodies use the total angle of attack and the aerodynamic roll angle; other bodies use the angle of attack and the sideslip.

Aerodynamic coefficients (the `coefficients` model, `aircraft.md`) can be given in three sets of axes:

| Axes | Definition | Force coefficients |
|---|---|---|
| Body | The body axes | Along x, y and z |
| Stability | The body axes turned about y through the angle of attack: x along the airflow's projection on the plane of symmetry | Drag (along -x), side force (along y), lift (along -z) |
| Wind | The stability axes turned about z through the sideslip: x along the airflow | Drag (along -x), side force (along y), lift (along -z) |

Moment coefficients are positive right wing down (rolling), nose up (pitching) and nose right (yawing), on the span, the chord and the span. These definitions are checked in `tests/unit/test_aircraft.cpp`.

## Six degrees of freedom

- The attitude state `state.attitude` is the quaternion `q_int_body`: it maps body components to the integration frame.
- The angular velocity state `state.angular_velocity` is the body's rotation relative to inertial space, in body components. `body.angular_velocity_earth` is the rotation relative to the central body, which aerodynamic damping uses. Initial rates can be given relative to the central body, `{"earth": [p, q, r]}`; relative to inertial space, `{"inertial": [p, q, r]}`; or relative to the local north-east-down frame, which turns as the vehicle moves over the curved surface, `{"ned": [p, q, r]}` (zero rates keep the attitude relative to the horizon, as in steady level flight).
- `vehicle.inertia` is the inertia tensor about the centre of mass, in body axes. Its diagonal holds the moments of inertia and its off-diagonal elements are minus the products of inertia. Three values give the principal moments (a diagonal tensor).
- Positions on the vehicle (`vehicle.center_of_mass`, a thrust `position`, an aerodynamic `reference_point`) are body-frame coordinates from one reference point of the user's choice, often the nose tip. Points behind that reference therefore have negative x.
- Force models give their force in the integration frame and their moment about the centre of mass in body components.
- Wind is the velocity of the air relative to the ground. A `horizontal` wind is given by the direction it blows from, clockwise from north, as in weather reports.

# MeridianVehicle plugin

Drives the cars with the shared Rust vehicle model from
[Meridian Drive](https://github.com/g-t-georgiev/meridian-drive) (`crates/vehicle-ffi`) instead of
Unreal's Chaos vehicle. Chaos keeps the car's rigid body and all collisions. The model
computes the suspension, tyre, drivetrain and aero forces each physics step.

## Layout

| Path | What it is |
| --- | --- |
| `Source/ThirdParty/MeridianVehicleLib/` | The library's C header, vendored, and `VERSION` (pinned tag and commit). CI checks the header against the tag. |
| `Source/MeridianVehicleCore/` | Engine-free C++17 core: the car handle, conversions to Unreal's frame (cm, Z up, X forward, Y right), the two-phase wheel contacts, body and wheel setup, telemetry. No Unreal headers, no exceptions, no allocation per step. |
| `Tests/Core/` | CMake tests for the core against the real library, without Unreal. |

The Unreal module (the physics-step callback, wheel traces, Chaos body setup, wheel
bones) comes next, once Unreal 5.9 is installed. It only maps the core's plain structs to
`FVector`/`FQuat` and calls it from a Chaos sim callback.

## How a physics step works

For each car, in the Chaos sim callback (fixed step from Project Settings > Physics >
Async Fixed Time Step Size):

1. `SetInput` with the driver's input. Steer is -1 left .. +1 right.
2. `BeginStep(state, queries)`. The state is the body's centre of mass, rotation and
   velocities. It returns one trace per wheel in world cm.
3. Trace each wheel (ray, or a sphere sweep reporting distance + radius). Pass the hits
   to `SetContacts`: position, normal, distance, surface id from the Physical Material,
   and the hit body's velocity.
4. `Step(dt, result)`. Apply `result.Force` at `result.Point` and `result.Torque` to the
   body. Chaos applies gravity itself.
5. `GetTelemetry` for rpm, gear and per wheel load, slip, compression, spin and the
   wheel's visual rotation (for the wheel bones).

Set up the body once from `GetBodySetup`: mass, inertia, collider box and its offset. The
centre of mass goes at the body origin. Use `GetWheelSetup` to place the wheel bones.

Every step is re-centred on the car's centre of mass before it reaches the library,
because the model only uses relative geometry. A car 500 km from the world origin
drives within 0.001 cm of one at the origin; the tests check this.

## Tests

```
# in a meridian-drive checkout at the tag in VERSION
cargo build --locked -p vehicle-ffi --profile ffi
cargo run --locked -p vehicle-ffi --profile ffi --example reference   # prints the reference hash

# here
cmake -S Plugins/MeridianVehicle/Tests/Core -B build-core -DMERIDIAN_LIB_DIR=<meridian-drive>/target/ffi
cmake --build build-core
build-core/core_tests <meridian-drive>/crates/vehicle/cars/sample-coupe.json <reference hash>
```

The tests drive Meridian's reference scenario three ways and check that all three agree:

- through the raw C API, where the result must match Meridian's hash bit for bit;
- through the core in Unreal's frame;
- through the core in Unreal's frame 500 km from the origin.

They also check steering direction, the body and wheel setup, the wheels' visual
rotation, error codes and call order.

## Updating the library

Change `tag` and `commit` in `VERSION`, copy the tag's
`crates/vehicle-ffi/include/meridian_vehicle.h` here, and bump the `static_assert` on
`MV_ABI_VERSION` in `MeridianVehicleCore.cpp` if the ABI version changed.

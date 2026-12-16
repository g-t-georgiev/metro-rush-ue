// Engine-free C++ core of the MeridianVehicle plugin.
//
// Wraps the Meridian Drive vehicle library (C ABI, see ThirdParty/MeridianVehicleLib) and
// speaks Unreal's frame: centimetres, Z up, X forward, Y right, left-handed. The Unreal
// module only maps these plain structs to FVector/FQuat, runs the wheel traces and applies
// the result to its Chaos body.
//
// No Unreal headers, no exceptions, and no allocation after Create, so it builds in an
// Unreal module and in the plain CMake tests under Tests/Core.
//
// Precision: every step is re-centred on the chassis' centre of mass before it reaches the
// library (the model only uses relative geometry), so a car far from the world origin
// keeps the same float precision as one at the origin.

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>

struct MvVehicle;

namespace meridian {

constexpr uint32_t MaxWheels = 8;

enum class Status : int32_t {
	Ok = 0,
	Null = -1,
	Size = -2,
	Spec = -3,
	Arg = -4,
	Panic = -5,
	Capacity = -6,
	// The loaded library implements a different ABI version than the vendored header.
	AbiMismatch = -100,
	// A call out of order, e.g. Step without BeginStep.
	Order = -101,
};

const char* StatusName(Status S);

// Unreal-frame vectors and rotations (double, like UE5's FVector and FQuat).
struct UeVec {
	double X = 0, Y = 0, Z = 0;
};
struct UeQuat {
	double X = 0, Y = 0, Z = 0, W = 1;
};

// Surface ids: a stable table shared with Meridian Drive (MV_SURFACE_*). Never renumber.
enum class Surface : uint8_t {
	Asphalt = 0,
	Concrete = 1,
	Cobbles = 2,
	Gravel = 3,
	Dirt = 4,
	Grass = 5,
	Sand = 6,
	Snow = 7,
	Ice = 8,
	Kerb = 9,
};

struct DriverInput {
	float Throttle = 0;   // 0..1
	float Brake = 0;      // 0..1
	float Steer = 0;      // -1 full left .. +1 full right (Unreal's usual axis)
	float Handbrake = 0;  // 0..1
	int32_t Shift = 0;    // -1 down, 0 none, +1 up (manual gearbox)
};

// The chassis body as Chaos has it. CenterOfMass is the world centre of mass (not the actor
// origin); Rotation maps the car's local frame (X forward, Y right, Z up) to world.
struct ChassisState {
	UeVec CenterOfMass;     // cm
	UeQuat Rotation;
	UeVec LinearVelocity;   // cm/s
	UeVec AngularVelocity;  // rad/s
};

// How to set up the Chaos body so it matches the model.
struct BodySetup {
	double Mass = 0;              // kg
	UeVec Inertia;                // principal moments, car frame, kg·cm²
	UeVec ColliderHalfExtents;    // box, car frame, cm
	UeVec ColliderOffset;         // box centre relative to the centre of mass, car frame, cm
};

struct WheelSetup {
	char Name[32] = {};  // glTF node / skeleton bone name (wheel_FL, ...)
	UeVec HubOffset;     // hub at suspension rest, relative to the centre of mass, car frame, cm
	double Radius = 0;   // cm
	double Width = 0;    // cm
	uint32_t Axle = 0;   // 0 front, 1 rear
	bool bSteer = false;
	bool bDrive = false;
	bool bHandbrake = false;
};

// One wheel's suspension trace (world, cm). A sphere sweep of Radius also works: report
// the distance a ray would have (sweep distance + Radius).
struct WheelQuery {
	UeVec Start;
	UeVec Direction;  // unit
	double Length = 0;
	double Radius = 0;
};

struct WheelContact {
	bool bHit = false;
	UeVec Position;    // world, cm
	UeVec Normal;      // unit
	double Distance = 0;  // from the query's start, cm
	Surface SurfaceId = Surface::Asphalt;
	UeVec Velocity;    // velocity of the hit body at the point, cm/s (zero for static ground)
};

// Apply Force at Point and Torque to the body for the step's dt. Gravity is not included.
struct StepResult {
	UeVec Force;   // kg·cm/s² (Chaos force units)
	UeVec Torque;  // kg·cm²/s² about the centre of mass
	UeVec Point;   // the centre of mass the step started from, cm
	uint32_t Substeps = 0;
};

struct WheelTelemetry {
	float Load = 0;          // N
	float SlipRatio = 0;
	float SlipAngle = 0;     // rad
	float Temperature = 0;   // °C (0 until Meridian's thermal tyre model lands)
	Surface SurfaceId = Surface::Asphalt;
	bool bInContact = false;
	float Compression = 0;   // cm, 0 = fully extended
	float SpinRate = 0;      // rad/s, positive = rolling forward
	float SteerAngle = 0;    // rad, positive = right (Unreal yaw sense)
	float SpinAngle = 0;     // rad, wrapped
	UeQuat VisualRotation;   // the wheel's rotation (steer, then spin) in the car frame
};

struct Telemetry {
	float Rpm = 0;
	int32_t Gear = 0;      // -1 reverse, 0 neutral, 1.. forward
	float Throttle = 0;    // as applied (the automatic swaps pedals in reverse)
	float Brake = 0;
	float Speed = 0;       // cm/s along the car's forward axis
	uint32_t WheelCount = 0;
	std::array<WheelTelemetry, MaxWheels> Wheels{};
};

// Frame conversions, Meridian (m, Y up, +Z forward, +X left) <-> Unreal. All go through the
// library's mv_ue_* functions, the single source of truth for the convention.
namespace frame {
UeVec PositionToUe(float X, float Y, float Z);
void PositionFromUe(const UeVec& V, float Out[3]);
UeVec DirectionToUe(float X, float Y, float Z);
void DirectionFromUe(const UeVec& V, float Out[3]);
UeQuat QuatToUe(float X, float Y, float Z, float W);
void QuatFromUe(const UeQuat& Q, float Out[4]);
}  // namespace frame

class Vehicle {
public:
	// Creates a car from its spec JSON. On failure returns the status, leaves Out null and
	// writes a message into Error (if given).
	static Status Create(std::string_view SpecJson, Vehicle*& Out, std::string* Error = nullptr);
	~Vehicle();
	Vehicle(const Vehicle&) = delete;
	Vehicle& operator=(const Vehicle&) = delete;

	uint32_t WheelCount() const { return NumWheels; }
	Status GetBodySetup(BodySetup& Out) const;
	Status GetWheelSetup(uint32_t Index, WheelSetup& Out) const;

	Status SetInput(const DriverInput& Input);
	// Wetness 0 (dry) .. 1 (standing water); air density kg/m³ (0 = sea level).
	Status SetWeather(float Wetness, float AirDensity);
	// World gravity in cm/s² (default 0, 0, -981). Used for the model's own prediction
	// between internal substeps; the host still applies gravity to its body.
	Status SetGravity(const UeVec& Gravity);

	// Phase one: the wheel traces for this chassis state. Writes WheelCount() queries.
	Status BeginStep(const ChassisState& State, std::array<WheelQuery, MaxWheels>& OutQueries);
	// Phase two: the hits, in wheel order (Count at most WheelCount(); missing ones hang free).
	Status SetContacts(const WheelContact* Contacts, uint32_t Count);
	// Advances by Dt seconds (any fixed step; substepped inside) from the BeginStep state.
	Status Step(float Dt, StepResult& Out);

	// Respawn or teleport: the host moves its body; the model zeroes wheel spin, suspension
	// and slip, and puts the gearbox in 1st. Weather and gravity are kept.
	Status Reset(const ChassisState& Pose);

	Status GetTelemetry(Telemetry& Out) const;

	// The library's last error message for this car (empty if none).
	std::string LastError() const;

	// The raw handle, for tests and diagnostics.
	MvVehicle* Raw() const { return Handle; }

private:
	Vehicle(MvVehicle* InHandle, uint32_t InWheels);

	MvVehicle* Handle = nullptr;
	uint32_t NumWheels = 0;
	// The step's origin (world centre of mass, cm) and its state, re-centred, Meridian frame.
	UeVec Origin;
	bool bHaveState = false;
	float StatePosition[3] = {};
	float StateRotation[4] = {0, 0, 0, 1};
	float StateLinvel[3] = {};
	float StateAngvel[3] = {};
	std::string OrderError;
};

}  // namespace meridian

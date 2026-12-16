#include "MeridianVehicleCore.h"

#include <cmath>
#include <cstring>

#include "meridian_vehicle.h"

static_assert(MV_ABI_VERSION == 1, "MeridianVehicleCore is written against ABI v1");
static_assert(meridian::MaxWheels == MV_MAX_WHEELS, "MaxWheels must match the library");
static_assert(static_cast<int>(meridian::Surface::Kerb) == MV_SURFACE_KERB, "surface table drifted");

namespace meridian {

const char* StatusName(Status S)
{
	switch (S) {
	case Status::Ok: return "ok";
	case Status::Null: return "null pointer";
	case Status::Size: return "struct size mismatch";
	case Status::Spec: return "invalid car spec";
	case Status::Arg: return "argument out of range";
	case Status::Panic: return "library panicked";
	case Status::Capacity: return "array too small";
	case Status::AbiMismatch: return "library ABI version mismatch";
	case Status::Order: return "call out of order";
	}
	return "unknown status";
}

namespace {

Status ToStatus(int32_t Rc)
{
	return static_cast<Status>(Rc);
}

MvVec3 Mv(float X, float Y, float Z)
{
	MvVec3 V;
	V.x = X;
	V.y = Y;
	V.z = Z;
	return V;
}

MvVec3 Mv(const float In[3])
{
	return Mv(In[0], In[1], In[2]);
}

UeVec Ue(const MvVec3& V)
{
	return UeVec{V.x, V.y, V.z};
}

MvVec3 FromUeVec(const UeVec& V)
{
	return Mv(static_cast<float>(V.X), static_cast<float>(V.Y), static_cast<float>(V.Z));
}

UeVec Add(const UeVec& A, const UeVec& B)
{
	return UeVec{A.X + B.X, A.Y + B.Y, A.Z + B.Z};
}

UeVec Sub(const UeVec& A, const UeVec& B)
{
	return UeVec{A.X - B.X, A.Y - B.Y, A.Z - B.Z};
}

UeVec Abs(const UeVec& V)
{
	return UeVec{std::fabs(V.X), std::fabs(V.Y), std::fabs(V.Z)};
}

// Hamilton product, (x, y, z, w).
void QuatMul(const float A[4], const float B[4], float Out[4])
{
	Out[0] = A[3] * B[0] + A[0] * B[3] + A[1] * B[2] - A[2] * B[1];
	Out[1] = A[3] * B[1] - A[0] * B[2] + A[1] * B[3] + A[2] * B[0];
	Out[2] = A[3] * B[2] + A[0] * B[1] - A[1] * B[0] + A[2] * B[3];
	Out[3] = A[3] * B[3] - A[0] * B[0] - A[1] * B[1] - A[2] * B[2];
}

void AxisAngle(float AX, float AY, float AZ, float Angle, float Out[4])
{
	const float S = std::sin(Angle * 0.5f);
	Out[0] = AX * S;
	Out[1] = AY * S;
	Out[2] = AZ * S;
	Out[3] = std::cos(Angle * 0.5f);
}

}  // namespace

namespace frame {

UeVec PositionToUe(float X, float Y, float Z)
{
	return Ue(mv_ue_position(Mv(X, Y, Z)));
}

void PositionFromUe(const UeVec& V, float Out[3])
{
	const MvVec3 M = mv_ue_position_from(FromUeVec(V));
	Out[0] = M.x;
	Out[1] = M.y;
	Out[2] = M.z;
}

UeVec DirectionToUe(float X, float Y, float Z)
{
	return Ue(mv_ue_direction(Mv(X, Y, Z)));
}

void DirectionFromUe(const UeVec& V, float Out[3])
{
	const MvVec3 M = mv_ue_direction_from(FromUeVec(V));
	Out[0] = M.x;
	Out[1] = M.y;
	Out[2] = M.z;
}

UeQuat QuatToUe(float X, float Y, float Z, float W)
{
	MvQuat Q;
	Q.x = X;
	Q.y = Y;
	Q.z = Z;
	Q.w = W;
	const MvQuat R = mv_ue_quat(Q);
	return UeQuat{R.x, R.y, R.z, R.w};
}

void QuatFromUe(const UeQuat& Q, float Out[4])
{
	MvQuat In;
	In.x = static_cast<float>(Q.X);
	In.y = static_cast<float>(Q.Y);
	In.z = static_cast<float>(Q.Z);
	In.w = static_cast<float>(Q.W);
	const MvQuat R = mv_ue_quat_from(In);
	Out[0] = R.x;
	Out[1] = R.y;
	Out[2] = R.z;
	Out[3] = R.w;
}

}  // namespace frame

Vehicle::Vehicle(MvVehicle* InHandle, uint32_t InWheels) : Handle(InHandle), NumWheels(InWheels) {}

Vehicle::~Vehicle()
{
	mv_vehicle_destroy(Handle);
}

Status Vehicle::Create(std::string_view SpecJson, Vehicle*& Out, std::string* Error)
{
	Out = nullptr;
	if (mv_abi_version() != MV_ABI_VERSION) {
		if (Error) {
			*Error = "meridian_vehicle library implements ABI " + std::to_string(mv_abi_version()) +
			         ", this plugin was built for ABI " + std::to_string(MV_ABI_VERSION);
		}
		return Status::AbiMismatch;
	}
	MvVehicle* H = nullptr;
	const int32_t Rc =
	    mv_vehicle_create(reinterpret_cast<const uint8_t*>(SpecJson.data()), SpecJson.size(), &H);
	if (Rc != MV_OK || !H) {
		if (Error) {
			// Creation errors have no handle to ask; report the status.
			*Error = std::string("mv_vehicle_create failed: ") + StatusName(ToStatus(Rc));
		}
		return Rc != MV_OK ? ToStatus(Rc) : Status::Null;
	}
	uint32_t Wheels = 0;
	const int32_t Rc2 = mv_vehicle_wheel_count(H, &Wheels);
	if (Rc2 != MV_OK || Wheels > MaxWheels) {
		mv_vehicle_destroy(H);
		if (Error) {
			*Error = "unexpected wheel count";
		}
		return Rc2 != MV_OK ? ToStatus(Rc2) : Status::Capacity;
	}
	Out = new Vehicle(H, Wheels);
	return Status::Ok;
}

Status Vehicle::GetBodySetup(BodySetup& Out) const
{
	MvMassProperties M;
	std::memset(&M, 0, sizeof M);
	M.size = static_cast<uint32_t>(sizeof M);
	const Status S = ToStatus(mv_vehicle_mass_properties(Handle, &M));
	if (S != Status::Ok) {
		return S;
	}
	Out.Mass = M.mass;
	Out.Inertia = Ue(mv_ue_inertia(M.inertia));
	// Half extents are lengths along the car axes: map the axes, drop the signs.
	Out.ColliderHalfExtents = Abs(Ue(mv_ue_position(M.half_extents)));
	Out.ColliderOffset = Ue(mv_ue_position(M.collider_offset));
	return Status::Ok;
}

Status Vehicle::GetWheelSetup(uint32_t Index, WheelSetup& Out) const
{
	MvWheelDesc D;
	std::memset(&D, 0, sizeof D);
	D.size = static_cast<uint32_t>(sizeof D);
	const Status S = ToStatus(mv_vehicle_wheel_desc(Handle, Index, &D));
	if (S != Status::Ok) {
		return S;
	}
	static_assert(sizeof Out.Name == sizeof D.name, "name buffer size");
	std::memcpy(Out.Name, D.name, sizeof Out.Name);
	Out.Name[sizeof Out.Name - 1] = '\0';
	Out.HubOffset = Ue(mv_ue_position(D.position));
	Out.Radius = D.radius * 100.0;
	Out.Width = D.width * 100.0;
	Out.Axle = D.axle;
	Out.bSteer = D.steer != 0;
	Out.bDrive = D.drive != 0;
	Out.bHandbrake = D.handbrake != 0;
	return Status::Ok;
}

Status Vehicle::SetInput(const DriverInput& Input)
{
	MvInput I;
	std::memset(&I, 0, sizeof I);
	I.size = static_cast<uint32_t>(sizeof I);
	I.throttle = Input.Throttle;
	I.brake = Input.Brake;
	// Meridian steers +1 = left; Unreal's axis is +1 = right.
	I.steer = -Input.Steer;
	I.handbrake = Input.Handbrake;
	I.shift = Input.Shift;
	return ToStatus(mv_vehicle_set_input(Handle, &I));
}

Status Vehicle::SetWeather(float Wetness, float AirDensity)
{
	return ToStatus(mv_vehicle_set_weather(Handle, Wetness, AirDensity));
}

Status Vehicle::SetGravity(const UeVec& Gravity)
{
	// cm/s² -> m/s² uses the same map as velocities.
	return ToStatus(mv_vehicle_set_gravity(Handle, mv_ue_velocity_from(FromUeVec(Gravity))));
}

Status Vehicle::BeginStep(const ChassisState& State, std::array<WheelQuery, MaxWheels>& OutQueries)
{
	// Re-centre on the centre of mass: the model sees the car at the origin.
	Origin = State.CenterOfMass;
	StatePosition[0] = StatePosition[1] = StatePosition[2] = 0.0f;
	frame::QuatFromUe(State.Rotation, StateRotation);
	const MvVec3 V = mv_ue_velocity_from(FromUeVec(State.LinearVelocity));
	const MvVec3 W = mv_ue_angular_velocity_from(FromUeVec(State.AngularVelocity));
	StateLinvel[0] = V.x;
	StateLinvel[1] = V.y;
	StateLinvel[2] = V.z;
	StateAngvel[0] = W.x;
	StateAngvel[1] = W.y;
	StateAngvel[2] = W.z;
	bHaveState = true;

	MvChassisState Cs;
	std::memset(&Cs, 0, sizeof Cs);
	Cs.size = static_cast<uint32_t>(sizeof Cs);
	Cs.position = Mv(StatePosition);
	Cs.rotation.x = StateRotation[0];
	Cs.rotation.y = StateRotation[1];
	Cs.rotation.z = StateRotation[2];
	Cs.rotation.w = StateRotation[3];
	Cs.linvel = Mv(StateLinvel);
	Cs.angvel = Mv(StateAngvel);

	MvWheelQuery Q[MaxWheels];
	for (MvWheelQuery& E : Q) {
		std::memset(&E, 0, sizeof E);
		E.size = static_cast<uint32_t>(sizeof E);
	}
	uint32_t Count = 0;
	const Status S = ToStatus(mv_vehicle_wheel_queries(Handle, &Cs, Q, MaxWheels, &Count));
	if (S != Status::Ok) {
		bHaveState = false;
		return S;
	}
	for (uint32_t I = 0; I < Count && I < MaxWheels; ++I) {
		WheelQuery& O = OutQueries[I];
		O.Start = Add(Origin, Ue(mv_ue_position(Q[I].start)));
		O.Direction = Ue(mv_ue_direction(Q[I].direction));
		O.Length = Q[I].length * 100.0;
		O.Radius = Q[I].radius * 100.0;
	}
	return Status::Ok;
}

Status Vehicle::SetContacts(const WheelContact* Contacts, uint32_t Count)
{
	if (!bHaveState) {
		OrderError = "SetContacts before BeginStep";
		return Status::Order;
	}
	if (Count > NumWheels) {
		return Status::Arg;
	}
	if (Count > 0 && !Contacts) {
		return Status::Null;
	}
	MvWheelContact C[MaxWheels];
	for (uint32_t I = 0; I < Count; ++I) {
		const WheelContact& In = Contacts[I];
		MvWheelContact& O = C[I];
		std::memset(&O, 0, sizeof O);
		O.size = static_cast<uint32_t>(sizeof O);
		O.hit = In.bHit ? 1u : 0u;
		if (In.bHit) {
			O.position = mv_ue_position_from(FromUeVec(Sub(In.Position, Origin)));
			O.normal = mv_ue_direction_from(FromUeVec(In.Normal));
			O.distance = static_cast<float>(In.Distance / 100.0);
			O.surface = static_cast<uint32_t>(In.SurfaceId);
			O.velocity = mv_ue_velocity_from(FromUeVec(In.Velocity));
		}
	}
	return ToStatus(mv_vehicle_set_contacts(Handle, C, Count));
}

Status Vehicle::Step(float Dt, StepResult& Out)
{
	if (!bHaveState) {
		OrderError = "Step before BeginStep";
		return Status::Order;
	}
	MvChassisState Cs;
	std::memset(&Cs, 0, sizeof Cs);
	Cs.size = static_cast<uint32_t>(sizeof Cs);
	Cs.position = Mv(StatePosition);
	Cs.rotation.x = StateRotation[0];
	Cs.rotation.y = StateRotation[1];
	Cs.rotation.z = StateRotation[2];
	Cs.rotation.w = StateRotation[3];
	Cs.linvel = Mv(StateLinvel);
	Cs.angvel = Mv(StateAngvel);

	MvStepResult R;
	std::memset(&R, 0, sizeof R);
	R.size = static_cast<uint32_t>(sizeof R);
	const Status S = ToStatus(mv_vehicle_step(Handle, &Cs, Dt, &R));
	// One step per BeginStep: the next step needs fresh traces.
	bHaveState = false;
	if (S != Status::Ok) {
		return S;
	}
	Out.Force = Ue(mv_ue_velocity(R.force));
	Out.Torque = Ue(mv_ue_torque(R.torque));
	Out.Point = Add(Origin, Ue(mv_ue_position(R.point)));
	Out.Substeps = R.substeps;
	return Status::Ok;
}

Status Vehicle::Reset(const ChassisState& Pose)
{
	MvChassisState Cs;
	std::memset(&Cs, 0, sizeof Cs);
	Cs.size = static_cast<uint32_t>(sizeof Cs);
	Cs.position = Mv(0.0f, 0.0f, 0.0f);
	float Q[4];
	frame::QuatFromUe(Pose.Rotation, Q);
	Cs.rotation.x = Q[0];
	Cs.rotation.y = Q[1];
	Cs.rotation.z = Q[2];
	Cs.rotation.w = Q[3];
	Cs.linvel = mv_ue_velocity_from(FromUeVec(Pose.LinearVelocity));
	Cs.angvel = mv_ue_angular_velocity_from(FromUeVec(Pose.AngularVelocity));
	bHaveState = false;
	return ToStatus(mv_vehicle_reset(Handle, &Cs));
}

Status Vehicle::GetTelemetry(Telemetry& Out) const
{
	MvTelemetry T;
	std::memset(&T, 0, sizeof T);
	T.size = static_cast<uint32_t>(sizeof T);
	MvWheelTelemetry W[MaxWheels];
	for (MvWheelTelemetry& E : W) {
		std::memset(&E, 0, sizeof E);
		E.size = static_cast<uint32_t>(sizeof E);
	}
	const Status S = ToStatus(mv_vehicle_telemetry(Handle, &T, W, MaxWheels));
	if (S != Status::Ok) {
		return S;
	}
	Out.Rpm = T.rpm;
	Out.Gear = T.gear;
	Out.Throttle = T.throttle;
	Out.Brake = T.brake;
	Out.Speed = T.speed * 100.0f;
	Out.WheelCount = T.wheel_count;
	for (uint32_t I = 0; I < T.wheel_count && I < MaxWheels; ++I) {
		const MvWheelTelemetry& In = W[I];
		WheelTelemetry& O = Out.Wheels[I];
		O.Load = In.load;
		O.SlipRatio = In.slip_ratio;
		O.SlipAngle = In.slip_angle;
		O.Temperature = In.temperature;
		O.SurfaceId = static_cast<Surface>(In.surface);
		O.bInContact = In.in_contact != 0;
		O.Compression = In.compression * 100.0f;
		O.SpinRate = In.spin_rate;
		O.SteerAngle = -In.steer_angle;
		O.SpinAngle = In.spin_angle;
		// Meridian car frame: steer about +Y (up, positive = left), then spin about +X (the
		// axle, pointing left; positive = rolling forward). Mapped to Unreal as a whole.
		float Steer[4], Spin[4], Q[4];
		AxisAngle(0.0f, 1.0f, 0.0f, In.steer_angle, Steer);
		AxisAngle(1.0f, 0.0f, 0.0f, In.spin_angle, Spin);
		QuatMul(Steer, Spin, Q);
		O.VisualRotation = frame::QuatToUe(Q[0], Q[1], Q[2], Q[3]);
	}
	return Status::Ok;
}

std::string Vehicle::LastError() const
{
	char Buf[512];
	const int32_t Len = mv_vehicle_last_error(Handle, Buf, sizeof Buf);
	if (Len > 0) {
		return std::string(Buf);
	}
	return OrderError;
}

}  // namespace meridian

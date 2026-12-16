// Tests for MeridianVehicleCore without Unreal: a stand-in host integrates the chassis on a
// flat ground plane, the way the Chaos body will.
//
//   core_tests <car spec json> <expected reference hash (hex)>
//
// The expected hash comes from `cargo run -p vehicle-ffi --example reference` at the
// pinned Meridian Drive commit. Build with -ffp-contract=off (see CMakeLists.txt).

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "MeridianVehicleCore.h"
#include "meridian_vehicle.h"

using namespace meridian;

static int Failures = 0;

#define EXPECT(cond)                                                       \
	do {                                                                   \
		if (!(cond)) {                                                     \
			std::fprintf(stderr, "  FAILED: %s (line %d)\n", #cond, __LINE__); \
			++Failures;                                                    \
		}                                                                  \
	} while (0)

#define EXPECT_OK(call) EXPECT((call) == Status::Ok)

// ---------------------------------------------------------------------------------------
// 1. The raw C ABI in Meridian's frame: the same host as Meridian's smoke.c, operation for
//    operation, must print the same hash as their Rust reference.

namespace raw {

struct V {
	float x, y, z;
};
struct Q {
	float x, y, z, w;
};

static V add(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static V sub(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V mul(V a, float s) { return {a.x * s, a.y * s, a.z * s}; }
static V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static V rotate(Q q, V v)
{
	V u = {q.x, q.y, q.z};
	V t = mul(cross(u, v), 2.0f);
	return add(add(v, mul(t, q.w)), cross(u, t));
}
static V of(MvVec3 m) { return {m.x, m.y, m.z}; }
static MvVec3 mv(V v) { return {v.x, v.y, v.z}; }

struct State {
	V p;
	Q q;
	V v;
	V w;
};

static void integrate(State* s, V force, V torque, float mass, V inertia, V gravity, float h)
{
	s->v = add(s->v, mul(add(mul(force, 1.0f / mass), gravity), h));
	Q inv = {-s->q.x, -s->q.y, -s->q.z, s->q.w};
	V w = rotate(inv, s->w);
	V t = rotate(inv, torque);
	V iw = {inertia.x * w.x, inertia.y * w.y, inertia.z * w.z};
	V net = sub(t, cross(w, iw));
	V a = {net.x / inertia.x, net.y / inertia.y, net.z / inertia.z};
	V wb = add(w, mul(a, h));
	s->w = rotate(s->q, wb);
	s->p = add(s->p, mul(s->v, h));
	Q q = s->q;
	V o = s->w;
	Q dq = {0.5f * (o.x * q.w + o.y * q.z - o.z * q.y), 0.5f * (o.y * q.w + o.z * q.x - o.x * q.z),
	        0.5f * (o.z * q.w + o.x * q.y - o.y * q.x), 0.5f * (-o.x * q.x - o.y * q.y - o.z * q.z)};
	Q r = {q.x + dq.x * h, q.y + dq.y * h, q.z + dq.z * h, q.w + dq.w * h};
	float len = std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w);
	s->q = {r.x / len, r.y / len, r.z / len, r.w / len};
}

static uint64_t hash;
static void hash_f32(float f)
{
	uint32_t bits;
	std::memcpy(&bits, &f, 4);
	for (int i = 0; i < 4; i++) hash = (hash ^ ((bits >> (8 * i)) & 0xff)) * 0x100000001b3ULL;
}

#define DT (1.0f / 60.0f)

// The reference scenario; returns the hash and the end state.
static uint64_t scenario(MvVehicle* car, State* end)
{
	MvMassProperties mp;
	std::memset(&mp, 0, sizeof mp);
	mp.size = static_cast<uint32_t>(sizeof mp);
	mv_vehicle_mass_properties(car, &mp);
	State s = {{0.0f, 0.6f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}, {0, 0, 0}, {0, 0, 0}};
	const V gravity = {0.0f, -9.81f, 0.0f};
	hash = 0xcbf29ce484222325ULL;
	MvWheelQuery queries[8];
	MvWheelContact contacts[8];
	for (int i = 0; i < 8; i++) {
		std::memset(&queries[i], 0, sizeof queries[i]);
		std::memset(&contacts[i], 0, sizeof contacts[i]);
		queries[i].size = static_cast<uint32_t>(sizeof queries[i]);
		contacts[i].size = static_cast<uint32_t>(sizeof contacts[i]);
	}
	for (uint32_t t = 0; t < 300; t++) {
		float sec = (float)t * DT;
		MvInput input = {static_cast<uint32_t>(sizeof input), sec < 3.5f ? 1.0f : 0.0f, sec >= 3.5f ? 0.8f : 0.0f,
		                 (sec >= 1.5f && sec < 3.0f) ? 0.35f : 0.0f, 0.0f, 0};
		mv_vehicle_set_input(car, &input);
		MvChassisState st = {static_cast<uint32_t>(sizeof st), mv(s.p), {s.q.x, s.q.y, s.q.z, s.q.w}, mv(s.v), mv(s.w)};
		uint32_t n = 0;
		mv_vehicle_wheel_queries(car, &st, queries, 8, &n);
		for (uint32_t i = 0; i < n; i++) {
			V start = of(queries[i].start), dir = of(queries[i].direction);
			MvWheelContact* c = &contacts[i];
			c->hit = 0;
			if (dir.y < 0.0f) {
				float d = start.y / -dir.y;
				if (d < 0.0f) d = 0.0f;
				if (d <= queries[i].length) {
					c->hit = 1;
					c->position = mv(add(start, mul(dir, d)));
					c->normal = {0.0f, 1.0f, 0.0f};
					c->distance = d;
				}
			}
		}
		mv_vehicle_set_contacts(car, contacts, n);
		MvStepResult r;
		std::memset(&r, 0, sizeof r);
		r.size = static_cast<uint32_t>(sizeof r);
		mv_vehicle_step(car, &st, DT, &r);
		integrate(&s, of(r.force), of(r.torque), mp.mass, of(mp.inertia), gravity, DT);
		V parts[3] = {s.p, s.v, s.w};
		for (auto& p : parts) {
			hash_f32(p.x);
			hash_f32(p.y);
			hash_f32(p.z);
		}
		hash_f32(s.q.x);
		hash_f32(s.q.y);
		hash_f32(s.q.z);
		hash_f32(s.q.w);
	}
	MvTelemetry tel;
	std::memset(&tel, 0, sizeof tel);
	tel.size = static_cast<uint32_t>(sizeof tel);
	mv_vehicle_telemetry(car, &tel, nullptr, 0);
	hash_f32(tel.rpm);
	hash_f32((float)tel.gear);
	*end = s;
	return hash;
}

}  // namespace raw

// ---------------------------------------------------------------------------------------
// 2. The Unreal-frame host: cm, Z up, X forward, Y right. Double precision like UE5.

struct Host {
	UeVec P;
	UeQuat Q;
	UeVec V;
	UeVec W;
};

static UeVec Add(UeVec a, UeVec b) { return {a.X + b.X, a.Y + b.Y, a.Z + b.Z}; }
static UeVec Sub(UeVec a, UeVec b) { return {a.X - b.X, a.Y - b.Y, a.Z - b.Z}; }
static UeVec Mul(UeVec a, double s) { return {a.X * s, a.Y * s, a.Z * s}; }
static UeVec Cross(UeVec a, UeVec b)
{
	return {a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X};
}
static double Len(UeVec a) { return std::sqrt(a.X * a.X + a.Y * a.Y + a.Z * a.Z); }
static UeVec Rotate(UeQuat q, UeVec v)
{
	UeVec u = {q.X, q.Y, q.Z};
	UeVec t = Mul(Cross(u, v), 2.0);
	return Add(Add(v, Mul(t, q.W)), Cross(u, t));
}

static void Integrate(Host& s, UeVec force, UeVec torque, double mass, UeVec inertia, UeVec gravity, double h)
{
	s.V = Add(s.V, Mul(Add(Mul(force, 1.0 / mass), gravity), h));
	UeQuat inv = {-s.Q.X, -s.Q.Y, -s.Q.Z, s.Q.W};
	UeVec w = Rotate(inv, s.W);
	UeVec t = Rotate(inv, torque);
	UeVec iw = {inertia.X * w.X, inertia.Y * w.Y, inertia.Z * w.Z};
	UeVec net = Sub(t, Cross(w, iw));
	UeVec a = {net.X / inertia.X, net.Y / inertia.Y, net.Z / inertia.Z};
	s.W = Rotate(s.Q, Add(w, Mul(a, h)));
	s.P = Add(s.P, Mul(s.V, h));
	UeQuat q = s.Q;
	UeVec o = s.W;
	UeQuat dq = {0.5 * (o.X * q.W + o.Y * q.Z - o.Z * q.Y), 0.5 * (o.Y * q.W + o.Z * q.X - o.X * q.Z),
	             0.5 * (o.Z * q.W + o.X * q.Y - o.Y * q.X), 0.5 * (-o.X * q.X - o.Y * q.Y - o.Z * q.Z)};
	UeQuat r = {q.X + dq.X * h, q.Y + dq.Y * h, q.Z + dq.Z * h, q.W + dq.W * h};
	double l = std::sqrt(r.X * r.X + r.Y * r.Y + r.Z * r.Z + r.W * r.W);
	s.Q = {r.X / l, r.Y / l, r.Z / l, r.W / l};
}

// Drives the reference script through the core from `start` (cm) on the plane z = groundZ.
// Steering: the reference steers left (Meridian +0.35), which is -0.35 on Unreal's axis.
static Host DriveUe(Vehicle& Car, UeVec Start, double GroundZ, Telemetry* EndTelemetry = nullptr)
{
	BodySetup Body;
	EXPECT_OK(Car.GetBodySetup(Body));
	const UeVec Gravity = {0, 0, -981.0};
	Host S{Start, {0, 0, 0, 1}, {}, {}};
	std::array<WheelQuery, MaxWheels> Queries;
	std::array<WheelContact, MaxWheels> Contacts;
	const float Dt = 1.0f / 60.0f;
	for (uint32_t T = 0; T < 300; ++T) {
		const float Sec = (float)T * Dt;
		DriverInput In;
		In.Throttle = Sec < 3.5f ? 1.0f : 0.0f;
		In.Brake = Sec >= 3.5f ? 0.8f : 0.0f;
		In.Steer = (Sec >= 1.5f && Sec < 3.0f) ? -0.35f : 0.0f;
		EXPECT_OK(Car.SetInput(In));
		ChassisState Cs{S.P, S.Q, S.V, S.W};
		EXPECT_OK(Car.BeginStep(Cs, Queries));
		for (uint32_t I = 0; I < Car.WheelCount(); ++I) {
			const WheelQuery& Q = Queries[I];
			WheelContact& C = Contacts[I];
			C = WheelContact{};
			if (Q.Direction.Z < 0) {
				double D = (Q.Start.Z - GroundZ) / -Q.Direction.Z;
				if (D < 0) D = 0;
				if (D <= Q.Length) {
					C.bHit = true;
					C.Position = Add(Q.Start, Mul(Q.Direction, D));
					C.Normal = {0, 0, 1};
					C.Distance = D;
				}
			}
		}
		EXPECT_OK(Car.SetContacts(Contacts.data(), Car.WheelCount()));
		StepResult R;
		EXPECT_OK(Car.Step(Dt, R));
		Integrate(S, R.Force, R.Torque, Body.Mass, Body.Inertia, Gravity, Dt);
	}
	if (EndTelemetry) {
		EXPECT_OK(Car.GetTelemetry(*EndTelemetry));
	}
	return S;
}

static std::string ReadFile(const char* Path)
{
	std::ifstream F(Path, std::ios::binary);
	std::stringstream B;
	B << F.rdbuf();
	return B.str();
}

static std::unique_ptr<Vehicle> Make(const std::string& Spec)
{
	Vehicle* Car = nullptr;
	std::string Error;
	const Status S = Vehicle::Create(Spec, Car, &Error);
	if (S != Status::Ok) {
		std::fprintf(stderr, "  create failed: %s (%s)\n", StatusName(S), Error.c_str());
		std::exit(1);
	}
	return std::unique_ptr<Vehicle>(Car);
}

int main(int Argc, char** Argv)
{
	if (Argc < 3) {
		std::fprintf(stderr, "usage: core_tests <car spec json> <expected reference hash>\n");
		return 2;
	}
	const std::string Spec = ReadFile(Argv[1]);
	const uint64_t Expected = std::strtoull(Argv[2], nullptr, 16);

	std::puts("raw ABI: reference scenario matches Meridian's hash");
	raw::State RefEnd;
	{
		auto Car = Make(Spec);
		const uint64_t H = raw::scenario(Car->Raw(), &RefEnd);
		std::printf("  hash %016llx, expected %016llx\n", (unsigned long long)H, (unsigned long long)Expected);
		EXPECT(H == Expected);
	}
	// Where the reference ends, in Unreal's frame.
	const UeVec RefUe = frame::PositionToUe(RefEnd.p.x, RefEnd.p.y, RefEnd.p.z);

	std::puts("unreal frame: the same drive ends in the same place");
	{
		auto Car = Make(Spec);
		Telemetry Tel;
		const Host End = DriveUe(*Car, {0, 0, 60.0}, 0.0, &Tel);
		const double Err = Len(Sub(End.P, RefUe));
		std::printf("  end (%.1f, %.1f, %.1f) cm, reference (%.1f, %.1f, %.1f) cm, off by %.3f cm\n", End.P.X,
		            End.P.Y, End.P.Z, RefUe.X, RefUe.Y, RefUe.Z, Err);
		EXPECT(Err < 1.0);
		// It went forward (+X) and, steering left, to the left (-Y), and is stopped.
		EXPECT(End.P.X > 1500.0 && End.P.Y < -500.0);
		EXPECT(Len(End.V) < 20.0);
		EXPECT(Tel.WheelCount == 4 && Tel.Gear >= 1);
	}

	std::puts("unreal frame: 500 km from the origin drives the same");
	{
		auto Car = Make(Spec);
		const UeVec Far = {5.0e7, -3.0e7, 1.0e4};
		const Host End = DriveUe(*Car, Add(Far, UeVec{0, 0, 60.0}), Far.Z);
		const double Err = Len(Sub(Sub(End.P, Far), RefUe));
		std::printf("  relative end off by %.3f cm\n", Err);
		EXPECT(Err < 1.0);
	}

	std::puts("steering right turns right");
	{
		auto Car = Make(Spec);
		BodySetup Body;
		EXPECT_OK(Car->GetBodySetup(Body));
		Host S{{0, 0, 60.0}, {0, 0, 0, 1}, {}, {}};
		std::array<WheelQuery, MaxWheels> Queries;
		std::array<WheelContact, MaxWheels> Contacts;
		for (int T = 0; T < 240; ++T) {
			DriverInput In;
			In.Throttle = 0.5f;
			In.Steer = 0.5f;
			EXPECT_OK(Car->SetInput(In));
			EXPECT_OK(Car->BeginStep(ChassisState{S.P, S.Q, S.V, S.W}, Queries));
			for (uint32_t I = 0; I < Car->WheelCount(); ++I) {
				const WheelQuery& Q = Queries[I];
				double D = Q.Start.Z / -Q.Direction.Z;
				Contacts[I] = WheelContact{};
				if (D <= Q.Length) {
					Contacts[I].bHit = true;
					Contacts[I].Position = Add(Q.Start, Mul(Q.Direction, D));
					Contacts[I].Normal = {0, 0, 1};
					Contacts[I].Distance = D;
				}
			}
			EXPECT_OK(Car->SetContacts(Contacts.data(), Car->WheelCount()));
			StepResult R;
			EXPECT_OK(Car->Step(1.0f / 60.0f, R));
			Integrate(S, R.Force, R.Torque, Body.Mass, Body.Inertia, {0, 0, -981.0}, 1.0 / 60.0);
		}
		std::printf("  after 4 s: (%.1f, %.1f) cm\n", S.P.X, S.P.Y);
		EXPECT(S.P.Y > 200.0);
		Telemetry Tel;
		EXPECT_OK(Car->GetTelemetry(Tel));
		EXPECT(Tel.Wheels[0].SteerAngle > 0.0f);  // positive = right
	}

	std::puts("body and wheel setup in Unreal units");
	{
		auto Car = Make(Spec);
		BodySetup Body;
		EXPECT_OK(Car->GetBodySetup(Body));
		MvMassProperties M;
		std::memset(&M, 0, sizeof M);
		M.size = static_cast<uint32_t>(sizeof M);
		EXPECT(mv_vehicle_mass_properties(Car->Raw(), &M) == MV_OK);
		EXPECT(Body.Mass == M.mass);
		// Unreal X (forward) is Meridian Z; Y (right) is Meridian X; Z (up) is Meridian Y.
		EXPECT(std::fabs(Body.Inertia.X - M.inertia.z * 1e4) < 1.0);
		EXPECT(std::fabs(Body.Inertia.Y - M.inertia.x * 1e4) < 1.0);
		EXPECT(std::fabs(Body.Inertia.Z - M.inertia.y * 1e4) < 1.0);
		EXPECT(std::fabs(Body.ColliderHalfExtents.X - M.half_extents.z * 100.0) < 1e-3);
		EXPECT(std::fabs(Body.ColliderHalfExtents.Y - M.half_extents.x * 100.0) < 1e-3);
		EXPECT(std::fabs(Body.ColliderHalfExtents.Z - M.half_extents.y * 100.0) < 1e-3);
		EXPECT(Body.ColliderOffset.Z > 0.0);  // the box sits above the low centre of mass
		const char* Names[4] = {"wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR"};
		for (uint32_t I = 0; I < 4; ++I) {
			WheelSetup W;
			EXPECT_OK(Car->GetWheelSetup(I, W));
			EXPECT(std::strcmp(W.Name, Names[I]) == 0);
			EXPECT((W.HubOffset.X > 0) == (I < 2));        // front wheels ahead of the CoM
			EXPECT((W.HubOffset.Y > 0) == (I % 2 == 1));   // right wheels at +Y
			EXPECT(W.Radius > 25.0 && W.Width > 15.0);
			EXPECT(W.bSteer == (I < 2) && W.bDrive == (I >= 2));
		}
		WheelSetup Bad;
		EXPECT(Car->GetWheelSetup(4, Bad) == Status::Arg);
	}

	std::puts("wheel visual rotation in Unreal's frame");
	{
		auto Car = Make(Spec);
		// Roll forward while steering right, then read the wheel rotations.
		BodySetup Body;
		EXPECT_OK(Car->GetBodySetup(Body));
		Host S{{0, 0, 60.0}, {0, 0, 0, 1}, {}, {}};
		std::array<WheelQuery, MaxWheels> Queries;
		std::array<WheelContact, MaxWheels> Contacts;
		for (int T = 0; T < 30; ++T) {
			DriverInput In;
			In.Throttle = 0.3f;
			In.Steer = 1.0f;
			EXPECT_OK(Car->SetInput(In));
			EXPECT_OK(Car->BeginStep(ChassisState{S.P, S.Q, S.V, S.W}, Queries));
			for (uint32_t I = 0; I < Car->WheelCount(); ++I) {
				const WheelQuery& Q = Queries[I];
				double D = Q.Start.Z / -Q.Direction.Z;
				Contacts[I] = WheelContact{};
				if (D <= Q.Length) {
					Contacts[I].bHit = true;
					Contacts[I].Position = Add(Q.Start, Mul(Q.Direction, D));
					Contacts[I].Normal = {0, 0, 1};
					Contacts[I].Distance = D;
				}
			}
			EXPECT_OK(Car->SetContacts(Contacts.data(), Car->WheelCount()));
			StepResult R;
			EXPECT_OK(Car->Step(1.0f / 60.0f, R));
			Integrate(S, R.Force, R.Torque, Body.Mass, Body.Inertia, {0, 0, -981.0}, 1.0 / 60.0);
		}
		Telemetry Tel;
		EXPECT_OK(Car->GetTelemetry(Tel));
		const WheelTelemetry& Front = Tel.Wheels[0];
		const WheelTelemetry& Rear = Tel.Wheels[2];
		EXPECT(Front.SpinRate > 0.0f && Front.SteerAngle > 0.0f);
		// A front wheel steered right: its spin axis (Unreal Y) still level, its
		// "forward" turned toward +Y once the spin is removed.
		const UeQuat Unspin = frame::QuatToUe(std::sin(-Front.SpinAngle * 0.5f), 0, 0, std::cos(-Front.SpinAngle * 0.5f));
		UeQuat Steered;  // Visual * Unspin (Hamilton), i.e. steer only
		{
			const UeQuat& A = Front.VisualRotation;
			const UeQuat& B = Unspin;
			Steered = {A.W * B.X + A.X * B.W + A.Y * B.Z - A.Z * B.Y, A.W * B.Y - A.X * B.Z + A.Y * B.W + A.Z * B.X,
			           A.W * B.Z + A.X * B.Y - A.Y * B.X + A.Z * B.W, A.W * B.W - A.X * B.X - A.Y * B.Y - A.Z * B.Z};
		}
		const UeVec Fwd = Rotate(Steered, {1, 0, 0});
		std::printf("  steered forward (%.3f, %.3f, %.3f)\n", Fwd.X, Fwd.Y, Fwd.Z);
		EXPECT(Fwd.Y > 0.05 && std::fabs(Fwd.Z) < 1e-3);
		// Rolling forward means positive spin, and positive spin carries a wheel's top point
		// forward (+X) in Unreal's frame.
		EXPECT(Rear.SpinRate > 0.0f);
		const UeQuat Small = frame::QuatToUe(std::sin(0.05f), 0, 0, std::cos(0.05f));
		const UeVec Top = Rotate(Small, {0, 0, 1});
		std::printf("  top point after +0.1 rad spin (%.4f, %.4f, %.4f)\n", Top.X, Top.Y, Top.Z);
		EXPECT(Top.X > 0.09 && std::fabs(Top.Y) < 1e-6);
	}

	std::puts("errors and call order");
	{
		Vehicle* Car = nullptr;
		std::string Error;
		EXPECT(Vehicle::Create("{ not json", Car, &Error) == Status::Spec);
		EXPECT(Car == nullptr && !Error.empty());

		auto Ok = Make(Spec);
		StepResult R;
		EXPECT(Ok->Step(1.0f / 60.0f, R) == Status::Order);
		EXPECT(!Ok->LastError().empty());
		WheelContact C[MaxWheels + 1];
		std::array<WheelQuery, MaxWheels> Q;
		EXPECT_OK(Ok->BeginStep(ChassisState{{0, 0, 60}, {0, 0, 0, 1}, {}, {}}, Q));
		EXPECT(Ok->SetContacts(C, MaxWheels + 1) == Status::Arg);
		EXPECT(Ok->Step(-1.0f, R) == Status::Arg);
		// A failed step still consumes the state: the next step needs fresh traces.
		EXPECT(Ok->Step(1.0f / 60.0f, R) == Status::Order);
		EXPECT_OK(Ok->Reset(ChassisState{{100, 200, 60}, {0, 0, 0, 1}, {}, {}}));
		EXPECT_OK(Ok->SetWeather(0.5f, 1.2f));
		EXPECT_OK(Ok->SetGravity({0, 0, -981.0}));
	}

	if (Failures) {
		std::fprintf(stderr, "%d check(s) failed\n", Failures);
		return 1;
	}
	std::puts("all core tests passed");
	return 0;
}

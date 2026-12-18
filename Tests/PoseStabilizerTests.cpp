// Automated tests and numeric evaluation of the pose stabilizer using synthetic pose sequences.
// Build:  see Tests/README.md (CMake, or a single g++/cl command). No OpenVR / PVR / Windows needed.
// Run:    ./PoseStabilizerTests            (exit code 0 = all checks passed)
//         ./PoseStabilizerTests --csv DIR  (also writes per-scenario CSV traces for plotting)

#include "../CustomHeadsetOpenVR/src/Tracking/PoseDiagnostics.h"
#include "../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.h"
#include "../CustomHeadsetOpenVR/src/Config/PoseSmoothingMigration.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <functional>
#include <random>
#include <string>
#include <vector>

using namespace PoseStab;

// ------------------------------------------------------------------ tiny test framework

static int g_failures = 0;
static int g_checks = 0;
static std::string g_csvDir;

#define CHECK(cond, ...)                                              \
	do {                                                              \
		g_checks++;                                                   \
		if (!(cond)) {                                                \
			g_failures++;                                             \
			std::printf("    FAIL  %s:%d  (%s)  ", __FILE__, __LINE__, #cond); \
			std::printf(__VA_ARGS__);                                 \
			std::printf("\n");                                        \
		}                                                             \
	} while (0)

static const double kPi = 3.14159265358979323846;
static double Deg(double d) { return d * kPi / 180.0; }

// ------------------------------------------------------------------ presets used by the tests (mirror the GUI presets)

// Controller "Dream Air" profile (Config.h defaults) plus a 60 ms prediction grace so the tracking-loss tests can exercise prediction.
// The shipped default for prediction is OFF (maxPredictionMs = 0); tests that need it opt in here.
static DeviceParams ControllerParams() {
	DeviceParams d;
	d.enable = true;
	d.pos.minCutoffHz = 1.5;
	d.pos.beta = 50.0;
	d.pos.derivativeCutoffHz = 3.0;
	d.pos.outlierStrength = 0.8;
	d.rot.minCutoffHz = 2.0;
	d.rot.beta = 5.0;
	d.rot.derivativeCutoffHz = 3.0;
	d.rot.outlierStrength = 0.7;
	d.maxPredictionSec = 0.06;
	d.reacquireBlendSec = 0.10;
	d.outlierPersistSec = 0.05;
	return d;
}

static DeviceParams HmdParams() {
	DeviceParams d;
	d.enable = true;
	d.pos.minCutoffHz = 3.0;
	d.pos.beta = 100.0;
	d.pos.derivativeCutoffHz = 3.0;
	d.pos.outlierStrength = 0.5;
	d.rot.minCutoffHz = 4.0;
	d.rot.beta = 6.0;
	d.rot.derivativeCutoffHz = 3.0;
	d.rot.outlierStrength = 0.5;
	d.maxPredictionSec = 0.0;
	d.reacquireBlendSec = 0.10;
	d.outlierPersistSec = 0.04;
	return d;
}

// ------------------------------------------------------------------ synthetic data

struct Truth {
	Vec3 pos;
	Quat rot;
	Vec3 vel;
	Vec3 angVel;
};

struct Noise {
	double posSigma = 0.0005;     // 0.5 mm
	double rotSigmaDeg = 0.15;    // 0.15 degrees
	double velSigma = 0.01;       // 1 cm/s
	double angVelSigma = 0.01;    // rad/s
};

struct Series {
	std::vector<Sample> raw;
	std::vector<Truth> truth;
};

typedef std::function<Truth(double)> TruthFn;

static Series Generate(const TruthFn& fn, const std::vector<double>& times, const Noise& n, unsigned seed) {
	std::mt19937 rng(seed);
	std::normal_distribution<double> g(0.0, 1.0);
	Series s;
	for (double t : times) {
		const Truth tr = fn(t);
		Sample sm;
		sm.time = t;
		sm.position = {tr.pos.x + g(rng) * n.posSigma, tr.pos.y + g(rng) * n.posSigma, tr.pos.z + g(rng) * n.posSigma};
		const Vec3 axis = {g(rng), g(rng), g(rng)};
		const Quat noiseQ = FromAxisAngle(axis, Deg(n.rotSigmaDeg) * std::fabs(g(rng)));
		sm.rotation = Normalize(Multiply(noiseQ, tr.rot));
		sm.velocity = {tr.vel.x + g(rng) * n.velSigma, tr.vel.y + g(rng) * n.velSigma, tr.vel.z + g(rng) * n.velSigma};
		sm.angularVelocity = {tr.angVel.x + g(rng) * n.angVelSigma, tr.angVel.y + g(rng) * n.angVelSigma, tr.angVel.z + g(rng) * n.angVelSigma};
		sm.hasVelocity = true;
		s.raw.push_back(sm);
		s.truth.push_back(tr);
	}
	return s;
}

static std::vector<double> UniformTimes(double duration, double rateHz, double t0 = 100.0) {
	std::vector<double> t;
	const int n = (int)(duration * rateHz);
	for (int i = 0; i < n; i++) {
		t.push_back(t0 + i / rateHz);
	}
	return t;
}

static std::vector<double> JitteredTimes(double duration, double minDt, double maxDt, unsigned seed, double t0 = 100.0) {
	std::mt19937 rng(seed);
	std::uniform_real_distribution<double> d(minDt, maxDt);
	std::vector<double> t;
	double cur = t0;
	while (cur < t0 + duration) {
		t.push_back(cur);
		cur += d(rng);
	}
	return t;
}

static Truth StaticTruth(const Vec3& p = {0.1, 1.2, -0.3}, const Quat& q = {0, 0, 0, 1}) {
	Truth t;
	t.pos = p;
	t.rot = q;
	return t;
}

// ------------------------------------------------------------------ metrics

static double Rms(const std::vector<double>& v) {
	if (v.empty()) return 0;
	double s = 0;
	for (double x : v) s += x * x;
	return std::sqrt(s / v.size());
}

static double MaxOf(const std::vector<double>& v) {
	double m = 0;
	for (double x : v) m = std::max(m, x);
	return m;
}

struct Result {
	std::vector<Output> out;
	Stats stats;
};

static Result Run(PoseStabilizer& st, int device, const Series& s) {
	Result r;
	for (const Sample& sm : s.raw) {
		Output o;
		st.Update(device, sm, o);
		r.out.push_back(o);
	}
	r.stats = st.GetStats(device);
	return r;
}

static PoseStabilizer MakeStabilizer(const DeviceParams& hmd, const DeviceParams& left, const DeviceParams& right, bool commonMode = true) {
	PoseStabilizer st;
	StabilizerParams p;
	p.enable = true;
	p.commonModeDetection = commonMode;
	p.device[DeviceHmd] = hmd;
	p.device[DeviceLeftController] = left;
	p.device[DeviceRightController] = right;
	st.SetParams(p);
	return st;
}

static PoseStabilizer Single(const DeviceParams& d, int device = DeviceRightController) {
	DeviceParams off;
	off.enable = false;
	return MakeStabilizer(device == DeviceHmd ? d : off, device == DeviceLeftController ? d : off, device == DeviceRightController ? d : off);
}

static std::vector<double> PosErr(const std::vector<Output>& out, const Series& s, size_t from, size_t to) {
	std::vector<double> e;
	for (size_t i = from; i < to && i < out.size(); i++) {
		e.push_back(Length({out[i].position.x - s.truth[i].pos.x, out[i].position.y - s.truth[i].pos.y, out[i].position.z - s.truth[i].pos.z}));
	}
	return e;
}

static std::vector<double> RawPosErr(const Series& s, size_t from, size_t to) {
	std::vector<double> e;
	for (size_t i = from; i < to && i < s.raw.size(); i++) {
		e.push_back(Length({s.raw[i].position.x - s.truth[i].pos.x, s.raw[i].position.y - s.truth[i].pos.y, s.raw[i].position.z - s.truth[i].pos.z}));
	}
	return e;
}

static std::vector<double> RotErr(const std::vector<Output>& out, const Series& s, size_t from, size_t to) {
	std::vector<double> e;
	for (size_t i = from; i < to && i < out.size(); i++) {
		e.push_back(AngleBetween(out[i].rotation, s.truth[i].rot));
	}
	return e;
}

static std::vector<double> RawRotErr(const Series& s, size_t from, size_t to) {
	std::vector<double> e;
	for (size_t i = from; i < to && i < s.raw.size(); i++) {
		e.push_back(AngleBetween(s.raw[i].rotation, s.truth[i].rot));
	}
	return e;
}

static void AddPositionOffset(Series& s, size_t from, size_t count, const Vec3& d) {
	for (size_t i = from; i < from + count && i < s.raw.size(); i++) {
		s.raw[i].position = {s.raw[i].position.x + d.x, s.raw[i].position.y + d.y, s.raw[i].position.z + d.z};
	}
}

static int CountEvents(const Result& r, uint32_t mask) {
	int n = 0;
	for (const Output& o : r.out) {
		if (o.events & mask) n++;
	}
	return n;
}

static bool SamePosition(const Output& o, const Sample& s) {
	return std::memcmp(&o.position, &s.position, sizeof(Vec3)) == 0;
}

// Effective lag: the time shift tau that minimizes |out(t) - truth(t - tau)| over [from,to).
static double EffectivePositionLagMs(const std::vector<Output>& out, const std::function<Truth(double)>& fn, const Series& s, size_t from, size_t to) {
	double bestTau = 0, bestErr = 1e30;
	for (double tau = 0; tau <= 0.100; tau += 0.0005) {
		double e = 0;
		for (size_t i = from; i < to; i++) {
			const Truth tr = fn(s.raw[i].time - tau);
			const Vec3 d = {out[i].position.x - tr.pos.x, out[i].position.y - tr.pos.y, out[i].position.z - tr.pos.z};
			e += d.x * d.x + d.y * d.y + d.z * d.z;
		}
		if (e < bestErr) {
			bestErr = e;
			bestTau = tau;
		}
	}
	return bestTau * 1000.0;
}

static double EffectiveRotationLagMs(const std::vector<Output>& out, const std::function<Truth(double)>& fn, const Series& s, size_t from, size_t to) {
	double bestTau = 0, bestErr = 1e30;
	for (double tau = 0; tau <= 0.100; tau += 0.0005) {
		double e = 0;
		for (size_t i = from; i < to; i++) {
			const Truth tr = fn(s.raw[i].time - tau);
			const double a = AngleBetween(out[i].rotation, tr.rot);
			e += a * a;
		}
		if (e < bestErr) {
			bestErr = e;
			bestTau = tau;
		}
	}
	return bestTau * 1000.0;
}

static void WriteCsv(const char* name, const Series& s, const Result& r, const std::vector<double>* extraRaw = nullptr) {
	(void)extraRaw;
	if (g_csvDir.empty()) return;
	const std::string path = g_csvDir + "/" + name + ".csv";
	FILE* f = std::fopen(path.c_str(), "w");
	if (!f) return;
	std::fprintf(f, "t,truth_x,truth_y,truth_z,raw_x,raw_y,raw_z,out_x,out_y,out_z,truth_rot_deg_from_identity,raw_rot_err_deg,out_rot_err_deg,predicted\n");
	const double t0 = s.raw.empty() ? 0 : s.raw[0].time;
	for (size_t i = 0; i < s.raw.size(); i++) {
		const double tAng = 2.0 * std::acos(std::min(1.0, std::fabs(s.truth[i].rot.w))) * 180.0 / kPi;
		std::fprintf(f, "%.5f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%d\n", s.raw[i].time - t0, s.truth[i].pos.x, s.truth[i].pos.y,
			s.truth[i].pos.z, s.raw[i].position.x, s.raw[i].position.y, s.raw[i].position.z, r.out[i].position.x, r.out[i].position.y, r.out[i].position.z,
			tAng, AngleBetween(s.raw[i].rotation, s.truth[i].rot) * 180.0 / kPi, AngleBetween(r.out[i].rotation, s.truth[i].rot) * 180.0 / kPi,
			r.out[i].predicted ? 1 : 0);
	}
	std::fclose(f);
}

// A fast, hand-like motion: smooth point-to-point strokes plus a swing, with analytic velocity.
static Truth HandMotion(double t) {
	const double w = 2.0 * kPi * 1.5;  // 1.5 Hz back-and-forth
	const double A = 0.30;             // amplitude 30 cm -> peak speed A*w = 2.8 m/s
	Truth tr;
	tr.pos = {0.1 + A * std::sin(w * t), 1.2 + 0.1 * std::sin(0.5 * w * t), -0.3};
	tr.vel = {A * w * std::cos(w * t), 0.1 * 0.5 * w * std::cos(0.5 * w * t), 0};
	const double angA = Deg(60), wr = 2.0 * kPi * 1.2;
	tr.rot = FromAxisAngle({0, 1, 0}, angA * std::sin(wr * t));
	tr.angVel = {0, angA * wr * std::cos(wr * t), 0};
	return tr;
}

// ------------------------------------------------------------------ tests

static void Header(const char* title) {
	std::printf("\n[%s]\n", title);
}

static void TestPassthroughAndSafety() {
	Header("0. disabled = bit-identical passthrough, NaN / duplicate / sign-flip safety");
	DeviceParams off;
	off.enable = false;
	PoseStabilizer st = MakeStabilizer(off, off, off);
	Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(1.0, 500), Noise(), 1);
	bool identical = true;
	for (const Sample& sm : s.raw) {
		Output o;
		st.Update(DeviceRightController, sm, o);
		identical &= std::memcmp(&o.position, &sm.position, sizeof(Vec3)) == 0 && std::memcmp(&o.rotation, &sm.rotation, sizeof(Quat)) == 0 &&
		             std::memcmp(&o.velocity, &sm.velocity, sizeof(Vec3)) == 0;
	}
	CHECK(identical, "disabled device must be bit-identical passthrough");

	PoseStabilizer st2 = Single(ControllerParams());
	Series s2 = Generate([](double) { return StaticTruth(); }, UniformTimes(0.5, 500), Noise(), 2);
	size_t n = 0;
	for (Sample sm : s2.raw) {
		if (n == 100) sm.position.x = NAN;       // garbage must not poison the filter
		if (n == 150) sm.rotation = {0, 0, 0, 0};  // degenerate quaternion
		Output o;
		st2.Update(DeviceRightController, sm, o);
		if (n > 200) {
			CHECK(std::isfinite(o.position.x) && std::isfinite(o.rotation.w), "state poisoned by garbage at n=%zu", n);
		}
		if (n == 120) {
			// duplicate timestamp must not change anything or divide by zero
			Output o2;
			st2.Update(DeviceRightController, sm, o2);
			CHECK(std::isfinite(o2.position.x), "duplicate timestamp");
		}
		n++;
	}
	// q and -q represent the same rotation: output must not flip.
	PoseStabilizer st3 = Single(ControllerParams());
	Series s3 = Generate([](double) { return StaticTruth({0, 1, 0}, FromAxisAngle({0, 1, 0}, Deg(170))); }, UniformTimes(0.5, 500), Noise(), 3);
	double worst = 0;
	int k = 0;
	for (Sample sm : s3.raw) {
		if (k++ % 3 == 0) {
			sm.rotation = {-sm.rotation.x, -sm.rotation.y, -sm.rotation.z, -sm.rotation.w};
		}
		Output o;
		st3.Update(DeviceRightController, sm, o);
		worst = std::max(worst, AngleBetween(o.rotation, FromAxisAngle({0, 1, 0}, Deg(170))));
	}
	CHECK(worst < Deg(1.0), "quaternion sign ambiguity leaked, worst error %.3f deg", worst * 180 / kPi);
	std::printf("  sign-flip worst error %.3f deg\n", worst * 180 / kPi);
}

static void TestStationaryJitter(const char* label, const DeviceParams& params, int device, double minPosReduction, double minRotReduction) {
	Header(label);
	PoseStabilizer st = Single(params, device);
	Noise nz;
	Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(5.0, 500), nz, 10);
	Result r = Run(st, device, s);
	const size_t from = 250;  // skip settling
	const double rawP = Rms(RawPosErr(s, from, s.raw.size()));
	const double outP = Rms(PosErr(r.out, s, from, s.raw.size()));
	const double rawR = Rms(RawRotErr(s, from, s.raw.size()));
	const double outR = Rms(RotErr(r.out, s, from, s.raw.size()));
	std::printf("  position RMS jitter: raw %.3f mm -> filtered %.3f mm   (x%.1f reduction)\n", rawP * 1000, outP * 1000, rawP / outP);
	std::printf("  rotation RMS jitter: raw %.3f deg -> filtered %.3f deg  (x%.1f reduction)\n", rawR * 180 / kPi, outR * 180 / kPi, rawR / outR);
	CHECK(rawP / outP >= minPosReduction, "position jitter reduction %.1f < %.1f", rawP / outP, minPosReduction);
	CHECK(rawR / outR >= minRotReduction, "rotation jitter reduction %.1f < %.1f", rawR / outR, minRotReduction);
	// Velocity handed to SteamVR must also be quiet at rest.
	std::vector<double> rv, ov;
	for (size_t i = from; i < s.raw.size(); i++) {
		rv.push_back(Length(s.raw[i].velocity));
		ov.push_back(Length(r.out[i].velocity));
	}
	std::printf("  velocity RMS at rest: raw %.2f mm/s -> filtered %.2f mm/s\n", Rms(rv) * 1000, Rms(ov) * 1000);
	CHECK(Rms(ov) < Rms(rv) * 0.25, "velocity not coherently filtered");
	CHECK(r.stats.positionSpikesRejected == 0 && r.stats.positionRelocations == 0, "false outlier detections on stationary noise");
	WriteCsv(device == DeviceHmd ? "stationary_hmd" : "stationary_controller", s, r);
}

static void TestSpike(const char* label, int device, const DeviceParams& params, bool rotation, double magnitude, double durationSec, bool moving) {
	Header(label);
	PoseStabilizer st = Single(params, device);
	Noise nz;
	TruthFn fn = moving ? TruthFn(HandMotion) : TruthFn([](double) { return StaticTruth(); });
	auto times = UniformTimes(3.0, 500);
	Series s = Generate(fn, times, nz, 20);
	// inject spike(s) at t0 + 1.5 s
	const double spikeStart = times[0] + 1.5;
	size_t first = 0, last = 0;
	bool in = false;
	for (size_t i = 0; i < s.raw.size(); i++) {
		const double t = s.raw[i].time;
		if (t >= spikeStart && t < spikeStart + durationSec) {
			if (!in) { first = i; in = true; }
			last = i;
			if (rotation) {
				s.raw[i].rotation = Normalize(Multiply(FromAxisAngle({0.3, 1, 0.2}, Deg(magnitude)), s.raw[i].rotation));
			} else {
				s.raw[i].position.x += magnitude;
				s.raw[i].position.y += magnitude * 0.5;
			}
		}
	}
	Result r = Run(st, device, s);
	double worstOut = 0, worstRaw = 0;
	if (rotation) {
		worstOut = MaxOf(RotErr(r.out, s, first, last + 40)) * 180 / kPi;
		worstRaw = MaxOf(RawRotErr(s, first, last + 1)) * 180 / kPi;
	} else {
		worstOut = MaxOf(PosErr(r.out, s, first, last + 40)) * 100;
		worstRaw = MaxOf(RawPosErr(s, first, last + 1)) * 100;
	}
	const char* unit = rotation ? "deg" : "cm";
	std::printf("  spike %.0f%s lasting %.0f ms%s: raw error %.1f %s -> output worst error %.2f %s (spikes rejected: %u)\n", rotation ? magnitude : magnitude * 100, rotation ? " deg" : " cm",
		durationSec * 1000, moving ? " during fast motion" : "", worstRaw, unit, worstOut, unit, rotation ? r.stats.rotationSpikesRejected : r.stats.positionSpikesRejected);
	if (moving) {
		// In fast motion some lag error is expected; the spike itself must not be visible.
		CHECK(worstOut < (rotation ? 6.0 : 6.0), "spike leaked into output: %.2f %s", worstOut, unit);
	} else {
		CHECK(worstOut < (rotation ? 1.0 : 1.0), "spike leaked into output: %.2f %s", worstOut, unit);
	}
	CHECK((rotation ? r.stats.rotationSpikesRejected : r.stats.positionSpikesRejected) >= 1, "spike not classified as rejected");
	CHECK((rotation ? r.stats.rotationRelocations : r.stats.positionRelocations) == 0, "spike wrongly accepted as relocation");
	WriteCsv(rotation ? (moving ? "rot_spike_moving" : "rot_spike") : (moving ? "pos_spike_moving" : "pos_spike"), s, r);
}

static void TestGenuineFastMovement() {
	Header("6. genuine fast controller movement (no false rejection, bounded lag/overshoot)");
	PoseStabilizer st = Single(ControllerParams());
	Series s = Generate(HandMotion, UniformTimes(4.0, 500), Noise(), 30);
	Result r = Run(st, DeviceRightController, s);
	const size_t from = 500, to = s.raw.size();
	const double lagP = EffectivePositionLagMs(r.out, HandMotion, s, from, to);
	const double lagR = EffectiveRotationLagMs(r.out, HandMotion, s, from, to);
	const double errP = Rms(PosErr(r.out, s, from, to)) * 1000;
	const double rawErrP = Rms(RawPosErr(s, from, to)) * 1000;
	double peakSpeed = 0;
	for (auto& sm : s.raw) peakSpeed = std::max(peakSpeed, Length(sm.velocity));
	std::printf("  peak speed %.2f m/s; effective lag: position %.1f ms, rotation %.1f ms\n", peakSpeed, lagP, lagR);
	std::printf("  position RMS error vs truth: raw %.2f mm, filtered %.2f mm\n", rawErrP, errP);
	// overshoot: max signed excess of output beyond truth extremum along x
	double maxOut = -1e9, maxTruth = -1e9;
	for (size_t i = from; i < to; i++) {
		maxOut = std::max(maxOut, r.out[i].position.x);
		maxTruth = std::max(maxTruth, s.truth[i].pos.x);
	}
	std::printf("  overshoot beyond truth extremum: %.2f mm\n", (maxOut - maxTruth) * 1000);
	CHECK(r.stats.positionSpikesRejected == 0 && r.stats.rotationSpikesRejected == 0 && r.stats.positionRelocations == 0 && r.stats.rotationRelocations == 0,
		"genuine motion flagged as outlier (pos spikes %u, rot spikes %u, reloc %u/%u)", r.stats.positionSpikesRejected, r.stats.rotationSpikesRejected,
		r.stats.positionRelocations, r.stats.rotationRelocations);
	CHECK(lagP < 12.0, "position lag too high: %.1f ms", lagP);
	CHECK(lagR < 20.0, "rotation lag too high: %.1f ms", lagR);
	CHECK(maxOut - maxTruth < 0.002, "overshoot too high");
	WriteCsv("fast_movement", s, r);
}

static void TestHmdLag() {
	Header("6b. HMD head-like motion: additional latency");
	PoseStabilizer st = Single(HmdParams(), DeviceHmd);
	auto fn = [](double t) {
		Truth tr;
		const double w = 2.0 * kPi * 0.8;
		tr.pos = {0.05 * std::sin(w * t), 1.7, 0.03 * std::sin(0.7 * w * t)};
		tr.vel = {0.05 * w * std::cos(w * t), 0, 0.03 * 0.7 * w * std::cos(0.7 * w * t)};
		const double A = Deg(70), wr = 2.0 * kPi * 0.7;
		tr.rot = FromAxisAngle({0, 1, 0}, A * std::sin(wr * t));
		tr.angVel = {0, A * wr * std::cos(wr * t), 0};
		return tr;
	};
	Series s = Generate(fn, UniformTimes(5.0, 500), Noise(), 31);
	Result r = Run(st, DeviceHmd, s);
	const double lagP = EffectivePositionLagMs(r.out, fn, s, 500, s.raw.size());
	const double lagR = EffectiveRotationLagMs(r.out, fn, s, 500, s.raw.size());
	std::printf("  HMD effective added lag: position %.1f ms, rotation %.1f ms (peak head turn %.0f deg/s)\n", lagP, lagR, 70.0 * 2 * kPi * 0.7);
	CHECK(lagR < 10.0, "HMD rotation lag %.1f ms must be single digit", lagR);
	CHECK(lagP < 10.0, "HMD position lag %.1f ms must be single digit", lagP);
	CHECK(r.stats.rotationSpikesRejected == 0 && r.stats.positionSpikesRejected == 0, "false outlier on head motion");
}

static void TestDirectionChange() {
	Header("7. rapid change of direction");
	PoseStabilizer st = Single(ControllerParams());
	// triangle wave in x: 3 m/s, instantaneous reversals (worst case for a velocity-predicting rejector)
	auto fn = [](double t) {
		Truth tr;
		const double v = 3.0, half = 0.1;  // 30 cm strokes
		const double ph = std::fmod(t, 2 * half);
		const bool fwd = ph < half;
		const double x = fwd ? v * ph : v * (2 * half - ph);
		tr.pos = {x, 1.2, 0};
		tr.vel = {fwd ? v : -v, 0, 0};
		return tr;
	};
	Series s = Generate(fn, UniformTimes(3.0, 500), Noise(), 40);
	Result r = Run(st, DeviceRightController, s);
	const double lag = EffectivePositionLagMs(r.out, fn, s, 500, s.raw.size());
	double maxErr = MaxOf(PosErr(r.out, s, 500, s.raw.size())) * 100;
	double maxOut = -1e9, maxTruth = -1e9;
	for (size_t i = 500; i < s.raw.size(); i++) {
		maxOut = std::max(maxOut, r.out[i].position.x);
		maxTruth = std::max(maxTruth, s.truth[i].pos.x);
	}
	std::printf("  3 m/s reversals: effective lag %.1f ms, worst error %.1f cm, overshoot %.1f mm, false rejections %u\n", lag, maxErr, (maxOut - maxTruth) * 1000,
		r.stats.positionSpikesRejected + r.stats.positionRelocations);
	CHECK(r.stats.positionSpikesRejected == 0 && r.stats.positionRelocations == 0, "direction change flagged as outlier");
	CHECK(maxErr < 4.0, "error at reversal too high (%.1f cm)", maxErr);
	CHECK(maxOut - maxTruth < 0.005, "overshoot at reversal");
	WriteCsv("direction_change", s, r);
}

static void TestTrackingLoss(double lossMs, bool prediction) {
	char title[160];
	std::snprintf(title, sizeof(title), "8. temporary tracking loss %.0f ms, prediction %s (controller moving 1 m/s)", lossMs, prediction ? "ON (60 ms cap)" : "OFF");
	Header(title);
	DeviceParams p = ControllerParams();
	p.maxPredictionSec = prediction ? 0.06 : 0.0;
	PoseStabilizer st = Single(p);
	auto fn = [](double t) {
		Truth tr;
		tr.pos = {1.0 * (t - 100.0), 1.2, 0};  // constant 1 m/s drift (the "last known velocity" case)
		tr.vel = {1.0, 0, 0};
		return tr;
	};
	auto times = UniformTimes(3.0, 500);
	Series s = Generate(fn, times, Noise(), 50);
	const double lossStart = times[0] + 1.5;
	size_t i0 = 0, i1 = 0;
	Vec3 frozen = {};
	bool haveFrozen = false;
	for (size_t i = 0; i < s.raw.size(); i++) {
		const double t = s.raw[i].time;
		if (t >= lossStart && t < lossStart + lossMs / 1000.0) {
			if (!i0) i0 = i;
			i1 = i;
			if (!haveFrozen) { frozen = s.raw[i - 1].position; haveFrozen = true; }
			s.raw[i].position = frozen;  // what a tracker does: keeps reporting the last known position
			s.raw[i].velocity = {};
			s.raw[i].positionValid = false;
		}
	}
	Result r = Run(st, DeviceRightController, s);
	const double errEnd = Length({r.out[i1].position.x - s.truth[i1].pos.x, r.out[i1].position.y - s.truth[i1].pos.y, r.out[i1].position.z - s.truth[i1].pos.z}) * 100;
	const double rawErrEnd = Length({s.raw[i1].position.x - s.truth[i1].pos.x, 0, 0}) * 100;
	double worstDuring = MaxOf(PosErr(r.out, s, i0, i1 + 1)) * 100;
	// continuity: largest per-tick output step during/after the event (expected motion is 2 mm per tick)
	double worstStep = 0;
	for (size_t i = i0; i + 1 < s.raw.size() && i < i1 + 200; i++) {
		worstStep = std::max(worstStep, Length({r.out[i + 1].position.x - r.out[i].position.x, r.out[i + 1].position.y - r.out[i].position.y,
		                               r.out[i + 1].position.z - r.out[i].position.z}));
	}
	// bounded drift: prediction never runs away past the grace window
	const double bound = prediction ? 0.5 * 1.0 * 0.06 + 0.01 : 0.01;
	size_t lastPredicted = 0;
	for (size_t i = i0; i <= i1; i++) if (r.out[i].predicted) lastPredicted = i;
	std::printf("  at end of loss: raw frozen error %.1f cm, output error %.1f cm; worst during loss %.1f cm; worst output step %.1f mm/tick; predicted for %.0f ms\n",
		rawErrEnd, errEnd, worstDuring, worstStep * 1000, prediction && lastPredicted ? (s.raw[lastPredicted].time - s.raw[i0].time) * 1000 : 0.0);
	if (prediction && lossMs <= 60.0) {
		CHECK(errEnd < rawErrEnd * 0.5 + 0.5, "prediction did not reduce error (%.1f vs %.1f cm)", errEnd, rawErrEnd);
	}
	// output displacement beyond the last valid position is bounded
	double maxDisp = 0;
	for (size_t i = i0; i <= i1; i++) maxDisp = std::max(maxDisp, r.out[i].position.x - frozen.x);
	CHECK(maxDisp <= bound + 0.005 || !prediction, "unbounded extrapolation: %.1f cm", maxDisp * 100);
	if (prediction) {
		CHECK(maxDisp <= 0.5 * 0.06 + 0.01, "prediction exceeded bound: %.1f cm", maxDisp * 100);
		if (lossMs > 60.0) {
			CHECK(r.out[i1].positionLostBeyondGrace, "grace period expired but loss not reported to caller");
			CHECK(!r.out[i1].predicted, "still predicting after grace");
		}
	}
	CHECK(worstStep < 0.012, "output discontinuity %.1f mm/tick around loss/reacquire", worstStep * 1000);
	// reacquisition: converges to truth after tracking returns
	const double after = Length({r.out[i1 + 150].position.x - s.truth[i1 + 150].pos.x, r.out[i1 + 150].position.y - s.truth[i1 + 150].pos.y, 0}) * 1000;
	CHECK(after < 5.0, "did not reacquire true position (%.1f mm off 300 ms later)", after);
	char name[64];
	std::snprintf(name, sizeof(name), "loss_%.0fms_%s", lossMs, prediction ? "pred" : "nopred");
	WriteCsv(name, s, r);
}

static void TestPersistentJump() {
	Header("10. persistent new tracking position (genuine relocation of one device)");
	// 15 cm: a glide of 100 ms stays hand-plausible (peak 2.25 m/s), so it is smoothed.
	{
		PoseStabilizer st = Single(ControllerParams());
		auto times = UniformTimes(3.0, 500);
		Series s = Generate([](double) { return StaticTruth(); }, times, Noise(), 60);
		const size_t jumpAt = 750;
		for (size_t i = jumpAt; i < s.raw.size(); i++) {
			s.raw[i].position.x += 0.15;
			s.truth[i].pos.x += 0.15;  // the real position really changed
		}
		Result r = Run(st, DeviceRightController, s);
		size_t adopt = 0;
		for (size_t i = jumpAt; i < s.raw.size(); i++) {
			if (std::fabs(r.out[i].position.x - s.truth[i].pos.x) < 0.01) { adopt = i; break; }
		}
		double worstStep = 0;
		for (size_t i = jumpAt - 5; i + 1 < s.raw.size(); i++) {
			worstStep = std::max(worstStep, std::fabs(r.out[i + 1].position.x - r.out[i].position.x));
		}
		const double ms = (adopt - jumpAt) * 2.0;
		std::printf("  15 cm persistent move adopted within %.0f ms (persist 50 ms + glide 100 ms); largest step %.2f mm/tick; relocations %u\n", ms, worstStep * 1000,
			r.stats.positionRelocations);
		CHECK(adopt > 0 && ms <= 200.0, "persistent movement adopted too slowly: %.0f ms", ms);
		CHECK(worstStep < 0.012, "visible jump while reacquiring: %.1f mm/tick", worstStep * 1000);
		CHECK(r.stats.positionRelocations == 1, "expected exactly one relocation, got %u", r.stats.positionRelocations);
		WriteCsv("persistent_jump", s, r);
	}
	// 30 cm: gliding would need 4.5 m/s peak, which looks like the device zipping across the room. It is adopted in one step instead.
	{
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(3.0, 500), Noise(), 61);
		for (size_t i = 750; i < s.raw.size(); i++) { s.raw[i].position.x += 0.30; s.truth[i].pos.x += 0.30; }
		Result r = Run(st, DeviceRightController, s);
		double maxStep = 0; int bigSteps = 0;
		for (size_t i = 745; i + 1 < s.raw.size(); i++) {
			const double d = std::fabs(r.out[i + 1].position.x - r.out[i].position.x);
			maxStep = std::max(maxStep, d);
			if (d > 0.012) bigSteps++;
		}
		std::printf("  30 cm persistent move: %d step(s) above 12 mm, largest %.0f mm (adopted in one step, never swept across the room)\n", bigSteps, maxStep * 1000);
		CHECK(bigSteps == 1 && maxStep > 0.25, "30 cm relocation must be a single step, not a sweep");
		CHECK(r.stats.positionRelocations == 1, "relocation count");
	}
}

static void TestVariableIntervals() {
	Header("12. variable sample intervals (1-20 ms, irregular)");
	PoseStabilizer st = Single(ControllerParams());
	Series s = Generate([](double) { return StaticTruth(); }, JitteredTimes(5.0, 0.001, 0.020, 70), Noise(), 71);
	Result r = Run(st, DeviceRightController, s);
	const double rawP = Rms(RawPosErr(s, 200, s.raw.size()));
	const double outP = Rms(PosErr(r.out, s, 200, s.raw.size()));
	std::printf("  stationary, irregular dt: jitter %.3f mm -> %.3f mm (x%.1f)\n", rawP * 1000, outP * 1000, rawP / outP);
	CHECK(rawP / outP > 3.0, "variable dt: insufficient jitter reduction");
	CHECK(r.stats.positionSpikesRejected == 0 && r.stats.positionRelocations == 0, "variable dt: false outlier");

	// moving, irregular
	PoseStabilizer st2 = Single(ControllerParams());
	Series s2 = Generate(HandMotion, JitteredTimes(4.0, 0.001, 0.020, 72), Noise(), 73);
	Result r2 = Run(st2, DeviceRightController, s2);
	CHECK(r2.stats.positionSpikesRejected == 0 && r2.stats.positionRelocations == 0 && r2.stats.rotationSpikesRejected == 0, "variable dt, motion: false outlier (%u/%u/%u)",
		r2.stats.positionSpikesRejected, r2.stats.positionRelocations, r2.stats.rotationSpikesRejected);
	const double lag = EffectivePositionLagMs(r2.out, HandMotion, s2, 300, s2.raw.size());
	std::printf("  fast motion, irregular dt: effective lag %.1f ms, errors flagged: %u\n", lag, r2.stats.positionSpikesRejected);
	CHECK(lag < 15.0, "variable dt lag %.1f", lag);

	// same physical motion sampled at 60 Hz vs 500 Hz must give comparable lag (rate independence)
	PoseStabilizer st3 = Single(ControllerParams());
	Series s3 = Generate(HandMotion, UniformTimes(4.0, 60), Noise(), 74);
	Result r3 = Run(st3, DeviceRightController, s3);
	const double lag60 = EffectivePositionLagMs(r3.out, HandMotion, s3, 60, s3.raw.size());
	std::printf("  fast motion at 60 Hz sampling: effective lag %.1f ms\n", lag60);
	CHECK(std::fabs(lag60 - lag) < 8.0, "lag depends on sample rate (%.1f vs %.1f)", lag60, lag);
}

// Three devices in a shared space; at tOrigin the whole space moves rigidly (SLAM relocalization).
static void TestCommonMode(bool commonMode) {
	char title[128];
	std::snprintf(title, sizeof(title), "11. common-mode tracking-origin change (HMD + both controllers), detection %s", commonMode ? "ON" : "OFF");
	Header(title);
	PoseStabilizer st = MakeStabilizer(HmdParams(), ControllerParams(), ControllerParams(), commonMode);
	auto times = UniformTimes(3.0, 500);
	const Vec3 hmdP = {0, 1.7, 0}, lP = {-0.25, 1.3, -0.35}, rP = {0.25, 1.3, -0.35};
	Series sh = Generate([&](double) { return StaticTruth(hmdP); }, times, Noise(), 80);
	Series sl = Generate([&](double) { return StaticTruth(lP); }, times, Noise(), 81);
	Series sr = Generate([&](double) { return StaticTruth(rP); }, times, Noise(), 82);
	const Rigid w = {FromAxisAngle({0, 1, 0}, Deg(25)), {0.20, 0.0, -0.15}};
	const size_t at = 750;
	auto apply = [&](Series& s) {
		for (size_t i = at; i < s.raw.size(); i++) {
			const Vec3 p = s.raw[i].position;
			const Vec3 rp = Rotate(w.rotation, p);
			s.raw[i].position = {rp.x + w.translation.x, rp.y + w.translation.y, rp.z + w.translation.z};
			s.raw[i].rotation = Normalize(Multiply(w.rotation, s.raw[i].rotation));
			const Vec3 tp = s.truth[i].pos;
			const Vec3 rtp = Rotate(w.rotation, tp);
			s.truth[i].pos = {rtp.x + w.translation.x, rtp.y + w.translation.y, rtp.z + w.translation.z};
			s.truth[i].rot = Normalize(Multiply(w.rotation, s.truth[i].rot));
		}
	};
	apply(sh);
	apply(sl);
	apply(sr);
	std::vector<Output> oh, ol, orr;
	for (size_t i = 0; i < times.size(); i++) {
		Output a, b, c;
		st.Update(DeviceHmd, sh.raw[i], a);
		st.Update(DeviceLeftController, sl.raw[i], b);
		st.Update(DeviceRightController, sr.raw[i], c);
		oh.push_back(a);
		ol.push_back(b);
		orr.push_back(c);
	}
	// spatial coherence: HMD->controller offsets expressed in the HMD frame must stay ~constant
	double worstRel = 0;
	for (size_t i = 0; i < times.size(); i++) {
		auto rel = [&](const Output& dev) {
			const Vec3 d = {dev.position.x - oh[i].position.x, dev.position.y - oh[i].position.y, dev.position.z - oh[i].position.z};
			return Rotate(Conjugate(oh[i].rotation), d);
		};
		const Vec3 relNow = rel(ol[i]);
		const Vec3 expected = Rotate(Conjugate(Quat{0, 0, 0, 1}), {lP.x - hmdP.x, lP.y - hmdP.y, lP.z - hmdP.z});
		const Vec3 diff = {relNow.x - expected.x, relNow.y - expected.y, relNow.z - expected.z};
		if (i > at - 5) worstRel = std::max(worstRel, Length(diff));
	}
	const Stats hs = st.GetStats(DeviceHmd);
	const Vec3 endErr = {oh.back().position.x - sh.truth.back().pos.x, oh.back().position.y - sh.truth.back().pos.y, oh.back().position.z - sh.truth.back().pos.z};
	std::printf("  worst HMD->left-controller relative error during/after event: %.1f mm; final HMD error %.1f mm; common-mode events %u\n", worstRel * 1000,
		Length(endErr) * 1000, hs.commonModeEvents);
	if (commonMode) {
		CHECK(hs.commonModeEvents == 1, "common-mode event not detected exactly once (%u)", hs.commonModeEvents);
		CHECK(worstRel < 0.015, "relative HMD/controller drift %.1f mm during common-mode change", worstRel * 1000);
		CHECK(Length(endErr) < 0.01, "did not converge to new tracking space");
	} else {
		std::printf("  (without detection the devices adopt the new space independently; relative error shown above)\n");
	}
}


static void TestStairStepSource() {
	Header("12b. source updating at 90 Hz but polled at 500 Hz (stair-stepped / repeated samples)");
	auto times = UniformTimes(4.0, 500);
	Series s = Generate(HandMotion, times, Noise(), 75);
	// sample & hold every 11.1 ms
	const double period = 1.0 / 90.0;
	Sample held = s.raw[0];
	double nextUpdate = times[0];
	for (size_t i = 0; i < s.raw.size(); i++) {
		if (s.raw[i].time >= nextUpdate) {
			held = s.raw[i];
			nextUpdate += period;
		}
		const double tt = s.raw[i].time;
		s.raw[i] = held;
		s.raw[i].time = tt;
	}
	PoseStabilizer st = Single(ControllerParams());
	Result r = Run(st, DeviceRightController, s);
	std::printf("  false outliers: pos %u/%u rot %u/%u; effective lag vs truth %.1f ms\n", r.stats.positionSpikesRejected, r.stats.positionRelocations,
		r.stats.rotationSpikesRejected, r.stats.rotationRelocations, EffectivePositionLagMs(r.out, HandMotion, s, 500, s.raw.size()));
	CHECK(r.stats.positionSpikesRejected == 0 && r.stats.positionRelocations == 0 && r.stats.rotationSpikesRejected == 0 && r.stats.rotationRelocations == 0,
		"stair-stepped input produced false outlier detections");
	// stationary stair-stepped
	Series s2 = Generate([](double) { return StaticTruth(); }, times, Noise(), 76);
	held = s2.raw[0];
	nextUpdate = times[0];
	for (size_t i = 0; i < s2.raw.size(); i++) {
		if (s2.raw[i].time >= nextUpdate) { held = s2.raw[i]; nextUpdate += period; }
		const double tt = s2.raw[i].time;
		s2.raw[i] = held;
		s2.raw[i].time = tt;
	}
	PoseStabilizer st2 = Single(ControllerParams());
	Result r2 = Run(st2, DeviceRightController, s2);
	const double rawP = Rms(RawPosErr(s2, 250, s2.raw.size()));
	const double outP = Rms(PosErr(r2.out, s2, 250, s2.raw.size()));
	std::printf("  stationary stair-stepped: jitter %.3f mm -> %.3f mm (x%.1f)\n", rawP * 1000, outP * 1000, rawP / outP);
	CHECK(rawP / outP > 3.0, "stair-stepped stationary jitter reduction too low");
}


// Numeric comparison of the GUI profiles (values mirror SmoothingProfiles in smoothing.component.ts and the Config.h defaults).
static void TestPresetTable() {
	Header("14. GUI profiles on the synthetic data (headset = spike rejection only in all profiles)");
	struct P { const char* name; double cp, cpb, cr, crb, co, croot, persist, blend; };
	const P profiles[] = {
		{"Responsive", 2.5, 60, 3.0, 6, 0.7, 0.6, 50, 100},
		{"Dream Air (default)", 1.5, 50, 2.0, 5, 0.8, 0.7, 50, 100},
		{"Steady", 0.8, 30, 1.0, 3, 0.9, 0.8, 50, 150},
	};
	std::printf("  %-20s | controller jitter x (pos / rot) | lag ms (pos / rot, 2.9 m/s hand) | 6 cm / 12 ms spike leaks | 10 cm / 12 ms spike leaks\n", "profile");
	for (const P& p : profiles) {
		DeviceParams c = ControllerParams();
		c.maxPredictionSec = 0.0;
		c.pos.minCutoffHz = p.cp; c.pos.beta = p.cpb; c.rot.minCutoffHz = p.cr; c.rot.beta = p.crb; c.pos.outlierStrength = p.co; c.rot.outlierStrength = p.croot;
		c.outlierPersistSec = p.persist / 1000.0; c.reacquireBlendSec = p.blend / 1000.0;
		PoseStabilizer st = Single(c);
		Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(5.0, 500), Noise(), 100);
		Result r = Run(st, DeviceRightController, s);
		const double jp = Rms(RawPosErr(s, 250, s.raw.size())) / Rms(PosErr(r.out, s, 250, s.raw.size()));
		const double jr = Rms(RawRotErr(s, 250, s.raw.size())) / Rms(RotErr(r.out, s, 250, s.raw.size()));
		PoseStabilizer st2 = Single(c);
		Series s2 = Generate(HandMotion, UniformTimes(5.0, 500), Noise(), 111);
		Result r2 = Run(st2, DeviceRightController, s2);
		const double lp = EffectivePositionLagMs(r2.out, HandMotion, s2, 500, s2.raw.size()), lr = EffectiveRotationLagMs(r2.out, HandMotion, s2, 500, s2.raw.size());
		CHECK(r2.stats.positionSpikesRejected == 0 && r2.stats.rotationSpikesRejected == 0 && CountEvents(r2, EvPositionSpikeHeld | EvRotationSpikeHeld) == 0, "%s: false outliers in fast motion", p.name);
		double leak[2];
		int k = 0;
		for (double mag : {0.06, 0.10}) {
			PoseStabilizer st3 = Single(c);
			Series s3 = Generate([](double) { return StaticTruth(); }, UniformTimes(3.0, 500), Noise(), 120);
			AddPositionOffset(s3, 750, 6, {mag, 0, 0});
			Result r3 = Run(st3, DeviceRightController, s3);
			leak[k++] = MaxOf(PosErr(r3.out, s3, 740, 800)) * 100;
		}
		std::printf("  %-20s | %6.1fx / %5.1fx               | %5.1f / %5.1f                    | %5.1f cm                  | %5.2f cm\n", p.name, jp, jr, lp, lr, leak[0], leak[1]);
		CHECK(leak[1] < 1.0, "%s: 10 cm controller spike leaks %.1f cm", p.name, leak[1]);
		CHECK(lp < 8.0 && lr < 14.0, "%s: lag too high", p.name);
	}
	std::printf("  headset (all profiles): added latency 0 ms for accepted samples (position and rotation pass through unmodified); 10 cm / 12 ms spike leaks 0.16 cm (see H1)\n");
	std::printf("  NOTE: spikes smaller than the profile threshold (Responsive 6 cm, Dream Air 4.8 cm, Steady 3.8 cm, plus allowances) are not rejected; they are only low-pass filtered, and One Euro lets a short jump through almost at full size (see docs).\n");
}

// ---------------------------------------------------------------- tracking validity transitions

// Moving controller: 0.8 m/s along x, 40 deg/s yaw. Used for the validity tests.
static Truth SteadyMotion(double t) {
	Truth tr;
	const double u = t - 100.0;
	tr.pos = {0.8 * u, 1.2, -0.3};
	tr.vel = {0.8, 0, 0};
	tr.rot = FromAxisAngle({0, 1, 0}, Deg(40) * u);
	tr.angVel = {0, Deg(40), 0};
	return tr;
}

// Marks [from,to) invalid for the given channels. The invalid channel carries GARBAGE (2 m / 90 deg off), because a
// tracker's data during loss is not meaningful: the stabilizer must neither follow it nor learn from it.
static void InvalidateRange(Series& s, size_t from, size_t to, bool pos, bool rot) {
	for (size_t i = from; i < to && i < s.raw.size(); i++) {
		if (pos) {
			s.raw[i].positionValid = false;
			s.raw[i].position = {s.raw[i].position.x + 2.0, s.raw[i].position.y - 1.0, s.raw[i].position.z + 0.5};
			s.raw[i].velocity = {};
		}
		if (rot) {
			s.raw[i].rotationValid = false;
			s.raw[i].rotation = Normalize(Multiply(FromAxisAngle({1, 0, 0}, Deg(90)), s.raw[i].rotation));
			s.raw[i].angularVelocity = {};
		}
	}
}

static double MaxPosStep(const std::vector<Output>& out, size_t from, size_t to) {
	double m = 0;
	for (size_t i = from; i + 1 < to && i + 1 < out.size(); i++) {
		m = std::max(m, Length({out[i + 1].position.x - out[i].position.x, out[i + 1].position.y - out[i].position.y, out[i + 1].position.z - out[i].position.z}));
	}
	return m;
}

static double MaxRotStep(const std::vector<Output>& out, size_t from, size_t to) {
	double m = 0;
	for (size_t i = from; i + 1 < to && i + 1 < out.size(); i++) {
		m = std::max(m, AngleBetween(out[i + 1].rotation, out[i].rotation));
	}
	return m;
}


// Runs the same series without any invalidation: reference for "has the output converged back to normal filtering".
static Result Baseline(const DeviceParams& p, int device, const Series& withLoss, const TruthFn& fn, unsigned seed) {
	Series clean = Generate(fn, [&] { std::vector<double> t; for (auto& s : withLoss.raw) t.push_back(s.time); return t; }(), Noise(), seed);
	PoseStabilizer st = Single(p, device);
	return Run(st, device, clean);
}
static double OutDiffPos(const Result& a, const Result& b, size_t i) {
	return Length({a.out[i].position.x - b.out[i].position.x, a.out[i].position.y - b.out[i].position.y, a.out[i].position.z - b.out[i].position.z});
}

static void TestValidityTransitions() {
	Header("9. tracking-validity transitions: independent channels, prediction expiry, reacquisition");
	const size_t lossAt = 750;  // 1.5 s at 500 Hz

	// ---- A: position lost for 40 ms (inside the 60 ms grace), rotation stays valid and keeps moving
	{
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(SteadyMotion, UniformTimes(3.0, 500), Noise(), 120);
		InvalidateRange(s, lossAt, lossAt + 20, true, false);
		Result r = Run(st, DeviceRightController, s);
		double worstPos = MaxOf(PosErr(r.out, s, lossAt, lossAt + 20)) * 100;
		double worstRot = MaxOf(RotErr(r.out, s, lossAt, lossAt + 100)) * 180 / kPi;
		bool predicted = true, beyond = false;
		for (size_t i = lossAt; i < lossAt + 20; i++) { predicted &= r.out[i].predicted; beyond |= r.out[i].positionLostBeyondGrace || r.out[i].rotationLostBeyondGrace; }
		std::printf("  A  position lost 40 ms: position error %.1f cm (garbage input was 2.3 m off), rotation error %.2f deg (rotation channel unaffected)\n", worstPos, worstRot);
		CHECK(predicted && !beyond, "A: should be predicting inside the grace period, never beyond-grace");
		CHECK(worstPos < 2.0, "A: position not bridged (%.1f cm)", worstPos);
		CHECK(worstRot < 3.0, "A: rotation disturbed by a position-only loss (%.2f deg)", worstRot);
		CHECK(MaxPosStep(r.out, lossAt - 5, lossAt + 200) < 0.008, "A: position discontinuity");
		CHECK(r.stats.positionRelocations == 0 && r.stats.positionSpikesRejected == 0, "A: valid->invalid->valid must not be treated as outlier/relocation");
		Result base = Baseline(ControllerParams(), DeviceRightController, s, SteadyMotion, 120);
		CHECK(OutDiffPos(r, base, lossAt + 300) < 0.0015, "A: not back to normal filtering (%.2f mm from the no-loss run)", OutDiffPos(r, base, lossAt + 300) * 1000);
		std::printf("     A  300 ticks after regain: %.2f mm from the run without any loss\n", OutDiffPos(r, base, lossAt + 300) * 1000);
		WriteCsv("validity_pos_loss_40ms", s, r);
	}
	// ---- B: orientation lost for 40 ms, position valid
	{
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(SteadyMotion, UniformTimes(3.0, 500), Noise(), 121);
		InvalidateRange(s, lossAt, lossAt + 20, false, true);
		Result r = Run(st, DeviceRightController, s);
		double worstRot = MaxOf(RotErr(r.out, s, lossAt, lossAt + 20)) * 180 / kPi;
		double worstPos = MaxOf(PosErr(r.out, s, lossAt, lossAt + 100)) * 100;
		std::printf("  B  orientation lost 40 ms: rotation error %.2f deg (garbage input was 90 deg off), position error %.2f cm\n", worstRot, worstPos);
		CHECK(worstRot < 5.0, "B: rotation not bridged (%.2f deg)", worstRot);
		CHECK(worstPos < 1.5, "B: position disturbed by an orientation-only loss");
		CHECK(MaxRotStep(r.out, lossAt - 5, lossAt + 200) < Deg(1.5), "B: rotation discontinuity");
		CHECK(r.stats.rotationRelocations == 0 && r.stats.rotationSpikesRejected == 0, "B: false outlier/relocation");
		Result base = Baseline(ControllerParams(), DeviceRightController, s, SteadyMotion, 121);
		const double dB = AngleBetween(r.out[lossAt + 300].rotation, base.out[lossAt + 300].rotation) * 180 / kPi;
		CHECK(dB < 0.3, "B: rotation not back to normal filtering (%.2f deg from the no-loss run)", dB);
		std::printf("     B  300 ticks after regain: %.2f deg from the run without any loss\n", dB);
	}
	// ---- C: both lost for 200 ms: grace expires at 60 ms, caller is told, pose is held (not extrapolated further)
	{
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(SteadyMotion, UniformTimes(3.0, 500), Noise(), 122);
		InvalidateRange(s, lossAt, lossAt + 100, true, true);
		Result r = Run(st, DeviceRightController, s);
		const size_t graceEnd = lossAt + 30;  // 60 ms
		bool inGrace = true, afterGrace = true;
		for (size_t i = lossAt + 1; i < graceEnd - 2; i++) inGrace &= r.out[i].predicted && !r.out[i].positionLostBeyondGrace && !r.out[i].rotationLostBeyondGrace;
		for (size_t i = graceEnd + 2; i < lossAt + 100; i++) afterGrace &= !r.out[i].predicted && r.out[i].positionLostBeyondGrace && r.out[i].rotationLostBeyondGrace;
		const double held0 = r.out[graceEnd + 5].position.x, held1 = r.out[lossAt + 99].position.x;
		const double drift = (held0 - s.raw[lossAt - 1].position.x) * 100;
		std::printf("  C  both lost 200 ms: grace 60 ms then beyond-grace flagged; held drift %.1f cm (bound %.1f cm); hold stays put: %s\n", drift, 0.5 * 0.8 * 0.06 * 100,
			std::fabs(held1 - held0) < 1e-9 ? "yes" : "NO");
		CHECK(inGrace, "C: not predicting inside grace");
		CHECK(afterGrace, "C: beyond-grace not reported after the grace period");
		CHECK(std::fabs(held1 - held0) < 1e-9, "C: pose keeps moving after grace");
		CHECK(drift <= 0.5 * 0.8 * 0.06 * 100 + 1.0, "C: drift exceeds bound");
		// regain: flags clear immediately, output glides, no step bigger than motion + blend
		const size_t back = lossAt + 100;
		CHECK(!r.out[back].positionLostBeyondGrace && !r.out[back].rotationLostBeyondGrace, "C: loss flags must clear as soon as tracking is valid again");
		const double step = MaxPosStep(r.out, back - 2, back + 150);
		std::printf("  C  reacquisition: largest position step %.1f mm/tick (true motion 1.6 mm/tick), rotation step %.2f deg/tick\n", step * 1000, MaxRotStep(r.out, back - 2, back + 150) * 180 / kPi);
		CHECK(step < 0.012, "C: visible jump on reacquisition");
		Result base = Baseline(ControllerParams(), DeviceRightController, s, SteadyMotion, 122);
		CHECK(OutDiffPos(r, base, back + 200) < 0.0015, "C: position not back to normal filtering (%.2f mm)", OutDiffPos(r, base, back + 200) * 1000);
		CHECK(AngleBetween(r.out[back + 200].rotation, base.out[back + 200].rotation) < Deg(0.3), "C: rotation not back to normal filtering");
		CHECK(r.stats.reacquisitions == 2, "C: expected one reacquisition per channel, got %u", r.stats.reacquisitions);
	}
	// ---- D: prediction disabled -> the lost channel is the raw input, exactly like an unfiltered driver
	{
		DeviceParams p = ControllerParams();
		p.maxPredictionSec = 0.0;
		// D1: the tracker keeps reporting the last known (stale) position while lost
		PoseStabilizer st = Single(p);
		Series s = Generate(SteadyMotion, UniformTimes(3.0, 500), Noise(), 123);
		const Vec3 frozen = s.raw[lossAt - 1].position;
		for (size_t i = lossAt; i < lossAt + 60; i++) { s.raw[i].position = frozen; s.raw[i].velocity = {}; s.raw[i].positionValid = false; }
		Result r = Run(st, DeviceRightController, s);
		bool same = true, never = true;
		for (size_t i = lossAt; i < lossAt + 60; i++) {
			same &= r.out[i].position.x == s.raw[i].position.x && r.out[i].position.y == s.raw[i].position.y && r.out[i].position.z == s.raw[i].position.z;
			never &= !r.out[i].predicted;
		}
		const double step = MaxPosStep(r.out, lossAt + 59, lossAt + 200);
		std::printf("  D  prediction OFF: lost channel is bit-identical raw passthrough: %s, never reports predicted: %s; glide back from the stale pose, largest step %.1f mm/tick\n",
			same ? "yes" : "NO", never ? "yes" : "NO", step * 1000);
		CHECK(same, "D: with prediction off the lost channel must be the raw input");
		CHECK(never, "D: predicted flag set although prediction is off");
		CHECK(step < 0.012, "D: reacquisition from the stale pose is not smooth");
		// D2: implausible data (2.3 m away) is never glided across the room: restart at the real pose
		PoseStabilizer st2 = Single(p);
		Series s2 = Generate(SteadyMotion, UniformTimes(3.0, 500), Noise(), 123);
		InvalidateRange(s2, lossAt, lossAt + 60, true, false);
		Result r2 = Run(st2, DeviceRightController, s2);
		const size_t back = lossAt + 60;
		const double e2 = Length({r2.out[back].position.x - s2.raw[back].position.x, r2.out[back].position.y - s2.raw[back].position.y, r2.out[back].position.z - s2.raw[back].position.z});
		std::printf("     D2 regain after 2.3 m of garbage: first output is the real pose (|diff| %.4f mm), no sweep\n", e2 * 1000);
		CHECK(e2 < 1e-6, "D2: must not glide across an implausible distance");
	}
	// ---- E: headset parameters (blendAfterLoss=false, no prediction): conservative, restarts at the real pose
	{
		DeviceParams p = HmdParams();
		p.blendAfterLoss = false;
		PoseStabilizer st = Single(p, DeviceHmd);
		Series s = Generate(SteadyMotion, UniformTimes(3.0, 500), Noise(), 124);
		InvalidateRange(s, lossAt, lossAt + 100, true, true);
		Result r = Run(st, DeviceHmd, s);
		bool raw = true;
		for (size_t i = lossAt; i < lossAt + 100; i++) raw &= r.out[i].position.x == s.raw[i].position.x && !r.out[i].predicted;
		const size_t back = lossAt + 100;
		const double err = Length({r.out[back].position.x - s.raw[back].position.x, r.out[back].position.y - s.raw[back].position.y, r.out[back].position.z - s.raw[back].position.z});
		std::printf("  E  HMD, 200 ms loss: raw passthrough during loss: %s; first output after regain is the real pose (|diff| %.4f mm); outliers flagged %u/%u\n", raw ? "yes" : "NO", err * 1000,
			r.stats.positionSpikesRejected, r.stats.positionRelocations);
		CHECK(raw, "E: HMD must not predict or filter lost channels");
		CHECK(err < 1e-6, "E: HMD must restart at the real pose without blending");
		CHECK(r.stats.positionSpikesRejected == 0 && r.stats.positionRelocations == 0 && r.stats.rotationRelocations == 0, "E: regain misclassified as outlier");
	}
	// ---- F: rapid validity flicker must stay bounded and finite
	{
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(SteadyMotion, UniformTimes(3.0, 500), Noise(), 125);
		for (size_t i = 500; i < 750; i += 10) InvalidateRange(s, i, i + 4, true, (i / 10) % 2 == 0);
		Result r = Run(st, DeviceRightController, s);
		double worst = MaxOf(PosErr(r.out, s, 500, 1000)) * 100;
		bool finite = true;
		for (auto& o : r.out) finite &= std::isfinite(o.position.x) && std::isfinite(o.rotation.w);
		std::printf("  F  8 ms flicker every 20 ms for 0.5 s: worst position error %.1f cm\n", worst);
		CHECK(finite, "F: non-finite output");
		Result base = Baseline(ControllerParams(), DeviceRightController, s, SteadyMotion, 125);
		const double drift = MaxOf([&] { std::vector<double> d; for (size_t i = 500; i < 1000; i++) d.push_back(OutDiffPos(r, base, i)); return d; }()) * 100;
		std::printf("     F  worst deviation from the run without flicker: %.2f cm\n", drift);
		CHECK(worst < 3.0, "F: unbounded error under flicker (%.1f cm)", worst);
		CHECK(drift < 1.5, "F: error accumulates across repeated losses (%.2f cm)", drift);
	}
	// ---- G: a gap longer than the stabilizer's memory re-initializes cleanly
	{
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(SteadyMotion, UniformTimes(4.0, 500), Noise(), 126);
		Result r;
		for (size_t i = 0; i < s.raw.size(); i++) {
			if (i >= 750 && i < 1350) continue;  // 1.2 s without any samples
			Output o;
			st.Update(DeviceRightController, s.raw[i], o);
			if (i == 1350) {
				const double e = Length({o.position.x - s.raw[i].position.x, o.position.y - s.raw[i].position.y, o.position.z - s.raw[i].position.z});
				std::printf("  G  first sample after a 1.2 s gap is within %.1f cm of the real pose (blended from the last published pose)\n", e * 100);
			}
		}
		CHECK(st.GetStats(DeviceRightController).positionRelocations == 0, "G: long gap must not count as relocation");
	}
}

static void TestIntensity() {
	Header("9b. intensity: 0 is exact passthrough, no stale state when re-enabling");
	DeviceParams p = ControllerParams();
	p.intensity = 0.0;
	PoseStabilizer st = Single(p);
	Series s = Generate(HandMotion, UniformTimes(1.0, 500), Noise(), 130);
	bool identical = true;
	for (const Sample& sm : s.raw) {
		Output o;
		const bool applied = st.Update(DeviceRightController, sm, o);
		identical &= !applied && std::memcmp(&o.position, &sm.position, sizeof(Vec3)) == 0 && std::memcmp(&o.rotation, &sm.rotation, sizeof(Quat)) == 0 &&
		             std::memcmp(&o.velocity, &sm.velocity, sizeof(Vec3)) == 0 && std::memcmp(&o.angularVelocity, &sm.angularVelocity, sizeof(Vec3)) == 0;
	}
	CHECK(identical, "intensity 0 must be bit-identical passthrough and report 'not filtered'");
	std::printf("  intensity 0: bit-identical passthrough over %zu samples: %s\n", s.raw.size(), identical ? "yes" : "NO");

	// run filtered at a stationary place A, switch to 0 and move far away, switch back to 1: must start clean at the real pose
	StabilizerParams sp;
	sp.enable = true;
	sp.device[DeviceRightController] = ControllerParams();
	PoseStabilizer st2;
	st2.SetParams(sp);
	Series a = Generate([](double) { return StaticTruth({0, 1, 0}); }, UniformTimes(1.0, 500), Noise(), 131);
	Output o;
	for (const Sample& sm : a.raw) st2.Update(DeviceRightController, sm, o);
	sp.device[DeviceRightController].intensity = 0.0;
	st2.SetParams(sp);
	Sample far = a.raw.back();
	far.time += 0.002;
	far.position = {1.5, 1.0, 0.5};
	far.rotation = FromAxisAngle({0, 1, 0}, Deg(120));
	st2.Update(DeviceRightController, far, o);
	CHECK(std::memcmp(&o.position, &far.position, sizeof(Vec3)) == 0, "moved while intensity 0 must be passed through");
	sp.device[DeviceRightController].intensity = 1.0;
	st2.SetParams(sp);
	Sample next = far;
	next.time += 0.002;
	st2.Update(DeviceRightController, next, o);
	const double dPos = Length({o.position.x - next.position.x, o.position.y - next.position.y, o.position.z - next.position.z});
	const double dRot = AngleBetween(o.rotation, next.rotation);
	std::printf("  0 -> 1 after moving 1.8 m / 120 deg: first filtered output differs from the real pose by %.6f m / %.6f deg (no stale state)\n", dPos, dRot * 180 / kPi);
	CHECK(dPos < 1e-9 && dRot < 1e-9, "stale filter state survived intensity 0");
	// and nothing was classified as an outlier because of the old state
	for (int i = 2; i < 100; i++) {
		next.time += 0.002;
		st2.Update(DeviceRightController, next, o);
	}
	CHECK(st2.GetStats(DeviceRightController).positionSpikesRejected == 0 && st2.GetStats(DeviceRightController).positionRelocations == 0, "stale state caused outlier handling");

	// low but nonzero intensity still filters (documented: values < 0.05 behave like 0.05)
	DeviceParams low = ControllerParams();
	low.intensity = 0.05;
	PoseStabilizer st3 = Single(low);
	Series b = Generate([](double) { return StaticTruth(); }, UniformTimes(3.0, 500), Noise(), 132);
	Result rb = Run(st3, DeviceRightController, b);
	const double red = Rms(RawPosErr(b, 250, b.raw.size())) / Rms(PosErr(rb.out, b, 250, b.raw.size()));
	std::printf("  intensity 0.05 still filters lightly: jitter x%.2f\n", red);
	CHECK(red > 1.0 && red < 3.0, "intensity 0.05 should be a very light filter");
}


// ================================================================ headset spike rejection (no continuous smoothing)

// Mirrors the headset defaults of PoseSmoothingDeviceConfig: continuous filters OFF, spike rejection only.
static DeviceParams HeadsetSpikeParams() {
	DeviceParams d;
	d.enable = true;
	d.pos.filter = false;
	d.rot.filter = false;
	d.pos.outlierStrength = 0.8;
	d.rot.outlierStrength = 0.7;
	d.outlierPersistSec = 0.1;
	d.blendAfterLoss = false;
	d.maxPredictionSec = 0.0;
	d.maxAcceleration = 20.0;
	d.maxAngularAcceleration = 30.0;
	return d;
}

// Ordinary but lively head motion: lean 0.5 m/s, yaw up to 300 deg/s.
static Truth HeadWalk(double t) {
	const double u = t - 100.0;
	Truth tr;
	const double w = 2.0 * kPi * 0.4, A = 0.20;
	tr.pos = {A * std::sin(w * u), 1.7, 0.1 * std::sin(0.7 * w * u)};
	tr.vel = {A * w * std::cos(w * u), 0, 0.1 * 0.7 * w * std::cos(0.7 * w * u)};
	const double wr = 2.0 * kPi * 0.5, ya = Deg(95);
	tr.rot = FromAxisAngle({0, 1, 0}, ya * std::sin(wr * u));
	tr.angVel = {0, ya * wr * std::cos(wr * u), 0};
	return tr;
}

// Energetic head motion: 1.6 m/s translation and about 570 deg/s rotation.
static Truth HeadFast(double t) {
	const double u = t - 100.0;
	Truth tr;
	const double w = 2.0 * kPi * 1.0, A = 0.25;
	tr.pos = {A * std::sin(w * u), 1.7, 0};
	tr.vel = {A * w * std::cos(w * u), 0, 0};
	const double ya = Deg(90);
	tr.rot = FromAxisAngle({0, 1, 0}, ya * std::sin(w * u));
	tr.angVel = {0, ya * w * std::cos(w * u), 0};
	return tr;
}

static void TestHeadsetSpikeRejection() {
	Header("H1. headset: transient sideways jump (10 cm) followed by return is never published");
	struct Case { const char* name; double dtMs; bool moving; };
	const Case cases[] = {{"1 sample (2 ms), head still", 2, false}, {"12 ms (6 samples), head still", 12, false}, {"30 ms, head still", 30, false}, {"80 ms, head still", 80, false},
		{"2 ms, head moving", 2, true}, {"30 ms, head moving", 30, true}, {"80 ms, head moving", 80, true}};
	for (const Case& cs : cases) {
		PoseStabilizer st = Single(HeadsetSpikeParams(), DeviceHmd);
		const TruthFn fn = cs.moving ? TruthFn(HeadWalk) : TruthFn([](double) { return StaticTruth({0, 1.7, 0}); });
		Series s = Generate(fn, UniformTimes(3.0, 500), Noise(), 200);
		const size_t first = 750, count = (size_t)(cs.dtMs / 2.0);
		AddPositionOffset(s, first, count, {0.10, 0, 0});
		Result r = Run(st, DeviceHmd, s);
		const double worst = MaxOf(PosErr(r.out, s, first, first + count + 40)) * 100;
		bool exactAfter = true;
		for (size_t i = first + count + 1; i < s.raw.size(); i++) exactAfter &= SamePosition(r.out[i], s.raw[i]);
		std::printf("  %-34s leak into output: %.2f cm (raw error 10 cm); spikes rejected %u, relocations %u; exact raw afterwards: %s\n", cs.name, worst,
			r.stats.positionSpikesRejected, r.stats.positionRelocations, exactAfter ? "yes" : "NO");
		CHECK(worst < 1.6, "%s: spike leaked %.2f cm", cs.name, worst);
		CHECK(r.stats.positionSpikesRejected == 1 && r.stats.positionRelocations == 0, "%s: spike not classified as a rejected spike", cs.name);
		CHECK(exactAfter, "%s: after the spike the output must equal the raw pose exactly (nothing blended back)", cs.name);
	}

	Header("H2. headset: persistent relocation is accepted, in one step, after the confirmation time");
	{
		PoseStabilizer st = Single(HeadsetSpikeParams(), DeviceHmd);
		Series s = Generate([](double) { return StaticTruth({0, 1.7, 0}); }, UniformTimes(3.0, 500), Noise(), 201);
		const size_t at = 750;
		AddPositionOffset(s, at, s.raw.size() - at, {0.10, 0, 0});
		for (size_t i = at; i < s.raw.size(); i++) s.truth[i].pos.x += 0.10;
		Result r = Run(st, DeviceHmd, s);
		size_t adopt = 0;
		for (size_t i = at; i < s.raw.size(); i++) if (SamePosition(r.out[i], s.raw[i])) { adopt = i; break; }
		const double ms = (adopt - at) * 2.0;
		int bigSteps = 0;
		double maxStep = 0;
		for (size_t i = at - 3; i + 1 < s.raw.size(); i++) {
			const double d = std::fabs(r.out[i + 1].position.x - r.out[i].position.x);
			maxStep = std::max(maxStep, d);
			if (d > 0.02) bigSteps++;
		}
		bool exactAfter = true;
		for (size_t i = adopt; i < s.raw.size(); i++) exactAfter &= SamePosition(r.out[i], s.raw[i]);
		std::printf("  10 cm persistent move: accepted after %.0f ms (confirmation 100 ms), %d step(s) above 2 cm (largest %.1f cm), exact raw afterwards: %s\n", ms, bigSteps,
			maxStep * 100, exactAfter ? "yes" : "NO");
		CHECK(adopt > 0 && ms >= 100.0 && ms <= 130.0, "acceptance time %.0f ms outside [100,130]", ms);
		CHECK(bigSteps == 1 && maxStep > 0.09, "a relocation must be adopted in a single step, not blended");
		CHECK(exactAfter, "after acceptance the output must equal the raw pose");
		CHECK(r.stats.positionRelocations == 1, "relocations %u", r.stats.positionRelocations);
	}

	Header("H3/H4. headset: genuine fast head movement is untouched; with filters off every accepted sample is the raw sample (zero added latency)");
	for (int variant = 0; variant < 3; variant++) {
		PoseStabilizer st = Single(HeadsetSpikeParams(), DeviceHmd);
		const char* names[] = {"clean sensor", "noisy sensor (3 mm, 10 cm/s)", "noisy + 90 Hz stair-stepped"};
		Noise nz;
		if (variant) { nz.posSigma = 0.003; nz.velSigma = 0.10; nz.rotSigmaDeg = 0.15; }
		Series s = Generate(HeadFast, UniformTimes(5.0, 500), nz, 210 + variant);
		if (variant == 2) {
			Sample held = s.raw[0];
			double next = s.raw[0].time;
			for (size_t i = 0; i < s.raw.size(); i++) {
				if (s.raw[i].time >= next) { held = s.raw[i]; next += 1.0 / 90.0; }
				const double tt = s.raw[i].time;
				s.raw[i] = held;
				s.raw[i].time = tt;
			}
		}
		Result r = Run(st, DeviceHmd, s);
		bool posExact = true, velExact = true;
		double worstRot = 0;
		for (size_t i = 0; i < s.raw.size(); i++) {
			posExact &= SamePosition(r.out[i], s.raw[i]);
			velExact &= std::memcmp(&r.out[i].velocity, &s.raw[i].velocity, sizeof(Vec3)) == 0;
			worstRot = std::max(worstRot, AngleBetween(r.out[i].rotation, s.raw[i].rotation));
		}
		const int events = CountEvents(r, EvPositionSpikeHeld | EvRotationSpikeHeld | EvPositionRelocation | EvRotationRelocation | EvVelocityOverride | EvAngularVelocityOverride);
		std::printf("  %-30s peak 1.6 m/s, 570 deg/s: samples held/overridden %d; position identical to raw: %s; velocity identical: %s; rotation differs by %.1e rad\n", names[variant],
			events, posExact ? "yes" : "NO", velExact ? "yes" : "NO", worstRot);
		CHECK(events == 0, "%s: genuine head movement was flagged %d times", names[variant], events);
		CHECK(posExact && velExact, "%s: position/velocity must be passed through bit for bit", names[variant]);
		CHECK(worstRot < 1e-6, "%s: rotation must be passed through", names[variant]);
	}

	Header("H5. headset: position and rotation are rejected independently");
	{
		PoseStabilizer st = Single(HeadsetSpikeParams(), DeviceHmd);
		Series s = Generate(HeadWalk, UniformTimes(3.0, 500), Noise(), 220);
		AddPositionOffset(s, 750, 10, {0.10, 0, 0});  // position spike only
		Result r = Run(st, DeviceHmd, s);
		double rotDiff = 0;
		for (size_t i = 0; i < s.raw.size(); i++) rotDiff = std::max(rotDiff, AngleBetween(r.out[i].rotation, s.raw[i].rotation));
		CHECK(r.stats.positionSpikesRejected == 1 && r.stats.rotationSpikesRejected == 0, "position spike must not touch the rotation channel");
		CHECK(rotDiff < 1e-6, "rotation must stay the raw rotation during a position spike");
		std::printf("  position spike: rotation channel untouched (max difference %.1e rad), position spikes %u, rotation spikes %u\n", rotDiff, r.stats.positionSpikesRejected,
			r.stats.rotationSpikesRejected);

		PoseStabilizer st2 = Single(HeadsetSpikeParams(), DeviceHmd);
		Series s2 = Generate(HeadWalk, UniformTimes(3.0, 500), Noise(), 221);
		for (size_t i = 750; i < 760; i++) s2.raw[i].rotation = Normalize(Multiply(FromAxisAngle({0.2, 1, 0.1}, Deg(25)), s2.raw[i].rotation));  // rotation spike only
		Result r2 = Run(st2, DeviceHmd, s2);
		bool posExact = true;
		for (size_t i = 0; i < s2.raw.size(); i++) posExact &= SamePosition(r2.out[i], s2.raw[i]);
		const double rotWorst = MaxOf(RotErr(r2.out, s2, 750, 800)) * 180 / kPi;
		CHECK(r2.stats.rotationSpikesRejected == 1 && r2.stats.positionSpikesRejected == 0, "rotation spike must not touch the position channel");
		CHECK(posExact, "position must stay the raw position during a rotation spike");
		CHECK(rotWorst < 5.0, "rotation spike leaked %.2f deg", rotWorst);
		std::printf("  25 deg rotation spike: position channel untouched: %s; rotation error during spike %.2f deg; position spikes %u, rotation spikes %u\n", posExact ? "yes" : "NO", rotWorst,
			r2.stats.positionSpikesRejected, r2.stats.rotationSpikesRejected);
	}

	Header("H6. ROOT CAUSE regression: the old headset setting (strength 0.4) could not reject a 10 cm jump");
	{
		std::printf("  threshold floors: strength 0.4 -> %.1f cm, 0.7 -> %.1f cm, 0.8 -> %.1f cm, 0.9 -> %.1f cm (rotation 0.7 -> %.1f deg)\n", PositionOutlierFloor(0.4) * 100,
			PositionOutlierFloor(0.7) * 100, PositionOutlierFloor(0.8) * 100, PositionOutlierFloor(0.9) * 100, RotationOutlierFloor(0.7) * 180 / kPi);
		CHECK(std::fabs(PositionOutlierFloor(0.4) - 0.1194) < 0.0005, "0.4 floor");
		CHECK(std::fabs(PositionOutlierFloor(0.8) - 0.0476) < 0.0005, "0.8 floor");
		CHECK(std::fabs(RotationOutlierFloor(0.7) * 180 / kPi - 7.98) < 0.05, "rotation 0.7 floor");
		for (double strength : {0.4, 0.8}) {
			DeviceParams p = HeadsetSpikeParams();
			p.pos.outlierStrength = strength;
			PoseStabilizer st = Single(p, DeviceHmd);
			Series s = Generate([](double) { return StaticTruth({0, 1.7, 0}); }, UniformTimes(3.0, 500), Noise(), 230);
			AddPositionOffset(s, 750, 6, {0.10, 0, 0});
			Result r = Run(st, DeviceHmd, s);
			const double worst = MaxOf(PosErr(r.out, s, 750, 800)) * 100;
			std::printf("  strength %.1f: 10 cm / 12 ms spike -> output error %.1f cm\n", strength, worst);
			if (strength < 0.5) {
				CHECK(worst > 9.0, "documented defect: the old threshold passes a 10 cm spike");
			} else {
				CHECK(worst < 1.0, "new default must reject it");
			}
		}
	}

	Header("H7. continuous filtering is NOT required for rejection: same result with the low-pass filters on or off");
	for (int filters = 0; filters < 2; filters++) {
		DeviceParams p = HeadsetSpikeParams();
		p.pos.filter = p.rot.filter = filters == 1;
		PoseStabilizer st = Single(p, DeviceHmd);
		Series s = Generate([](double) { return StaticTruth({0, 1.7, 0}); }, UniformTimes(3.0, 500), Noise(), 231);
		AddPositionOffset(s, 750, 6, {0.10, 0, 0});
		for (size_t i = 900; i < 906; i++) s.raw[i].rotation = Normalize(Multiply(FromAxisAngle({0, 1, 0}, Deg(25)), s.raw[i].rotation));
		Result r = Run(st, DeviceHmd, s);
		const double worstPos = MaxOf(PosErr(r.out, s, 750, 800)) * 100;
		const double worstRot = MaxOf(RotErr(r.out, s, 900, 950)) * 180 / kPi;
		std::printf("  filterPosition/filterRotation %s: position leak %.2f cm, rotation leak %.2f deg, rejected %u+%u\n", filters ? "ON " : "OFF", worstPos, worstRot,
			r.stats.positionSpikesRejected, r.stats.rotationSpikesRejected);
		CHECK(worstPos < 1.0 && worstRot < 2.0, "rejection must work with filters %s", filters ? "on" : "off");
		CHECK(r.stats.positionSpikesRejected == 1 && r.stats.rotationSpikesRejected == 1, "spikes must be rejected with filters %s", filters ? "on" : "off");
	}

	Header("H8. headset: a velocity glitch accompanying the position spike does not reach SteamVR (it would be extrapolated)");
	for (int validate = 0; validate < 2; validate++) {
		DeviceParams p = HeadsetSpikeParams();
		p.validateVelocity = validate == 1;
		PoseStabilizer st = Single(p, DeviceHmd);
		Series s = Generate([](double) { return StaticTruth({0, 1.7, 0}); }, UniformTimes(3.0, 500), Noise(), 232);
		for (size_t i = 750; i < 760; i++) s.raw[i].velocity = {6.0, 0, 0};  // velocity glitch only, position is fine
		Result r = Run(st, DeviceHmd, s);
		double maxV = 0;
		for (size_t i = 750; i < 800; i++) maxV = std::max(maxV, Length(r.out[i].velocity));
		std::printf("  velocity validation %s: published velocity peak %.2f m/s (raw glitch 6 m/s); overrides %u\n", validate ? "ON " : "OFF", maxV, r.stats.velocityOverrides);
		if (validate) CHECK(maxV < 0.5 && r.stats.velocityOverrides >= 1, "velocity glitch reached SteamVR");
		else CHECK(maxV > 5.0, "control: without validation the glitch is published");
	}

	Header("H9. headset: degraded device velocity (zero) does not cause false rejection of fast head movement");
	{
		PoseStabilizer st = Single(HeadsetSpikeParams(), DeviceHmd);
		Series s = Generate(HeadFast, UniformTimes(5.0, 500), Noise(), 233);
		for (auto& sm : s.raw) { sm.velocity = {}; sm.angularVelocity = {}; }
		Result r = Run(st, DeviceHmd, s);
		const int held = CountEvents(r, EvPositionSpikeHeld | EvRotationSpikeHeld);
		std::printf("  zero velocity reported, 1.6 m/s / 570 deg/s head motion: %d samples held out\n", held);
		CHECK(held == 0, "velocity-less fast head motion was flagged %d times", held);
	}
}

// ================================================================ controllers

static void TestControllerBehaviours() {
	Header("C1. controller: jitter reduction during slow aiming movement");
	{
		auto aim = [](double t) {
			Truth tr;
			const double u = t - 100.0;
			tr.pos = {0.10 * u, 1.3, -0.3};
			tr.vel = {0.10, 0, 0};
			tr.rot = FromAxisAngle({0, 1, 0}, Deg(6) * u);
			tr.angVel = {0, Deg(6), 0};
			return tr;
		};
		Noise nz;
		nz.posSigma = 0.001;
		nz.rotSigmaDeg = 0.2;
		DeviceParams p = ControllerParams();
		p.pos.minCutoffHz = 1.5; p.pos.beta = 50; p.rot.minCutoffHz = 2.0; p.rot.beta = 5; p.pos.outlierStrength = p.rot.outlierStrength = 0.7;
		PoseStabilizer st = Single(p);
		Series s = Generate(aim, UniformTimes(5.0, 500), nz, 240);
		Result r = Run(st, DeviceRightController, s);
		// jitter = RMS of the second difference (removes the smooth motion), in mm and deg
		auto second = [&](auto get) {
			std::vector<double> v;
			for (size_t i = 250; i + 2 < s.raw.size(); i++) v.push_back(get(i) - 2 * get(i + 1) + get(i + 2));
			return Rms(v);
		};
		const double rawP = second([&](size_t i) { return s.raw[i].position.x; }), outP = second([&](size_t i) { return r.out[i].position.x; });
		const double rawA = second([&](size_t i) { return 2 * std::asin(s.raw[i].rotation.y) * 180 / kPi; }), outA = second([&](size_t i) { return 2 * std::asin(r.out[i].rotation.y) * 180 / kPi; });
		const double lag = EffectivePositionLagMs(r.out, aim, s, 300, s.raw.size());
		std::printf("  slow aim (10 cm/s, 6 deg/s): position jitter x%.1f, rotation jitter x%.1f, effective lag %.1f ms\n", rawP / outP, rawA / outA, lag);
		CHECK(rawP / outP > 2.5 && rawA / outA > 2.5, "moving jitter not reduced");
		CHECK(r.stats.positionSpikesRejected == 0 && r.stats.rotationSpikesRejected == 0, "false outlier in slow movement");
	}

	Header("C2. controller: after a rejected spike during motion the output does not snap to catch up");
	{
		PoseStabilizer st = Single(ControllerParams());
		auto fn = [](double t) { Truth tr; tr.pos = {1.0 * (t - 100.0), 1.2, 0}; tr.vel = {1.0, 0, 0}; return tr; };
		Series s = Generate(fn, UniformTimes(3.0, 500), Noise(), 241);
		AddPositionOffset(s, 750, 12, {0.15, 0.05, 0});
		Result r = Run(st, DeviceRightController, s);
		double worstStep = 0;
		for (size_t i = 740; i < 830; i++) worstStep = std::max(worstStep, Length({r.out[i + 1].position.x - r.out[i].position.x, r.out[i + 1].position.y - r.out[i].position.y, r.out[i + 1].position.z - r.out[i].position.z}));
		const double leak = MaxOf(PosErr(r.out, s, 750, 830)) * 100;
		std::printf("  1 m/s motion, 15 cm / 24 ms spike: worst step %.1f mm/tick (true motion 2 mm/tick), worst error vs truth %.1f cm\n", worstStep * 1000, leak);
		CHECK(worstStep < 0.006, "snap after the spike: %.1f mm/tick", worstStep * 1000);
		CHECK(leak < 2.5, "spike leaked into controller output (%.1f cm)", leak);
		CHECK(r.stats.positionSpikesRejected == 1, "spike not rejected");
	}

	Header("C3. controller: velocity validation (SteamVR extrapolates published poses with the published velocity)");
	{
		for (int validate = 0; validate < 2; validate++) {
			DeviceParams p = ControllerParams();
			p.validateVelocity = validate == 1;
			p.filterVelocity = false;  // show the effect without the smoothing that would hide a short glitch
			PoseStabilizer st = Single(p);
			Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(3.0, 500), Noise(), 242);
			for (size_t i = 750; i < 758; i++) s.raw[i].velocity = {0, 0, -8.0};
			Result r = Run(st, DeviceRightController, s);
			double maxV = 0;
			for (size_t i = 750; i < 800; i++) maxV = std::max(maxV, Length(r.out[i].velocity));
			// what SteamVR would draw 30 ms ahead
			std::printf("  validation %s: published velocity peak %.2f m/s -> SteamVR 30 ms extrapolation error %.1f cm (position itself is steady)\n", validate ? "ON " : "OFF", maxV, maxV * 0.03 * 100);
			if (validate) CHECK(maxV < 0.5, "velocity glitch published");
			else CHECK(maxV > 5.0, "control case");
		}
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(HandMotion, UniformTimes(4.0, 500), Noise(), 243);
		Result r = Run(st, DeviceRightController, s);
		std::printf("  genuine fast motion: velocity overrides %u / %u (must be 0)\n", r.stats.velocityOverrides, r.stats.angularVelocityOverrides);
		CHECK(r.stats.velocityOverrides == 0 && r.stats.angularVelocityOverrides == 0, "false velocity override in genuine motion");
	}

	Header("C4. controller: published velocity and rotation are consistent with each other");
	{
		auto fn = [](double t) {
			Truth tr;
			const double u = t - 100.0;
			tr.pos = {0.8 * u, 1.2, 0};
			tr.vel = {0.8, 0, 0};
			tr.rot = FromAxisAngle({0, 1, 0}, Deg(40) * u);
			tr.angVel = {0, Deg(40), 0};
			return tr;
		};
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(fn, UniformTimes(4.0, 500), Noise(), 244);
		Result r = Run(st, DeviceRightController, s);
		std::vector<double> dv, dw;
		for (size_t i = 500; i + 25 < s.raw.size(); i += 5) {
			const double dt = s.raw[i + 25].time - s.raw[i].time;
			const double vFd = (r.out[i + 25].position.x - r.out[i].position.x) / dt;
			dv.push_back(std::fabs(vFd - r.out[i + 12].velocity.x));
			const Vec3 rv = {0, 0, 0};
			(void)rv;
			const double angFd = AngleBetween(r.out[i + 25].rotation, r.out[i].rotation) / dt;
			dw.push_back(std::fabs(angFd - Length(r.out[i + 12].angularVelocity)));
		}
		double mv = 0, mw = 0;
		for (double x : dv) mv += x;
		for (double x : dw) mw += x;
		mv /= dv.size();
		mw /= dw.size();
		std::printf("  published velocity vs finite difference of published position: mean difference %.3f m/s (at 0.8 m/s); angular: %.3f rad/s (at 0.70 rad/s)\n", mv, mw);
		CHECK(mv < 0.05, "linear velocity inconsistent with published motion");
		CHECK(mw < 0.05, "angular velocity inconsistent with published rotation");
	}

	Header("C5. controller: degraded velocity (zero) and a 6 m/s whip do not cause false holds (strength 0.7)");
	{
		auto whip = [](double t) {
			Truth tr;
			const double w = 2.0 * kPi * 2.0, A = 0.48;  // 6 m/s peak
			tr.pos = {A * std::sin(w * t), 1.2, 0};
			tr.vel = {A * w * std::cos(w * t), 0, 0};
			return tr;
		};
		for (int zeroVel = 0; zeroVel < 2; zeroVel++) {
			PoseStabilizer st = Single(ControllerParams());
			Series s = Generate(whip, UniformTimes(4.0, 500), Noise(), 245 + zeroVel);
			if (zeroVel) for (auto& sm : s.raw) { sm.velocity = {}; sm.angularVelocity = {}; }
			Result r = Run(st, DeviceRightController, s);
			const int held = CountEvents(r, EvPositionSpikeHeld);
			std::printf("  6 m/s whip, velocity %s: %d samples held, effective lag %.1f ms\n", zeroVel ? "reported as ZERO" : "accurate", held, EffectivePositionLagMs(r.out, whip, s, 300, s.raw.size()));
			CHECK(held == 0, "whip flagged %d times", held);
		}
	}

	Header("C6. controller: duplicate and backwards timestamps are counted and never freeze or corrupt the output");
	{
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate([](double t) { Truth tr; tr.pos = {0.5 * (t - 100.0), 1.2, 0}; tr.vel = {0.5, 0, 0}; return tr; }, UniformTimes(3.0, 500), Noise(), 246);
		Result r;
		for (size_t i = 0; i < s.raw.size(); i++) {
			Sample sm = s.raw[i];
			if (i % 50 == 25 && i > 100) sm.time = s.raw[i - 1].time;          // duplicate
			if (i % 120 == 60 && i > 100) sm.time = s.raw[i].time - 0.005;      // 5 ms backwards
			Output o;
			st.Update(DeviceRightController, sm, o);
			r.out.push_back(o);
		}
		const Stats stt = st.GetStats(DeviceRightController);
		const double worst = MaxOf(PosErr(r.out, s, 200, s.raw.size())) * 100;
		std::printf("  duplicates %u, backwards %u; worst error vs truth %.2f cm\n", stt.duplicateTimestamps, stt.outOfOrderTimestamps, worst);
		CHECK(stt.duplicateTimestamps > 5 && stt.outOfOrderTimestamps > 5, "timestamp anomalies not counted");
		CHECK(worst < 1.5, "timestamp anomalies disturbed the output (%.2f cm)", worst);
	}
}

// ================================================================ common-mode: transient vs persistent

static void TestCommonModeTransient() {
	Header("M1. HMD + both controllers jump together (rigid transform, 10 cm + 10 deg) for 30 ms and return: nothing reaches the output");
	for (int persistent = 0; persistent < 2; persistent++) {
		PoseStabilizer st = MakeStabilizer(HeadsetSpikeParams(), ControllerParams(), ControllerParams(), true);
		auto times = UniformTimes(3.0, 500);
		const Vec3 hmdP = {0, 1.7, 0}, lP = {-0.25, 1.3, -0.35}, rP = {0.25, 1.3, -0.35};
		Series sh = Generate([&](double) { return StaticTruth(hmdP); }, times, Noise(), 250);
		Series sl = Generate([&](double) { return StaticTruth(lP); }, times, Noise(), 251);
		Series sr = Generate([&](double) { return StaticTruth(rP); }, times, Noise(), 252);
		const Rigid w = {FromAxisAngle({0, 1, 0}, Deg(10)), {0.10, 0.0, 0.0}};
		const size_t at = 750, len = persistent ? times.size() - at : 15;
		auto apply = [&](Series& s) {
			for (size_t i = at; i < at + len && i < s.raw.size(); i++) {
				const Vec3 rp = Rotate(w.rotation, s.raw[i].position);
				s.raw[i].position = {rp.x + w.translation.x, rp.y + w.translation.y, rp.z + w.translation.z};
				s.raw[i].rotation = Normalize(Multiply(w.rotation, s.raw[i].rotation));
				if (persistent) {
					const Vec3 tp = Rotate(w.rotation, s.truth[i].pos);
					s.truth[i].pos = {tp.x + w.translation.x, tp.y + w.translation.y, tp.z + w.translation.z};
					s.truth[i].rot = Normalize(Multiply(w.rotation, s.truth[i].rot));
				}
			}
		};
		apply(sh); apply(sl); apply(sr);
		std::vector<Output> oh, ol, orr;
		for (size_t i = 0; i < times.size(); i++) {
			Output a, b, c;
			st.Update(DeviceHmd, sh.raw[i], a);
			st.Update(DeviceLeftController, sl.raw[i], b);
			st.Update(DeviceRightController, sr.raw[i], c);
			oh.push_back(a); ol.push_back(b); orr.push_back(c);
		}
		Result rh{oh, st.GetStats(DeviceHmd)}, rl{ol, st.GetStats(DeviceLeftController)}, rr{orr, st.GetStats(DeviceRightController)};
		double worstH = 0, worstL = 0, worstR = 0, worstRel = 0;
		const size_t endCheck = persistent ? at + 15 : times.size();   // transient: check the whole run
		for (size_t i = at - 2; i < endCheck; i++) {
			worstH = std::max(worstH, Length({oh[i].position.x - sh.truth[i].pos.x, oh[i].position.y - sh.truth[i].pos.y, oh[i].position.z - sh.truth[i].pos.z}));
			worstL = std::max(worstL, Length({ol[i].position.x - sl.truth[i].pos.x, ol[i].position.y - sl.truth[i].pos.y, ol[i].position.z - sl.truth[i].pos.z}));
			worstR = std::max(worstR, Length({orr[i].position.x - sr.truth[i].pos.x, orr[i].position.y - sr.truth[i].pos.y, orr[i].position.z - sr.truth[i].pos.z}));
		}
		for (size_t i = at - 2; i < times.size(); i++) {
			const Vec3 d = {ol[i].position.x - oh[i].position.x, ol[i].position.y - oh[i].position.y, ol[i].position.z - oh[i].position.z};
			const Vec3 rel = Rotate(Conjugate(oh[i].rotation), d);
			const Vec3 exp = {lP.x - hmdP.x, lP.y - hmdP.y, lP.z - hmdP.z};
			worstRel = std::max(worstRel, Length({rel.x - exp.x, rel.y - exp.y, rel.z - exp.z}));
		}
		const Stats hs = st.GetStats(DeviceHmd);
		if (!persistent) {
			std::printf("  TRANSIENT (30 ms): output error vs truth: HMD %.2f cm, left %.2f cm, right %.2f cm; HMD-left relative error %.1f mm; common-mode accepted %u, controller holds %u/%u\n",
				worstH * 100, worstL * 100, worstR * 100, worstRel * 1000, hs.commonModeEvents, rl.stats.commonModeHolds, rr.stats.commonModeHolds);
			CHECK(worstH < 0.012 && worstL < 0.012 && worstR < 0.012, "transient common-mode glitch leaked (%.2f/%.2f/%.2f cm)", worstH * 100, worstL * 100, worstR * 100);
			CHECK(worstRel < 0.006, "devices diverged from each other during the transient (%.1f mm)", worstRel * 1000);
			CHECK(hs.commonModeEvents == 0, "a transient glitch must not be accepted as a tracking-space change");
			CHECK(rl.stats.commonModeHolds > 0 && rr.stats.commonModeHolds > 0, "controllers that moved with the headset must have been held");
		} else {
			size_t adopt = 0;
			for (size_t i = at; i < times.size(); i++) if (Length({oh[i].position.x - sh.truth[i].pos.x, oh[i].position.y - sh.truth[i].pos.y, oh[i].position.z - sh.truth[i].pos.z}) < 0.005) { adopt = i; break; }
			std::printf("  PERSISTENT: accepted by all devices after %.0f ms (headset confirmation 100 ms); HMD-left relative error %.1f mm throughout; common-mode events %u\n", (adopt - at) * 2.0,
				worstRel * 1000, hs.commonModeEvents);
			CHECK(adopt > 0 && (adopt - at) * 2.0 >= 100.0 && (adopt - at) * 2.0 <= 140.0, "persistent shift accepted at the wrong time");
			CHECK(worstRel < 0.006, "devices diverged while adopting the new tracking space (%.1f mm)", worstRel * 1000);
			CHECK(hs.commonModeEvents == 1, "tracking-space change not accepted exactly once");
			CHECK(Length({orr.back().position.x - sr.truth.back().pos.x, orr.back().position.y - sr.truth.back().pos.y, orr.back().position.z - sr.truth.back().pos.z}) < 0.005, "controller did not follow the new space");
		}
	}

	Header("M2. only the headset glitches (controllers fine): headset spike rejected, controllers unaffected; only a controller glitches: headset unaffected");
	{
		PoseStabilizer st = MakeStabilizer(HeadsetSpikeParams(), ControllerParams(), ControllerParams(), true);
		auto times = UniformTimes(3.0, 500);
		Series sh = Generate([](double) { return StaticTruth({0, 1.7, 0}); }, times, Noise(), 253);
		Series sl = Generate([](double) { return StaticTruth({-0.25, 1.3, -0.35}); }, times, Noise(), 254);
		Series sr = Generate([](double) { return StaticTruth({0.25, 1.3, -0.35}); }, times, Noise(), 255);
		AddPositionOffset(sh, 750, 10, {0.10, 0, 0});    // headset only
		AddPositionOffset(sr, 1100, 10, {0.12, 0.05, 0}); // right controller only
		std::vector<Output> oh, ol, orr;
		for (size_t i = 0; i < times.size(); i++) {
			Output a, b, c;
			st.Update(DeviceHmd, sh.raw[i], a); st.Update(DeviceLeftController, sl.raw[i], b); st.Update(DeviceRightController, sr.raw[i], c);
			oh.push_back(a); ol.push_back(b); orr.push_back(c);
		}
		Result rh{oh, {}}, rl{ol, {}}, rr{orr, {}};
		const double hLeak = MaxOf(PosErr(rh.out, sh, 740, 800)) * 100, rLeak = MaxOf(PosErr(rr.out, sr, 1090, 1150)) * 100;
		double lDev = 0, hDev = 0;
		for (size_t i = 0; i < times.size(); i++) lDev = std::max(lDev, Length({ol[i].position.x - sl.raw[i].position.x, ol[i].position.y - sl.raw[i].position.y, ol[i].position.z - sl.raw[i].position.z}));
		for (size_t i = 1050; i < 1200; i++) hDev = std::max(hDev, Length({oh[i].position.x - sh.raw[i].position.x, oh[i].position.y - sh.raw[i].position.y, oh[i].position.z - sh.raw[i].position.z}));
		std::printf("  headset glitch: headset leak %.2f cm, left controller moved %.2f mm from its own raw (filtering only); controller glitch: right leak %.2f cm, headset exact raw: %s, common-mode events %u\n",
			hLeak, lDev * 1000, rLeak, hDev == 0 ? "yes" : "NO", st.GetStats(DeviceHmd).commonModeEvents);
		CHECK(hLeak < 1.0 && rLeak < 2.0, "isolated glitches leaked");
		CHECK(hDev == 0, "a controller glitch must not disturb the headset");
		CHECK(st.GetStats(DeviceHmd).commonModeEvents == 0, "isolated glitches are not tracking-space changes");
	}
}

// ================================================================ diagnostics

struct PipelineOut {
	std::vector<PoseDiag::Frame> frames;
};

// Builds frames the way the driver bridge does: raw sample, stabilizer output (or raw), published pose.
static PoseDiag::Frame MakeFrame(const Sample& s, const Output* o, uint32_t status, double clockMs) {
	PoseDiag::Frame f;
	f.time = s.time;
	f.clockMs = clockMs;
	f.pvrNow = s.time;
	f.statusFlags = status;
	f.rawPos = s.position; f.rawRot = s.rotation; f.rawVel = s.velocity; f.rawAng = s.angularVelocity;
	const Output pub = o ? *o : Output{s.position, s.rotation, s.velocity, s.angularVelocity};
	if (o) { f.flags |= PoseDiag::FlagStabilized; f.events = o->events; f.posInnovation = o->positionInnovation; f.posThreshold = o->positionThreshold; }
	f.stabPos = pub.position; f.stabRot = pub.rotation; f.stabVel = pub.velocity; f.stabAng = pub.angularVelocity;
	f.pubPos = pub.position; f.pubRot = pub.rotation; f.pubVel = pub.velocity; f.pubAng = pub.angularVelocity;
	f.flags |= PoseDiag::FlagPublished | PoseDiag::FlagPoseValid;
	return f;
}

static void TestDiagnostics() {
	Header("D1. diagnostics, smoothing OFF (baseline): a raw glitch is detected, captured with context, and shows up in the published pose");
	{
		PoseDiag::Diagnostics dg;
		PoseDiag::Config cfg;
		dg.Configure(cfg);
		Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(4.0, 500), Noise(), 260);
		AddPositionOffset(s, 1000, 6, {0.10, 0, 0});
		for (size_t i = 0; i < s.raw.size(); i++) dg.Record(DeviceRightController, MakeFrame(s.raw[i], nullptr, 3, i * 2.0));
		PoseDiag::Event e;
		const bool got = dg.TryPopEvent(e);
		CHECK(got, "no event captured for a 10 cm raw glitch");
		if (got) {
			const double preMs = (e.frames[e.triggerIndex].clockMs - e.frames.front().clockMs), postMs = e.frames.back().clockMs - e.frames[e.triggerIndex].clockMs;
			std::printf("  captured: triggers %s; %zu frames, %.0f ms before and %.0f ms after the trigger; summary: %s\n", PoseDiag::DescribeTriggers(e.triggers).c_str(), e.frames.size(), preMs, postMs,
				PoseDiag::EventSummaryLine(e, "rightController").c_str());
			CHECK((e.triggers & PoseDiag::TrigRawJump) && (e.triggers & PoseDiag::TrigPublishedJump), "both raw and published jump expected with smoothing off");
			CHECK(preMs >= 390 && preMs <= 410 && postMs >= 290, "capture window wrong (%.0f / %.0f ms)", preMs, postMs);
			CHECK(std::fabs(e.frames[e.triggerIndex].rawPos.x - s.raw[1000].position.x) < 1e-9, "trigger index must point at the first glitch sample");
			const std::string csv = PoseDiag::EventToCsv(e, "rightController");
			size_t lines = std::count(csv.begin(), csv.end(), '\n');
			CHECK(lines == e.frames.size() + 5, "csv has %zu lines for %zu frames", lines, e.frames.size());
			CHECK(csv.find("raw_px") != std::string::npos && csv.find("pub_px") != std::string::npos && csv.find("status") != std::string::npos, "csv header incomplete");
		}
		PoseDiag::Counters c = dg.GetCounters(DeviceRightController);
		CHECK(c.maxRawPosInnovationM > 0.09, "max raw innovation %.3f", c.maxRawPosInnovationM);
	}
	Header("D2. diagnostics, smoothing ON: same glitch, but the PUBLISHED pose stays clean, which is what separates 'raw input' from 'stabilizer' as the cause");
	{
		PoseDiag::Diagnostics dg;
		dg.Configure(PoseDiag::Config());
		PoseStabilizer st = Single(HeadsetSpikeParams(), DeviceHmd);
		Series s = Generate([](double) { return StaticTruth({0, 1.7, 0}); }, UniformTimes(4.0, 500), Noise(), 261);
		AddPositionOffset(s, 1000, 6, {0.10, 0, 0});
		for (size_t i = 0; i < s.raw.size(); i++) {
			Output o;
			st.Update(DeviceHmd, s.raw[i], o);
			dg.Record(DeviceHmd, MakeFrame(s.raw[i], &o, 3, i * 2.0));
		}
		PoseDiag::Event e;
		const bool got = dg.TryPopEvent(e);
		CHECK(got, "no event");
		if (got) {
			const std::string summary = PoseDiag::EventSummaryLine(e, "hmd");
			std::printf("  triggers %s; summary: %s\n", PoseDiag::DescribeTriggers(e.triggers).c_str(), summary.c_str());
			CHECK((e.triggers & PoseDiag::TrigRawJump) && (e.triggers & PoseDiag::TrigStabilizerEvent), "raw jump + stabilizer event expected");
			CHECK(!(e.triggers & PoseDiag::TrigPublishedJump), "the published pose must not show the glitch");
			CHECK(summary.find("PosSpikeHeld") != std::string::npos && summary.find("PosSpikeRejected") != std::string::npos, "stabilizer events missing in summary");
		}
	}
	Header("D3. diagnostics: status-flag statistics, validity-change trigger, rest velocity noise, timestamp statistics");
	{
		PoseDiag::Diagnostics dg;
		dg.Configure(PoseDiag::Config());
		Noise nz;
		nz.velSigma = 0.05;
		Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(3.0, 500), nz, 262);
		for (size_t i = 0; i < s.raw.size(); i++) {
			uint32_t status = 3;
			if (i >= 800 && i < 850) status = 1;                      // position tracking lost, orientation fine
			Sample sm = s.raw[i];
			if (i == 300) sm.time = s.raw[i - 1].time;                // duplicate
			if (i == 400) sm.time = s.raw[i - 1].time - 0.004;        // backwards
			dg.Record(DeviceLeftController, MakeFrame(sm, nullptr, status, i * 2.0));
		}
		const PoseDiag::Counters c = dg.GetCounters(DeviceLeftController);
		const double restRms = std::sqrt(c.restRawVelSumSq / std::max<uint64_t>(1, c.restSamples));
		std::printf("  %s\n", dg.DescribeCounters(DeviceLeftController).c_str());
		CHECK(c.positionClearWhileOrientationTracked == 50 && c.orientationClear == 0, "status counters: %llu / %llu", (unsigned long long)c.positionClearWhileOrientationTracked, (unsigned long long)c.orientationClear);
		CHECK(c.triggerCounts[3] >= 2, "validity change not triggered (%llu)", (unsigned long long)c.triggerCounts[3]);
		CHECK(c.duplicateTimestamps >= 1 && c.nonMonotonicTimestamps >= 1, "timestamp counters");
		CHECK(restRms > 0.07 && restRms < 0.10, "rest velocity noise %.3f m/s should be about 0.05*sqrt(3) = 0.087", restRms);
	}
	Header("D4. diagnostics: cooldown merges repeated glitches into one event, the session cap is honoured, nothing is captured when disabled");
	{
		PoseDiag::Diagnostics dg;
		PoseDiag::Config cfg;
		cfg.maxEvents = 2;
		dg.Configure(cfg);
		Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(12.0, 500), Noise(), 263);
		for (size_t g = 0; g < 8; g++) AddPositionOffset(s, 500 + g * 500, 3, {0.10, 0, 0});  // a glitch every second
		for (size_t i = 0; i < s.raw.size(); i++) dg.Record(DeviceRightController, MakeFrame(s.raw[i], nullptr, 3, i * 2.0));
		PoseDiag::Event e;
		int events = 0;
		while (dg.TryPopEvent(e)) events++;
		const PoseDiag::Counters c = dg.GetCounters(DeviceRightController);
		std::printf("  8 glitches, cap 2: %d captured, %llu suppressed\n", events, (unsigned long long)c.eventsSuppressed);
		CHECK(events == 2 && c.eventsSuppressed >= 5, "cap not honoured");
		PoseDiag::Diagnostics off;
		PoseDiag::Config offCfg;
		offCfg.enable = false;
		off.Configure(offCfg);
		for (size_t i = 0; i < s.raw.size(); i++) off.Record(DeviceRightController, MakeFrame(s.raw[i], nullptr, 3, i * 2.0));
		CHECK(!off.TryPopEvent(e) && off.GetCounters(DeviceRightController).frames == 0, "disabled diagnostics must record nothing");
	}
	Header("D5. diagnostics: the writer thread saves CSV files asynchronously");
	{
		namespace fs = std::filesystem;
		const fs::path dir = fs::temp_directory_path() / ("posediag-" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count()));
		PoseDiag::Diagnostics dg;
		dg.Configure(PoseDiag::Config());
		dg.Start(dir.string());
		Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(6.0, 500), Noise(), 264);
		AddPositionOffset(s, 800, 5, {0.10, 0, 0});
		AddPositionOffset(s, 2000, 5, {0.12, 0, 0});
		for (size_t i = 0; i < s.raw.size(); i++) dg.Record(DeviceRightController, MakeFrame(s.raw[i], nullptr, 3, i * 2.0));
		dg.Stop();
		int csvFiles = 0;
		bool summaryOk = false;
		std::error_code ec;
		for (auto& p : fs::directory_iterator(dir, ec)) {
			const std::string name = p.path().filename().string();
			if (name.rfind("event-", 0) == 0) csvFiles++;
			if (name == "summary.csv") {
				std::ifstream in(p.path());
				std::string line; int n = 0;
				while (std::getline(in, line)) n++;
				summaryOk = n == 3;  // header + 2 events
			}
		}
		std::printf("  event files written: %d (FilesWritten %d), summary.csv has header + 2 rows: %s, directory %s\n", csvFiles, dg.FilesWritten(), summaryOk ? "yes" : "NO", dir.string().c_str());
		CHECK(csvFiles == 2 && dg.FilesWritten() == 2 && summaryOk, "writer output wrong");
		fs::remove_all(dir, ec);
	}
	Header("D6. cost of the always-on parts (informational; the tracking thread has a 2 ms budget)");
	{
		PoseDiag::Diagnostics dg;
		dg.Configure(PoseDiag::Config());
		PoseStabilizer st = Single(ControllerParams());
		Series s = Generate(HandMotion, UniformTimes(20.0, 500), Noise(), 265);
		std::vector<PoseDiag::Frame> frames;
		std::vector<Output> outs(s.raw.size());
		const auto t0 = std::chrono::steady_clock::now();
		for (size_t i = 0; i < s.raw.size(); i++) st.Update(DeviceRightController, s.raw[i], outs[i]);
		const auto t1 = std::chrono::steady_clock::now();
		for (size_t i = 0; i < s.raw.size(); i++) frames.push_back(MakeFrame(s.raw[i], &outs[i], 3, i * 2.0));
		const auto t2 = std::chrono::steady_clock::now();
		for (size_t i = 0; i < frames.size(); i++) dg.Record(DeviceRightController, frames[i]);
		const auto t3 = std::chrono::steady_clock::now();
		const double n = (double)s.raw.size();
		const double stabUs = std::chrono::duration<double, std::micro>(t1 - t0).count() / n, recUs = std::chrono::duration<double, std::micro>(t3 - t2).count() / n;
		std::printf("  stabilizer Update: %.2f us/sample, diagnostics Record: %.2f us/sample (%.2f%% of a 2 ms tick for three devices)\n", stabUs, recUs, 3.0 * (stabUs + recUs) / 2000.0 * 100.0);
		CHECK(stabUs + recUs < 100.0, "per-sample cost too high");
	}
}


static void TestPerChannelClocks() {
	Header("R1. regression: a held position channel keeps predicting from ITS OWN last accepted sample (rotation updates must not refresh its clock)");
	// Fast straight motion at 2.5 m/s with a rotation that keeps updating, and a 15 cm / 40 ms position spike. With a shared clock the
	// position prediction stops advancing while the spike is held, so the genuine return of the signal (4 m... 10 cm ahead of a stale
	// prediction) is judged a NEW outlier, held again, and finally accepted as a "relocation" jump.
	PoseStabilizer st = Single(ControllerParams());
	auto fn = [](double t) {
		Truth tr;
		const double u = t - 100.0;
		tr.pos = {2.5 * u, 1.2, 0};
		tr.vel = {2.5, 0, 0};
		tr.rot = FromAxisAngle({0, 1, 0}, Deg(30) * u);
		tr.angVel = {0, Deg(30), 0};
		return tr;
	};
	Series s = Generate(fn, UniformTimes(2.0, 500), Noise(), 270);
	AddPositionOffset(s, 500, 20, {0, 0.15, 0});
	Result r = Run(st, DeviceRightController, s);
	int heldAfter = 0;
	for (size_t i = 525; i < s.raw.size(); i++) if (r.out[i].events & (EvPositionSpikeHeld | EvPositionRelocation)) heldAfter++;
	const double leak = MaxOf(PosErr(r.out, s, 500, 700)) * 100;
	std::printf("  2.5 m/s, 15 cm / 40 ms spike: spikes rejected %u, relocations %u, samples wrongly held after the spike %d, worst error %.1f cm\n", r.stats.positionSpikesRejected,
		r.stats.positionRelocations, heldAfter, leak);
	CHECK(r.stats.positionSpikesRejected == 1 && r.stats.positionRelocations == 0, "the return of the signal was mistaken for a new outlier / relocation");
	CHECK(heldAfter == 0, "%d samples wrongly held after the spike had ended", heldAfter);
	CHECK(leak < 4.0, "worst error %.1f cm", leak);
}


// ================================================================ the four GUI combinations at the stabilizer level

static void TestControllerCombinations() {
	Header("G1. the four controller combinations (steadiness x glitch rejection) behave as the GUI promises");
	struct Combo { const char* name; bool enable; bool filter; bool rejection; };
	const Combo combos[] = {
		{"Off + rejection OFF  (device disabled)", false, false, false},
		{"Off + rejection ON   (spike rejection only)", true, false, true},
		{"Medium + rejection OFF (smoothing only)", true, true, false},
		{"Medium + rejection ON  (both)", true, true, true},
	};
	for (const Combo& cb : combos) {
		DeviceParams p = ControllerParams();
		p.enable = cb.enable;
		p.pos.filter = p.rot.filter = cb.filter;
		p.pos.outlierStrength = cb.rejection ? 0.8 : 0.0;
		p.rot.outlierStrength = cb.rejection ? 0.7 : 0.0;
		p.maxPredictionSec = 0.0;

		// 1. ordinary noisy motion: is every accepted sample the raw sample, or is it smoothed?
		PoseStabilizer st = Single(p);
		Series s = Generate(HandMotion, UniformTimes(3.0, 500), Noise(), 280);
		Result r = Run(st, DeviceRightController, s);
		bool exact = true;
		for (size_t i = 0; i < s.raw.size(); i++) exact &= SamePosition(r.out[i], s.raw[i]);
		const int heldInMotion = CountEvents(r, EvPositionSpikeHeld | EvRotationSpikeHeld);

		// 2. a 10 cm / 12 ms spike on a still controller
		PoseStabilizer st2 = Single(p);
		Series s2 = Generate([](double) { return StaticTruth(); }, UniformTimes(3.0, 500), Noise(), 281);
		AddPositionOffset(s2, 750, 6, {0.10, 0, 0});
		Result r2 = Run(st2, DeviceRightController, s2);
		const double leak = MaxOf(PosErr(r2.out, s2, 740, 800)) * 100;
		const bool rejected = r2.stats.positionSpikesRejected == 1;

		// 3. stationary jitter
		PoseStabilizer st3 = Single(p);
		Series s3 = Generate([](double) { return StaticTruth(); }, UniformTimes(4.0, 500), Noise(), 282);
		Result r3 = Run(st3, DeviceRightController, s3);
		const double jitter = Rms(RawPosErr(s3, 250, s3.raw.size())) / Rms(PosErr(r3.out, s3, 250, s3.raw.size()));

		std::printf("  %-46s accepted samples identical to raw: %-3s | spike rejected: %-3s (leak %5.2f cm) | jitter x%.1f | false holds in motion %d\n", cb.name, exact ? "yes" : "no",
			rejected ? "yes" : "no", leak, jitter, heldInMotion);
		CHECK(heldInMotion == 0, "%s: false holds", cb.name);
		if (!cb.enable) {
			CHECK(exact && !rejected && leak > 9.0 && std::fabs(jitter - 1.0) < 1e-9, "%s must be completely original tracking", cb.name);
		} else if (!cb.filter) {
			CHECK(exact, "%s: continuous filtering must be off (samples identical to raw)", cb.name);
			CHECK(rejected && leak < 1.0, "%s: the spike must be rejected", cb.name);
			CHECK(std::fabs(jitter - 1.0) < 1e-9, "%s: no jitter reduction without smoothing", cb.name);
		} else if (!cb.rejection) {
			CHECK(!exact && jitter > 4.0, "%s: continuous filtering must be on", cb.name);
			CHECK(!rejected && r2.stats.positionSpikesRejected == 0 && CountEvents(r2, EvPositionSpikeHeld) == 0, "%s: no outlier rejection may happen", cb.name);
			CHECK(leak > 3.0, "%s: the spike is only smoothed, not rejected (leak %.2f cm)", cb.name, leak);
		} else {
			CHECK(!exact && jitter > 4.0 && rejected && leak < 1.0, "%s: smoothing plus rejection", cb.name);
		}
	}

	Header("V1. raw passthrough versus velocity override: position and rotation stay raw, only a grossly inconsistent velocity may be replaced");
	for (int validate = 0; validate < 2; validate++) {
		DeviceParams p = ControllerParams();
		p.pos.filter = p.rot.filter = false;
		p.pos.outlierStrength = p.rot.outlierStrength = 0.0;  // nothing but the velocity check can change anything
		p.validateVelocity = validate == 1;
		PoseStabilizer st = Single(p);
		Series s = Generate(HandMotion, UniformTimes(4.0, 500), Noise(), 283);
		for (size_t i = 1000; i < 1010; i++) s.raw[i].velocity = {0, 0, -9.0};  // velocity glitch only
		Result r = Run(st, DeviceRightController, s);
		bool posExact = true, rotExact = true;
		int velDiffers = 0;
		for (size_t i = 0; i < s.raw.size(); i++) {
			posExact &= SamePosition(r.out[i], s.raw[i]);
			rotExact &= AngleBetween(r.out[i].rotation, s.raw[i].rotation) < 1e-6;
			if (std::memcmp(&r.out[i].velocity, &s.raw[i].velocity, sizeof(Vec3)) != 0) velDiffers++;
		}
		std::printf("  validateVelocity %s: position identical to raw: %s, rotation identical: %s, samples whose published velocity differs from raw: %d (overrides counted: %u)\n", validate ? "ON " : "OFF",
			posExact ? "yes" : "NO", rotExact ? "yes" : "NO", velDiffers, r.stats.velocityOverrides);
		CHECK(posExact && rotExact, "position and rotation must stay raw regardless of velocity validation");
		if (validate) {
			CHECK(velDiffers > 0 && velDiffers <= 14 && r.stats.velocityOverrides >= 1, "only the glitching velocity samples may be replaced (%d)", velDiffers);
		} else {
			CHECK(velDiffers == 0 && r.stats.velocityOverrides == 0, "with validation off the velocity is always the raw velocity");
		}
	}
	{
		// ordinary motion with validation on: the velocity is also untouched
		PoseStabilizer st = Single(HeadsetSpikeParams(), DeviceHmd);
		Series s = Generate(HeadFast, UniformTimes(4.0, 500), Noise(), 284);
		Result r = Run(st, DeviceHmd, s);
		int velDiffers = 0;
		for (size_t i = 0; i < s.raw.size(); i++) if (std::memcmp(&r.out[i].velocity, &s.raw[i].velocity, sizeof(Vec3)) != 0) velDiffers++;
		std::printf("  ordinary fast head motion, validation ON: samples with a replaced velocity: %d\n", velDiffers);
		CHECK(velDiffers == 0, "velocity replaced during ordinary motion");
	}
}


static void TestDisabledDeviceDisablesEverything() {
	Header("G2. a disabled device (Off + Off) ignores ALL its other settings: prediction, velocity validation, spike rejection, filtering");
	// every advanced feature is configured as strongly as possible, but the device-level enable flag is off
	DeviceParams p = ControllerParams();
	p.enable = false;
	p.maxPredictionSec = 0.06;       // tracking-loss prediction configured
	p.validateVelocity = true;       // velocity validation configured
	p.pos.outlierStrength = p.rot.outlierStrength = 1.0;
	PoseStabilizer st = Single(p);
	Series s = Generate(HandMotion, UniformTimes(3.0, 500), Noise(), 290);
	for (size_t i = 500; i < 520; i++) { s.raw[i].positionValid = false; s.raw[i].position.x += 2.0; }   // 40 ms position tracking loss (garbage while lost)
	for (size_t i = 800; i < 808; i++) s.raw[i].velocity = {0, 0, -9.0};                                    // velocity glitch
	AddPositionOffset(s, 1000, 6, {0.15, 0, 0});                                                            // 15 cm spike
	bool identical = true, anyPredicted = false;
	int events = 0;
	for (const Sample& sm : s.raw) {
		Output o;
		const bool applied = st.Update(DeviceRightController, sm, o);
		identical &= !applied && std::memcmp(&o.position, &sm.position, sizeof(Vec3)) == 0 && std::memcmp(&o.rotation, &sm.rotation, sizeof(Quat)) == 0 &&
		             std::memcmp(&o.velocity, &sm.velocity, sizeof(Vec3)) == 0 && std::memcmp(&o.angularVelocity, &sm.angularVelocity, sizeof(Vec3)) == 0;
		anyPredicted |= o.predicted;
		events += o.events != 0;
	}
	const Stats stt = st.GetStats(DeviceRightController);
	std::printf("  tracking loss, velocity glitch and 15 cm spike with prediction/validation/rejection all configured: output identical to input: %s, predicted samples: %s, events: %d, velocity overrides %u\n",
		identical ? "yes" : "NO", anyPredicted ? "YES" : "none", events, stt.velocityOverrides);
	CHECK(identical && !anyPredicted && events == 0 && stt.velocityOverrides == 0 && stt.predictionsStarted == 0, "a disabled device must be completely original, whatever else is configured");
}

static void TestMasterAndLive() {
	Header("13. live reconfiguration & device reset");
	PoseStabilizer st;
	StabilizerParams p;
	p.enable = true;
	p.device[DeviceRightController] = ControllerParams();
	st.SetParams(p);
	Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(1.0, 500), Noise(), 90);
	Output o;
	for (size_t i = 0; i < 300; i++) st.Update(DeviceRightController, s.raw[i], o);
	p.enable = false;  // user flips the master switch off while running
	st.SetParams(p);
	st.Update(DeviceRightController, s.raw[300], o);
	CHECK(std::memcmp(&o.position, &s.raw[300].position, sizeof(Vec3)) == 0, "master off must be exact passthrough immediately");
	p.enable = true;
	st.SetParams(p);
	st.Update(DeviceRightController, s.raw[301], o);
	CHECK(Length({o.position.x - s.raw[301].position.x, o.position.y - s.raw[301].position.y, o.position.z - s.raw[301].position.z}) < 1e-9,
		"re-enable must start cleanly from the raw pose (no stale state)");
	st.ResetDevice(DeviceRightController);
	st.Update(DeviceRightController, s.raw[302], o);
	CHECK(Length({o.position.x - s.raw[302].position.x, o.position.y - s.raw[302].position.y, o.position.z - s.raw[302].position.z}) < 1e-9, "reset must restart from raw");
}

static Sample MakeSample(double time, double x, double velocity = 0.0) {
	Sample sample;
	sample.time = time;
	sample.position = {x, 0.0, 0.0};
	sample.rotation = Quat{};
	sample.velocity = {velocity, 0.0, 0.0};
	sample.angularVelocity = {};
	return sample;
}

static PoseStabilizer MakeControllerStabilizer(DeviceParams params, bool enabled = true) {
	PoseStabilizer stabilizer;
	StabilizerParams config;
	config.enable = enabled;
	config.device[DeviceLeftController] = params;
	config.device[DeviceRightController] = params;
	stabilizer.SetParams(config);
	return stabilizer;
}

static PoseSmoothingMigration::LegacyController MakeLegacyController(PoseSmoothingMigration::Level level) {
	using namespace PoseSmoothingMigration;
	LegacyController controller;
	controller.present = true;
	controller.enabledKnown = true;
	controller.enabled = true;
	controller.filterPositionKnown = controller.filterRotationKnown = true;
	controller.filterPosition = controller.filterRotation = true;
	controller.positionMinCutoffKnown = controller.positionBetaKnown = true;
	controller.rotationMinCutoffKnown = controller.rotationBetaKnown = true;
	switch (level) {
	case Level::Light:
		controller.positionMinCutoff = 2.5; controller.positionBeta = 60.0;
		controller.rotationMinCutoff = 3.0; controller.rotationBeta = 6.0;
		break;
	case Level::Medium:
		controller.positionMinCutoff = 1.5; controller.positionBeta = 50.0;
		controller.rotationMinCutoff = 2.0; controller.rotationBeta = 5.0;
		break;
	case Level::Strong:
		controller.positionMinCutoff = 0.8; controller.positionBeta = 30.0;
		controller.rotationMinCutoff = 1.0; controller.rotationBeta = 3.0;
		break;
	default:
		controller.positionMinCutoff = 99.0;
		break;
	}
	return controller;
}

static void TestLegacySettingsMigration() {
	using namespace PoseSmoothingMigration;
	Header("V4 controller smoothing migration");
	LegacyConfig legacy;
	legacy.enabledKnown = true;
	legacy.enabled = true;
	legacy.left = MakeLegacyController(Level::Medium);
	legacy.right = MakeLegacyController(Level::Medium);
	Settings migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 50.0, "matching medium levels should migrate to sensitivity 50");

	legacy.right = MakeLegacyController(Level::Strong);
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 50.0, "differing levels should choose the less aggressive level");

	legacy.enabled = false;
	migrated = Migrate(legacy);
	CHECK(!migrated.enable && migrated.sensitivity == 0.0, "global off must migrate to the conservative disabled default");
	legacy.enabled = true;
	legacy.right.enabled = false;
	migrated = Migrate(legacy);
	CHECK(!migrated.enable, "either disabled controller must turn the shared setting off");
	legacy.right = MakeLegacyController(Level::Strong);
	legacy.left.filterPositionKnown = false;
	migrated = Migrate(legacy);
	CHECK(!migrated.enable, "unreliable controller filter state must turn the shared setting off");

	legacy.left = MakeLegacyController(Level::Medium);
	legacy.left.filterPosition = legacy.left.filterRotation = false;
	legacy.right = MakeLegacyController(Level::Strong);
	migrated = Migrate(legacy);
	CHECK(!migrated.enable, "correction-only legacy settings must not enable smoothing");

	legacy.left = MakeLegacyController(Level::Medium);
	legacy.right = MakeLegacyController(Level::Unknown);
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 0.0, "custom sensitivity must use the conservative default");
	legacy.right.present = false;
	migrated = Migrate(legacy);
	CHECK(!migrated.enable, "missing controller state must migrate off");

	legacy.right = MakeLegacyController(Level::Strong);
	legacy.intensity = 0.0;
	migrated = Migrate(legacy);
	CHECK(!migrated.enable, "legacy zero intensity must migrate to smoothing off");
	legacy.intensity = 0.5;
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 0.0, "non-default legacy intensity must use the conservative sensitivity default");
	legacy.intensity = 1.0;
	legacy.adaptiveMode = false;
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 0.0, "fixed legacy mode must use the conservative sensitivity default");
}

static void TestControllerSmoothingContract() {
	Header("Controller-only temporal smoothing contract");
	DeviceParams params = ControllerParams();
	const DeviceParams light = ControllerParamsForSensitivity(0.0);
	const DeviceParams medium = ControllerParamsForSensitivity(50.0);
	const DeviceParams strong = ControllerParamsForSensitivity(100.0);
	CHECK(light.enable && light.pos.minCutoffHz == 2.5 && light.pos.beta == 60.0 && light.rot.minCutoffHz == 3.0 && light.rot.beta == 6.0,
		"lowest sensitivity must enable filtering with the recognized light anchor");
	CHECK(medium.enable && medium.pos.minCutoffHz == 1.5 && medium.pos.beta == 50.0 && medium.rot.minCutoffHz == 2.0 && medium.rot.beta == 5.0,
		"midpoint sensitivity must enable filtering with the recognized medium anchor");
	CHECK(strong.enable && strong.pos.minCutoffHz == 0.8 && strong.pos.beta == 30.0 && strong.rot.minCutoffHz == 1.0 && strong.rot.beta == 3.0,
		"highest sensitivity must enable filtering with the recognized strong anchor");
	params.maxPredictionSec = 0.0;
	params.pos.outlierStrength = params.rot.outlierStrength = 0.0;
	params.pos.beta = 5.0;
	params.rot.beta = 5.0;

	{
		PoseStabilizer stabilizer = MakeControllerStabilizer(params, false);
		Sample raw = MakeSample(0.1, 0.123456789, 0.25);
		raw.position.y = -0.031;
		raw.rotation = FromAxisAngle({0.0, 1.0, 0.0}, 0.71);
		raw.angularVelocity = {0.1, -0.2, 0.3};
		Output output;
		const bool applied = stabilizer.Update(DeviceRightController, raw, output);
		CHECK(!applied && std::memcmp(&output.position, &raw.position, sizeof(raw.position)) == 0 &&
			std::memcmp(&output.rotation, &raw.rotation, sizeof(raw.rotation)) == 0 &&
			std::memcmp(&output.velocity, &raw.velocity, sizeof(raw.velocity)) == 0 &&
			std::memcmp(&output.angularVelocity, &raw.angularVelocity, sizeof(raw.angularVelocity)) == 0,
			"disabled smoothing must pass the full raw pose and velocities through exactly");
	}

	{
		Sample raw = MakeSample(0.1, 0.123456789, 0.25);
		raw.angularVelocity = {0.1, -0.2, 0.3};
		const double cutoffs[] = {2.5, 1.5, 0.8};
		for (bool enabled : {false, true}) {
			for (double cutoff : cutoffs) {
				DeviceParams controller = params;
				controller.pos.minCutoffHz = cutoff;
				StabilizerParams config;
				config.enable = enabled;
				config.device[DeviceLeftController] = config.device[DeviceRightController] = controller;
				PoseStabilizer stabilizer;
				stabilizer.SetParams(config);
				Output output;
				const bool applied = stabilizer.Update(DeviceHmd, raw, output);
				CHECK(!applied && std::memcmp(&output.position, &raw.position, sizeof(raw.position)) == 0 &&
					std::memcmp(&output.rotation, &raw.rotation, sizeof(raw.rotation)) == 0 &&
					std::memcmp(&output.velocity, &raw.velocity, sizeof(raw.velocity)) == 0 &&
					std::memcmp(&output.angularVelocity, &raw.angularVelocity, sizeof(raw.angularVelocity)) == 0,
					"HMD samples must bypass the smoother for enabled=%d and controller cutoff %.1f", enabled, cutoff);
			}
		}
	}

	{
		PoseStabilizer stabilizer;
		StabilizerParams config;
		config.enable = true;
		config.device[DeviceLeftController] = params;
		config.device[DeviceRightController] = params;
		config.device[DeviceRightController].enable = false;
		stabilizer.SetParams(config);
		Output left, right;
		for (int i = 0; i < 10; ++i) {
			const double time = i / 90.0;
			stabilizer.Update(DeviceLeftController, MakeSample(time, i == 0 ? 0.0 : 0.01, 0.0), left);
			const Sample rawRight = MakeSample(time, i == 0 ? 0.0 : 0.01, 0.0);
			stabilizer.Update(DeviceRightController, rawRight, right);
			CHECK(std::memcmp(&right.position, &rawRight.position, sizeof(Vec3)) == 0 &&
				std::memcmp(&right.velocity, &rawRight.velocity, sizeof(Vec3)) == 0,
				"disabled right controller must remain raw while the left controller is enabled");
		}
	}

	{
		PoseStabilizer combined = MakeControllerStabilizer(params);
		PoseStabilizer rightOnly = MakeControllerStabilizer(params);
		Output combinedLeft, combinedRight, isolatedRight;
		for (int i = 0; i < 180; ++i) {
			const double time = i / 90.0;
			combined.Update(DeviceLeftController, MakeSample(time, 3.0 + 0.02 * i, 1.8), combinedLeft);
			const Sample right = MakeSample(time, 0.2 + 0.001 * std::sin(i * 0.7), 0.0);
			combined.Update(DeviceRightController, right, combinedRight);
			rightOnly.Update(DeviceRightController, right, isolatedRight);
			CHECK(std::memcmp(&combinedRight.position, &isolatedRight.position, sizeof(Vec3)) == 0 &&
				std::memcmp(&combinedRight.rotation, &isolatedRight.rotation, sizeof(Quat)) == 0,
				"left-controller history must not affect right-controller output at sample %d", i);
		}
	}

	{
		PoseStabilizer stabilizer = MakeControllerStabilizer(params);
		Output output;
		double rawSquare = 0.0, filteredSquare = 0.0;
		int measured = 0;
		for (int i = 0; i < 900; ++i) {
			const double time = i / 90.0;
			const double jitter = 0.0015 * std::sin(2.0 * kPi * 12.0 * time);
			Sample sample = MakeSample(time, jitter, 0.0);
			stabilizer.Update(DeviceRightController, sample, output);
			if (i > 90) {
				rawSquare += jitter * jitter;
				filteredSquare += output.position.x * output.position.x;
				++measured;
			}
		}
		CHECK(filteredSquare / measured < rawSquare / measured * 0.75,
			"stationary high-frequency jitter should be attenuated (raw RMS %.6f, output RMS %.6f)",
			std::sqrt(rawSquare / measured), std::sqrt(filteredSquare / measured));
	}

	{
		PoseStabilizer stabilizer = MakeControllerStabilizer(params);
		Output output;
		for (int i = 0; i <= 90; ++i) {
			const double time = i / 90.0;
			stabilizer.Update(DeviceRightController, MakeSample(time, 0.01 * time, 0.01), output);
		}
		CHECK(output.position.x > 0.0085, "slow continuous motion must not stick (expected near 0.01 m, got %.6f)", output.position.x);
	}

	{
		PoseStabilizer stabilizer = MakeControllerStabilizer(params);
		Output output;
		for (int i = 0; i <= 90; ++i) {
			const double time = i / 90.0;
			const double position = time < 0.2 ? 1.5 * time : 0.3 - 1.5 * (time - 0.2);
			stabilizer.Update(DeviceRightController, MakeSample(time, position, time < 0.2 ? 1.5 : -1.5), output);
		}
		CHECK(output.position.x < -0.8, "fast reversal should be accepted without holding the previous direction (got %.6f)", output.position.x);
	}

	{
		PoseStabilizer stabilizer = MakeControllerStabilizer(params);
		Output output;
		for (int i = 0; i <= 90; ++i) {
			const double time = i / 90.0;
			stabilizer.Update(DeviceRightController, MakeSample(time, time < 0.3 ? 0.0 : 0.4, 0.0), output);
		}
		CHECK(output.position.x > 0.35, "large deliberate movement should be accepted without relocation holding (got %.6f)", output.position.x);
	}
}

int main(int argc, char** argv) {
	(void)argc;
	(void)argv;
	std::printf("Pose stabilizer synthetic evaluation\n");
	TestLegacySettingsMigration();
	TestControllerSmoothingContract();
	std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}

#if 0
	for (int i = 1; i + 1 < argc; i++) {
		if (!std::strcmp(argv[i], "--csv")) g_csvDir = argv[i + 1];
	}
	std::printf("Pose stabilizer synthetic evaluation (sensor noise: 0.5 mm / 0.15 deg, 500 Hz unless noted)\n");

	TestPassthroughAndSafety();
	TestStationaryJitter("1. stationary HMD with small random noise", HmdParams(), DeviceHmd, 2.0, 2.0);
	TestStationaryJitter("2/3. stationary controller with small random position and rotation noise", ControllerParams(), DeviceRightController, 4.0, 3.0);
	TestSpike("4a. single-frame 15 cm position spike (controller, stationary)", DeviceRightController, ControllerParams(), false, 0.15, 0.002, false);
	TestSpike("4b. 12 ms (6 frame) 15 cm position spike (controller, stationary)", DeviceRightController, ControllerParams(), false, 0.15, 0.012, false);
	TestSpike("4c. single-frame 20 cm position spike during fast motion", DeviceRightController, ControllerParams(), false, 0.20, 0.002, true);
	TestSpike("4d. single-frame 15 cm position spike (HMD)", DeviceHmd, HmdParams(), false, 0.15, 0.002, false);
	TestSpike("5a. single-frame 30 degree rotation spike (controller)", DeviceRightController, ControllerParams(), true, 30.0, 0.002, false);
	TestSpike("5b. 12 ms 30 degree rotation spike (controller)", DeviceRightController, ControllerParams(), true, 30.0, 0.012, false);
	TestSpike("5c. single-frame 30 degree rotation spike (HMD)", DeviceHmd, HmdParams(), true, 30.0, 0.002, false);
	TestGenuineFastMovement();
	TestHmdLag();
	TestDirectionChange();
	for (double ms : {20.0, 40.0, 80.0, 150.0}) {
		TestTrackingLoss(ms, true);
	}
	TestTrackingLoss(80.0, false);
	TestPersistentJump();
	TestCommonMode(true);
	TestCommonMode(false);
	TestVariableIntervals();
	TestStairStepSource();
	TestMasterAndLive();
	TestPresetTable();
	TestValidityTransitions();
	TestIntensity();
	TestPerChannelClocks();
	TestHeadsetSpikeRejection();
	TestControllerCombinations();
	TestDisabledDeviceDisablesEverything();
	TestControllerBehaviours();
	TestCommonModeTransient();
	TestDiagnostics();

	std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}
#endif

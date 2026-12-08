// Automated tests and numeric evaluation of the pose stabilizer using synthetic pose sequences.
// Build:  see Tests/README.md (CMake, or a single g++/cl command). No OpenVR / PVR / Windows needed.
// Run:    ./PoseStabilizerTests            (exit code 0 = all checks passed)
//         ./PoseStabilizerTests --csv DIR  (also writes per-scenario CSV traces for plotting)

#include "../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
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

static DeviceParams ControllerParams() {
	DeviceParams d;
	d.enable = true;
	d.pos.minCutoffHz = 1.2;
	d.pos.beta = 40.0;
	d.pos.derivativeCutoffHz = 3.0;
	d.pos.outlierStrength = 0.6;
	d.rot.minCutoffHz = 1.5;
	d.rot.beta = 4.0;
	d.rot.derivativeCutoffHz = 3.0;
	d.rot.outlierStrength = 0.6;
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
	PoseStabilizer st = Single(ControllerParams());
	auto times = UniformTimes(3.0, 500);
	Series s = Generate([](double) { return StaticTruth(); }, times, Noise(), 60);
	const size_t jumpAt = 750;
	for (size_t i = jumpAt; i < s.raw.size(); i++) {
		s.raw[i].position.x += 0.30;
		s.truth[i].pos.x += 0.30;  // the real position really changed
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
	std::printf("  30 cm persistent move adopted within %.0f ms (persist 50 ms + blend 100 ms); largest step %.2f mm/tick; relocations %u\n", ms, worstStep * 1000,
		r.stats.positionRelocations);
	CHECK(adopt > 0 && ms <= 200.0, "persistent movement adopted too slowly: %.0f ms", ms);
	CHECK(worstStep < 0.012, "visible jump while reacquiring: %.1f mm/tick", worstStep * 1000);
	CHECK(r.stats.positionRelocations == 1, "expected exactly one relocation, got %u", r.stats.positionRelocations);
	WriteCsv("persistent_jump", s, r);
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


// Numeric comparison of the three GUI presets (values mirror SmoothingPresets in smoothing.component.ts).
static void TestPresetTable() {
	Header("14. preset comparison (what the GUI presets deliver on the synthetic data)");
	struct P { const char* name; double hp, hpb, hr, hrb, ho, cp, cpb, cr, crb, co, pred; };
	const P presets[] = {
		{"Light", 4.0, 100, 6.0, 8, 0.4, 2.5, 60, 3.0, 6, 0.5, 0},
		{"Balanced", 3.0, 100, 4.0, 6, 0.5, 1.2, 40, 1.5, 4, 0.6, 40},
		{"Strong", 2.0, 80, 2.5, 5, 0.6, 0.8, 30, 1.0, 3, 0.7, 60},
	};
	std::printf("  %-9s | %-26s | %-26s | %s\n", "preset", "HMD jitter pos/rot (x)", "controller jitter pos/rot (x)", "lag ms: HMD pos/rot, controller pos/rot (fast motion)");
	for (const P& p : presets) {
		DeviceParams h = HmdParams(), c = ControllerParams();
		h.pos.minCutoffHz = p.hp; h.pos.beta = p.hpb; h.rot.minCutoffHz = p.hr; h.rot.beta = p.hrb; h.pos.outlierStrength = h.rot.outlierStrength = p.ho;
		c.pos.minCutoffHz = p.cp; c.pos.beta = p.cpb; c.rot.minCutoffHz = p.cr; c.rot.beta = p.crb; c.pos.outlierStrength = c.rot.outlierStrength = p.co;
		c.maxPredictionSec = p.pred / 1000.0;
		double jh[2], jc[2];
		for (int dev = 0; dev < 2; dev++) {
			const DeviceParams& dp = dev == 0 ? h : c;
			PoseStabilizer st = Single(dp, dev == 0 ? DeviceHmd : DeviceRightController);
			Series s = Generate([](double) { return StaticTruth(); }, UniformTimes(5.0, 500), Noise(), 100 + dev);
			Result r = Run(st, dev == 0 ? DeviceHmd : DeviceRightController, s);
			double* j = dev == 0 ? jh : jc;
			j[0] = Rms(RawPosErr(s, 250, s.raw.size())) / Rms(PosErr(r.out, s, 250, s.raw.size()));
			j[1] = Rms(RawRotErr(s, 250, s.raw.size())) / Rms(RotErr(r.out, s, 250, s.raw.size()));
		}
		double lag[4];
		for (int dev = 0; dev < 2; dev++) {
			const DeviceParams& dp = dev == 0 ? h : c;
			TruthFn fn = dev == 0 ? TruthFn([](double t) {
				Truth tr; const double w = 2.0 * kPi * 0.8; tr.pos = {0.05 * std::sin(w * t), 1.7, 0}; tr.vel = {0.05 * w * std::cos(w * t), 0, 0};
				const double A = Deg(70), wr = 2.0 * kPi * 0.7; tr.rot = FromAxisAngle({0, 1, 0}, A * std::sin(wr * t)); tr.angVel = {0, A * wr * std::cos(wr * t), 0}; return tr; })
			                      : TruthFn(HandMotion);
			PoseStabilizer st = Single(dp, dev == 0 ? DeviceHmd : DeviceRightController);
			Series s = Generate(fn, UniformTimes(5.0, 500), Noise(), 110 + dev);
			Result r = Run(st, dev == 0 ? DeviceHmd : DeviceRightController, s);
			lag[dev * 2] = EffectivePositionLagMs(r.out, fn, s, 500, s.raw.size());
			lag[dev * 2 + 1] = EffectiveRotationLagMs(r.out, fn, s, 500, s.raw.size());
			CHECK(r.stats.positionSpikesRejected == 0 && r.stats.rotationSpikesRejected == 0, "%s: false outliers in motion", p.name);
		}
		std::printf("  %-9s | %5.1fx / %5.1fx            | %5.1fx / %5.1fx            | %.1f / %.1f,  %.1f / %.1f\n", p.name, jh[0], jh[1], jc[0], jc[1], lag[0], lag[1], lag[2], lag[3]);
		CHECK(lag[0] < 12.0 && lag[1] < 12.0, "%s HMD lag too high", p.name);
	}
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

int main(int argc, char** argv) {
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

	std::printf("\n%d checks, %d failed\n", g_checks, g_failures);
	return g_failures == 0 ? 0 : 1;
}

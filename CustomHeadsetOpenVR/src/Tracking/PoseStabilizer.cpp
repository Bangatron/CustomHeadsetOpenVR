#include "PoseStabilizer.h"

#include <algorithm>
#include <cmath>

namespace PoseStab {

static constexpr double kPi = 3.14159265358979323846;
static constexpr double kMaxGapSec = 0.5;

static inline Vec3 Add(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 Sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 Mul(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
static inline double Clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline bool Finite(double v) { return std::isfinite(v); }
static inline bool Finite(const Vec3& v) { return Finite(v.x) && Finite(v.y) && Finite(v.z); }
static inline bool Finite(const Quat& q) { return Finite(q.x) && Finite(q.y) && Finite(q.z) && Finite(q.w); }

double Length(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
double Dot(const Quat& a, const Quat& b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }

Quat Normalize(const Quat& q) {
	const double n = std::sqrt(Dot(q, q));
	if (!(n > 1e-12) || !Finite(n)) return Quat{0, 0, 0, 1};
	return {q.x / n, q.y / n, q.z / n, q.w / n};
}

Quat Multiply(const Quat& a, const Quat& b) {
	return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		a.w * b.z + a.z * b.w + a.x * b.y - a.y * b.x,
		a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

Quat Conjugate(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }

static inline Quat Negate(const Quat& q) { return {-q.x, -q.y, -q.z, -q.w}; }

Vec3 Rotate(const Quat& q, const Vec3& v) {
	const Vec3 u{q.x, q.y, q.z};
	const Vec3 uv{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
	const Vec3 uuv{u.y * uv.z - u.z * uv.y, u.z * uv.x - u.x * uv.z, u.x * uv.y - u.y * uv.x};
	return {v.x + 2.0 * (q.w * uv.x + uuv.x), v.y + 2.0 * (q.w * uv.y + uuv.y), v.z + 2.0 * (q.w * uv.z + uuv.z)};
}

Quat FromAxisAngle(const Vec3& axis, double angle) {
	const double length = Length(axis);
	if (length < 1e-12) return Quat{0, 0, 0, 1};
	const double s = std::sin(angle * 0.5) / length;
	return {axis.x * s, axis.y * s, axis.z * s, std::cos(angle * 0.5)};
}

static Vec3 ToRotationVector(Quat q) {
	if (q.w < 0) q = Negate(q);
	const double vlen = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
	if (vlen < 1e-12) return {2.0 * q.x, 2.0 * q.y, 2.0 * q.z};
	const double scale = 2.0 * std::atan2(vlen, q.w) / vlen;
	return {q.x * scale, q.y * scale, q.z * scale};
}

double AngleBetween(const Quat& a, const Quat& b) { return 2.0 * std::acos(Clamp(std::fabs(Dot(a, b)), 0.0, 1.0)); }

Quat Slerp(const Quat& a, Quat b, double t) {
	double d = Dot(a, b);
	if (d < 0) {
		b = Negate(b);
		d = -d;
	}
	if (d > 0.9995) return Normalize({a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t});
	const double theta = std::acos(Clamp(d, -1.0, 1.0));
	const double sinTheta = std::sin(theta);
	const double wa = std::sin((1.0 - t) * theta) / sinTheta;
	const double wb = std::sin(t * theta) / sinTheta;
	return Normalize({a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb});
}

static inline double Alpha(double cutoffHz, double dt) {
	const double tau = 1.0 / (2.0 * kPi * std::max(cutoffHz, 1e-6));
	return dt / (dt + tau);
}

static inline double EffectiveMinCutoff(const ChannelParams& channel, const DeviceParams& device) {
	return channel.minCutoffHz / std::max(0.05, device.intensity);
}

DeviceParams ControllerParamsForSensitivity(double sensitivity) {
	DeviceParams params;
	params.enable = true;
	const double value = Finite(sensitivity) ? (sensitivity < 0.0 ? 0.0 : (sensitivity > 100.0 ? 100.0 : sensitivity)) : 0.0;
	const bool lowerHalf = value <= 50.0;
	const double t = lowerHalf ? value / 50.0 : (value - 50.0) / 50.0;
	const auto interpolate = [t](double start, double end) { return start + (end - start) * t; };
	params.pos.filter = params.rot.filter = true;
	params.pos.minCutoffHz = interpolate(lowerHalf ? 2.5 : 1.5, lowerHalf ? 1.5 : 0.8);
	params.pos.beta = interpolate(lowerHalf ? 60.0 : 50.0, lowerHalf ? 50.0 : 30.0);
	params.pos.derivativeCutoffHz = 3.0;
	params.rot.minCutoffHz = interpolate(lowerHalf ? 3.0 : 2.0, lowerHalf ? 2.0 : 1.0);
	params.rot.beta = interpolate(lowerHalf ? 6.0 : 5.0, lowerHalf ? 5.0 : 3.0);
	params.rot.derivativeCutoffHz = 3.0;
	params.filterVelocity = true;
	return params;
}

double PositionOutlierFloor(double strength) { return 0.30 * std::pow(0.1, Clamp(strength, 0.0, 1.0)); }
double RotationOutlierFloor(double strength) { return 40.0 * (kPi / 180.0) * std::pow(0.1, Clamp(strength, 0.0, 1.0)); }

PoseFilter::PoseFilter() { Reset(); }

void PoseFilter::Reset() {
	positionInitialized = rotationInitialized = false;
	lastTime = 0;
	filteredPosition = previousRawPosition = positionDerivative = filteredVelocity = {};
	filteredRotation = previousRawRotation = Quat{};
	rotationDerivative = filteredAngularVelocity = {};
	stats = Stats{};
}

void PoseFilter::Process(const Sample& s, const DeviceParams& p, Output& out) {
	out = Output{};
	out.position = s.position;
	out.rotation = s.rotation;
	out.velocity = s.velocity;
	out.angularVelocity = s.angularVelocity;
	out.positionLostBeyondGrace = !s.positionValid;
	out.rotationLostBeyondGrace = !s.rotationValid;

	const bool validPosition = s.positionValid && Finite(s.position);
	const double rotationNorm = std::sqrt(Dot(s.rotation, s.rotation));
	const bool validRotation = s.rotationValid && Finite(s.rotation) && rotationNorm > 1e-12;
	if (!Finite(s.time)) {
		Reset();
		return;
	}
	if (!validPosition) positionInitialized = false;
	if (!validRotation) rotationInitialized = false;
	if (!validPosition && !validRotation) {
		lastTime = s.time;
		return;
	}

	const double dt = s.time - lastTime;
	if ((positionInitialized || rotationInitialized) && (!(dt > 1e-6) || dt > kMaxGapSec)) {
		if (dt > kMaxGapSec) {
			positionInitialized = rotationInitialized = false;
			out.events = EvGapReinit;
		} else {
			if (dt < -1e-6) ++stats.outOfOrderTimestamps;
			else ++stats.duplicateTimestamps;
			out.events = dt < -1e-6 ? EvOutOfOrderTimestamp : EvDuplicateTimestamp;
			return;
		}
	}

	const double filterDt = (dt > 1e-6 && dt <= kMaxGapSec) ? dt : 1.0 / 90.0;
	const bool velocityValid = s.hasVelocity && Finite(s.velocity);
	const bool angularVelocityValid = s.hasVelocity && Finite(s.angularVelocity);

	if (validPosition) {
		if (!positionInitialized) {
			filteredPosition = previousRawPosition = s.position;
			positionDerivative = velocityValid ? s.velocity : Vec3{};
			filteredVelocity = velocityValid ? s.velocity : Vec3{};
			positionInitialized = true;
		} else {
			const Vec3 rawDerivative = Mul(Sub(s.position, previousRawPosition), 1.0 / filterDt);
			positionDerivative = Add(positionDerivative, Mul(Sub(rawDerivative, positionDerivative), Alpha(p.pos.derivativeCutoffHz, filterDt)));
			const double speed = Length(positionDerivative);
			double cutoff = EffectiveMinCutoff(p.pos, p);
			if (!p.fixedMode) cutoff += p.pos.beta * speed;
			const double alpha = Alpha(cutoff, filterDt);
			if (p.pos.filter) filteredPosition = Add(filteredPosition, Mul(Sub(s.position, filteredPosition), alpha));
			else filteredPosition = s.position;
			const Vec3 rawVelocity = velocityValid ? s.velocity : rawDerivative;
			if (p.filterVelocity && p.pos.filter) filteredVelocity = Add(filteredVelocity, Mul(Sub(rawVelocity, filteredVelocity), alpha));
			else filteredVelocity = rawVelocity;
			previousRawPosition = s.position;
		}
		out.position = p.pos.filter ? filteredPosition : s.position;
		out.velocity = p.filterVelocity && p.pos.filter ? filteredVelocity : (velocityValid ? s.velocity : positionDerivative);
	}

	if (validRotation) {
		const Quat raw = Normalize(s.rotation);
		if (!rotationInitialized) {
			filteredRotation = previousRawRotation = raw;
			rotationDerivative = angularVelocityValid ? s.angularVelocity : Vec3{};
			filteredAngularVelocity = angularVelocityValid ? s.angularVelocity : Vec3{};
			rotationInitialized = true;
		} else {
			Quat aligned = raw;
			if (Dot(aligned, previousRawRotation) < 0) aligned = Negate(aligned);
			const Vec3 rawDerivative = Mul(ToRotationVector(Multiply(aligned, Conjugate(previousRawRotation))), 1.0 / filterDt);
			rotationDerivative = Add(rotationDerivative, Mul(Sub(rawDerivative, rotationDerivative), Alpha(p.rot.derivativeCutoffHz, filterDt)));
			const double speed = Length(rotationDerivative);
			double cutoff = EffectiveMinCutoff(p.rot, p);
			if (!p.fixedMode) cutoff += p.rot.beta * speed;
			const double alpha = Alpha(cutoff, filterDt);
			if (p.rot.filter) filteredRotation = Slerp(filteredRotation, aligned, alpha);
			else filteredRotation = s.rotation;
			const Vec3 rawVelocity = angularVelocityValid ? s.angularVelocity : rawDerivative;
			if (p.filterVelocity && p.rot.filter) filteredAngularVelocity = Add(filteredAngularVelocity, Mul(Sub(rawVelocity, filteredAngularVelocity), alpha));
			else filteredAngularVelocity = rawVelocity;
			previousRawRotation = aligned;
		}
		out.rotation = p.rot.filter ? filteredRotation : s.rotation;
		out.angularVelocity = p.filterVelocity && p.rot.filter ? filteredAngularVelocity : (angularVelocityValid ? s.angularVelocity : rotationDerivative);
	}
	lastTime = s.time;
}

PoseStabilizer::PoseStabilizer() = default;

static inline bool DeviceActive(const StabilizerParams& sp, int device) {
	return sp.enable && sp.device[device].enable && sp.device[device].intensity > 0.0;
}

void PoseStabilizer::SetParams(const StabilizerParams& newParams) {
	params = newParams;
	for (int i = 0; i < DeviceCount; ++i) {
		if (!DeviceActive(params, i)) {
			filters[i].Reset();
			prevEnabled[i] = false;
		}
	}
}

void PoseStabilizer::ResetDevice(int device) {
	if (device >= 0 && device < DeviceCount) {
		filters[device].Reset();
		prevEnabled[device] = false;
	}
}

void PoseStabilizer::ResetAll() {
	for (int i = 0; i < DeviceCount; ++i) {
		filters[i].Reset();
		prevEnabled[i] = false;
	}
}

Stats PoseStabilizer::GetStats(int device) const {
	return (device >= 0 && device < DeviceCount) ? filters[device].GetStats() : Stats{};
}

bool PoseStabilizer::Update(int device, const Sample& s, Output& out) {
	if (device < 0 || device >= DeviceCount || device == DeviceHmd || !DeviceActive(params, device)) {
		out = Output{};
		out.position = s.position;
		out.rotation = s.rotation;
		out.velocity = s.velocity;
		out.angularVelocity = s.angularVelocity;
		out.positionLostBeyondGrace = !s.positionValid;
		out.rotationLostBeyondGrace = !s.rotationValid;
		if (device >= 0 && device < DeviceCount && prevEnabled[device]) {
			filters[device].Reset();
			prevEnabled[device] = false;
		}
		return false;
	}
	prevEnabled[device] = true;
	filters[device].Process(s, params.device[device], out);
	return true;
}

}  // namespace PoseStab

#if 0  // Superseded correction-based implementation retained only until dependent diagnostics are removed.
namespace PoseStab {

static constexpr double kPi = 3.14159265358979323846;
static constexpr double kDegToRad = kPi / 180.0;
// Gaps longer than this re-initialize the filter (device was gone, thread stalled, ...).
static constexpr double kMaxGapSec = 0.5;
// Longest time over which the motion model is extrapolated for innovation checks.
static constexpr double kMaxPredictSec = 0.1;
// The pose source does not deliver independent measurements at the thread rate. Innovation checks
// therefore assume at least this much time passes between independent measurements.
static constexpr double kMinEffectiveDt = 0.012;
// Plausibility bounds of the motion model used for innovation checks.
static constexpr double kMaxSpeed = 30.0;       // m/s, above this a velocity is considered garbage
static constexpr double kMaxAngSpeed = 40.0;    // rad/s
// A suspected jump that never becomes consistent is force-accepted after this long.
static constexpr double kMaxSuspectSec = 0.4;
// Smallest deviation from its own trajectory for which a device is considered to move with an unresolved headset glitch.
static constexpr double kCoupledMinPosDeviation = 0.015;       // m
static constexpr double kCoupledMinRotDeviation = 1.15 * kDegToRad;  // rad
// Reacquisition offsets larger than this are not glided (see ReseedPosition / ReseedRotation).
static constexpr double kMaxBlendDistance = 0.5;           // m
static constexpr double kMaxBlendAngle = 60.0 * kDegToRad;  // rad
// A reacquisition glide is only used when its peak speed (1.5 x average, smoothstep) stays hand-plausible. A larger
// offset is not slid across the room (that would look like the device zipping around); the pose restarts at the real value.
static constexpr double kMaxGlideSpeed = 3.0;               // m/s
static constexpr double kMaxGlideAngularSpeed = 6.0;        // rad/s
// Window over which the pose-implied velocity is derived for velocity validation.
static constexpr double kVelocityWindowSec = 0.03;
static constexpr double kVelocityMinSpanSec = 0.015;


// ---------------------------------------------------------------- math

static inline Vec3 Add(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3 Sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3 Mul(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
static inline double Clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline bool Finite(double v) { return std::isfinite(v); }
static inline bool Finite(const Vec3& v) { return Finite(v.x) && Finite(v.y) && Finite(v.z); }
static inline bool Finite(const Quat& q) { return Finite(q.x) && Finite(q.y) && Finite(q.z) && Finite(q.w); }

double Length(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
double Dot(const Quat& a, const Quat& b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }

Quat Normalize(const Quat& q) {
	const double n = std::sqrt(Dot(q, q));
	if (!(n > 1e-12) || !Finite(n)) {
		return Quat{0, 0, 0, 1};
	}
	return {q.x / n, q.y / n, q.z / n, q.w / n};
}

Quat Multiply(const Quat& a, const Quat& b) {
	return {
		a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
		a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
	};
}

Quat Conjugate(const Quat& q) { return {-q.x, -q.y, -q.z, q.w}; }

static inline Quat Negate(const Quat& q) { return {-q.x, -q.y, -q.z, -q.w}; }

Vec3 Rotate(const Quat& q, const Vec3& v) {
	// v' = v + 2w(u x v) + 2 u x (u x v), u = (x,y,z)
	const Vec3 u{q.x, q.y, q.z};
	const Vec3 uv{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
	const Vec3 uuv{u.y * uv.z - u.z * uv.y, u.z * uv.x - u.x * uv.z, u.x * uv.y - u.y * uv.x};
	return {v.x + 2.0 * (q.w * uv.x + uuv.x), v.y + 2.0 * (q.w * uv.y + uuv.y), v.z + 2.0 * (q.w * uv.z + uuv.z)};
}

Quat FromAxisAngle(const Vec3& axis, double angle) {
	const double len = Length(axis);
	if (len < 1e-12) {
		return Quat{0, 0, 0, 1};
	}
	const double s = std::sin(angle * 0.5) / len;
	return {axis.x * s, axis.y * s, axis.z * s, std::cos(angle * 0.5)};
}

// Rotation vector (axis * angle) of the shortest rotation represented by q.
static Vec3 ToRotationVector(Quat q) {
	if (q.w < 0) {
		q = Negate(q);
	}
	const double vlen = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
	if (vlen < 1e-12) {
		return {2.0 * q.x, 2.0 * q.y, 2.0 * q.z};
	}
	const double angle = 2.0 * std::atan2(vlen, q.w);
	const double k = angle / vlen;
	return {q.x * k, q.y * k, q.z * k};
}

static Quat FromRotationVector(const Vec3& r) {
	const double angle = Length(r);
	if (angle < 1e-12) {
		return Normalize(Quat{r.x * 0.5, r.y * 0.5, r.z * 0.5, 1.0});
	}
	return FromAxisAngle(r, angle);
}

double AngleBetween(const Quat& a, const Quat& b) {
	const double d = std::fabs(Dot(a, b));
	return 2.0 * std::acos(Clamp(d, 0.0, 1.0));
}

Quat Slerp(const Quat& a, Quat b, double t) {
	double d = Dot(a, b);
	if (d < 0) {
		b = Negate(b);
		d = -d;
	}
	if (d > 0.9995) {
		return Normalize(Quat{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t});
	}
	const double theta = std::acos(Clamp(d, -1.0, 1.0));
	const double s = std::sin(theta);
	const double wa = std::sin((1.0 - t) * theta) / s;
	const double wb = std::sin(t * theta) / s;
	return Normalize(Quat{a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb, a.w * wa + b.w * wb});
}

static inline double Smoothstep(double u) {
	u = Clamp(u, 0.0, 1.0);
	return u * u * (3.0 - 2.0 * u);
}

static inline double Smooth(double v, double lo, double hi) {
	return Smoothstep((v - lo) / (hi - lo));
}

// One Euro smoothing factor for cutoff `fc` (Hz) and sample interval `dt`.
static inline double Alpha(double fc, double dt) {
	const double tau = 1.0 / (2.0 * kPi * std::max(fc, 1e-6));
	return dt / (dt + tau);
}

static Rigid Inverse(const Rigid& r) {
	const Quat inv = Conjugate(r.rotation);
	return {inv, Mul(Rotate(inv, r.translation), -1.0)};
}

// a after b: X -> a(b(X))
static Rigid Compose(const Rigid& a, const Rigid& b) {
	return {Normalize(Multiply(a.rotation, b.rotation)), Add(Rotate(a.rotation, b.translation), a.translation)};
}

static inline Vec3 Apply(const Rigid& r, const Vec3& v) { return Add(Rotate(r.rotation, v), r.translation); }

static inline double EffectiveMinCutoff(const ChannelParams& c, const DeviceParams& d) {
	return c.minCutoffHz / std::max(0.05, d.intensity);
}

// Per-channel outlier floor. strength 1 = tight, small = loose.
double PositionOutlierFloor(double strength) { return 0.30 * std::pow(0.1, Clamp(strength, 0.0, 1.0)); }
double RotationOutlierFloor(double strength) { return 40.0 * kDegToRad * std::pow(0.1, Clamp(strength, 0.0, 1.0)); }
static inline double PositionFloor(double strength) { return PositionOutlierFloor(strength); }
static inline double RotationFloor(double strength) { return RotationOutlierFloor(strength); }

// ---------------------------------------------------------------- PoseFilter

PoseFilter::PoseFilter() {
	Reset();
}

void PoseFilter::Reset() {
	initialized = false;
	lastTime = 0;
	lastOutput = Output{};
	havePrevRaw = false;
	posSuspect = Suspect{};
	rotSuspect = Suspect{};
	posLost = rotLost = false;
	posReacqEnd = rotReacqEnd = 0;
	posHistCount = rotHistCount = 0;
	posHistHead = rotHistHead = 0;
	posExpiryReported = rotExpiryReported = false;
}

bool PoseFilter::Predict(double t, Predicted& pr) const {
	if (!initialized) {
		return false;
	}
	const double dt = Clamp(t - accPosTime, 0.0, kMaxPredictSec);
	const double rdt = Clamp(t - accRotTime, 0.0, kMaxPredictSec);
	pr.dt = dt;
	pr.rotDt = rdt;
	pr.position = Add(accPos, Mul(accVel, dt));
	pr.rotation = Normalize(Multiply(FromRotationVector(Mul(accAngVel, rdt)), accRot));
	return true;
}

double PoseFilter::PositionThreshold(const DeviceParams& p, double dt, double speed) const {
	const double floorV = PositionFloor(p.pos.outlierStrength);
	const double dtEff = std::max(dt, kMinEffectiveDt);
	return floorV + 0.3 * speed * std::min(dtEff, 0.05) + 0.5 * p.maxAcceleration * std::pow(std::min(dtEff, 0.04), 2.0);
}

double PoseFilter::EffectivePositionThreshold(const DeviceParams& p, double dt, double speed) const {
	const double t = PositionThreshold(p, dt, speed);
	return posSuspect.active ? std::min(t, posSuspect.threshold) : t;
}

double PoseFilter::EffectiveRotationThreshold(const DeviceParams& p, double dt, double angularSpeed) const {
	const double t = RotationThreshold(p, dt, angularSpeed);
	return rotSuspect.active ? std::min(t, rotSuspect.threshold) : t;
}

double PoseFilter::RotationThreshold(const DeviceParams& p, double dt, double angularSpeed) const {
	const double floorV = RotationFloor(p.rot.outlierStrength);
	const double dtEff = std::max(dt, kMinEffectiveDt);
	return floorV + 0.3 * angularSpeed * std::min(dtEff, 0.05) + 0.5 * p.maxAngularAcceleration * std::pow(std::min(dtEff, 0.04), 2.0);
}

bool PoseFilter::ComputeJump(const Sample& s, const DeviceParams& p, Rigid& jumpOut) const {
	Predicted pr;
	if (!Predict(s.time, pr) || !s.positionValid || !s.rotationValid) {
		return false;
	}
	const Quat raw = Normalize(s.rotation);
	const double posInnov = Length(Sub(s.position, pr.position));
	const double rotInnov = AngleBetween(raw, pr.rotation);
	const bool posOut = p.pos.outlierStrength > 0 && posInnov > EffectivePositionThreshold(p, s.time - accPosTime, Length(accVel));
	const bool rotOut = p.rot.outlierStrength > 0 && rotInnov > EffectiveRotationThreshold(p, s.time - accRotTime, Length(accAngVel));
	if (!posOut && !rotOut) {
		return false;
	}
	Quat r = Normalize(Multiply(raw, Conjugate(pr.rotation)));
	if (r.w < 0) {
		r = Negate(r);
	}
	jumpOut.rotation = r;
	jumpOut.translation = Sub(s.position, Rotate(r, pr.position));
	return true;
}

bool PoseFilter::MatchesJump(const Sample& s, const DeviceParams& p, const Rigid& w) const {
	Predicted pr;
	if (!Predict(s.time, pr) || !s.positionValid || !s.rotationValid) {
		return false;
	}
	const Quat raw = Normalize(s.rotation);
	const double devPos = Length(Sub(s.position, pr.position));
	const double devRot = AngleBetween(raw, pr.rotation);
	const double fromWPos = Length(Sub(s.position, Apply(w, pr.position)));
	const double fromWRot = AngleBetween(raw, Normalize(Multiply(w.rotation, pr.rotation)));
	const double tolPos = 0.5 * PositionFloor(p.pos.outlierStrength) + 0.01;
	const double tolRot = 0.5 * RotationFloor(p.rot.outlierStrength) + 0.02;
	// "Moved with the headset" = deviates from its own trajectory (even if by less than its own outlier threshold, because a
	// rotation of the tracking space moves each device by a different amount) and matches the headset's jump much better.
	const bool posMatch = devPos > kCoupledMinPosDeviation && fromWPos <= tolPos && fromWPos < 0.6 * devPos;
	const bool rotMatch = devRot > kCoupledMinRotDeviation && fromWRot <= tolRot && fromWRot < 0.6 * devRot;
	return posMatch || rotMatch;
}

void PoseFilter::Rebase(const Rigid& w) {
	if (!initialized) {
		return;
	}
	const Quat r = w.rotation;
	xf = Apply(w, xf);
	qf = Normalize(Multiply(r, qf));
	accPos = Apply(w, accPos);
	accRot = Normalize(Multiply(r, accRot));
	accVel = Rotate(r, accVel);
	accAngVel = Rotate(r, accAngVel);
	dxHat = Rotate(r, dxHat);
	dwHat = Rotate(r, dwHat);
	vf = Rotate(r, vf);
	wf = Rotate(r, wf);
	posOffsetStart = Rotate(r, posOffsetStart);
	rotOffsetStart = Normalize(Multiply(Multiply(r, rotOffsetStart), Conjugate(r)));
	prevRawPos = Apply(w, prevRawPos);
	prevRawRot = Normalize(Multiply(r, prevRawRot));
	lastOutput.position = Apply(w, lastOutput.position);
	lastOutput.rotation = Normalize(Multiply(r, lastOutput.rotation));
	lastOutput.velocity = Rotate(r, lastOutput.velocity);
	lastOutput.angularVelocity = Rotate(r, lastOutput.angularVelocity);
	posAtLoss = Apply(w, posAtLoss);
	rotAtLoss = Normalize(Multiply(r, rotAtLoss));
	velAtLoss = Rotate(r, velAtLoss);
	angVelAtLoss = Rotate(r, angVelAtLoss);
	holdBasePos = Apply(w, holdBasePos);
	holdBaseRot = Normalize(Multiply(r, holdBaseRot));
	holdVel = Rotate(r, holdVel);
	holdAngVel = Rotate(r, holdAngVel);
	posHistCount = rotHistCount = 0;
	// A pending jump has been explained by the tracking space move, so it is no longer a suspect.
	posSuspect.active = false;
	rotSuspect.active = false;
}

void PoseFilter::Process(const Sample& sIn, const DeviceParams& p, Output& out, bool suppressRelocation) {
	Sample s = sIn;
	s.rotation = Normalize(s.rotation);

	// Garbage in -> pass through, don't poison filter state.
	if (!Finite(s.position) || !Finite(s.rotation) || !Finite(s.time)) {
		out.position = s.position;
		out.rotation = s.rotation;
		out.velocity = s.velocity;
		out.angularVelocity = s.angularVelocity;
		return;
	}
	if (!Finite(s.velocity) || Length(s.velocity) > kMaxSpeed) {
		s.velocity = Vec3{};
		s.hasVelocity = false;
	}
	if (!Finite(s.angularVelocity) || Length(s.angularVelocity) > kMaxAngSpeed) {
		s.angularVelocity = Vec3{};
		s.hasVelocity = false;
	}

	if (initialized && s.time <= lastTime + 1e-6) {
		// Repeated or out-of-order timestamp: no new information. Re-emit the previous output.
		if (s.time < lastTime - kMaxGapSec) {
			initialized = false;  // clock jumped backwards a lot
		} else {
			const bool outOfOrder = s.time < lastTime - 1e-6;
			if (outOfOrder) {
				stats.outOfOrderTimestamps++;
			} else {
				stats.duplicateTimestamps++;
			}
			out = lastOutput;
			out.events = outOfOrder ? EvOutOfOrderTimestamp : EvDuplicateTimestamp;
			out.spikeMagnitude = out.spikeDurationSec = 0;
			return;
		}
	}

	const bool gap = initialized && (s.time - lastTime) > kMaxGapSec;
	if (!initialized || gap) {
		const bool hadOutput = initialized;
		const Output previous = lastOutput;
		const double previousTime = lastTime;
		InitFromSample(s);
		if (hadOutput) {
			// Come back from wherever we last were: reseed from the last published pose and converge to the real one.
			lastTime = previousTime;
			if (s.positionValid) {
				ReseedPosition(s, p, previous.position);
			}
			if (s.rotationValid) {
				ReseedRotation(s, p, previous.rotation);
			}
			stats.reacquisitions++;
		}
		out = BuildOutput(s, p);
		if (hadOutput) {
			out.events |= EvGapReinit;
			if (s.positionValid) out.position = Add(xf, PosOffset(s.time));
			if (s.rotationValid) out.rotation = Normalize(Multiply(RotOffset(s.time), qf));
		}
		lastOutput = out;
		lastTime = s.time;
		return;
	}

	const double dt = s.time - lastTime;
	bool predicted = false;
	bool posBeyond = false;
	bool rotBeyond = false;

	Output o = lastOutput;
	o.predicted = false;
	o.positionLostBeyondGrace = false;
	o.rotationLostBeyondGrace = false;
	o.events = 0;
	o.positionInnovation = o.rotationInnovation = 0;
	o.positionThreshold = o.rotationThreshold = 0;
	o.spikeMagnitude = o.spikeDurationSec = 0;

	ProcessPosition(s, p, dt, o, predicted, posBeyond, suppressRelocation);
	ProcessRotation(s, p, dt, o, predicted, rotBeyond, suppressRelocation);

	o.predicted = predicted;
	o.positionLostBeyondGrace = posBeyond;
	o.rotationLostBeyondGrace = rotBeyond;
	out = o;
	lastOutput = o;
	lastTime = s.time;
}

void PoseFilter::InitFromSample(const Sample& s) {
	initialized = true;
	xf = s.position;
	qf = s.rotation;
	// The speed estimates start from the device velocity, not zero: starting at zero would put the filter in its
	// slowest (strongest smoothing) state while the device is still moving.
	dxHat = s.hasVelocity ? s.velocity : Vec3{};
	dwHat = s.hasVelocity ? s.angularVelocity : Vec3{};
	vf = dxHat;
	wf = dwHat;
	prevRawPos = s.position;
	prevRawRot = s.rotation;
	havePrevRaw = true;
	xfTime = s.time;
	qfTime = s.time;
	accPosTime = accRotTime = s.time;
	accPos = s.position;
	accRot = s.rotation;
	accVel = vf;
	accAngVel = wf;
	posSuspect = Suspect{};
	rotSuspect = Suspect{};
	posReacqEnd = rotReacqEnd = 0;
	posHistCount = rotHistCount = 0;
	posLost = !s.positionValid;
	rotLost = !s.rotationValid;
	posLostSince = rotLostSince = s.time;
	posAtLoss = s.position;
	rotAtLoss = s.rotation;
	velAtLoss = Vec3{};
	angVelAtLoss = Vec3{};
}

Output PoseFilter::BuildOutput(const Sample& s, const DeviceParams& p) const {
	Output o;
	o.position = s.position;
	o.rotation = s.rotation;
	o.velocity = s.velocity;
	o.angularVelocity = s.angularVelocity;
	o.positionLostBeyondGrace = !s.positionValid;
	o.rotationLostBeyondGrace = !s.rotationValid;
	(void)p;
	return o;
}

Vec3 PoseFilter::PosOffset(double t) const {
	if (posReacqEnd <= 0 || t >= posReacqEnd) {
		return Vec3{};
	}
	return Mul(posOffsetStart, 1.0 - Smoothstep((t - posReacqStart) / (posReacqEnd - posReacqStart)));
}

Quat PoseFilter::RotOffset(double t) const {
	if (rotReacqEnd <= 0 || t >= rotReacqEnd) {
		return Quat{};
	}
	return Slerp(Quat{}, rotOffsetStart, 1.0 - Smoothstep((t - rotReacqStart) / (rotReacqEnd - rotReacqStart)));
}

// The last published pose is one sample interval old when a reseed happens. Advance it to the current sample time with the
// published velocity, otherwise every loss/regain cycle would leave one interval of motion behind as fresh lag.
static inline double ExtrapolationSec(double now, double last) {
	const double dt = now - last;
	return (dt > 0.0 && dt <= 0.05) ? dt : 0.0;
}

void PoseFilter::ReseedPosition(const Sample& s, const DeviceParams& p, const Vec3& previousPublished) {
	const Vec3 previousOutput = Add(previousPublished, Mul(lastOutput.velocity, ExtrapolationSec(s.time, lastTime)));
	dxHat = s.hasVelocity ? s.velocity : Vec3{};
	vf = dxHat;
	const bool glide = p.blendAfterLoss && p.reacquireBlendSec > 1e-4 && Finite(previousOutput) && Length(Sub(previousOutput, s.position)) <= kMaxBlendDistance &&
	                   1.5 * Length(Sub(previousOutput, s.position)) / p.reacquireBlendSec <= kMaxGlideSpeed;
	// Gliding across an implausible distance would itself be a visible sweep: restart at the real pose instead.
	if (glide) {
		double fcN = EffectiveMinCutoff(p.pos, p);
		if (!p.fixedMode) {
			fcN += p.pos.beta * Length(dxHat);
		}
		xf = Sub(s.position, Mul(dxHat, p.pos.filter ? 1.0 / (2.0 * kPi * fcN) : 0.0));
		posOffsetStart = Sub(previousOutput, xf);
		posReacqStart = s.time;
		posReacqEnd = s.time + p.reacquireBlendSec;
	} else {
		xf = s.position;
		posReacqEnd = 0;
	}
	// Make the first derivative step equal to the device velocity instead of a spurious jump.
	const double dt = std::max(s.time - lastTime, 1e-4);
	prevRawPos = Sub(s.position, Mul(dxHat, dt));
	xfTime = lastTime;
	posSuspect.active = false;
	posHistCount = 0;
}

void PoseFilter::ReseedRotation(const Sample& s, const DeviceParams& p, const Quat& previousPublished) {
	const Quat previousOutput = Normalize(Multiply(FromRotationVector(Mul(lastOutput.angularVelocity, ExtrapolationSec(s.time, lastTime))), previousPublished));
	dwHat = s.hasVelocity ? s.angularVelocity : Vec3{};
	wf = dwHat;
	const bool glide = p.blendAfterLoss && p.reacquireBlendSec > 1e-4 && Finite(previousOutput) && AngleBetween(previousOutput, s.rotation) <= kMaxBlendAngle &&
	                   1.5 * AngleBetween(previousOutput, s.rotation) / p.reacquireBlendSec <= kMaxGlideAngularSpeed;
	if (glide) {
		double fcN = EffectiveMinCutoff(p.rot, p);
		if (!p.fixedMode) {
			fcN += p.rot.beta * Length(dwHat);
		}
		const double tau = p.rot.filter ? 1.0 / (2.0 * kPi * fcN) : 0.0;
		qf = Normalize(Multiply(FromRotationVector(Mul(dwHat, -tau)), s.rotation));
		rotOffsetStart = Normalize(Multiply(previousOutput, Conjugate(qf)));
		rotReacqStart = s.time;
		rotReacqEnd = s.time + p.reacquireBlendSec;
	} else {
		qf = s.rotation;
		rotReacqEnd = 0;
	}
	const double dt = std::max(s.time - lastTime, 1e-4);
	prevRawRot = Normalize(Multiply(FromRotationVector(Mul(dwHat, -dt)), s.rotation));
	qfTime = lastTime;
	rotSuspect.active = false;
	rotHistCount = 0;
}

void PoseFilter::PushPositionHistory(double t, const Vec3& p) {
	posHist[posHistHead] = {t, p};
	posHistHead = (posHistHead + 1) % kHistory;
	posHistCount = std::min(posHistCount + 1, kHistory);
}

void PoseFilter::PushRotationHistory(double t, const Quat& q) {
	rotHist[rotHistHead] = {t, q};
	rotHistHead = (rotHistHead + 1) % kHistory;
	rotHistCount = std::min(rotHistCount + 1, kHistory);
}

// Velocity implied by the accepted positions over about kVelocityWindowSec (a robust, stair-step tolerant estimate).
bool PoseFilter::WindowVelocity(double now, const Vec3& pos, Vec3& v) const {
	const PosHist* best = nullptr;
	for (int i = 0; i < posHistCount; i++) {
		const PosHist& h = posHist[(posHistHead - 1 - i + kHistory) % kHistory];  // newest first
		if (now - h.t >= kVelocityWindowSec) {
			best = &h;
			break;
		}
		best = &h;  // fall back to the oldest sample available
	}
	if (!best || now - best->t < kVelocityMinSpanSec) {
		return false;
	}
	v = Mul(Sub(pos, best->p), 1.0 / (now - best->t));
	return Finite(v);
}

bool PoseFilter::WindowAngularVelocity(double now, const Quat& rot, Vec3& w) const {
	const RotHist* best = nullptr;
	for (int i = 0; i < rotHistCount; i++) {
		const RotHist& h = rotHist[(rotHistHead - 1 - i + kHistory) % kHistory];
		if (now - h.t >= kVelocityWindowSec) {
			best = &h;
			break;
		}
		best = &h;
	}
	if (!best || now - best->t < kVelocityMinSpanSec) {
		return false;
	}
	w = Mul(ToRotationVector(Multiply(rot, Conjugate(best->q))), 1.0 / (now - best->t));
	return Finite(w);
}

void PoseFilter::ProcessPosition(const Sample& s, const DeviceParams& p, double dt, Output& o, bool& predicted, bool& beyondGrace, bool suppressRelocation) {
	const ChannelParams& c = p.pos;

	// ---- tracking loss handling: the invalid input is never fed to the filter
	if (!s.positionValid) {
		if (!posLost) {
			posLost = true;
			posLostSince = lastTime;  // time of lastOutput, so the first lost sample already advances by one interval
			posAtLoss = lastOutput.position;
			velAtLoss = lastOutput.velocity;
			posSuspect.active = false;
			posExpiryReported = false;
			o.events |= EvPositionLossStart;
			if (p.maxPredictionSec > 0) {
				stats.predictionsStarted++;
			}
		}
		const double lost = s.time - posLostSince;
		if (p.maxPredictionSec > 0 && lost <= p.maxPredictionSec) {
			// Constant deceleration to zero velocity at the end of the grace period: bounded drift of v*T/2.
			const double f = lost * (1.0 - 0.5 * lost / p.maxPredictionSec);
			o.position = Add(posAtLoss, Mul(velAtLoss, f));
			o.velocity = Mul(velAtLoss, 1.0 - lost / p.maxPredictionSec);
			predicted = true;
		} else if (p.maxPredictionSec > 0) {
			// Grace expired: stop extrapolating and hold the last bounded prediction (no snap to the stale source pose).
			// The caller is told so it can apply honest validity semantics.
			o.position = Add(posAtLoss, Mul(velAtLoss, 0.5 * p.maxPredictionSec));
			o.velocity = Vec3{};
			beyondGrace = true;
			if (!posExpiryReported) {
				posExpiryReported = true;
				o.events |= EvPredictionExpired;
			}
		} else {
			o.position = s.position;
			o.velocity = s.velocity;
			beyondGrace = true;
		}
		return;
	}

	bool reseeded = false;
	if (posLost) {
		// Tracking is back. Reseed from what was last published and converge to the real pose.
		posLost = false;
		ReseedPosition(s, p, lastOutput.position);
		stats.reacquisitions++;
		o.events |= EvPositionReacquire;
		reseeded = true;
	}

	// ---- innovation based outlier detection (skipped for the sample that ends a loss: there is no trustworthy history)
	const double floorV = PositionFloor(c.outlierStrength);
	if (!reseeded) {
		const double dtAcc = std::max(0.0, s.time - accPosTime);
		const Vec3 predPos = Add(accPos, Mul(accVel, std::min(dtAcc, kMaxPredictSec)));
		const double innov = Length(Sub(s.position, predPos));
		const double threshold = EffectivePositionThreshold(p, dtAcc, Length(accVel));
		o.positionInnovation = innov;
		o.positionThreshold = c.outlierStrength > 0 ? threshold : 0.0;
		const bool isOutlier = (c.outlierStrength > 0 && innov > threshold) || (suppressRelocation && innov > kCoupledMinPosDeviation);
		if (isOutlier) {
			bool relocation = false;
			if (!posSuspect.active) {
				posSuspect.active = true;
				posSuspect.firstTime = posSuspect.candStart = posSuspect.candLast = s.time;
				posSuspect.candPos = s.position;
				posSuspect.candVel = s.velocity;
				posSuspect.peak = innov;
				posSuspect.threshold = threshold;
				holdBasePos = lastOutput.position;
				holdVel = lastOutput.velocity;
				holdStart = s.time;
			} else {
				posSuspect.peak = std::max(posSuspect.peak, innov);
				const double dtc = s.time - posSuspect.candLast;
				const Vec3 candPred = Add(posSuspect.candPos, Mul(posSuspect.candVel, std::min(dtc, kMaxPredictSec)));
				const double tol = 0.5 * floorV + 0.3 * Length(posSuspect.candVel) * std::max(dtc, kMinEffectiveDt);
				if (Length(Sub(s.position, candPred)) <= tol) {
					posSuspect.candPos = s.position;
					posSuspect.candVel = s.velocity;
					posSuspect.candLast = s.time;
					if (s.time - posSuspect.candStart >= p.outlierPersistSec) {
						relocation = true;
					}
				} else {
					posSuspect.candStart = posSuspect.candLast = s.time;
					posSuspect.candPos = s.position;
					posSuspect.candVel = s.velocity;
				}
				if (s.time - posSuspect.firstTime > kMaxSuspectSec) {
					relocation = true;
				} else if (suppressRelocation) {
					relocation = false;  // moves with the headset: the headset's own verdict decides
				}
			}
			if (!relocation) {
				// Hold on the old trajectory (bounded extrapolation) while the suspect is evaluated.
				const double e = std::min(s.time - holdStart, p.outlierPersistSec);
				o.position = Add(holdBasePos, Mul(holdVel, e));
				o.velocity = holdVel;
				o.events |= EvPositionSpikeHeld;
				// Keep the filter on the published trajectory so that when the signal returns there is nothing to catch up on.
				xf = Sub(o.position, PosOffset(s.time));
				xfTime = s.time;
				prevRawPos = Add(accPos, Mul(accVel, std::max(0.0, s.time - accPosTime)));
				return;
			}
			// Persistent new position: accept it.
			o.events |= EvPositionRelocation;
			o.spikeMagnitude = posSuspect.peak;
			o.spikeDurationSec = s.time - posSuspect.firstTime;
			ReseedPosition(s, p, lastOutput.position);
			stats.positionRelocations++;
			reseeded = true;
		} else if (posSuspect.active) {
			// The signal returned to the old trajectory: the earlier deviation was an isolated spike.
			o.events |= EvPositionSpikeRejected;
			o.spikeMagnitude = posSuspect.peak;
			o.spikeDurationSec = s.time - posSuspect.firstTime;
			posSuspect.active = false;
			stats.positionSpikesRejected++;
		}
	}

	// ---- accepted sample: adaptive low-pass
	const double dtf = std::max(s.time - xfTime, 1e-4);
	const Vec3 rawDeriv = Mul(Sub(s.position, prevRawPos), 1.0 / dtf);
	dxHat = Add(dxHat, Mul(Sub(rawDeriv, dxHat), Alpha(c.derivativeCutoffHz, dtf)));
	const double speed = Length(dxHat);

	double fc = EffectiveMinCutoff(c, p);
	if (!p.fixedMode) {
		fc += c.beta * speed;
	}
	const double a = Alpha(fc, dtf);

	if (c.filter) {
		xf = Add(xf, Mul(Sub(s.position, xf), a));
	} else {
		xf = s.position;
	}

	// Velocity handed to SteamVR. Validation: SteamVR extrapolates every published pose with this velocity, so a velocity
	// that grossly disagrees with the motion of the accepted poses would show up as the device jumping ahead.
	Vec3 rawV = s.hasVelocity ? s.velocity : (Length(rawDeriv) < kMaxSpeed ? rawDeriv : dxHat);
	Vec3 windowV;
	const bool haveWindow = WindowVelocity(s.time, s.position, windowV);
	bool overridden = false;
	if (p.validateVelocity && s.hasVelocity && haveWindow && Length(Sub(s.velocity, windowV)) > 1.0 + 0.5 * Length(windowV)) {
		rawV = windowV;
		overridden = true;
		o.events |= EvVelocityOverride;
		stats.velocityOverrides++;
	}
	if (p.filterVelocity && c.filter) {
		vf = Add(vf, Mul(Sub(rawV, vf), a));
		o.velocity = Mul(vf, Smooth(speed, 0.004, 0.025));
	} else {
		vf = rawV;
		o.velocity = rawV;
	}

	// Motion model for the next innovation check.
	accPos = s.position;
	accPosTime = s.time;
	accVel = overridden ? rawV : (s.hasVelocity ? s.velocity : Add(Mul(accVel, 0.5), Mul(rawDeriv, 0.5)));
	if (Length(accVel) > kMaxSpeed) {
		accVel = Vec3{};
	}
	prevRawPos = s.position;
	xfTime = s.time;
	PushPositionHistory(s.time, s.position);
	(void)dt;

	o.position = Add(xf, PosOffset(s.time));
}

void PoseFilter::ProcessRotation(const Sample& s, const DeviceParams& p, double dt, Output& o, bool& predicted, bool& beyondGrace, bool suppressRelocation) {
	const ChannelParams& c = p.rot;

	if (!s.rotationValid) {
		if (!rotLost) {
			rotLost = true;
			rotLostSince = lastTime;
			rotAtLoss = lastOutput.rotation;
			angVelAtLoss = lastOutput.angularVelocity;
			rotSuspect.active = false;
			rotExpiryReported = false;
			o.events |= EvRotationLossStart;
			if (p.maxPredictionSec > 0) {
				stats.predictionsStarted++;
			}
		}
		const double lost = s.time - rotLostSince;
		if (p.maxPredictionSec > 0 && lost <= p.maxPredictionSec) {
			const double f = lost * (1.0 - 0.5 * lost / p.maxPredictionSec);
			o.rotation = Normalize(Multiply(FromRotationVector(Mul(angVelAtLoss, f)), rotAtLoss));
			o.angularVelocity = Mul(angVelAtLoss, 1.0 - lost / p.maxPredictionSec);
			predicted = true;
		} else if (p.maxPredictionSec > 0) {
			o.rotation = Normalize(Multiply(FromRotationVector(Mul(angVelAtLoss, 0.5 * p.maxPredictionSec)), rotAtLoss));
			o.angularVelocity = Vec3{};
			beyondGrace = true;
			if (!rotExpiryReported) {
				rotExpiryReported = true;
				o.events |= EvPredictionExpired;
			}
		} else {
			o.rotation = s.rotation;
			o.angularVelocity = s.angularVelocity;
			beyondGrace = true;
		}
		return;
	}

	Quat raw = s.rotation;
	const Quat rawAsGiven = s.rotation;  // keep the sign the source used when no filtering is applied
	bool reseeded = false;
	if (rotLost) {
		rotLost = false;
		ReseedRotation(s, p, lastOutput.rotation);
		stats.reacquisitions++;
		o.events |= EvRotationReacquire;
		reseeded = true;
	}

	const double floorV = RotationFloor(c.outlierStrength);
	if (!reseeded) {
		const double dtAcc = std::max(0.0, s.time - accRotTime);
		const Quat predRot = Normalize(Multiply(FromRotationVector(Mul(accAngVel, std::min(dtAcc, kMaxPredictSec))), accRot));
		const double innov = AngleBetween(raw, predRot);
		const double threshold = EffectiveRotationThreshold(p, dtAcc, Length(accAngVel));
		o.rotationInnovation = innov;
		o.rotationThreshold = c.outlierStrength > 0 ? threshold : 0.0;
		const bool isOutlier = (c.outlierStrength > 0 && innov > threshold) || (suppressRelocation && innov > kCoupledMinRotDeviation);
		if (isOutlier) {
			bool relocation = false;
			if (!rotSuspect.active) {
				rotSuspect.active = true;
				rotSuspect.firstTime = rotSuspect.candStart = rotSuspect.candLast = s.time;
				rotSuspect.candRot = raw;
				rotSuspect.peak = innov;
				rotSuspect.threshold = threshold;
				holdBaseRot = lastOutput.rotation;
				holdAngVel = lastOutput.angularVelocity;
				holdStartRot = s.time;
			} else {
				rotSuspect.peak = std::max(rotSuspect.peak, innov);
				const double dtc = s.time - rotSuspect.candLast;
				const double tol = 0.5 * floorV + 0.3 * Length(s.angularVelocity) * std::max(dtc, kMinEffectiveDt);
				if (AngleBetween(raw, rotSuspect.candRot) <= tol) {
					rotSuspect.candRot = raw;
					rotSuspect.candLast = s.time;
					if (s.time - rotSuspect.candStart >= p.outlierPersistSec) {
						relocation = true;
					}
				} else {
					rotSuspect.candStart = rotSuspect.candLast = s.time;
					rotSuspect.candRot = raw;
				}
				if (s.time - rotSuspect.firstTime > kMaxSuspectSec) {
					relocation = true;
				} else if (suppressRelocation) {
					relocation = false;
				}
			}
			if (!relocation) {
				const double e = std::min(s.time - holdStartRot, p.outlierPersistSec);
				o.rotation = Normalize(Multiply(FromRotationVector(Mul(holdAngVel, e)), holdBaseRot));
				o.angularVelocity = holdAngVel;
				o.events |= EvRotationSpikeHeld;
				qf = Normalize(Multiply(Conjugate(RotOffset(s.time)), o.rotation));
				qfTime = s.time;
				prevRawRot = Normalize(Multiply(FromRotationVector(Mul(accAngVel, std::max(0.0, s.time - accRotTime))), accRot));
				return;
			}
			o.events |= EvRotationRelocation;
			o.spikeMagnitude = rotSuspect.peak;
			o.spikeDurationSec = s.time - rotSuspect.firstTime;
			ReseedRotation(s, p, lastOutput.rotation);
			stats.rotationRelocations++;
			reseeded = true;
		} else if (rotSuspect.active) {
			o.events |= EvRotationSpikeRejected;
			o.spikeMagnitude = rotSuspect.peak;
			o.spikeDurationSec = s.time - rotSuspect.firstTime;
			rotSuspect.active = false;
			stats.rotationSpikesRejected++;
		}
	}

	// ---- accepted sample: adaptive low-pass on SO(3)
	if (Dot(raw, qf) < 0) {
		raw = Negate(raw);  // quaternion double cover: pick the representation closest to the filter state
	}
	const double dtf = std::max(s.time - qfTime, 1e-4);
	const Vec3 rawDeriv = Mul(ToRotationVector(Multiply(raw, Conjugate(prevRawRot))), 1.0 / dtf);
	dwHat = Add(dwHat, Mul(Sub(rawDeriv, dwHat), Alpha(c.derivativeCutoffHz, dtf)));
	const double angSpeed = Length(dwHat);

	double fc = EffectiveMinCutoff(c, p);
	if (!p.fixedMode) {
		fc += c.beta * angSpeed;
	}
	const double a = Alpha(fc, dtf);

	if (c.filter) {
		qf = Slerp(qf, raw, a);
	} else {
		qf = rawAsGiven;  // unfiltered: exactly the source's quaternion, including its sign
	}

	Vec3 rawW = s.hasVelocity ? s.angularVelocity : (Length(rawDeriv) < kMaxAngSpeed ? rawDeriv : dwHat);
	Vec3 windowW;
	const bool haveWindow = WindowAngularVelocity(s.time, raw, windowW);
	bool overridden = false;
	if (p.validateVelocity && s.hasVelocity && haveWindow && Length(Sub(s.angularVelocity, windowW)) > 3.0 + 0.5 * Length(windowW)) {
		rawW = windowW;
		overridden = true;
		o.events |= EvAngularVelocityOverride;
		stats.angularVelocityOverrides++;
	}
	if (p.filterVelocity && c.filter) {
		wf = Add(wf, Mul(Sub(rawW, wf), a));
		o.angularVelocity = Mul(wf, Smooth(angSpeed, 0.008, 0.05));
	} else {
		wf = rawW;
		o.angularVelocity = rawW;
	}

	accRot = raw;
	accRotTime = s.time;
	accAngVel = overridden ? rawW : (s.hasVelocity ? s.angularVelocity : Add(Mul(accAngVel, 0.5), Mul(rawDeriv, 0.5)));
	if (Length(accAngVel) > kMaxAngSpeed) {
		accAngVel = Vec3{};
	}
	prevRawRot = raw;
	qfTime = s.time;
	PushRotationHistory(s.time, raw);
	(void)dt;

	o.rotation = c.filter || rotReacqEnd > s.time ? Normalize(Multiply(RotOffset(s.time), qf)) : qf;
}

// ---------------------------------------------------------------- PoseStabilizer

PoseStabilizer::PoseStabilizer() {
	originStart.rotation = Quat{};
}

static inline bool DeviceActive(const StabilizerParams& sp, int device) {
	// intensity <= 0 (or NaN) is defined as "no filtering at all"
	return sp.enable && sp.device[device].enable && sp.device[device].intensity > 0.0;
}

void PoseStabilizer::SetParams(const StabilizerParams& newParams) {
	params = newParams;
	for (int i = 0; i < DeviceCount; i++) {
		if (!DeviceActive(params, i)) {
			filters[i].Reset();
			prevEnabled[i] = false;
		}
	}
	if (!params.enable) {
		originBlendActive = false;
		hmdJumpValid = false;
	}
}

void PoseStabilizer::ResetDevice(int device) {
	if (device >= 0 && device < DeviceCount) {
		filters[device].Reset();
		if (device == DeviceHmd) {
			hmdJumpValid = false;
		}
	}
}

void PoseStabilizer::ResetAll() {
	for (int i = 0; i < DeviceCount; i++) {
		filters[i].Reset();
	}
	hmdJumpValid = false;
	originBlendActive = false;
}

Stats PoseStabilizer::GetStats(int device) const {
	Stats st = {};
	if (device >= 0 && device < DeviceCount) {
		st = filters[device].GetStats();
		if (device == DeviceHmd) {
			st.commonModeEvents = commonModeEvents;
		}
	}
	return st;
}

Rigid PoseStabilizer::CurrentOriginCorrection(double t) {
	if (!originBlendActive) {
		return Rigid{};
	}
	const double u = (t - originBlendStart) / originBlendDuration;
	if (u >= 1.0) {
		originBlendActive = false;
		return Rigid{};
	}
	const double k = 1.0 - Smoothstep(u);
	Rigid r;
	r.rotation = Slerp(Quat{}, originStart.rotation, k);
	r.translation = Mul(originStart.translation, k);
	return r;
}

void PoseStabilizer::ApplyOriginCorrection(const Rigid& c, Output& out) const {
	out.position = Apply(c, out.position);
	out.rotation = Normalize(Multiply(c.rotation, out.rotation));
	out.velocity = Rotate(c.rotation, out.velocity);
	out.angularVelocity = Rotate(c.rotation, out.angularVelocity);
}

// Two jump transforms describe the same glitch if they differ by less than the measurement noise of a jump estimate.
static bool JumpsSimilar(const Rigid& a, const Rigid& b, const DeviceParams& p) {
	const double tolPos = 0.5 * PositionFloor(p.pos.outlierStrength) + 0.02;
	const double tolRot = 0.5 * RotationFloor(p.rot.outlierStrength) + 0.03;
	return Length(Sub(a.translation, b.translation)) <= tolPos && AngleBetween(a.rotation, b.rotation) <= tolRot;
}

void PoseStabilizer::ApplyOriginShift(const Rigid& w, double t, const DeviceParams& hmdParams) {
	// With the headset configured for no gliding (the default) the new tracking space is simply adopted by all devices at once.
	// Otherwise one shared correction (identical for every device) decays to identity so the devices stay spatially consistent.
	if (hmdParams.blendAfterLoss && hmdParams.reacquireBlendSec > 1e-4) {
		const Rigid current = CurrentOriginCorrection(t);
		originStart = Compose(current, Inverse(w));
		originBlendStart = t;
		originBlendDuration = hmdParams.reacquireBlendSec;
		originBlendActive = true;
	} else {
		originBlendActive = false;
	}
	for (int i = 0; i < DeviceCount; i++) {
		filters[i].Rebase(w);
	}
	commonModeEvents++;
}

bool PoseStabilizer::Update(int device, const Sample& s, Output& out) {
	const bool passthrough = device < 0 || device >= DeviceCount || !DeviceActive(params, device);
	if (passthrough) {
		out.position = s.position;
		out.rotation = s.rotation;
		out.velocity = s.velocity;
		out.angularVelocity = s.angularVelocity;
		out.predicted = false;
		out.positionLostBeyondGrace = !s.positionValid;
		out.rotationLostBeyondGrace = !s.rotationValid;
		out.events = 0;
		out.positionInnovation = out.rotationInnovation = 0;
		out.positionThreshold = out.rotationThreshold = 0;
		out.spikeMagnitude = out.spikeDurationSec = 0;
		if (device >= 0 && device < DeviceCount && prevEnabled[device]) {
			filters[device].Reset();
			prevEnabled[device] = false;
		}
		return false;
	}

	prevEnabled[device] = true;
	const DeviceParams& p = params.device[device];
	bool coupled = false;
	bool acceptedNow = false;

	if (params.commonModeDetection) {
		if (device == DeviceHmd) {
			Rigid w;
			if (filters[DeviceHmd].ComputeJump(s, p, w)) {
				const bool sameEpisode = hmdJumpValid && (s.time - hmdJumpTime) < 0.03 && JumpsSimilar(w, hmdJump, p);
				if (!sameEpisode) {
					hmdEpisodeStart = s.time;
					coupledSeen = false;
				}
				hmdJump = w;
				hmdJumpTime = s.time;
				hmdJumpValid = true;
				// The whole tracking space moved only if the glitch persists. A transient headset glitch that moves the controllers
				// with it (their world poses are derived from the same SLAM estimate) must NOT be accepted: it is held everywhere
				// and discarded when the headset returns to its trajectory.
				if (coupledSeen && (s.time - hmdEpisodeStart) >= p.outlierPersistSec) {
					ApplyOriginShift(w, s.time, p);
					acceptedNow = true;
					hmdJumpValid = false;
					coupledSeen = false;
				}
			} else {
				hmdJumpValid = false;
				coupledSeen = false;
			}
		} else if (hmdJumpValid && std::fabs(s.time - hmdJumpTime) < 0.03 && filters[device].MatchesJump(s, p, hmdJump)) {
			coupled = true;
			coupledSeen = true;
			filters[device].GetStatsMutable().commonModeHolds++;
		}
	}

	filters[device].Process(s, p, out, coupled);
	if (coupled) {
		out.events |= EvCommonModeHold;
	}
	if (acceptedNow) {
		out.events |= EvCommonModeAccepted;
	}

	if (originBlendActive) {
		const Rigid c = CurrentOriginCorrection(s.time);
		if (originBlendActive) {
			ApplyOriginCorrection(c, out);
		}
	}
	return true;
}

}  // namespace PoseStab
#endif

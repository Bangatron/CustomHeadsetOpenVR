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

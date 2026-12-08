#pragma once
// Pose stabilization for HMD / controller tracking.
//
// This component is deliberately independent of OpenVR, PVR and DirectX so that it can be unit tested
// with synthetic pose sequences (see Tests/PoseStabilizerTests.cpp).
//
// Features (all per device, all optional):
//  * One Euro adaptive low-pass filtering of position (3D vector, single shared alpha so there is no
//    directional distortion) and rotation (quaternion SLERP, sign-safe, never Euler angles).
//  * Adaptive outlier rejection based on innovation (residual) against a motion-model prediction, with a
//    temporal consistency check that separates isolated spikes from persistent genuine movement.
//  * Smooth reacquisition (blended offset) after persistent jumps and after tracking loss.
//  * Bounded predictive tracking during short tracking loss.
//  * Coherent filtering of linear/angular velocity so that the compositor's pose prediction does not
//    reintroduce the jitter.
//  * Common-mode detection: when the HMD and a controller both "jump" by the same rigid transform
//    (SLAM relocalization / tracking origin change) the whole tracking space is shifted together and
//    blended with one shared correction so the devices stay spatially consistent.
//
// Threading: a PoseStabilizer instance is NOT thread safe. The driver uses it only from the PVR tracking
// thread. There are no heap allocations after construction.

#include <cstdint>

namespace PoseStab {

struct Vec3 {
	double x = 0, y = 0, z = 0;
};

struct Quat {
	double x = 0, y = 0, z = 0, w = 1;
};

enum DeviceIndex : int {
	DeviceHmd = 0,
	DeviceLeftController = 1,
	DeviceRightController = 2,
	DeviceCount = 3,
};

// Parameters of one filtered channel (position or rotation).
struct ChannelParams {
	// Run the adaptive low-pass on this channel. When false the channel is passed through unchanged
	// (outlier rejection / prediction can still apply if enabled below).
	bool filter = true;
	// One Euro minimum cutoff in Hz. Lower = steadier at rest, but more lag during slow movement.
	double minCutoffHz = 1.5;
	// One Euro speed coefficient. Added cutoff in Hz per unit of speed (m/s for position, rad/s for rotation).
	// Higher = lag disappears faster as soon as you start moving.
	double beta = 30.0;
	// Cutoff of the derivative (speed) estimator in Hz.
	double derivativeCutoffHz = 3.0;
	// Outlier rejection strength in 0..1. 0 disables outlier rejection for this channel.
	double outlierStrength = 0.6;
};

struct DeviceParams {
	// Device filtering enabled. When false the device output is bit-identical to the input.
	bool enable = false;
	ChannelParams pos;
	ChannelParams rot;
	// Maximum duration (seconds) to predict through a tracking loss. 0 disables prediction.
	double maxPredictionSec = 0.0;
	// Duration (seconds) used to blend back to the real pose after loss, a persistent jump or relocalization.
	double reacquireBlendSec = 0.10;
	// How long (seconds) an apparent jump must persist (consistently) before it is accepted as real.
	double outlierPersistSec = 0.05;
	// Global intensity multiplier (0..2). 1 = parameters as configured. Scales the minimum cutoffs.
	// 0 (or less) means completely unfiltered passthrough and drops all filter state. Values between 0 and 0.05
	// behave like 0.05 (the weakest filtering that is still applied).
	double intensity = 1.0;
	// After a tracking loss of a channel (or a persistent jump) blend smoothly from the last published pose to the
	// real pose. When false the channel simply restarts at the real pose, exactly like unfiltered tracking would.
	// Used with false for the headset, which stays conservative.
	bool blendAfterLoss = true;
	// True: fixed low-pass (beta ignored) instead of adaptive One Euro.
	bool fixedMode = false;
	// Smooth the velocities that are handed to SteamVR for its own pose prediction.
	bool filterVelocity = true;
};

struct StabilizerParams {
	// Master switch. When false everything is passed through unchanged.
	bool enable = false;
	DeviceParams device[DeviceCount];
	// Allow the HMD to arbitrate common-mode tracking-origin changes for all devices.
	bool commonModeDetection = true;
};

// One input sample from the tracking system.
struct Sample {
	// Monotonic timestamp in seconds. Only differences are used.
	double time = 0;
	Vec3 position;
	Quat rotation;
	Vec3 velocity;
	Vec3 angularVelocity;
	// True when the source provides velocities.
	bool hasVelocity = true;
	// Tracking validity of the individual channels (e.g. pvrStatus_PositionTracked / OrientationTracked).
	bool positionValid = true;
	bool rotationValid = true;
};

struct Output {
	Vec3 position;
	Quat rotation;
	Vec3 velocity;
	Vec3 angularVelocity;
	// True while the pose is bounded-predicted because tracking is lost (position or rotation).
	bool predicted = false;
	// True while the position / rotation channel is lost AND the prediction grace period has expired.
	// The caller should then fall back to its original (unfiltered) tracking-validity behaviour.
	bool positionLostBeyondGrace = false;
	bool rotationLostBeyondGrace = false;
};

struct Stats {
	uint32_t positionSpikesRejected = 0;
	uint32_t rotationSpikesRejected = 0;
	uint32_t positionRelocations = 0;
	uint32_t rotationRelocations = 0;
	uint32_t commonModeEvents = 0;
	uint32_t predictionsStarted = 0;
	uint32_t reacquisitions = 0;
};

// Rigid transform X' = R * X + t.
struct Rigid {
	Quat rotation;
	Vec3 translation;
};

// Per-device filter. Use through PoseStabilizer unless testing in isolation.
class PoseFilter {
public:
	PoseFilter();
	void Reset();
	bool IsInitialized() const { return initialized; }

	// Computes the output for a sample. `hmdJump` (optional) is not used here; see MatchesJump.
	void Process(const Sample& s, const DeviceParams& p, Output& out);

	// True if the sample is an outlier relative to this device's own prediction, but consistent with
	// the rigid transform `w` applied to the prediction (i.e. the tracking space moved, not the device).
	bool MatchesJump(const Sample& s, const DeviceParams& p, const Rigid& w) const;

	// Computes the rigid transform from this filter's prediction to the given sample.
	// Returns false when there is not enough state or the sample is not an outlier.
	bool ComputeJump(const Sample& s, const DeviceParams& p, Rigid& jumpOut) const;

	// Re-expresses all internal state in a tracking space that moved by `w`.
	void Rebase(const Rigid& w);

	const Stats& GetStats() const { return stats; }
	Stats& GetStatsMutable() { return stats; }

private:
	struct Predicted {
		Vec3 position;
		Quat rotation;
		double dt = 0;
	};
	struct Suspect {
		bool active = false;
		double firstTime = 0;
		double candStart = 0;
		double candLast = 0;
		Vec3 candPos;
		Quat candRot;
		Vec3 candVel;
	};

	bool Predict(double t, Predicted& pr) const;
	double PositionThreshold(const DeviceParams& p, double dt, double speed) const;
	double RotationThreshold(const DeviceParams& p, double dt, double angularSpeed) const;
	void InitFromSample(const Sample& s);
	Output BuildOutput(const Sample& s, const DeviceParams& p) const;
	void ProcessPosition(const Sample& s, const DeviceParams& p, double dt, Output& o, bool& predicted, bool& beyondGrace);
	void ProcessRotation(const Sample& s, const DeviceParams& p, double dt, Output& o, bool& predicted, bool& beyondGrace);
	// Restarts the position/rotation filter at the real pose after a tracking loss, a persistent jump or a long gap. The
	// restarted filter is seeded with its steady-state lag (raw - v*tau) so it is already in the state the never-interrupted
	// filter would have, and the visible difference to the last PUBLISHED pose is blended out as an offset.
	void ReseedPosition(const Sample& s, const DeviceParams& p, const Vec3& previousOutput);
	void ReseedRotation(const Sample& s, const DeviceParams& p, const Quat& previousOutput);
	Vec3 PosOffset(double t) const;
	Quat RotOffset(double t) const;

	bool initialized = false;
	double lastTime = 0;
	Output lastOutput;

	// Last accepted raw sample (basis of the motion-model prediction).
	double accTime = 0;
	Vec3 accPos;
	Quat accRot;
	Vec3 accVel;
	Vec3 accAngVel;

	// Filter state.
	Vec3 xf;
	Quat qf;
	double xfTime = 0;
	double qfTime = 0;
	Vec3 dxHat;
	Vec3 dwHat;
	Vec3 vf;
	Vec3 wf;
	Vec3 prevRawPos;
	Quat prevRawRot;
	bool havePrevRaw = false;

	// Reacquisition blend per channel: output = filtered + offset(t), offset decays from its start value to zero with a
	// smoothstep between blend start and end. Inactive when end == 0.
	double posReacqStart = 0;
	double posReacqEnd = 0;
	Vec3 posOffsetStart;
	double rotReacqStart = 0;
	double rotReacqEnd = 0;
	Quat rotOffsetStart;

	// Outlier "suspect" tracking, per channel, and the bounded hold used while a suspect is evaluated.
	Suspect posSuspect;
	Suspect rotSuspect;
	Vec3 holdBasePos;
	Vec3 holdVel;
	double holdStart = 0;
	Quat holdBaseRot;
	Vec3 holdAngVel;
	double holdStartRot = 0;

	// Loss tracking per channel.
	bool posLost = false;
	bool rotLost = false;
	double posLostSince = 0;
	double rotLostSince = 0;
	Vec3 posAtLoss;
	Quat rotAtLoss;
	Vec3 velAtLoss;
	Vec3 angVelAtLoss;

	Stats stats;
};

class PoseStabilizer {
public:
	PoseStabilizer();
	// Replaces the parameters. Cheap; call from the tracking thread only.
	void SetParams(const StabilizerParams& params);
	const StabilizerParams& GetParams() const { return params; }

	// Resets the state of one device (e.g. after disconnect/reconnect).
	void ResetDevice(int device);
	void ResetAll();

	// Filters a sample. When filtering is disabled for the device the output equals the input.
	// Returns true if the output differs from passthrough (i.e. filtering was applied).
	bool Update(int device, const Sample& s, Output& out);

	Stats GetStats(int device) const;

private:
	StabilizerParams params;
	PoseFilter filters[DeviceCount];

	// Common-mode state.
	bool hmdJumpValid = false;
	double hmdJumpTime = 0;
	Rigid hmdJump;
	bool originBlendActive = false;
	double originBlendStart = 0;
	double originBlendDuration = 0.1;
	Rigid originStart;  // correction at start of blend (maps new space back towards old space)
	Rigid CurrentOriginCorrection(double t);
	void ApplyOriginCorrection(const Rigid& c, Output& out) const;
	bool prevEnabled[DeviceCount] = {};
	uint32_t commonModeEvents = 0;
};

// Small math helpers shared with tests.
double Dot(const Quat& a, const Quat& b);
double Length(const Vec3& v);
Quat Normalize(const Quat& q);
Quat Multiply(const Quat& a, const Quat& b);
Quat Conjugate(const Quat& q);
Quat Slerp(const Quat& a, Quat b, double t);
double AngleBetween(const Quat& a, const Quat& b);
Vec3 Rotate(const Quat& q, const Vec3& v);
Quat FromAxisAngle(const Vec3& axis, double angle);

}  // namespace PoseStab

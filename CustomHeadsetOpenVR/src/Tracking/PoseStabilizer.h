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
	// Largest plausible acceleration of the tracked device. The outlier threshold grows with 0.5 * a * dt^2 while a sample is
	// being held, so this decides how long a transient jump stays recognisable as one. Hands can accelerate far harder than a head.
	double maxAcceleration = 80.0;         // m/s^2   (controllers; the headset uses 20)
	double maxAngularAcceleration = 60.0;  // rad/s^2 (controllers; the headset uses 30)
	// Replace the device velocity with the velocity implied by the accepted poses when the two grossly disagree. SteamVR
	// extrapolates every published pose with the published velocity, so a bad velocity becomes a visible jump.
	bool validateVelocity = true;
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

// Per-sample event bits reported in Output::events (for diagnostics; they do not change behaviour).
enum EventBits : uint32_t {
	EvPositionSpikeHeld = 1u << 0,        // position sample judged an outlier and held out of the output
	EvRotationSpikeHeld = 1u << 1,
	EvPositionSpikeRejected = 1u << 2,    // the signal returned to the old trajectory: the earlier deviation was a spike
	EvRotationSpikeRejected = 1u << 3,
	EvPositionRelocation = 1u << 4,       // a persistent jump was accepted as real
	EvRotationRelocation = 1u << 5,
	EvPositionReacquire = 1u << 6,        // position tracking came back after a loss
	EvRotationReacquire = 1u << 7,
	EvPositionLossStart = 1u << 8,
	EvRotationLossStart = 1u << 9,
	EvPredictionExpired = 1u << 10,       // grace period over, pose now held
	EvCommonModeHold = 1u << 11,          // device held because it moved with the headset glitch
	EvCommonModeAccepted = 1u << 12,      // the tracking space moved persistently, all devices were shifted together
	EvVelocityOverride = 1u << 13,        // device linear velocity replaced by the pose-implied velocity
	EvAngularVelocityOverride = 1u << 14,
	EvDuplicateTimestamp = 1u << 15,      // no new information, previous output re-emitted
	EvOutOfOrderTimestamp = 1u << 16,
	EvGapReinit = 1u << 17,               // long gap, filter restarted
};

struct Output {
	Vec3 position;
	Quat rotation;
	Vec3 velocity;
	Vec3 angularVelocity;
	// Diagnostics (valid for the sample that produced this output).
	uint32_t events = 0;
	double positionInnovation = 0;     // metres between the raw sample and the motion-model prediction
	double rotationInnovation = 0;     // radians
	double positionThreshold = 0;      // outlier threshold in force
	double rotationThreshold = 0;
	double spikeMagnitude = 0;         // peak innovation of the episode that just ended (metres / radians)
	double spikeDurationSec = 0;      // how long that episode lasted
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
	uint32_t commonModeHolds = 0;
	uint32_t velocityOverrides = 0;
	uint32_t angularVelocityOverrides = 0;
	uint32_t duplicateTimestamps = 0;
	uint32_t outOfOrderTimestamps = 0;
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
	// suppressRelocation: an outlier is held but never accepted as a relocation by this filter alone (used while the device
	// moves together with an unresolved headset glitch, see PoseStabilizer).
	void Process(const Sample& s, const DeviceParams& p, Output& out, bool suppressRelocation = false);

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
		double dt = 0;       // position channel
		double rotDt = 0;    // rotation channel
	};
	struct Suspect {
		bool active = false;
		double firstTime = 0;
		double candStart = 0;
		double candLast = 0;
		Vec3 candPos;
		Quat candRot;
		Vec3 candVel;
		double peak = 0;
		double threshold = 0;  // outlier threshold at the first deviation: frozen for the whole episode
	};

	bool Predict(double t, Predicted& pr) const;
	double PositionThreshold(const DeviceParams& p, double dt, double speed) const;
	double RotationThreshold(const DeviceParams& p, double dt, double angularSpeed) const;
	// Threshold in force right now: while an episode is being evaluated it stays frozen at its starting value, otherwise the
	// allowances that grow with the held time (0.5*a*dt^2, 0.3*v*dt) would eventually exceed the deviation and the spike would be
	// accepted as ordinary movement without any confirmation.
	double EffectivePositionThreshold(const DeviceParams& p, double dt, double speed) const;
	double EffectiveRotationThreshold(const DeviceParams& p, double dt, double angularSpeed) const;
	void InitFromSample(const Sample& s);
	Output BuildOutput(const Sample& s, const DeviceParams& p) const;
	void ProcessPosition(const Sample& s, const DeviceParams& p, double dt, Output& o, bool& predicted, bool& beyondGrace, bool suppressRelocation);
	void ProcessRotation(const Sample& s, const DeviceParams& p, double dt, Output& o, bool& predicted, bool& beyondGrace, bool suppressRelocation);
	bool WindowVelocity(double now, const Vec3& pos, Vec3& v) const;
	bool WindowAngularVelocity(double now, const Quat& rot, Vec3& w) const;
	void PushPositionHistory(double t, const Vec3& p);
	void PushRotationHistory(double t, const Quat& q);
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
	// Time of the last accepted sample of each channel. They MUST be separate: a held position channel (spike under evaluation)
	// has to keep predicting from its own last accepted sample while the rotation channel keeps accepting samples.
	double accPosTime = 0;
	double accRotTime = 0;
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

	// Short history of accepted samples, used to derive the pose-implied velocity over a window.
	static constexpr int kHistory = 48;
	struct PosHist { double t; Vec3 p; };
	struct RotHist { double t; Quat q; };
	PosHist posHist[kHistory] = {};
	RotHist rotHist[kHistory] = {};
	int posHistCount = 0, posHistHead = 0, rotHistCount = 0, rotHistHead = 0;
	bool posExpiryReported = false;
	bool rotExpiryReported = false;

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
	bool hmdJumpValid = false;       // the headset is currently an unresolved outlier episode
	double hmdJumpTime = 0;
	double hmdEpisodeStart = 0;
	bool coupledSeen = false;        // a controller moved with the headset during this episode
	Rigid hmdJump;
	void ApplyOriginShift(const Rigid& w, double t, const DeviceParams& hmdParams);
	bool originBlendActive = false;
	double originBlendStart = 0;
	double originBlendDuration = 0.1;
	Rigid originStart;  // correction at start of blend (maps new space back towards old space)
	Rigid CurrentOriginCorrection(double t);
	void ApplyOriginCorrection(const Rigid& c, Output& out) const;
	bool prevEnabled[DeviceCount] = {};
	uint32_t commonModeEvents = 0;
};

// Outlier threshold floors (the part of the threshold that does not depend on speed) for a strength in 0..1.
// Position: 30 cm * 0.1^strength  (strength 0.8 -> 4.8 cm, 1.0 -> 3.0 cm). Rotation: 40 deg * 0.1^strength.
double PositionOutlierFloor(double strength);
double RotationOutlierFloor(double strength);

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

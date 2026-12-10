#pragma once
// Lightweight, event-triggered tracking diagnostics for the pose pipeline.
//
// Purpose: tell apart WHERE a tracking anomaly comes from: the raw PVR input, the stabilizer, or the pose publication.
// For every sample of every device the tracking thread records one fixed-size Frame (raw PVR pose + status flags +
// velocities, stabilized pose, published SteamVR pose, stabilizer events) into a ring buffer in memory. Nothing is written to
// disk per sample. When an anomaly is detected, a window of frames around it (before and after) is copied out once and handed
// to a background writer thread that saves it as a CSV file, with a one-line summary appended to summary.csv.
//
// Anomaly detection runs on the RAW and PUBLISHED poses independently of the stabilizer, so it also works (and is most useful
// as a baseline) with smoothing switched off.
//
// Threading: Record() must be called from one thread (the PVR tracking thread). The writer thread only touches finished events.
// Cost on the tracking thread: copy of one ~450 byte frame plus a handful of comparisons per sample; one memcpy of the window
// and one short lock per captured event (at most one event per `minGapSec`, at most `maxEvents` per session).

#include "PoseStabilizer.h"

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace PoseDiag {

using PoseStab::Quat;
using PoseStab::Vec3;

enum FrameFlags : uint32_t {
	FlagStabilized = 1u << 0,       // the published pose came from the stabilizer (otherwise it equals the raw pose)
	FlagPoseValid = 1u << 1,        // DriverPose_t::poseIsValid as published
	FlagPredicted = 1u << 2,
	FlagPositionLostBeyondGrace = 1u << 3,
	FlagRotationLostBeyondGrace = 1u << 4,
	FlagPublished = 1u << 5,        // a pose was actually published for this sample (the HMD publishes nothing valid without orientation)
	FlagPositionValidInput = 1u << 6,   // validity as given to the stabilizer
	FlagRotationValidInput = 1u << 7,
};

struct Frame {
	double time = 0;       // PVR pose timestamp (seconds)
	double clockMs = 0;    // steady clock, milliseconds since diagnostics start
	double pvrNow = 0;     // PVR time at which the tracking state was queried
	double poseTimeOffset = 0;
	uint32_t statusFlags = 0;  // raw pvrStatus_* bits
	uint32_t events = 0;       // PoseStab::EventBits
	uint32_t flags = 0;        // FrameFlags
	int32_t trackingResult = 0;
	Vec3 rawPos;
	Quat rawRot;
	Vec3 rawVel, rawAng;
	Vec3 stabPos;
	Quat stabRot;
	Vec3 stabVel, stabAng;
	Vec3 pubPos;
	Quat pubRot;
	Vec3 pubVel, pubAng;
	double posInnovation = 0, rotInnovation = 0, posThreshold = 0, rotThreshold = 0;
	double spikeMagnitude = 0, spikeDurationSec = 0;
};

enum Trigger : uint32_t {
	TrigStabilizerEvent = 1u << 0,    // spike held/rejected, relocation, reacquisition, loss, common-mode, velocity override, ...
	TrigRawJump = 1u << 1,            // raw pose deviates from the raw motion model (position or rotation)
	TrigPublishedJump = 1u << 2,      // the same check on the pose that was published to SteamVR
	TrigValidityChange = 1u << 3,     // pvrStatus orientation/position bit changed
	TrigRawVelocityMismatch = 1u << 4,   // raw velocity disagrees with the motion of the raw poses
	TrigPublishedVelocityMismatch = 1u << 5,
	TrigTimestamp = 1u << 6,          // timestamp went backwards
};

struct Config {
	bool enable = true;
	int maxEvents = 40;          // per session (all devices)
	double preSec = 0.4;
	double postSec = 0.3;
	double minGapSec = 1.0;      // no new event on the same device until this long after the previous one was finalized
	double maxEventSec = 1.5;    // an event that keeps retriggering is closed after this long
	// Raw / published pose deviation from the motion model (metres, radians) that counts as an anomaly.
	double hmdPosJumpM = 0.03, controllerPosJumpM = 0.04;
	double hmdRotJumpRad = 5.0 * 3.14159265358979 / 180.0, controllerRotJumpRad = 8.0 * 3.14159265358979 / 180.0;
};

struct Event {
	int device = 0;
	int serial = 0;
	uint32_t triggers = 0;
	double triggerClockMs = 0;
	std::vector<Frame> frames;
	size_t triggerIndex = 0;  // index in `frames` of the first triggering frame
};

struct Counters {
	uint64_t frames = 0;
	// Status flag statistics: the key evidence for whether pvrStatus_PositionTracked is a usable validity signal.
	uint64_t orientationClear = 0;                    // samples without pvrStatus_OrientationTracked
	uint64_t positionSet = 0;                         // samples with pvrStatus_PositionTracked
	uint64_t positionClearWhileOrientationTracked = 0;
	uint64_t eventsCaptured = 0;
	uint64_t eventsSuppressed = 0;   // anomalies that were not captured (cooldown or session cap)
	uint64_t triggerCounts[7] = {};
	uint64_t duplicateTimestamps = 0;
	uint64_t nonMonotonicTimestamps = 0;
	double minDtSec = 1e9, maxDtSec = 0;     // between distinct sample timestamps
	double maxRawPosInnovationM = 0;          // raw pose vs raw motion model
	double maxRawRotInnovationRad = 0;
	double maxPublishedPosInnovationM = 0;
	double maxRawVelocityMismatch = 0;        // m/s
	// Noise of the reported velocity while the device is at rest (raw poses nearly stationary): RMS in m/s and rad/s.
	uint64_t restSamples = 0;
	double restRawVelSumSq = 0, restRawAngSumSq = 0, restPubVelSumSq = 0, restPubAngSumSq = 0;
};

class Diagnostics {
public:
	Diagnostics();
	~Diagnostics();
	void Configure(const Config& config);
	// Starts the writer thread. `directory` is created if needed. Without Start() events are only kept for TryPopEvent().
	void Start(const std::string& directory);
	void Stop();
	void ResetSession();

	// Hot path: call once per sample of a device (device index as PoseStab::DeviceIndex), from the tracking thread only.
	void Record(int device, const Frame& frame);

	Counters GetCounters(int device) const;
	std::string DescribeCounters(int device) const;
	// For tests and for the writer thread.
	bool TryPopEvent(Event& out);
	int FilesWritten() const;

private:
	struct Impl;
	std::unique_ptr<Impl> impl;
	void WriterLoop();
	std::thread writer;
};

std::string DescribeTriggers(uint32_t triggers);
std::string DescribeEvents(uint32_t events);
std::string EventToCsv(const Event& e, const char* deviceName);
std::string EventSummaryLine(const Event& e, const char* deviceName);
const char* DeviceName(int device);
// Monotonic milliseconds since the first call, for Frame::clockMs.
double SteadyClockMs();

}  // namespace PoseDiag

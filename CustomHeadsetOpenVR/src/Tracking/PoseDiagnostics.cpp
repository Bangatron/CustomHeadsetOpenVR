#include "PoseDiagnostics.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>

namespace PoseDiag {

using PoseStab::AngleBetween;
using PoseStab::Conjugate;
using PoseStab::Length;
using PoseStab::Multiply;
using PoseStab::Normalize;

static constexpr int kRing = 1024;
static constexpr int kDevices = PoseStab::DeviceCount;

double SteadyClockMs() {
	static const auto start = std::chrono::steady_clock::now();
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

const char* DeviceName(int device) {
	static const char* const names[] = {"hmd", "leftController", "rightController"};
	return (device >= 0 && device < kDevices) ? names[device] : "unknown";
}

static Vec3 Sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static Vec3 AddScaled(const Vec3& a, const Vec3& b, double s) { return {a.x + b.x * s, a.y + b.y * s, a.z + b.z * s}; }
static double Clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Rotation of `q` predicted forward by angular velocity `w` (rad/s, world frame) over dt.
static Quat Predicted(const Quat& q, const Vec3& w, double dt) {
	const double angle = Length(w) * dt;
	if (angle < 1e-12) {
		return q;
	}
	return Normalize(Multiply(PoseStab::FromAxisAngle(w, angle), q));
}

struct Diagnostics::Impl {
	struct Dev {
		std::vector<Frame> ring = std::vector<Frame>(kRing);
		uint64_t seq = 0;  // number of frames recorded so far; ring index = seq % kRing
		Counters c;
		bool havePrev = false;
		Frame prev;
		bool pending = false;
		uint32_t pendTriggers = 0;
		double startMs = 0, lastTriggerMs = 0;
		uint64_t triggerSeq = 0;
		double cooldownUntilMs = 0;
	};
	Config cfg;
	Dev dev[kDevices];
	int totalEvents = 0;
	int serial = 0;

	std::mutex m;
	std::condition_variable cv;
	std::deque<Event> queue;
	bool stop = false;
	bool started = false;
	std::string dir;
	std::atomic<int> files{0};

	const Frame& At(const Dev& d, uint64_t seqIndex) const { return d.ring[seqIndex % kRing]; }

	void Finalize(int device, double nowMs) {
		Dev& d = dev[device];
		Event e;
		e.device = device;
		e.serial = ++serial;
		e.triggers = d.pendTriggers;
		e.triggerClockMs = d.lastTriggerMs;
		const uint64_t oldest = d.seq > (uint64_t)kRing ? d.seq - kRing : 0;
		uint64_t first = d.triggerSeq;
		while (first > oldest && At(d, first - 1).clockMs >= d.startMs - cfg.preSec * 1000.0) {
			first--;
		}
		e.frames.reserve((size_t)(d.seq - first));
		for (uint64_t i = first; i < d.seq; i++) {
			e.frames.push_back(At(d, i));
		}
		e.triggerIndex = (size_t)(d.triggerSeq - first);
		d.pending = false;
		d.cooldownUntilMs = nowMs + cfg.minGapSec * 1000.0;
		d.c.eventsCaptured++;
		totalEvents++;
		{
			std::lock_guard<std::mutex> lock(m);
			queue.push_back(std::move(e));
		}
		cv.notify_one();
	}

	// Velocity implied by the pose over >= minSpan seconds, using the ring. Returns false if not enough history.
	// The current frame is the newest one (seq - 1); older frames are searched newest-first.
	bool WindowVelocity(const Dev& d, bool published, const Frame& now, double minSpan, Vec3& v) const {
		if (d.seq < 2) {
			return false;
		}
		const uint64_t oldest = d.seq > (uint64_t)kRing ? d.seq - kRing : 0;
		for (uint64_t idx = d.seq - 2;; idx--) {
			const Frame& f = At(d, idx);
			const double dt = now.time - f.time;
			if (dt >= minSpan) {
				const Vec3 d3 = Sub(published ? now.pubPos : now.rawPos, published ? f.pubPos : f.rawPos);
				v = {d3.x / dt, d3.y / dt, d3.z / dt};
				return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
			}
			if (idx == oldest) {
				return false;
			}
		}
	}
};

Diagnostics::Diagnostics() : impl(new Impl()) {}

Diagnostics::~Diagnostics() {
	Stop();
}

void Diagnostics::Configure(const Config& config) {
	impl->cfg = config;
}

int Diagnostics::FilesWritten() const {
	return impl->files.load();
}

void Diagnostics::ResetSession() {
	std::lock_guard<std::mutex> lock(impl->m);
	for (int i = 0; i < kDevices; i++) {
		Impl::Dev& d = impl->dev[i];
		d.seq = 0;
		d.c = Counters();
		d.havePrev = false;
		d.pending = false;
		d.cooldownUntilMs = 0;
	}
	impl->totalEvents = 0;
	impl->queue.clear();
}

void Diagnostics::Record(int device, const Frame& frame) {
	if (device < 0 || device >= kDevices || !impl->cfg.enable) {
		return;
	}
	Impl& im = *impl;
	Impl::Dev& d = im.dev[device];
	Counters& c = d.c;
	const Config& cfg = im.cfg;
	c.frames++;
	if (!(frame.statusFlags & 1)) {
		c.orientationClear++;
	} else if (!(frame.statusFlags & 2)) {
		c.positionClearWhileOrientationTracked++;
	}
	if (frame.statusFlags & 2) {
		c.positionSet++;
	}
	d.ring[d.seq % kRing] = frame;
	d.seq++;

	uint32_t trig = 0;
	const bool isHmd = device == PoseStab::DeviceHmd;
	const double posJump = isHmd ? cfg.hmdPosJumpM : cfg.controllerPosJumpM;
	const double rotJump = isHmd ? cfg.hmdRotJumpRad : cfg.controllerRotJumpRad;

	const uint32_t anomalyEvents = frame.events & ~(uint32_t)(PoseStab::EvDuplicateTimestamp);
	if (anomalyEvents) {
		trig |= TrigStabilizerEvent;
	}

	if (d.havePrev) {
		const Frame& prev = d.prev;
		const double dt = frame.time - prev.time;
		if (dt > 1e-6) {
			c.minDtSec = std::min(c.minDtSec, dt);
			c.maxDtSec = std::max(c.maxDtSec, dt);
			const bool bothTracked = (frame.statusFlags & 2) && (prev.statusFlags & 2);
			if (bothTracked) {
				const Vec3 pred = AddScaled(prev.rawPos, prev.rawVel, Clamp(dt, 0.0, 0.1));
				const double innov = Length(Sub(frame.rawPos, pred));
				c.maxRawPosInnovationM = std::max(c.maxRawPosInnovationM, innov);
				if (innov > posJump) {
					trig |= TrigRawJump;
				}
			}
			if ((frame.statusFlags & 1) && (prev.statusFlags & 1)) {
				const double ang = AngleBetween(frame.rawRot, Predicted(prev.rawRot, prev.rawAng, Clamp(dt, 0.0, 0.1)));
				c.maxRawRotInnovationRad = std::max(c.maxRawRotInnovationRad, ang);
				if (ang > rotJump) {
					trig |= TrigRawJump;
				}
			}
			if ((frame.flags & FlagPublished) && (prev.flags & FlagPublished) && (frame.flags & FlagPoseValid) && (prev.flags & FlagPoseValid)) {
				const Vec3 pred = AddScaled(prev.pubPos, prev.pubVel, Clamp(dt, 0.0, 0.1));
				const double innov = Length(Sub(frame.pubPos, pred));
				c.maxPublishedPosInnovationM = std::max(c.maxPublishedPosInnovationM, innov);
				if (innov > posJump) {
					trig |= TrigPublishedJump;
				}
				if (AngleBetween(frame.pubRot, Predicted(prev.pubRot, prev.pubAng, Clamp(dt, 0.0, 0.1))) > rotJump) {
					trig |= TrigPublishedJump;
				}
			}
		} else if (dt < -1e-6) {
			c.nonMonotonicTimestamps++;
			trig |= TrigTimestamp;
		} else {
			c.duplicateTimestamps++;
		}
		if ((frame.statusFlags & 3) != (prev.statusFlags & 3)) {
			trig |= TrigValidityChange;
		}

		// Velocity consistency and at-rest velocity noise (needs a 20 ms baseline in the ring).
		Vec3 wv;
		if (dt > 1e-6 && im.WindowVelocity(d, false, frame, 0.02, wv)) {
			const double mismatch = Length(Sub(frame.rawVel, wv));
			c.maxRawVelocityMismatch = std::max(c.maxRawVelocityMismatch, mismatch);
			if (mismatch > 2.0 + 0.5 * Length(wv) && (frame.statusFlags & 2)) {
				trig |= TrigRawVelocityMismatch;
			}
			if (Length(wv) < 0.03 && (frame.statusFlags & 2)) {
				c.restSamples++;
				c.restRawVelSumSq += Length(frame.rawVel) * Length(frame.rawVel);
				c.restRawAngSumSq += Length(frame.rawAng) * Length(frame.rawAng);
				c.restPubVelSumSq += Length(frame.pubVel) * Length(frame.pubVel);
				c.restPubAngSumSq += Length(frame.pubAng) * Length(frame.pubAng);
			}
		}
		Vec3 pv;
		if (dt > 1e-6 && (frame.flags & FlagPublished) && (frame.flags & FlagPoseValid) && im.WindowVelocity(d, true, frame, 0.02, pv)) {
			if (Length(Sub(frame.pubVel, pv)) > 2.0 + 0.5 * Length(pv)) {
				trig |= TrigPublishedVelocityMismatch;
			}
		}
	}
	d.prev = frame;
	d.havePrev = true;

	for (int bit = 0; bit < 7; bit++) {
		if (trig & (1u << bit)) {
			c.triggerCounts[bit]++;
		}
	}

	const double nowMs = frame.clockMs;
	if (d.pending) {
		if (trig) {
			d.pendTriggers |= trig;
			d.lastTriggerMs = nowMs;
		}
		if (nowMs - d.lastTriggerMs >= cfg.postSec * 1000.0 || nowMs - d.startMs >= cfg.maxEventSec * 1000.0) {
			im.Finalize(device, nowMs);
		}
	} else if (trig) {
		if (im.totalEvents >= cfg.maxEvents || nowMs < d.cooldownUntilMs) {
			c.eventsSuppressed++;
		} else {
			d.pending = true;
			d.pendTriggers = trig;
			d.startMs = d.lastTriggerMs = nowMs;
			d.triggerSeq = d.seq - 1;
		}
	}
}

Counters Diagnostics::GetCounters(int device) const {
	return (device >= 0 && device < kDevices) ? impl->dev[device].c : Counters();
}

std::string Diagnostics::DescribeCounters(int device) const {
	const Counters c = GetCounters(device);
	char buf[1800];
	const double n = c.restSamples ? (double)c.restSamples : 1.0;
	std::snprintf(buf, sizeof(buf),
		"%s: %llu samples (%llu without orientation tracking, %llu with PositionTracked set, %llu without PositionTracked while orientation tracked), %llu events captured (%llu suppressed); triggers: stabilizer %llu, rawJump %llu, publishedJump %llu, validityChange %llu, "
		"rawVelMismatch %llu, publishedVelMismatch %llu, timestamp %llu; timestamps: dt %.2f-%.1f ms, %llu duplicate, %llu backwards; "
		"max raw innovation %.1f mm / %.2f deg, max published innovation %.1f mm, max raw velocity mismatch %.2f m/s; "
		"at rest (%llu samples): raw velocity noise %.1f mm/s %.3f rad/s -> published %.1f mm/s %.3f rad/s",
		DeviceName(device), (unsigned long long)c.frames, (unsigned long long)c.orientationClear, (unsigned long long)c.positionSet,
		(unsigned long long)c.positionClearWhileOrientationTracked, (unsigned long long)c.eventsCaptured, (unsigned long long)c.eventsSuppressed,
		(unsigned long long)c.triggerCounts[0], (unsigned long long)c.triggerCounts[1], (unsigned long long)c.triggerCounts[2], (unsigned long long)c.triggerCounts[3],
		(unsigned long long)c.triggerCounts[4], (unsigned long long)c.triggerCounts[5], (unsigned long long)c.triggerCounts[6],
		c.minDtSec > 1e8 ? 0.0 : c.minDtSec * 1000.0, c.maxDtSec * 1000.0, (unsigned long long)c.duplicateTimestamps, (unsigned long long)c.nonMonotonicTimestamps,
		c.maxRawPosInnovationM * 1000.0, c.maxRawRotInnovationRad * 180.0 / 3.14159265358979, c.maxPublishedPosInnovationM * 1000.0, c.maxRawVelocityMismatch,
		(unsigned long long)c.restSamples, std::sqrt(c.restRawVelSumSq / n) * 1000.0, std::sqrt(c.restRawAngSumSq / n), std::sqrt(c.restPubVelSumSq / n) * 1000.0,
		std::sqrt(c.restPubAngSumSq / n));
	return buf;
}

bool Diagnostics::TryPopEvent(Event& out) {
	std::lock_guard<std::mutex> lock(impl->m);
	if (impl->queue.empty()) {
		return false;
	}
	out = std::move(impl->queue.front());
	impl->queue.pop_front();
	return true;
}

// ---------------------------------------------------------------- formatting

std::string DescribeTriggers(uint32_t t) {
	static const char* const names[] = {"StabilizerEvent", "RawJump", "PublishedJump", "ValidityChange", "RawVelocityMismatch", "PublishedVelocityMismatch", "Timestamp"};
	std::string s;
	for (int i = 0; i < 7; i++) {
		if (t & (1u << i)) {
			s += (s.empty() ? "" : "|");
			s += names[i];
		}
	}
	return s.empty() ? "none" : s;
}

std::string DescribeEvents(uint32_t e) {
	static const char* const names[] = {"PosSpikeHeld", "RotSpikeHeld", "PosSpikeRejected", "RotSpikeRejected", "PosRelocation", "RotRelocation", "PosReacquire",
		"RotReacquire", "PosLossStart", "RotLossStart", "PredictionExpired", "CommonModeHold", "CommonModeAccepted", "VelocityOverride", "AngVelocityOverride",
		"DuplicateTimestamp", "OutOfOrderTimestamp", "GapReinit"};
	std::string s;
	for (int i = 0; i < 18; i++) {
		if (e & (1u << i)) {
			s += (s.empty() ? "" : "|");
			s += names[i];
		}
	}
	return s;
}

static void AppendF(std::string& out, const char* fmt, ...) {
	char buf[512];
	va_list args;
	va_start(args, fmt);
	std::vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);
	out += buf;
}

std::string EventToCsv(const Event& e, const char* deviceName) {
	std::string s;
	s.reserve(e.frames.size() * 600 + 1024);
	AppendF(s, "# device=%s serial=%d triggers=%s trigger_frame_index=%zu frames=%zu\n", deviceName, e.serial, DescribeTriggers(e.triggers).c_str(), e.triggerIndex, e.frames.size());
	s += "# raw_* = pose/velocity exactly as reported by PVR; stab_* = stabilizer output (equals raw when smoothing is off); pub_* = pose written into DriverPose_t before SteamVR sees it\n";
	s += "# status bit0 = pvrStatus_OrientationTracked, bit1 = pvrStatus_PositionTracked. flags: 1 stabilized, 2 poseIsValid, 4 predicted, 8 posLostBeyondGrace, 16 rotLostBeyondGrace, 32 published, 64 posValidInput, 128 rotValidInput\n";
	s += "# positions in metres, quaternions x y z w, velocities m/s and rad/s, innovation/threshold in metres/radians, spike_dur in seconds\n";
	s += "t_rel_ms,time_s,clock_ms,pvr_now_s,pose_time_offset_s,status,flags,tracking_result,events_hex,events,"
	     "raw_px,raw_py,raw_pz,raw_qx,raw_qy,raw_qz,raw_qw,raw_vx,raw_vy,raw_vz,raw_wx,raw_wy,raw_wz,"
	     "stab_px,stab_py,stab_pz,stab_qx,stab_qy,stab_qz,stab_qw,stab_vx,stab_vy,stab_vz,stab_wx,stab_wy,stab_wz,"
	     "pub_px,pub_py,pub_pz,pub_qx,pub_qy,pub_qz,pub_qw,pub_vx,pub_vy,pub_vz,pub_wx,pub_wy,pub_wz,"
	     "pos_innov,rot_innov,pos_thr,rot_thr,spike_mag,spike_dur\n";
	const double t0 = e.frames.empty() ? 0.0 : e.frames[std::min(e.triggerIndex, e.frames.size() - 1)].clockMs;
	for (const Frame& f : e.frames) {
		AppendF(s, "%.3f,%.6f,%.3f,%.6f,%.6f,%u,%u,%d,%x,%s,", f.clockMs - t0, f.time, f.clockMs, f.pvrNow, f.poseTimeOffset, f.statusFlags, f.flags, f.trackingResult, f.events,
			DescribeEvents(f.events).c_str());
		AppendF(s, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,", f.rawPos.x, f.rawPos.y, f.rawPos.z, f.rawRot.x, f.rawRot.y, f.rawRot.z, f.rawRot.w,
			f.rawVel.x, f.rawVel.y, f.rawVel.z, f.rawAng.x, f.rawAng.y, f.rawAng.z);
		AppendF(s, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,", f.stabPos.x, f.stabPos.y, f.stabPos.z, f.stabRot.x, f.stabRot.y, f.stabRot.z, f.stabRot.w,
			f.stabVel.x, f.stabVel.y, f.stabVel.z, f.stabAng.x, f.stabAng.y, f.stabAng.z);
		AppendF(s, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,", f.pubPos.x, f.pubPos.y, f.pubPos.z, f.pubRot.x, f.pubRot.y, f.pubRot.z, f.pubRot.w,
			f.pubVel.x, f.pubVel.y, f.pubVel.z, f.pubAng.x, f.pubAng.y, f.pubAng.z);
		AppendF(s, "%.5f,%.5f,%.5f,%.5f,%.5f,%.4f\n", f.posInnovation, f.rotInnovation, f.posThreshold, f.rotThreshold, f.spikeMagnitude, f.spikeDurationSec);
	}
	return s;
}

std::string EventSummaryLine(const Event& e, const char* deviceName) {
	uint32_t allEvents = 0;
	double peakRaw = 0, peakPub = 0, maxSpikeMs = 0, peakRawRotDeg = 0;
	double peakDeviation = 0;  // largest |published - raw| position, the part the stabilizer changed
	for (size_t i = 0; i < e.frames.size(); i++) {
		const Frame& f = e.frames[i];
		allEvents |= f.events;
		maxSpikeMs = std::max(maxSpikeMs, f.spikeDurationSec * 1000.0);
		peakDeviation = std::max(peakDeviation, Length(Sub(f.pubPos, f.rawPos)));
		if (i > 0) {
			const Frame& p = e.frames[i - 1];
			const double dt = f.time - p.time;
			if (dt > 1e-6) {
				peakRaw = std::max(peakRaw, Length(Sub(f.rawPos, AddScaled(p.rawPos, p.rawVel, Clamp(dt, 0.0, 0.1)))));
				peakPub = std::max(peakPub, Length(Sub(f.pubPos, AddScaled(p.pubPos, p.pubVel, Clamp(dt, 0.0, 0.1)))));
				peakRawRotDeg = std::max(peakRawRotDeg, AngleBetween(f.rawRot, Predicted(p.rawRot, p.rawAng, Clamp(dt, 0.0, 0.1))) * 180.0 / 3.14159265358979);
			}
		}
	}
	const double durMs = e.frames.size() > 1 ? e.frames.back().clockMs - e.frames.front().clockMs : 0.0;
	std::string s;
	AppendF(s, "%d,%s,%s,%s,%zu,%.0f,%.1f,%.1f,%.1f,%.1f,%.0f", e.serial, deviceName, DescribeTriggers(e.triggers).c_str(), DescribeEvents(allEvents).c_str(), e.frames.size(), durMs,
		peakRaw * 1000.0, peakRawRotDeg, peakPub * 1000.0, peakDeviation * 1000.0, maxSpikeMs);
	return s;
}

// ---------------------------------------------------------------- writer thread

void Diagnostics::Start(const std::string& directory) {
	Stop();
	{
		std::lock_guard<std::mutex> lock(impl->m);
		impl->stop = false;
		impl->dir = directory;
		impl->started = true;
	}
	writer = std::thread([this] { WriterLoop(); });
}

void Diagnostics::Stop() {
	if (!writer.joinable()) {
		return;
	}
	{
		std::lock_guard<std::mutex> lock(impl->m);
		impl->stop = true;
	}
	impl->cv.notify_all();
	writer.join();
	impl->started = false;
}

void Diagnostics::WriterLoop() {
	namespace fs = std::filesystem;
	std::error_code ec;
	fs::create_directories(impl->dir, ec);
	for (;;) {
		Event e;
		{
			std::unique_lock<std::mutex> lock(impl->m);
			impl->cv.wait(lock, [this] { return impl->stop || !impl->queue.empty(); });
			if (impl->queue.empty()) {
				if (impl->stop) {
					return;
				}
				continue;
			}
			e = std::move(impl->queue.front());
			impl->queue.pop_front();
		}
		const char* name = DeviceName(e.device);
		const std::time_t now = std::time(nullptr);
		char stamp[32];
		std::tm tmv;
#ifdef _WIN32
		localtime_s(&tmv, &now);
#else
		localtime_r(&now, &tmv);
#endif
		std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &tmv);
		char fileName[160];
		std::snprintf(fileName, sizeof(fileName), "event-%04d-%s-%s.csv", e.serial, name, stamp);
		const fs::path path = fs::path(impl->dir) / fileName;
		{
			std::ofstream out(path, std::ios::binary);
			if (out) {
				out << EventToCsv(e, name);
			}
		}
		const fs::path summary = fs::path(impl->dir) / "summary.csv";
		const bool isNew = !fs::exists(summary, ec);
		std::ofstream sum(summary, std::ios::app | std::ios::binary);
		if (sum) {
			if (isNew) {
				sum << "serial,device,triggers,stabilizer_events,frames,window_ms,peak_raw_pos_innovation_mm,peak_raw_rot_innovation_deg,peak_published_pos_innovation_mm,"
				       "max_published_minus_raw_mm,max_spike_duration_ms,wall_time,file\n";
			}
			sum << EventSummaryLine(e, name) << "," << stamp << "," << fileName << "\n";
		}
		impl->files++;
	}
}

}  // namespace PoseDiag

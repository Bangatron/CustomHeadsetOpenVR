#include "TelemetryRecorder.h"

#include "../Driver/DriverLog.h"

#include <Windows.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <string>

namespace CaappTelemetry {
	namespace {
		constexpr uint32_t RecordTypeTracking = 1;
		constexpr uint32_t RecordTypeInput = 2;
		constexpr uint32_t RecordTypeLifecycle = 3;
		constexpr uint32_t RecordTypeFooter = 0xFFFF;
		constexpr uint16_t RecordingFormatVersion = 2;
		constexpr uint32_t EndianMarker = 0x01020304;

		#pragma pack(push, 1)
		struct FileRecordHeader {
			uint32_t type;
			uint32_t recordSize;
			uint64_t sequence;
			int64_t qpcTimestamp;
		};

		struct FileFooter {
			uint64_t recordsWritten;
			uint64_t droppedTrackingSamples;
			uint64_t droppedOtherRecords;
		};
		#pragma pack(pop)

		std::atomic<uint32_t> s_sessionCounter{ 0 };

		int64_t ReadQpc() {
			LARGE_INTEGER value = {};
			QueryPerformanceCounter(&value);
			return value.QuadPart;
		}
	}

	struct Recorder::QueueRecord {
		uint32_t type;
		uint64_t sequence;
		int64_t qpcTimestamp;
		union Payload {
			TrackingSample tracking;
			InputSample input;
			LifecycleSample lifecycle;
			FileFooter footer;
		} payload;
	};

	static_assert(sizeof(FileHeader) == 96, "Unexpected CAAPP file header layout");
	static_assert(sizeof(FileRecordHeader) == 24, "Unexpected CAAPP record header layout");
	static_assert(sizeof(PvrPoseSample) == 88, "Unexpected PVR pose layout");
	static_assert(sizeof(SteamPoseSample) == 280, "Unexpected SteamVR pose layout");
	static_assert(sizeof(DeviceSample) == 380, "Unexpected device sample layout");
	static_assert(sizeof(TrackingSample) == 1228, "Unexpected tracking sample layout");
	static_assert(sizeof(InputSample) == 60, "Unexpected v2 input sample layout");
	static_assert(sizeof(LifecycleSample) == 32, "Unexpected lifecycle sample layout");
	static_assert(sizeof(FileFooter) == 24, "Unexpected CAAPP footer layout");

	class Recorder::SubmissionGuard {
	public:
		SubmissionGuard(Recorder& recorder, SessionToken sessionToken)
			: recorder(recorder), admitted(recorder.TryEnterSubmission(sessionToken)) {
		}

		~SubmissionGuard() {
			if (admitted) {
				recorder.LeaveSubmission();
			}
		}

		explicit operator bool() const {
			return admitted;
		}

	private:
		Recorder& recorder;
		bool admitted;
	};

	Recorder& Recorder::Instance() {
		static Recorder recorder;
		return recorder;
	}

	Recorder::~Recorder() {
		StopForPvrSession();
	}

	bool Recorder::IsEnabledByEnvironment() const {
		const char* enabled = std::getenv("CAAPP_TELEMETRY");
		if (!enabled) {
			return false;
		}

		std::string value(enabled);
		std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
			return static_cast<char>(std::tolower(ch));
		});
		return value == "1" || value == "true" || value == "yes" || value == "on";
	}

	bool Recorder::StartForPvrSession() {
		std::lock_guard<std::mutex> stateLock(stateMutex);
		if (IsRecording()) {
			return true;
		}
		const uint64_t previousState = submissionState.load(std::memory_order_acquire);
		const uint32_t previousGeneration = static_cast<uint32_t>((previousState >> 32) & SubmissionGenerationMask);
		if (previousGeneration == SubmissionGenerationMask) {
			DriverLog("CAAPP telemetry disabled: session generation limit reached");
			return false;
		}
		const uint32_t nextGeneration = previousGeneration + 1;
		if (!IsEnabledByEnvironment()) {
			return false;
		}

		LARGE_INTEGER frequency = {};
		LARGE_INTEGER startQpc = {};
		if (!QueryPerformanceFrequency(&frequency) || !QueryPerformanceCounter(&startQpc)) {
			DriverLog("CAAPP telemetry disabled: QueryPerformanceCounter is unavailable");
			return false;
		}

		try {
			std::filesystem::path outputDirectory;
			if (const char* customDirectory = std::getenv("CAAPP_TELEMETRY_DIR")) {
				if (*customDirectory) {
					outputDirectory = std::filesystem::path(customDirectory);
				}
			}
			if (outputDirectory.empty()) {
				const char* localAppData = std::getenv("LOCALAPPDATA");
				if (!localAppData || !*localAppData) {
					DriverLog("CAAPP telemetry disabled: LOCALAPPDATA is not set");
					return false;
				}
				outputDirectory = std::filesystem::path(localAppData) / "CustomHeadsetOpenVR" / "CAAPPRecordings";
			}
			std::filesystem::create_directories(outputDirectory);

			queue = std::make_unique<QueueRecord[]>(QueueCapacity);
			wakeEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);
			if (!wakeEvent) {
				queue.reset();
				DriverLog("CAAPP telemetry disabled: could not create writer event");
				return false;
			}

			const uint32_t counter = s_sessionCounter.fetch_add(1);
			fileHeader = {};
			std::memcpy(fileHeader.magic, "CAAPPTLM", 8);
			fileHeader.version = RecordingFormatVersion;
			fileHeader.headerSize = sizeof(FileHeader);
			fileHeader.endianMarker = EndianMarker;
			fileHeader.recordHeaderSize = sizeof(FileRecordHeader);
			fileHeader.maximumRecordSize = static_cast<uint32_t>(sizeof(FileRecordHeader) + sizeof(TrackingSample));
			fileHeader.sessionIdHigh = (static_cast<uint64_t>(GetCurrentProcessId()) << 32) | counter;
			fileHeader.sessionIdLow = static_cast<uint64_t>(startQpc.QuadPart);
			fileHeader.qpcFrequency = frequency.QuadPart;
			fileHeader.startQpc = startQpc.QuadPart;
			FILETIME systemTime = {};
			GetSystemTimeAsFileTime(&systemTime);
			fileHeader.startUtcFileTime = (static_cast<uint64_t>(systemTime.dwHighDateTime) << 32) | systemTime.dwLowDateTime;

			std::ostringstream fileName;
			fileName << "caapp-" << GetCurrentProcessId() << "-" << std::hex
				<< static_cast<uint64_t>(startQpc.QuadPart) << "-" << counter << ".caapp";
			const auto recordingPath = outputDirectory / fileName.str();
			file.open(recordingPath, std::ios::binary | std::ios::out | std::ios::trunc);
			if (!file) {
				CloseHandle(static_cast<HANDLE>(wakeEvent));
				wakeEvent = nullptr;
				queue.reset();
				DriverLog("CAAPP telemetry disabled: could not create recording file");
				return false;
			}
			file.write(reinterpret_cast<const char*>(&fileHeader), sizeof(fileHeader));
			file.flush();
			if (!file) {
				file.close();
				CloseHandle(static_cast<HANDLE>(wakeEvent));
				wakeEvent = nullptr;
				queue.reset();
				DriverLog("CAAPP telemetry disabled: could not write recording header");
				return false;
			}

			queueHead = 0;
			queueTail = 0;
			queueCount = 0;
			nextRecordSequence = 0;
			recordsWritten = 0;
			droppedTrackingSamples = 0;
			droppedOtherRecords = 0;
			nextTrackingSampleId = 1;
			qpcFrequency = frequency.QuadPart;
			stopRequested = false;
			ioFailed = false;
			try {
				writerThread = std::thread(&Recorder::WriterThread, this);
			}
			catch (...) {
				file.close();
				CloseHandle(static_cast<HANDLE>(wakeEvent));
				wakeEvent = nullptr;
				queue.reset();
				throw;
			}
			submissionState.store(static_cast<uint64_t>(nextGeneration) << 32, std::memory_order_release);

			RecordLifecycle(CaptureSessionToken(), LifecycleEvent::RecorderStarted, -1, -1, 0, 0, 0.0);
			DriverLog("CAAPP telemetry recording to %s", recordingPath.string().c_str());
			return true;
		}
		catch (const std::exception& exception) {
			DriverLog("CAAPP telemetry disabled: %s", exception.what());
			return false;
		}
	}

	void Recorder::StopForPvrSession() {
		std::lock_guard<std::mutex> stateLock(stateMutex);
		if (!writerThread.joinable()) {
			return;
		}

		const uint64_t previousState = submissionState.fetch_or(SubmissionClosedBit, std::memory_order_acq_rel);
		const bool wasRecording = (previousState & SubmissionClosedBit) == 0;
		while ((submissionState.load(std::memory_order_acquire) & SubmissionCountMask) != 0) {
			std::this_thread::yield();
		}
		if (wasRecording) {
			AppendShutdownLifecycleRecord();
		}
		{
			std::lock_guard<std::mutex> queueLock(queueMutex);
			stopRequested.store(true, std::memory_order_release);
		}
		if (wakeEvent) {
			SetEvent(static_cast<HANDLE>(wakeEvent));
		}
		if (writerThread.joinable()) {
			writerThread.join();
		}
		if (file.is_open()) {
			file.close();
		}
		if (wakeEvent) {
			CloseHandle(static_cast<HANDLE>(wakeEvent));
			wakeEvent = nullptr;
		}
		queue.reset();
	}

	bool Recorder::IsRecording() const {
		return CaptureSessionToken() != InvalidSessionToken;
	}

	Recorder::SessionToken Recorder::CaptureSessionToken() const {
		const uint64_t state = submissionState.load(std::memory_order_acquire);
		if (state & SubmissionClosedBit) {
			return InvalidSessionToken;
		}
		return static_cast<SessionToken>((state >> 32) & SubmissionGenerationMask);
	}

	uint64_t Recorder::QpcFrequency() const {
		return qpcFrequency.load(std::memory_order_relaxed);
	}

	uint64_t Recorder::NextSampleId() {
		return nextTrackingSampleId.fetch_add(1, std::memory_order_relaxed);
	}

	bool Recorder::RecordTrackingSample(TrackingSample& sample, SessionToken sessionToken) {
		return TrySubmit(sessionToken, RecordTypeTracking, sample.qpcTimestamp, &sample, sizeof(sample), true);
	}

	bool Recorder::RecordInputSample(const pvrInputState& input, pvrResult queryResult, uint32_t side,
		int32_t deviceIndex, int32_t role, SessionToken sessionToken) {
		if (side >= 2 || sessionToken == InvalidSessionToken) {
			return false;
		}

		InputSample sample = {};
		sample.qpcTimestamp = ReadQpc();
		sample.qpcFrequency = QpcFrequency();
		sample.pvrTimestamp = input.TimeInSeconds;
		sample.steamDeviceIndex = deviceIndex;
		sample.role = role;
		sample.trigger = input.Trigger[side];
		sample.grip = input.Grip[side];
		sample.joystick[0] = input.JoyStick[side].x;
		sample.joystick[1] = input.JoyStick[side].y;
		sample.buttons = input.HandButtons[side];
		sample.touches = input.HandTouches[side];
		sample.pvrQueryResult = static_cast<int32_t>(queryResult);
		return TrySubmit(sessionToken, RecordTypeInput, sample.qpcTimestamp, &sample, sizeof(sample), false);
	}

	bool Recorder::RecordLifecycle(SessionToken sessionToken, LifecycleEvent event, int32_t role, int32_t deviceIndex,
		int32_t result, uint32_t statusFlags, double pvrTime) {
		if (sessionToken == InvalidSessionToken) {
			return false;
		}
		LifecycleSample sample = {};
		sample.event = static_cast<uint32_t>(event);
		sample.role = role;
		sample.steamDeviceIndex = deviceIndex;
		sample.result = result;
		sample.pvrStatusFlags = statusFlags;
		sample.pvrTime = pvrTime;
		return TrySubmit(sessionToken, RecordTypeLifecycle, ReadQpc(), &sample, sizeof(sample), false);
	}

	bool Recorder::TryEnterSubmission(SessionToken sessionToken) {
		if (sessionToken == InvalidSessionToken) {
			return false;
		}
		uint64_t state = submissionState.load(std::memory_order_acquire);
		while ((state & SubmissionClosedBit) == 0 &&
			static_cast<SessionToken>((state >> 32) & SubmissionGenerationMask) == sessionToken) {
			if ((state & SubmissionCountMask) == SubmissionCountMask) {
				return false;
			}
			if (submissionState.compare_exchange_weak(state, state + 1,
				std::memory_order_acq_rel, std::memory_order_acquire)) {
				return true;
			}
		}
		return false;
	}

	void Recorder::LeaveSubmission() {
		submissionState.fetch_sub(1, std::memory_order_release);
	}

	bool Recorder::TrySubmit(SessionToken sessionToken, uint32_t type, int64_t qpc,
		void* payload, size_t payloadSize, bool trackingSample) {
		SubmissionGuard submission(*this, sessionToken);
		if (!submission) {
			return false;
		}

#ifdef CAAPP_TELEMETRY_TESTING
		if (const auto hook = testHook.load(std::memory_order_acquire)) {
			hook(TestPoint::Admitted, testHookContext.load(std::memory_order_acquire));
		}
#endif

		LARGE_INTEGER begin = {};
		QueryPerformanceCounter(&begin);
		std::unique_lock<std::mutex> queueLock(queueMutex, std::try_to_lock);
		if (!queueLock.owns_lock()) {
		#ifdef CAAPP_TELEMETRY_TESTING
			if (const auto hook = testHook.load(std::memory_order_acquire)) {
				hook(TestPoint::QueueTryLockFailedBeforeDrop, testHookContext.load(std::memory_order_acquire));
			}
		#endif
			(trackingSample ? droppedTrackingSamples : droppedOtherRecords).fetch_add(1, std::memory_order_relaxed);
			return false;
		}
		if (queueCount == QueueCapacity || payloadSize > sizeof(queue[0].payload)) {
			(trackingSample ? droppedTrackingSamples : droppedOtherRecords).fetch_add(1, std::memory_order_relaxed);
			return false;
		}

		const size_t slotIndex = queueTail;
		QueueRecord& slot = queue[slotIndex];
		slot.type = type;
		slot.sequence = nextRecordSequence++;
		slot.qpcTimestamp = qpc;
		std::memcpy(&slot.payload, payload, payloadSize);
		queueTail = (queueTail + 1) % QueueCapacity;
		++queueCount;
		SetEvent(static_cast<HANDLE>(wakeEvent));

		if (trackingSample) {
			LARGE_INTEGER end = {};
			QueryPerformanceCounter(&end);
			slot.payload.tracking.recorderSubmitTicks = end.QuadPart - begin.QuadPart;
		}
		return true;
	}

	void Recorder::AppendShutdownLifecycleRecord() {
		LifecycleSample sample = {};
		sample.event = static_cast<uint32_t>(LifecycleEvent::RecorderStopped);
		QueueRecord* slot = nullptr;
		{
			std::lock_guard<std::mutex> queueLock(queueMutex);
			if (!queue || queueCount == QueueCapacity) {
				droppedOtherRecords.fetch_add(1, std::memory_order_relaxed);
				return;
			}
			slot = &queue[queueTail];
			slot->type = RecordTypeLifecycle;
			slot->sequence = nextRecordSequence++;
			slot->qpcTimestamp = ReadQpc();
			std::memcpy(&slot->payload.lifecycle, &sample, sizeof(sample));
			queueTail = (queueTail + 1) % QueueCapacity;
			++queueCount;
		}
		SetEvent(static_cast<HANDLE>(wakeEvent));
	}

	bool Recorder::TryPop(QueueRecord& record) {
		std::lock_guard<std::mutex> queueLock(queueMutex);
		if (!queueCount) {
			return false;
		}
		record = queue[queueHead];
		queueHead = (queueHead + 1) % QueueCapacity;
		--queueCount;
		return true;
	}

#ifdef CAAPP_TELEMETRY_TESTING
	void Recorder::SetTestHook(TestHook hook, void* context) {
		testHookContext.store(context, std::memory_order_release);
		testHook.store(hook, std::memory_order_release);
	}

	void Recorder::LockQueueForTesting() {
		queueMutex.lock();
	}

	void Recorder::UnlockQueueForTesting() {
		queueMutex.unlock();
	}
#endif

	void Recorder::WriterThread() {
		QueueRecord record = {};
		while (true) {
			WaitForSingleObject(static_cast<HANDLE>(wakeEvent), 100);
		#ifdef CAAPP_TELEMETRY_TESTING
			if (const auto hook = testHook.load(std::memory_order_acquire)) {
				hook(TestPoint::WriterBeforePop, testHookContext.load(std::memory_order_acquire));
			}
		#endif
			while (TryPop(record)) {
				WriteRecord(record);
			}
			if (stopRequested.load(std::memory_order_acquire)) {
				break;
			}
		}
		while (TryPop(record)) {
			WriteRecord(record);
		}
		FinalizeRecording();
	}

	void Recorder::WriteRecord(const QueueRecord& record) {
		if (ioFailed.load(std::memory_order_relaxed)) {
			(record.type == RecordTypeTracking ? droppedTrackingSamples : droppedOtherRecords).fetch_add(1, std::memory_order_relaxed);
			return;
		}

		FileRecordHeader header = {};
		header.type = record.type;
		header.sequence = record.sequence;
		header.qpcTimestamp = record.qpcTimestamp;
		size_t payloadSize = 0;
		const void* payload = nullptr;
		switch (record.type) {
		case RecordTypeTracking:
			payloadSize = sizeof(TrackingSample);
			payload = &record.payload.tracking;
			break;
		case RecordTypeInput:
			payloadSize = sizeof(InputSample);
			payload = &record.payload.input;
			break;
		case RecordTypeLifecycle:
			payloadSize = sizeof(LifecycleSample);
			payload = &record.payload.lifecycle;
			break;
		default:
			ioFailed = true;
			return;
		}
		header.recordSize = static_cast<uint32_t>(sizeof(header) + payloadSize);
		file.write(reinterpret_cast<const char*>(&header), sizeof(header));
		file.write(reinterpret_cast<const char*>(payload), static_cast<std::streamsize>(payloadSize));
		if (!file) {
			ioFailed = true;
			(record.type == RecordTypeTracking ? droppedTrackingSamples : droppedOtherRecords).fetch_add(1, std::memory_order_relaxed);
			return;
		}
		++recordsWritten;
	}

	void Recorder::FinalizeRecording() {
		if (ioFailed.load(std::memory_order_relaxed) || !file) {
			DriverLog("CAAPP telemetry recording is incomplete because the writer encountered an I/O error");
			return;
		}

		FileRecordHeader footerHeader = {};
		footerHeader.type = RecordTypeFooter;
		footerHeader.recordSize = static_cast<uint32_t>(sizeof(footerHeader) + sizeof(FileFooter));
		footerHeader.sequence = nextRecordSequence;
		footerHeader.qpcTimestamp = ReadQpc();
		FileFooter footer = {};
		footer.recordsWritten = recordsWritten;
		footer.droppedTrackingSamples = droppedTrackingSamples.load(std::memory_order_relaxed);
		footer.droppedOtherRecords = droppedOtherRecords.load(std::memory_order_relaxed);
		file.write(reinterpret_cast<const char*>(&footerHeader), sizeof(footerHeader));
		file.write(reinterpret_cast<const char*>(&footer), sizeof(footer));
		file.flush();
		if (!file) {
			ioFailed = true;
			DriverLog("CAAPP telemetry recording is incomplete because the footer could not be written");
			return;
		}

		fileHeader.complete = 1;
		fileHeader.recordsWritten = recordsWritten;
		fileHeader.droppedTrackingSamples = footer.droppedTrackingSamples;
		fileHeader.droppedOtherRecords = footer.droppedOtherRecords;
		file.seekp(0, std::ios::beg);
		file.write(reinterpret_cast<const char*>(&fileHeader), sizeof(fileHeader));
		file.flush();
		if (!file) {
			ioFailed = true;
			DriverLog("CAAPP telemetry recording footer exists, but its header could not be finalized");
		}
	}

	void CopyPvrPose(const pvrPoseStatef& source, PvrPoseSample& destination) {
		destination.position[0] = source.ThePose.Position.x;
		destination.position[1] = source.ThePose.Position.y;
		destination.position[2] = source.ThePose.Position.z;
		destination.orientation[0] = source.ThePose.Orientation.x;
		destination.orientation[1] = source.ThePose.Orientation.y;
		destination.orientation[2] = source.ThePose.Orientation.z;
		destination.orientation[3] = source.ThePose.Orientation.w;
		destination.linearVelocity[0] = source.LinearVelocity.x;
		destination.linearVelocity[1] = source.LinearVelocity.y;
		destination.linearVelocity[2] = source.LinearVelocity.z;
		destination.angularVelocity[0] = source.AngularVelocity.x;
		destination.angularVelocity[1] = source.AngularVelocity.y;
		destination.angularVelocity[2] = source.AngularVelocity.z;
		destination.linearAcceleration[0] = source.LinearAcceleration.x;
		destination.linearAcceleration[1] = source.LinearAcceleration.y;
		destination.linearAcceleration[2] = source.LinearAcceleration.z;
		destination.angularAcceleration[0] = source.AngularAcceleration.x;
		destination.angularAcceleration[1] = source.AngularAcceleration.y;
		destination.angularAcceleration[2] = source.AngularAcceleration.z;
		destination.timestamp = source.TimeInSeconds;
		destination.statusFlags = source.StatusFlags;
	}

	void CopySteamPose(const vr::DriverPose_t& source, SteamPoseSample& destination) {
		std::copy(std::begin(source.vecPosition), std::end(source.vecPosition), destination.position);
		destination.orientation[0] = source.qRotation.w;
		destination.orientation[1] = source.qRotation.x;
		destination.orientation[2] = source.qRotation.y;
		destination.orientation[3] = source.qRotation.z;
		std::copy(std::begin(source.vecVelocity), std::end(source.vecVelocity), destination.linearVelocity);
		std::copy(std::begin(source.vecAngularVelocity), std::end(source.vecAngularVelocity), destination.angularVelocity);
		std::copy(std::begin(source.vecAcceleration), std::end(source.vecAcceleration), destination.linearAcceleration);
		std::copy(std::begin(source.vecAngularAcceleration), std::end(source.vecAngularAcceleration), destination.angularAcceleration);
		destination.poseTimeOffset = source.poseTimeOffset;
		destination.worldFromDriverRotation[0] = source.qWorldFromDriverRotation.w;
		destination.worldFromDriverRotation[1] = source.qWorldFromDriverRotation.x;
		destination.worldFromDriverRotation[2] = source.qWorldFromDriverRotation.y;
		destination.worldFromDriverRotation[3] = source.qWorldFromDriverRotation.z;
		std::copy(std::begin(source.vecWorldFromDriverTranslation), std::end(source.vecWorldFromDriverTranslation), destination.worldFromDriverTranslation);
		destination.driverFromHeadRotation[0] = source.qDriverFromHeadRotation.w;
		destination.driverFromHeadRotation[1] = source.qDriverFromHeadRotation.x;
		destination.driverFromHeadRotation[2] = source.qDriverFromHeadRotation.y;
		destination.driverFromHeadRotation[3] = source.qDriverFromHeadRotation.z;
		std::copy(std::begin(source.vecDriverFromHeadTranslation), std::end(source.vecDriverFromHeadTranslation), destination.driverFromHeadTranslation);
		destination.result = static_cast<int32_t>(source.result);
		destination.poseIsValid = source.poseIsValid ? 1 : 0;
		destination.willDriftInYaw = source.willDriftInYaw ? 1 : 0;
		destination.shouldApplyHeadModel = source.shouldApplyHeadModel ? 1 : 0;
		destination.deviceIsConnected = source.deviceIsConnected ? 1 : 0;
	}
}
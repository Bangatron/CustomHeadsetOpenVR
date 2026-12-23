#pragma once

#include <PVR_Types.h>
#include <openvr_driver.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <memory>
#include <mutex>
#include <thread>

namespace CaappTelemetry {
	enum class LifecycleEvent : uint32_t {
		RecorderStarted = 1,
		RecorderStopped,
		PvrSessionCreated,
		PvrSessionTerminated,
		ControllerRegistered,
		ControllerConnected,
		ControllerDisconnected,
		ControllerReconnected,
		ControllerTrackingAcquired,
		HmdTrackingLost,
		HmdTrackingRegained,
		TrackingRecentered,
	};

	#pragma pack(push, 1)
	struct PvrPoseSample {
		float position[3];
		float orientation[4];
		float linearVelocity[3];
		float angularVelocity[3];
		float linearAcceleration[3];
		float angularAcceleration[3];
		double timestamp;
		uint32_t statusFlags;
	};

	struct SteamPoseSample {
		double position[3];
		double orientation[4];
		double linearVelocity[3];
		double angularVelocity[3];
		double linearAcceleration[3];
		double angularAcceleration[3];
		double poseTimeOffset;
		double worldFromDriverRotation[4];
		double worldFromDriverTranslation[3];
		double driverFromHeadRotation[4];
		double driverFromHeadTranslation[3];
		int32_t result;
		uint8_t poseIsValid;
		uint8_t willDriftInYaw;
		uint8_t shouldApplyHeadModel;
		uint8_t deviceIsConnected;
	};

	struct DeviceSample {
		PvrPoseSample pvr;
		SteamPoseSample steam;
		int32_t steamDeviceIndex;
		int32_t role;
		uint8_t isRegistered;
		uint8_t driverConnected;
		uint8_t pvrDeviceConnected;
		uint8_t reserved;
	};

	struct TrackingSample {
		uint64_t sampleId;
		int64_t qpcTimestamp;
		uint64_t qpcFrequency;
		double pvrTimeAtQuery;
		int64_t queryStartQpc;
		int64_t queryCompleteQpc;
		int64_t lockWaitTicks;
		int64_t queryDurationTicks;
		int64_t updateIntervalTicks;
		int64_t recorderSubmitTicks;
		int32_t pvrQueryResult;
		uint32_t reserved;
		DeviceSample hmd;
		DeviceSample controllers[2];
	};

	struct InputSample {
		int64_t qpcTimestamp;
		uint64_t qpcFrequency;
		double pvrTimestamp;
		int32_t steamDeviceIndex;
		int32_t role;
		float trigger;
		float grip;
		float joystick[2];
		uint32_t buttons;
		uint32_t touches;
		int32_t pvrQueryResult;
	};

	struct LifecycleSample {
		uint32_t event;
		int32_t role;
		int32_t steamDeviceIndex;
		int32_t result;
		uint32_t pvrStatusFlags;
		uint32_t reserved;
		double pvrTime;
	};

	struct FileHeader {
		char magic[8];
		uint16_t version;
		uint16_t headerSize;
		uint32_t endianMarker;
		uint32_t recordHeaderSize;
		uint32_t maximumRecordSize;
		uint64_t sessionIdHigh;
		uint64_t sessionIdLow;
		int64_t qpcFrequency;
		int64_t startQpc;
		uint64_t startUtcFileTime;
		uint8_t complete;
		uint8_t reserved[7];
		uint64_t recordsWritten;
		uint64_t droppedTrackingSamples;
		uint64_t droppedOtherRecords;
	};
	#pragma pack(pop)

	class Recorder {
	public:
		using SessionToken = uint32_t;
		static constexpr SessionToken InvalidSessionToken = 0;

		static Recorder& Instance();

		bool StartForPvrSession();
		void StopForPvrSession();
		bool IsRecording() const;
		SessionToken CaptureSessionToken() const;
		uint64_t QpcFrequency() const;
		uint64_t NextSampleId();
		bool RecordTrackingSample(TrackingSample& sample, SessionToken sessionToken);
		bool RecordInputSample(const pvrInputState& input, pvrResult queryResult, uint32_t side,
			int32_t deviceIndex, int32_t role, SessionToken sessionToken);
		bool RecordLifecycle(SessionToken sessionToken, LifecycleEvent event, int32_t role = -1,
			int32_t deviceIndex = -1, int32_t result = 0, uint32_t statusFlags = 0, double pvrTime = 0.0);

#ifdef CAAPP_TELEMETRY_TESTING
		enum class TestPoint { Admitted, QueueTryLockFailedBeforeDrop, WriterBeforePop };
		using TestHook = void (*)(TestPoint point, void* context);
		void SetTestHook(TestHook hook, void* context);
		void LockQueueForTesting();
		void UnlockQueueForTesting();
#endif

	private:
		Recorder() = default;
		~Recorder();
		Recorder(const Recorder&) = delete;
		Recorder& operator=(const Recorder&) = delete;

		struct QueueRecord;
		class SubmissionGuard;
		static constexpr size_t QueueCapacity = 8192;
		static constexpr uint64_t SubmissionClosedBit = uint64_t{ 1 } << 63;
		static constexpr uint64_t SubmissionCountMask = 0xFFFFFFFFull;
		static constexpr uint32_t SubmissionGenerationMask = 0x7FFFFFFFu;

		bool IsEnabledByEnvironment() const;
		bool TryEnterSubmission(SessionToken sessionToken);
		void LeaveSubmission();
		bool TrySubmit(SessionToken sessionToken, uint32_t type, int64_t qpc,
			void* payload, size_t payloadSize, bool trackingSample);
		void AppendShutdownLifecycleRecord();
		bool TryPop(QueueRecord& record);
		void WriterThread();
		void WriteRecord(const QueueRecord& record);
		void FinalizeRecording();

		mutable std::mutex stateMutex;
		std::mutex queueMutex;
		std::unique_ptr<QueueRecord[]> queue;
		std::ofstream file;
		FileHeader fileHeader{};
		std::thread writerThread;
		void* wakeEvent = nullptr;
		size_t queueHead = 0;
		size_t queueTail = 0;
		size_t queueCount = 0;
		uint64_t nextRecordSequence = 0;
		uint64_t recordsWritten = 0;
		std::atomic<uint64_t> droppedTrackingSamples{ 0 };
		std::atomic<uint64_t> droppedOtherRecords{ 0 };
		std::atomic<uint64_t> nextTrackingSampleId{ 1 };
		std::atomic<uint64_t> qpcFrequency{ 0 };
		std::atomic<uint64_t> submissionState{ SubmissionClosedBit };
		std::atomic<bool> stopRequested{ false };
		std::atomic<bool> ioFailed{ false };
#ifdef CAAPP_TELEMETRY_TESTING
		std::atomic<TestHook> testHook{ nullptr };
		std::atomic<void*> testHookContext{ nullptr };
#endif
	};

	void CopyPvrPose(const pvrPoseStatef& source, PvrPoseSample& destination);
	void CopySteamPose(const vr::DriverPose_t& source, SteamPoseSample& destination);
}
#include "../../../CustomHeadsetOpenVR/src/Telemetry/TelemetryRecorder.h"

#include <Windows.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

void DriverLog(const char*, ...) {
}

namespace {
	#pragma pack(push, 1)
	struct TestFileHeader {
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

	struct TestRecordHeader {
		uint32_t type;
		uint32_t recordSize;
		uint64_t sequence;
		int64_t qpcTimestamp;
	};

	struct TestFooter {
		uint64_t recordsWritten;
		uint64_t droppedTrackingSamples;
		uint64_t droppedOtherRecords;
	};
	#pragma pack(pop)

	static_assert(sizeof(TestFileHeader) == 96);
	static_assert(sizeof(TestRecordHeader) == 24);
	static_assert(sizeof(TestFooter) == 24);

	void Require(bool condition, const char* message) {
		if (!condition) {
			throw std::runtime_error(message);
		}
	}

	void SetEnvironment(const char* name, const std::string& value) {
		if (_putenv_s(name, value.c_str()) != 0) {
			throw std::runtime_error("could not set test environment variable");
		}
	}

	struct TestCleanup {
		std::filesystem::path outputDirectory;
		bool ownsOutputDirectory = false;

		~TestCleanup() {
			CaappTelemetry::Recorder::Instance().StopForPvrSession();
			std::error_code error;
			if (ownsOutputDirectory) {
				std::filesystem::remove_all(outputDirectory, error);
			}
			_putenv_s("CAAPP_TELEMETRY", "");
			_putenv_s("CAAPP_TELEMETRY_DIR", "");
		}
	};

	struct RecordingStats {
		TestFileHeader header = {};
		TestFooter footer = {};
		uint64_t trackingRecords = 0;
		uint64_t inputRecords = 0;
		uint64_t lifecycleRecords = 0;
		uint64_t footerSequence = 0;
		int64_t totalSubmissionTicks = 0;
		int64_t maximumSubmissionTicks = 0;
		std::vector<int32_t> inputQueryResults;
		std::vector<int32_t> trackingMarkers;
		std::vector<uint64_t> trackingSampleIds;
	};

	class HookPause {
	public:
		explicit HookPause(CaappTelemetry::Recorder::TestPoint point) : point(point) {
		}

		static void Hook(CaappTelemetry::Recorder::TestPoint point, void* context) {
			auto& pause = *static_cast<HookPause*>(context);
			if (pause.point != point) {
				return;
			}
			std::unique_lock<std::mutex> lock(pause.mutex);
			if (pause.reached) {
				return;
			}
			pause.reached = true;
			pause.condition.notify_all();
			pause.condition.wait(lock, [&pause] { return pause.released; });
		}

		void WaitUntilReached() {
			std::unique_lock<std::mutex> lock(mutex);
			Require(condition.wait_for(lock, std::chrono::seconds(10), [this] { return reached; }),
				"test hook was not reached");
		}

		void Release() {
			std::lock_guard<std::mutex> lock(mutex);
			released = true;
			condition.notify_all();
		}

	private:
		CaappTelemetry::Recorder::TestPoint point;
		std::mutex mutex;
		std::condition_variable condition;
		bool reached = false;
		bool released = false;
	};

	CaappTelemetry::TrackingSample MakeTrackingSample(uint64_t frequency, int32_t marker = 0) {
		CaappTelemetry::TrackingSample sample = {};
		LARGE_INTEGER timestamp = {};
		QueryPerformanceCounter(&timestamp);
		sample.qpcTimestamp = timestamp.QuadPart;
		sample.qpcFrequency = frequency;
		sample.queryStartQpc = timestamp.QuadPart;
		sample.queryCompleteQpc = timestamp.QuadPart + 1;
		sample.queryDurationTicks = 1;
		sample.pvrQueryResult = marker;
		return sample;
	}

	bool SubmitTrackingSample(CaappTelemetry::Recorder& recorder, CaappTelemetry::TrackingSample sample,
		CaappTelemetry::Recorder::SessionToken sessionToken) {
		sample.sampleId = recorder.NextSampleId();
		return recorder.RecordTrackingSample(sample, sessionToken);
	}

	RecordingStats ReadRecording(const std::filesystem::path& directory) {
		std::vector<std::filesystem::path> paths;
		for (const auto& entry : std::filesystem::directory_iterator(directory)) {
			if (entry.path().extension() == ".caapp") {
				paths.push_back(entry.path());
			}
		}
		Require(paths.size() == 1, "expected exactly one recording in test directory");
		std::ifstream recording(paths.front(), std::ios::binary);
		Require(static_cast<bool>(recording), "could not open generated recording");
		RecordingStats stats;
		recording.read(reinterpret_cast<char*>(&stats.header), sizeof(stats.header));
		Require(static_cast<bool>(recording), "recording header is truncated");
		Require(std::string(stats.header.magic, sizeof(stats.header.magic)) == "CAAPPTLM", "recording magic is invalid");
		Require(stats.header.version == 2 && stats.header.complete == 1, "recording was not finalized as v2");
		Require(stats.header.maximumRecordSize == sizeof(TestRecordHeader) + sizeof(CaappTelemetry::TrackingSample),
			"advertised maximum record size is incorrect");

		uint64_t expectedSequence = 0;
		while (true) {
			TestRecordHeader recordHeader = {};
			recording.read(reinterpret_cast<char*>(&recordHeader), sizeof(recordHeader));
			if (recording.eof() && recording.gcount() == 0) {
				break;
			}
			Require(static_cast<bool>(recording), "record header is truncated");
			Require(recordHeader.sequence == expectedSequence, "record sequence is not contiguous");
			++expectedSequence;
			Require(recordHeader.recordSize >= sizeof(recordHeader), "record size is invalid");
			const uint32_t payloadSize = recordHeader.recordSize - sizeof(recordHeader);
			if (recordHeader.type == 1) {
				Require(payloadSize == sizeof(CaappTelemetry::TrackingSample), "tracking payload size is invalid");
				CaappTelemetry::TrackingSample sample = {};
				recording.read(reinterpret_cast<char*>(&sample), sizeof(sample));
				Require(static_cast<bool>(recording), "tracking payload is truncated");
				stats.totalSubmissionTicks += sample.recorderSubmitTicks;
				stats.maximumSubmissionTicks = (std::max)(stats.maximumSubmissionTicks, sample.recorderSubmitTicks);
				stats.trackingMarkers.push_back(sample.pvrQueryResult);
				stats.trackingSampleIds.push_back(sample.sampleId);
				++stats.trackingRecords;
			}
			else if (recordHeader.type == 2) {
				Require(payloadSize == sizeof(CaappTelemetry::InputSample), "v2 input payload size is invalid");
				CaappTelemetry::InputSample sample = {};
				recording.read(reinterpret_cast<char*>(&sample), sizeof(sample));
				Require(static_cast<bool>(recording), "input payload is truncated");
				stats.inputQueryResults.push_back(sample.pvrQueryResult);
				++stats.inputRecords;
			}
			else if (recordHeader.type == 3) {
				Require(payloadSize == sizeof(CaappTelemetry::LifecycleSample), "lifecycle payload size is invalid");
				recording.seekg(payloadSize, std::ios::cur);
				Require(static_cast<bool>(recording), "lifecycle payload is truncated");
				++stats.lifecycleRecords;
			}
			else if (recordHeader.type == 0xFFFF) {
				Require(payloadSize == sizeof(TestFooter), "footer size is invalid");
				recording.read(reinterpret_cast<char*>(&stats.footer), sizeof(stats.footer));
				Require(static_cast<bool>(recording), "footer is truncated");
				stats.footerSequence = recordHeader.sequence;
				break;
			}
			else {
				throw std::runtime_error("unexpected record type in stress recording");
			}
		}

		Require(recording.peek() == std::char_traits<char>::eof(), "unexpected data follows footer");
		Require(stats.header.recordsWritten == stats.footer.recordsWritten, "header/footer record counts differ");
		Require(stats.header.recordsWritten == stats.trackingRecords + stats.inputRecords + stats.lifecycleRecords,
			"written record count is inconsistent");
		Require(stats.footerSequence == stats.header.recordsWritten, "footer sequence is inconsistent");
		Require(stats.header.droppedTrackingSamples == stats.footer.droppedTrackingSamples,
			"tracking drop counts differ");
		Require(stats.header.droppedOtherRecords == stats.footer.droppedOtherRecords, "other drop counts differ");
		return stats;
	}

	std::filesystem::path MakeSessionDirectory(const std::filesystem::path& root, const char* name) {
		auto directory = root / name;
		Require(std::filesystem::create_directory(directory), "could not create session test directory");
		SetEnvironment("CAAPP_TELEMETRY_DIR", directory.string());
		return directory;
	}

	void WaitUntilClosed(CaappTelemetry::Recorder& recorder) {
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
		while (recorder.IsRecording() && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::yield();
		}
		Require(!recorder.IsRecording(), "Stop did not close producer admission");
	}
}

int main(int argc, char** argv) {
	try {
		Require(argc == 2, "usage: TelemetryRecorderStressTest <existing-output-root>");
		LARGE_INTEGER start = {};
		QueryPerformanceCounter(&start);
		TestCleanup cleanup;
		cleanup.outputDirectory = std::filesystem::path(argv[1]) /
			("recorder-stress-" + std::to_string(GetCurrentProcessId()) + "-" + std::to_string(start.QuadPart));
		Require(std::filesystem::create_directory(cleanup.outputDirectory), "test output directory already exists");
		cleanup.ownsOutputDirectory = true;
		SetEnvironment("CAAPP_TELEMETRY", "1");

		auto& recorder = CaappTelemetry::Recorder::Instance();
		const auto concurrentDirectory = MakeSessionDirectory(cleanup.outputDirectory, "concurrent");
		Require(recorder.StartForPvrSession(), "concurrent-producer recording failed to start");
		const auto concurrentToken = recorder.CaptureSessionToken();
		const uint64_t qpcFrequency = recorder.QpcFrequency();
		Require(qpcFrequency > 0, "recorder did not publish its QPC frequency");

		constexpr uint32_t ProducerCount = 8;
		constexpr uint32_t SamplesPerProducer = 5'000;
		std::atomic<uint64_t> concurrentAccepted{ 0 };
		std::vector<std::thread> producers;
		producers.reserve(ProducerCount);
		for (uint32_t producer = 0; producer < ProducerCount; ++producer) {
			producers.emplace_back([&recorder, qpcFrequency, concurrentToken, producer,
				SamplesPerProducer, &concurrentAccepted] {
				for (uint32_t i = 0; i < SamplesPerProducer; ++i) {
					auto sample = MakeTrackingSample(qpcFrequency,
						static_cast<int32_t>(producer * SamplesPerProducer + i));
					if (SubmitTrackingSample(recorder, sample, concurrentToken)) {
						concurrentAccepted.fetch_add(1, std::memory_order_relaxed);
					}
				}
			});
		}
		for (auto& producer : producers) {
			producer.join();
		}
		recorder.StopForPvrSession();
		const auto concurrentStats = ReadRecording(concurrentDirectory);
		const uint64_t concurrentAttempts = static_cast<uint64_t>(ProducerCount) * SamplesPerProducer;
		Require(concurrentStats.trackingRecords == concurrentAccepted.load(),
			"concurrent accepted count does not match written tracking records");
		Require(concurrentStats.trackingRecords + concurrentStats.footer.droppedTrackingSamples == concurrentAttempts,
			"concurrent submissions were not accepted or dropped exactly once");
		std::unordered_set<int32_t> concurrentMarkers;
		std::unordered_set<uint64_t> concurrentSampleIds;
		for (const int32_t marker : concurrentStats.trackingMarkers) {
			Require(marker >= 0 && static_cast<uint64_t>(marker) < concurrentAttempts,
				"concurrent producer payload was corrupted");
			Require(concurrentMarkers.insert(marker).second, "concurrent producer payload was duplicated");
		}
		Require(concurrentMarkers.size() == concurrentStats.trackingRecords,
			"concurrent producer payload count is inconsistent");
		for (const uint64_t sampleId : concurrentStats.trackingSampleIds) {
			Require(sampleId != 0 && concurrentSampleIds.insert(sampleId).second,
				"concurrent tracking sample ID was missing or duplicated");
		}

		const auto saturatedDirectory = MakeSessionDirectory(cleanup.outputDirectory, "queue-saturation");
		HookPause writerPause(CaappTelemetry::Recorder::TestPoint::WriterBeforePop);
		recorder.SetTestHook(&HookPause::Hook, &writerPause);
		Require(recorder.StartForPvrSession(), "queue-saturation recording failed to start");
		writerPause.WaitUntilReached();
		const auto saturatedToken = recorder.CaptureSessionToken();
		constexpr uint32_t QueueCapacity = 8192;
		for (uint32_t i = 0; i < QueueCapacity; ++i) {
			auto sample = MakeTrackingSample(qpcFrequency, static_cast<int32_t>(i));
			const bool accepted = SubmitTrackingSample(recorder, sample, saturatedToken);
			Require(accepted == (i < QueueCapacity - 1), "bounded queue saturation outcome was unexpected");
		}
		std::atomic<bool> saturationStopDone{ false };
		std::thread saturationStop([&] {
			recorder.StopForPvrSession();
			saturationStopDone.store(true, std::memory_order_release);
		});
		WaitUntilClosed(recorder);
		Require(!saturationStopDone.load(std::memory_order_acquire), "Stop did not wait for the paused writer");
		writerPause.Release();
		saturationStop.join();
		recorder.SetTestHook(nullptr, nullptr);
		const auto saturatedStats = ReadRecording(saturatedDirectory);
		Require(saturatedStats.trackingRecords == QueueCapacity - 1, "queue-full tracking record count is wrong");
		Require(saturatedStats.footer.droppedTrackingSamples == 1, "queue-full drop was not counted exactly once");
		Require(saturatedStats.footer.droppedOtherRecords == 1,
			"full-queue shutdown lifecycle drop was not counted exactly once");

		const auto admissionDirectory = MakeSessionDirectory(cleanup.outputDirectory, "admission-barrier");
		Require(recorder.StartForPvrSession(), "admission-barrier recording failed to start");
		const auto admissionToken = recorder.CaptureSessionToken();
		HookPause admittedPause(CaappTelemetry::Recorder::TestPoint::Admitted);
		recorder.SetTestHook(&HookPause::Hook, &admittedPause);
		std::atomic<bool> admittedResult{ false };
		std::thread admittedProducer([&] {
			auto sample = MakeTrackingSample(qpcFrequency, 900001);
			admittedResult.store(SubmitTrackingSample(recorder, sample, admissionToken), std::memory_order_release);
		});
		admittedPause.WaitUntilReached();
		std::atomic<bool> admissionStopDone{ false };
		std::thread admissionStop([&] {
			recorder.StopForPvrSession();
			admissionStopDone.store(true, std::memory_order_release);
		});
		WaitUntilClosed(recorder);
		Require(!admissionStopDone.load(std::memory_order_acquire), "Stop finalized before an admitted producer completed");
		admittedPause.Release();
		admittedProducer.join();
		admissionStop.join();
		recorder.SetTestHook(nullptr, nullptr);
		Require(admittedResult.load(std::memory_order_acquire), "admitted submission was rejected after Stop began");
		const auto admissionStats = ReadRecording(admissionDirectory);
		Require(admissionStats.trackingRecords == 1 && admissionStats.footer.droppedTrackingSamples == 0,
			"admitted producer outcome was not reflected in the final recording");

		const auto failedLockDirectory = MakeSessionDirectory(cleanup.outputDirectory, "failed-try-lock");
		Require(recorder.StartForPvrSession(), "failed-try-lock recording failed to start");
		const auto failedLockToken = recorder.CaptureSessionToken();
		HookPause failedLockPause(CaappTelemetry::Recorder::TestPoint::QueueTryLockFailedBeforeDrop);
		recorder.SetTestHook(&HookPause::Hook, &failedLockPause);
		recorder.LockQueueForTesting();
		std::atomic<bool> failedLockResult{ true };
		std::thread failedLockProducer([&] {
			auto sample = MakeTrackingSample(qpcFrequency, 900002);
			failedLockResult.store(SubmitTrackingSample(recorder, sample, failedLockToken), std::memory_order_release);
		});
		failedLockPause.WaitUntilReached();
		std::atomic<bool> failedLockStopDone{ false };
		std::thread failedLockStop([&] {
			recorder.StopForPvrSession();
			failedLockStopDone.store(true, std::memory_order_release);
		});
		WaitUntilClosed(recorder);
		Require(!failedLockStopDone.load(std::memory_order_acquire), "Stop missed the paused failed-lock producer");
		recorder.UnlockQueueForTesting();
		failedLockPause.Release();
		failedLockProducer.join();
		failedLockStop.join();
		recorder.SetTestHook(nullptr, nullptr);
		Require(!failedLockResult.load(std::memory_order_acquire), "forced queue-lock contention was accepted");
		const auto failedLockStats = ReadRecording(failedLockDirectory);
		Require(failedLockStats.trackingRecords == 0 && failedLockStats.footer.droppedTrackingSamples == 1,
			"failed try-lock drop was missing from the final footer");
		Require(failedLockStats.footer.droppedOtherRecords == 0,
			"failed try-lock submission was attributed to the wrong drop counter");

		const auto sampleIdGapDirectory = MakeSessionDirectory(cleanup.outputDirectory, "sample-id-gap");
		Require(recorder.StartForPvrSession(), "sample-id-gap recording failed to start");
		const auto sampleIdGapToken = recorder.CaptureSessionToken();
		HookPause sampleIdDropPause(CaappTelemetry::Recorder::TestPoint::QueueTryLockFailedBeforeDrop);
		recorder.SetTestHook(&HookPause::Hook, &sampleIdDropPause);
		recorder.LockQueueForTesting();
		std::atomic<bool> sampleIdDropResult{ true };
		std::thread sampleIdDropProducer([&] {
			auto sample = MakeTrackingSample(qpcFrequency, 900005);
			sampleIdDropResult.store(SubmitTrackingSample(recorder, sample, sampleIdGapToken), std::memory_order_release);
		});
		sampleIdDropPause.WaitUntilReached();
		recorder.UnlockQueueForTesting();
		sampleIdDropPause.Release();
		sampleIdDropProducer.join();
		recorder.SetTestHook(nullptr, nullptr);
		Require(!sampleIdDropResult.load(std::memory_order_acquire), "forced sample-ID drop was accepted");
		auto afterDropSample = MakeTrackingSample(qpcFrequency, 900006);
		Require(SubmitTrackingSample(recorder, afterDropSample, sampleIdGapToken),
			"tracking sample after the forced drop was rejected");
		recorder.StopForPvrSession();
		const auto sampleIdGapStats = ReadRecording(sampleIdGapDirectory);
		Require(sampleIdGapStats.trackingRecords == 1 && sampleIdGapStats.trackingSampleIds[0] == 2,
			"dropped tracking sample did not leave the expected sample-ID gap");
		Require(sampleIdGapStats.footer.droppedTrackingSamples == 1,
			"sample-ID gap drop was not recorded in the footer");

		const auto oldSessionDirectory = MakeSessionDirectory(cleanup.outputDirectory, "old-session");
		Require(recorder.StartForPvrSession(), "old-session recording failed to start");
		const auto oldSessionToken = recorder.CaptureSessionToken();
		auto staleSample = MakeTrackingSample(qpcFrequency, 900003);
		staleSample.sampleId = recorder.NextSampleId();
		recorder.StopForPvrSession();
		const auto newSessionDirectory = MakeSessionDirectory(cleanup.outputDirectory, "new-session");
		Require(recorder.StartForPvrSession(), "immediate new-session recording failed to start");
		const auto newSessionToken = recorder.CaptureSessionToken();
		Require(!recorder.RecordTrackingSample(staleSample, oldSessionToken),
			"old-session producer was admitted into the new session");
		auto newSample = MakeTrackingSample(qpcFrequency, 900004);
		Require(SubmitTrackingSample(recorder, newSample, newSessionToken), "current-session producer was rejected");
		recorder.StopForPvrSession();
		const auto oldSessionStats = ReadRecording(oldSessionDirectory);
		const auto newSessionStats = ReadRecording(newSessionDirectory);
		Require(oldSessionStats.trackingRecords == 0 && oldSessionStats.footer.droppedTrackingSamples == 0,
			"old-session counters or records crossed into its finalized file");
		Require(newSessionStats.trackingRecords == 1 && newSessionStats.trackingMarkers[0] == 900004,
			"new session contains a stale or missing tracking payload");
		Require(newSessionStats.footer.droppedTrackingSamples == 0,
			"stale old-session submission changed the new session drop counter");

		const auto inputDirectory = MakeSessionDirectory(cleanup.outputDirectory, "input-result");
		Require(recorder.StartForPvrSession(), "input-result recording failed to start");
		const auto inputToken = recorder.CaptureSessionToken();
		pvrInputState input = {};
		input.TimeInSeconds = 12.5;
		input.Trigger[0] = 0.75f;
		input.HandButtons[0] = 0x40;
		Require(recorder.RecordInputSample(input, pvr_invalid_param, 0, 7, 1, inputToken),
			"failed input query telemetry submission was rejected");
		recorder.StopForPvrSession();
		const auto inputStats = ReadRecording(inputDirectory);
		Require(inputStats.inputRecords == 1 && inputStats.inputQueryResults[0] == static_cast<int32_t>(pvr_invalid_param),
			"v2 input query result was not serialized unchanged");

		const double meanSubmissionMicroseconds = static_cast<double>(concurrentStats.totalSubmissionTicks) * 1'000'000.0 /
			(static_cast<double>(concurrentStats.trackingRecords) * concurrentStats.header.qpcFrequency);
		const double maximumSubmissionMicroseconds = static_cast<double>(concurrentStats.maximumSubmissionTicks) *
			1'000'000.0 / concurrentStats.header.qpcFrequency;
		std::cout << "concurrent_attempts=" << concurrentAttempts
			<< " concurrent_records=" << concurrentStats.trackingRecords
			<< " concurrent_drops=" << concurrentStats.footer.droppedTrackingSamples
			<< " mean_queue_submission_us=" << meanSubmissionMicroseconds
			<< " max_queue_submission_us=" << maximumSubmissionMicroseconds
			<< " queue_full_drop=" << saturatedStats.footer.droppedTrackingSamples
			<< " shutdown_drop=" << failedLockStats.footer.droppedTrackingSamples
			<< " sample_id_gap=1"
			<< " v2_input_result=" << inputStats.inputQueryResults[0] << '\n';

		return 0;
	}
	catch (const std::exception& exception) {
		std::cerr << exception.what() << '\n';
		return 1;
	}
}
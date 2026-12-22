#include "../../../CustomHeadsetOpenVR/src/Telemetry/TelemetryRecorder.h"

#include <Windows.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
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
		SetEnvironment("CAAPP_TELEMETRY_DIR", cleanup.outputDirectory.string());

		auto& recorder = CaappTelemetry::Recorder::Instance();
		Require(recorder.StartForPvrSession(), "recorder failed to start");
		const uint64_t qpcFrequency = recorder.QpcFrequency();
		Require(qpcFrequency > 0, "recorder did not publish its QPC frequency");

		constexpr uint32_t ProducerCount = 8;
		constexpr uint32_t SamplesPerProducer = 12'500;
		std::vector<std::thread> producers;
		producers.reserve(ProducerCount);
		for (uint32_t producer = 0; producer < ProducerCount; ++producer) {
			producers.emplace_back([&recorder, qpcFrequency, SamplesPerProducer] {
				for (uint32_t i = 0; i < SamplesPerProducer; ++i) {
					CaappTelemetry::TrackingSample sample = {};
					LARGE_INTEGER timestamp = {};
					QueryPerformanceCounter(&timestamp);
					sample.sampleId = recorder.NextSampleId();
					sample.qpcTimestamp = timestamp.QuadPart;
					sample.queryStartQpc = timestamp.QuadPart;
					sample.queryCompleteQpc = timestamp.QuadPart + 1;
					sample.qpcFrequency = qpcFrequency;
					sample.queryDurationTicks = 1;
					recorder.RecordTrackingSample(sample);
				}
			});
		}
		for (auto& producer : producers) {
			producer.join();
		}
		recorder.StopForPvrSession();

		std::vector<std::filesystem::path> recordings;
		for (const auto& entry : std::filesystem::directory_iterator(cleanup.outputDirectory)) {
			if (entry.path().extension() == ".caapp") {
				recordings.push_back(entry.path());
			}
		}
		Require(recordings.size() == 1, "expected exactly one recording file");

		std::ifstream recording(recordings.front(), std::ios::binary);
		Require(static_cast<bool>(recording), "could not open generated recording");
		TestFileHeader fileHeader = {};
		recording.read(reinterpret_cast<char*>(&fileHeader), sizeof(fileHeader));
		Require(static_cast<bool>(recording), "recording header is truncated");
		Require(std::string(fileHeader.magic, sizeof(fileHeader.magic)) == "CAAPPTLM", "recording magic is invalid");
		Require(fileHeader.version == 1 && fileHeader.complete == 1, "recording was not finalized cleanly");

		uint64_t expectedSequence = 0;
		uint64_t trackingRecords = 0;
		uint64_t lifecycleRecords = 0;
		uint64_t footerSequence = 0;
		int64_t totalSubmissionTicks = 0;
		int64_t maximumSubmissionTicks = 0;
		TestFooter footer = {};
		while (true) {
			TestRecordHeader recordHeader = {};
			recording.read(reinterpret_cast<char*>(&recordHeader), sizeof(recordHeader));
			if (recording.eof() && recording.gcount() == 0) {
				break;
			}
			Require(static_cast<bool>(recording), "record header is truncated");
			Require(recordHeader.sequence == expectedSequence++, "record sequence is not deterministic");
			Require(recordHeader.recordSize >= sizeof(recordHeader), "record size is invalid");
			const uint32_t payloadSize = recordHeader.recordSize - sizeof(recordHeader);
			if (recordHeader.type == 1) {
				Require(payloadSize == sizeof(CaappTelemetry::TrackingSample), "tracking payload size is invalid");
				std::vector<uint8_t> payload(payloadSize);
				recording.read(reinterpret_cast<char*>(payload.data()), payloadSize);
				Require(static_cast<bool>(recording), "tracking payload is truncated");
				int64_t submissionTicks = 0;
				std::memcpy(&submissionTicks, payload.data() + 72, sizeof(submissionTicks));
				totalSubmissionTicks += submissionTicks;
				maximumSubmissionTicks = (std::max)(maximumSubmissionTicks, submissionTicks);
				++trackingRecords;
			}
			else if (recordHeader.type == 3) {
				Require(payloadSize == sizeof(CaappTelemetry::LifecycleSample), "lifecycle payload size is invalid");
				recording.seekg(payloadSize, std::ios::cur);
				Require(static_cast<bool>(recording), "lifecycle payload is truncated");
				++lifecycleRecords;
			}
			else if (recordHeader.type == 0xFFFF) {
				Require(payloadSize == sizeof(TestFooter), "footer size is invalid");
				recording.read(reinterpret_cast<char*>(&footer), sizeof(footer));
				Require(static_cast<bool>(recording), "footer is truncated");
				footerSequence = recordHeader.sequence;
				break;
			}
			else {
				throw std::runtime_error("unexpected record type in stress recording");
			}
		}

		Require(recording.peek() == std::char_traits<char>::eof(), "unexpected data follows footer");
		Require(trackingRecords > 0 && lifecycleRecords == 2, "record data is missing");
		Require(fileHeader.recordsWritten == footer.recordsWritten, "header/footer record counts differ");
		Require(fileHeader.recordsWritten == trackingRecords + lifecycleRecords, "written record count is inconsistent");
		Require(footerSequence == fileHeader.recordsWritten, "footer sequence is inconsistent");
		Require(fileHeader.droppedTrackingSamples == footer.droppedTrackingSamples, "tracking drop counts differ");
		Require(fileHeader.droppedOtherRecords == footer.droppedOtherRecords, "other drop counts differ");
		Require(footer.droppedTrackingSamples > 0, "stress run did not exercise non-blocking drops");

		const double meanSubmissionMicroseconds = static_cast<double>(totalSubmissionTicks) * 1'000'000.0 /
			(static_cast<double>(trackingRecords) * fileHeader.qpcFrequency);
		const double maximumSubmissionMicroseconds = static_cast<double>(maximumSubmissionTicks) * 1'000'000.0 /
			fileHeader.qpcFrequency;
		std::cout << "records=" << trackingRecords
			<< " dropped_tracking=" << footer.droppedTrackingSamples
			<< " mean_queue_submission_us=" << meanSubmissionMicroseconds
			<< " max_queue_submission_us=" << maximumSubmissionMicroseconds << '\n';
		return 0;
	}
	catch (const std::exception& exception) {
		std::cerr << exception.what() << '\n';
		return 1;
	}
}
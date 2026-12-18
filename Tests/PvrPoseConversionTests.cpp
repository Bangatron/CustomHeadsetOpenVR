#include "../CustomHeadsetOpenVR/src/Headsets/PvrPoseConversion.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PvrCameraDiagnostics.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PvrRuntimeDiagnostics.h"

#include <cmath>
#include <cstdio>

using namespace PvrPoseConversion;

namespace {
	int failures = 0;

	void Expect(bool condition, const char* message) {
		if (!condition) {
			std::printf("FAIL: %s\n", message);
			++failures;
		}
	}

	bool Near(float left, float right, float tolerance = 0.0001f) {
		return std::fabs(left - right) <= tolerance;
	}

	void TestFullyTrackedPoseCopiesDataAndTimestamp() {
		PoseSample sample{};
		sample.statusFlags = kOrientationTracked | kPositionTracked;
		sample.position = {1.0f, 2.0f, 3.0f};
		sample.orientation = {0.1f, 0.2f, 0.3f, 0.9f};
		sample.linearVelocity = {4.0f, 5.0f, 6.0f};
		sample.angularVelocity = {7.0f, 8.0f, 9.0f};
		sample.timeInSeconds = 12.5;

		const ConvertedPose pose = ConvertPose(sample, false, 12.0);
		Expect(pose.deviceIsConnected, "orientation-tracked controller is connected");
		Expect(pose.poseIsValid, "fully tracked pose is valid");
		Expect(pose.result == TrackingResult::RunningOk, "fully tracked pose reports 6DoF");
		Expect(Near(pose.position.x, 1.0f) && Near(pose.position.y, 2.0f) && Near(pose.position.z, 3.0f),
			"position is copied without scaling or remapping");
		Expect(Near(pose.orientation.x, 0.1f) && Near(pose.orientation.w, 0.9f),
			"orientation is copied");
		Expect(Near(pose.linearVelocity.x, 4.0f) && Near(pose.linearVelocity.z, 6.0f),
			"linear velocity is copied");
		Expect(Near(pose.angularVelocity.x, 7.0f) && Near(pose.angularVelocity.z, 9.0f),
			"angular velocity is copied");
		Expect(std::fabs(pose.poseTimeOffset - 0.5) < 0.0001, "timestamp is relative to PVR time");
	}

	void TestOrientationOnlyPoseUsesRotationFallback() {
		PoseSample sample{};
		sample.statusFlags = kOrientationTracked;
		sample.orientation = {0.0f, 0.0f, 0.5f, 0.5f};
		sample.angularVelocity = {1.0f, 2.0f, 3.0f};
		sample.position = {20.0f, 30.0f, 40.0f};
		sample.linearVelocity = {50.0f, 60.0f, 70.0f};
		sample.timeInSeconds = 8.0;

		const ConvertedPose pose = ConvertPose(sample, false, 7.75);
		Expect(pose.poseIsValid, "orientation-only pose remains valid");
		Expect(pose.result == TrackingResult::RotationOnly, "orientation-only pose reports rotation fallback");
		Expect(Near(pose.position.x, 0.0f) && Near(pose.linearVelocity.x, 0.0f),
			"untracked position and linear velocity are not published");
		Expect(Near(pose.orientation.z, 0.5f) && Near(pose.angularVelocity.y, 2.0f),
			"tracked orientation and angular velocity are preserved");
		Expect(std::fabs(pose.poseTimeOffset - 0.25) < 0.0001, "orientation-only timestamp remains PVR-relative");
	}

	void TestPositionOnlyAndLostTrackingAreInvalid() {
		PoseSample sample{};
		sample.statusFlags = kPositionTracked;
		sample.position = {1.0f, 2.0f, 3.0f};
		const ConvertedPose positionOnly = ConvertPose(sample, true, 1.0);
		Expect(positionOnly.deviceIsConnected, "tracking loss does not disconnect a previously connected device");
		Expect(!positionOnly.poseIsValid, "position-only sample is not a valid orientation pose");
		Expect(positionOnly.result == TrackingResult::OutOfRange, "position-only sample reports out of range");

		sample.statusFlags = 0;
		const ConvertedPose lost = ConvertPose(sample, true, 1.0);
		Expect(lost.deviceIsConnected, "temporary tracking loss does not disconnect the controller");
		Expect(!lost.poseIsValid, "a previously tracked controller is invalid when current flags are clear");
		Expect(lost.result == TrackingResult::OutOfRange, "lost tracking is not reported as running OK");
	}

	void TestReconnectAndDisconnect() {
		PoseSample sample{};
		sample.statusFlags = kOrientationTracked | kPositionTracked;
		const ConvertedPose connected = ConvertPose(sample, false, 1.0);
		sample.statusFlags = 0;
		const ConvertedPose temporarilyLost = ConvertPose(sample, connected.deviceIsConnected, 1.0);
		Expect(temporarilyLost.deviceIsConnected && !temporarilyLost.poseIsValid,
			"tracking loss keeps the controller connected but invalid");

		const ConvertedPose disconnected = DisconnectedPose();
		Expect(!disconnected.deviceIsConnected && !disconnected.poseIsValid,
			"disconnect clears connection and pose validity");
		Expect(disconnected.result == TrackingResult::OutOfRange,
			"disconnected pose reports out of range");

		sample.statusFlags = kOrientationTracked | kPositionTracked;
		const ConvertedPose trackedAgain = ConvertPose(sample, disconnected.deviceIsConnected, 1.0);
		Expect(trackedAgain.deviceIsConnected && trackedAgain.poseIsValid,
			"a valid PVR sample reconnects after disconnect");
		Expect(trackedAgain.result == TrackingResult::RunningOk,
			"reconnected full-tracking sample reports 6DoF");
	}

	void TestControllerRoleMapping() {
		Expect(ControllerIndexForRole(true) == 0, "left role maps to PVR hand index zero");
		Expect(ControllerIndexForRole(false) == 1, "right role maps to PVR hand index one");
	}

	void TestControllerDiagnosticsSeparateRawAndPublishedSamples() {
		PvrDiagnostics::ControllerWindow window;
		PvrDiagnostics::ControllerSample sample;
		sample.isLeft = true;
		sample.pvrIndex = 0;
		sample.deviceIndex = 3;
		sample.hostTimeSeconds = 1.0;
		sample.sourceTimeSeconds = 10.0;
		sample.pvrTimeAtConversion = 10.01;
		sample.pvrTimeAtPublication = 10.012;
		sample.poseTimeOffset = -0.01;
		sample.statusFlags = kOrientationTracked | kPositionTracked;
		sample.positionTracked = true;
		sample.orientationTracked = true;
		sample.rawPosition[0] = 1.0;
		sample.rawOrientation[3] = 1.0;
		sample.publishedValid = true;
		sample.publishedRunningOk = true;
		sample.publishedPosition[0] = 0.9;
		sample.publishedOrientation[3] = 1.0;
		window.Observe(sample);

		sample.hostTimeSeconds = 1.002;
		sample.pvrTimeAtPublication = 10.014;
		window.Observe(sample);

		sample.hostTimeSeconds = 1.004;
		sample.sourceTimeSeconds = 10.02;
		sample.pvrTimeAtConversion = 10.021;
		sample.pvrTimeAtPublication = 10.022;
		sample.poseTimeOffset = -0.001;
		sample.positionTracked = false;
		sample.publishedRunningOk = false;
		sample.publishedRotationOnly = true;
		sample.publishedPosition[0] = 0.0;
		sample.publishedOrientation[2] = 0.1;
		sample.publishedOrientation[3] = 0.995;
		window.Observe(sample);

		Expect(window.pollCount == 3, "controller diagnostics count each published pose");
		Expect(window.distinctSourceSamples == 2 && window.repeatedSourceSamples == 1,
			"controller diagnostics distinguish new and repeated PVR timestamps");
		Expect(std::fabs(window.SourceRateHz() - 50.0) < 0.001,
			"controller diagnostics estimate the raw source rate from PVR timestamps");
		Expect(window.positionValidityTransitions == 1 && window.orientationValidityTransitions == 0,
			"controller diagnostics count position and orientation transitions independently");
		Expect(window.poseValidityMismatches == 0 && window.fullTrackingMismatches == 0,
			"controller diagnostics detect inconsistent PVR flags and published validity");
		Expect(window.rawPositionStepMeters.count == 0 && window.rawRotationStepDegrees.count == 1,
			"raw motion metrics advance only when a distinct valid source sample arrives");
		Expect(window.publishedPositionStepMeters.count == 1,
			"published position metrics exclude rotation-only poses without a valid position");
		Expect(window.publishedRotationStepDegrees.count == 2,
			"published orientation metrics continue across rotation-only poses");
		Expect(window.poseTimestampConsistencyMs.maximum < 0.0001,
			"published pose offsets remain relative to the PVR time used during conversion");

		window.ResetWindow();
		Expect(window.pollCount == 0 && window.repeatedSourceSamples == 0,
			"diagnostic windows reset counters after summaries");
	}

	void TestControllerDiagnosticPositionPeaksKeepCorrelatedSamples() {
		PvrDiagnostics::ControllerWindow window;
		PvrDiagnostics::ControllerSample sample;
		sample.positionTracked = true;
		sample.orientationTracked = true;
		sample.publishedValid = true;
		sample.publishedRunningOk = true;
		sample.statusFlags = kOrientationTracked | kPositionTracked;
		sample.sourceTimeSeconds = 1.0;
		sample.hostTimeSeconds = 2.0;
		sample.rawPosition[0] = 0.0;
		sample.publishedPosition[0] = 0.0;
		window.Observe(sample);

		sample.sourceTimeSeconds = 1.01;
		sample.hostTimeSeconds = 2.01;
		sample.pvrTimeAtPublication = 1.012;
		sample.rawPosition[0] = 1.0;
		sample.publishedPosition[0] = 0.8;
		window.Observe(sample);

		Expect(window.rawPositionPeak.available && std::fabs(window.rawPositionPeak.stepMeters - 1.0) < 0.0001,
			"raw position peak retains the largest distinct valid PVR step");
		Expect(window.rawPositionPeak.sample.sourceTimeSeconds == 1.01 &&
			window.rawPositionPeak.sample.statusFlags == (kOrientationTracked | kPositionTracked) &&
			std::fabs(window.rawPositionPeak.sample.publishedPosition[0] - 0.8) < 0.0001,
			"raw peak retains source timing, validity, and simultaneous published pose");
		Expect(window.publishedPositionPeak.available && std::fabs(window.publishedPositionPeak.stepMeters - 0.8) < 0.0001 &&
			std::fabs(window.publishedPositionPeak.sample.rawPosition[0] - 1.0) < 0.0001,
			"published peak retains the simultaneous raw PVR position");

		window.ResetWindow();
		Expect(!window.rawPositionPeak.available && !window.publishedPositionPeak.available,
			"position peak records reset with their one-second diagnostic window");
	}

	void TestTrackingResultDiagnosticsCountApiErrors() {
		PvrDiagnostics::TrackingResultWindow window;
		window.Observe(0, 0);
		window.Observe(7, 0);

		Expect(window.polls == 2 && window.errors == 1 && window.lastResult == 7,
			"tracking diagnostics count failed PVR results and retain the latest result");
		window.ResetWindow();
		Expect(window.polls == 0 && window.errors == 0 && window.lastResult == 0,
			"tracking result counters reset for the next diagnostic interval");
	}

	void TestCameraDiagnosticsCountRepeatedAndSkippedFrames() {
		PvrDiagnostics::CameraWindow window;
		Expect(PvrDiagnostics::IsCameraFrameDeliverable(true, true, true),
			"successful acquisition with a supported non-null frame can be delivered");
		Expect(!PvrDiagnostics::IsCameraFrameDeliverable(false, true, true),
			"failed PVR acquisition must not expose an invalid frame buffer");
		Expect(!PvrDiagnostics::IsCameraFrameDeliverable(true, false, true),
			"a null PVR buffer must not be copied to SteamVR");
		Expect(!PvrDiagnostics::IsCameraFrameDeliverable(true, true, false),
			"unsupported PVR formats must not be delivered as stale frames");
		window.sourceFrames.Observe(10);
		window.sourceFrames.Observe(11);
		window.sourceFrames.Observe(11);
		window.sourceFrames.Observe(14);
		window.sourceFrames.Observe(13);
		window.ObserveExposure(0.25);
		window.ObserveExposure(0.25);
		window.ObserveExposure(0.30);

		Expect(window.sourceFrames.observations == 5 && window.sourceFrames.distinctFrames == 4,
			"camera diagnostics count unique source frame indices");
		Expect(window.sourceFrames.repeatedFrames == 1 && window.sourceFrames.skippedFrames == 2,
			"camera diagnostics distinguish repeated from skipped source frames");
		Expect(window.sourceFrames.outOfOrderFrames == 1,
			"camera diagnostics report source frame index regressions");
		Expect(window.exposureValueRepeats == 1 && window.exposureValueChanges == 1,
			"camera diagnostics track exposureTime values without assuming their units");
	}

	void TestModelTransformIsInverted() {
		using namespace DirectX;
		XMMATRIX modelFromDevice = XMMatrixRotationRollPitchYaw(0.0f, 0.0f, 1.57079632679f);
		modelFromDevice.r[3] = XMVectorSet(1.0f, 2.0f, 3.0f, 1.0f);
		const RigidTransform driverFromHead = InverseRigidTransform(modelFromDevice);
		const XMMATRIX identity = XMMatrixMultiply(modelFromDevice, ToMatrix(driverFromHead));
		XMFLOAT4X4 values;
		XMStoreFloat4x4(&values, identity);
		Expect(
			Near(values._11, 1.0f) && Near(values._12, 0.0f) && Near(values._13, 0.0f) && Near(values._14, 0.0f) &&
			Near(values._21, 0.0f) && Near(values._22, 1.0f) && Near(values._23, 0.0f) && Near(values._24, 0.0f) &&
			Near(values._31, 0.0f) && Near(values._32, 0.0f) && Near(values._33, 1.0f) && Near(values._34, 0.0f) &&
			Near(values._41, 0.0f) && Near(values._42, 0.0f) && Near(values._43, 0.0f) && Near(values._44, 1.0f),
			"inverse model transform composes with the model transform to identity");
	}
}

int main() {
	TestFullyTrackedPoseCopiesDataAndTimestamp();
	TestOrientationOnlyPoseUsesRotationFallback();
	TestPositionOnlyAndLostTrackingAreInvalid();
	TestReconnectAndDisconnect();
	TestControllerRoleMapping();
	TestControllerDiagnosticsSeparateRawAndPublishedSamples();
	TestControllerDiagnosticPositionPeaksKeepCorrelatedSamples();
	TestTrackingResultDiagnosticsCountApiErrors();
	TestCameraDiagnosticsCountRepeatedAndSkippedFrames();
	TestModelTransformIsInverted();

	if (failures != 0) {
		std::printf("%d tracking conversion test(s) failed\n", failures);
		return 1;
	}
	std::printf("All tracking conversion tests passed\n");
	return 0;
}
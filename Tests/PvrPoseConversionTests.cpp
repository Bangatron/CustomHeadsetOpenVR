#include "../CustomHeadsetOpenVR/src/Headsets/PvrPoseConversion.h"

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
	TestModelTransformIsInverted();

	if (failures != 0) {
		std::printf("%d tracking conversion test(s) failed\n", failures);
		return 1;
	}
	std::printf("All tracking conversion tests passed\n");
	return 0;
}
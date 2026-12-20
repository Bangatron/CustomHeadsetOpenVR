#include "../CustomHeadsetOpenVR/src/Tracking/ControllerPoseSmoothing.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

using namespace PoseStab;

static int checks = 0;
static int failures = 0;

#define CHECK(condition, ...) \
	do { \
		++checks; \
		if (!(condition)) { \
			++failures; \
			std::printf("FAIL %s:%d: ", __FILE__, __LINE__); \
			std::printf(__VA_ARGS__); \
			std::printf("\n"); \
		} \
	} while (false)

static vr::DriverPose_t MakeDriverPose(double x, double angle) {
	vr::DriverPose_t pose{};
	pose.deviceIsConnected = true;
	pose.poseIsValid = true;
	pose.result = vr::TrackingResult_Running_OK;
	pose.qWorldFromDriverRotation.w = 1.0;
	pose.qDriverFromHeadRotation.w = 1.0;
	pose.qRotation.x = 0.0;
	pose.qRotation.y = std::sin(angle * 0.5);
	pose.qRotation.z = 0.0;
	pose.qRotation.w = std::cos(angle * 0.5);
	pose.vecPosition[0] = x;
	pose.vecPosition[1] = -0.25;
	pose.vecPosition[2] = 0.75;
	pose.vecVelocity[0] = 0.1;
	pose.vecVelocity[1] = -0.2;
	pose.vecVelocity[2] = 0.3;
	pose.vecAngularVelocity[0] = -0.3;
	pose.vecAngularVelocity[1] = 0.2;
	pose.vecAngularVelocity[2] = 0.1;
	pose.vecWorldFromDriverTranslation[0] = 1.25;
	pose.vecWorldFromDriverTranslation[1] = -2.5;
	pose.vecWorldFromDriverTranslation[2] = 3.75;
	pose.qWorldFromDriverRotation.x = 0.1;
	pose.qWorldFromDriverRotation.y = 0.2;
	pose.qWorldFromDriverRotation.z = 0.3;
	pose.qWorldFromDriverRotation.w = 0.9;
	pose.vecDriverFromHeadTranslation[0] = -0.5;
	pose.vecDriverFromHeadTranslation[1] = 0.6;
	pose.vecDriverFromHeadTranslation[2] = -0.7;
	pose.qDriverFromHeadRotation.x = 0.4;
	pose.qDriverFromHeadRotation.y = -0.3;
	pose.qDriverFromHeadRotation.z = 0.2;
	pose.qDriverFromHeadRotation.w = 0.8;
	pose.poseTimeOffset = -0.0125;
	return pose;
}

static bool Near(double a, double b, double tolerance = 1e-10) { return std::fabs(a - b) <= tolerance; }
static bool Same(const Vec3& a, const Vec3& b) { return std::memcmp(&a, &b, sizeof(Vec3)) == 0; }

static StabilizerParams MakeParams() {
	StabilizerParams params;
	params.enable = true;
	DeviceParams controller = ControllerParamsForSensitivity(50.0);
	controller.pos.minCutoffHz = 0.5;
	controller.pos.beta = 0.0;
	controller.rot.minCutoffHz = 0.5;
	controller.rot.beta = 0.0;
	controller.filterVelocity = false;
	params.device[DeviceLeftController] = controller;
	params.device[DeviceRightController] = controller;
	return params;
}

static void TestControllerRoleRouting() {
	CHECK(ControllerSmoothingDeviceForRole(vr::TrackedControllerRole_LeftHand) == DeviceLeftController,
		"left role must route to the left controller filter history");
	CHECK(ControllerSmoothingDeviceForRole(vr::TrackedControllerRole_RightHand) == DeviceRightController,
		"right role must route to the right controller filter history");
	CHECK(ControllerSmoothingDeviceForRole(vr::TrackedControllerRole_Invalid) == -1,
		"non-controller roles must not route to a controller filter history");
}

static void TestHmdAndDisabledPassthrough() {
	PoseStabilizer stabilizer;
	stabilizer.SetParams(MakeParams());
	vr::DriverPose_t hmdPose = MakeDriverPose(0.123456789, 0.71);
	unsigned char hmdBytes[sizeof(hmdPose)];
	std::memcpy(hmdBytes, &hmdPose, sizeof(hmdPose));
	CHECK(!ApplyControllerPoseSmoothing(stabilizer, DeviceHmd, 0.1, hmdPose), "HMD must not enter the controller smoothing bridge");
	CHECK(std::memcmp(hmdBytes, &hmdPose, sizeof(hmdPose)) == 0, "HMD publication must remain bit-identical");

	StabilizerParams disabled;
	stabilizer.SetParams(disabled);
	vr::DriverPose_t controllerPose = MakeDriverPose(0.123456789, 0.71);
	unsigned char controllerBytes[sizeof(controllerPose)];
	std::memcpy(controllerBytes, &controllerPose, sizeof(controllerPose));
	CHECK(!ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.1, controllerPose), "disabled smoothing should report passthrough");
	CHECK(std::memcmp(controllerBytes, &controllerPose, sizeof(controllerPose)) == 0,
		"disabled smoothing must preserve the complete corrected tracking pose exactly");
}

static void TestRuntimeSettingsRefreshWithoutRestart() {
	PoseStabilizer stabilizer;
	uint32_t appliedGeneration = UINT32_MAX;
	CHECK(RefreshControllerPoseSmoothingConfig(stabilizer, false, 20.0, 0, appliedGeneration),
		"initial settings generation should initialize the running stabilizer");
	CHECK(!RefreshControllerPoseSmoothingConfig(stabilizer, false, 20.0, 0, appliedGeneration),
		"an unchanged generation should not reapply settings");

	CHECK(RefreshControllerPoseSmoothingConfig(stabilizer, true, 10.0, 1, appliedGeneration),
		"enabling smoothing should refresh the running stabilizer");
	CHECK(stabilizer.GetParams().enable, "the running stabilizer should observe smoothing enabled");
	const double lowerSensitivityCutoff = stabilizer.GetParams().device[DeviceLeftController].pos.minCutoffHz;

	vr::DriverPose_t first = MakeDriverPose(0.0, 0.0);
	vr::DriverPose_t second = MakeDriverPose(1.0, 0.0);
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.1, first);
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.11, second);
	CHECK(second.vecPosition[0] > 0.0 && second.vecPosition[0] < 1.0,
		"controller poses should be filtered after the live enable update");

	CHECK(RefreshControllerPoseSmoothingConfig(stabilizer, true, 100.0, 2, appliedGeneration),
		"sensitivity changes should refresh the running stabilizer");
	CHECK(stabilizer.GetParams().device[DeviceLeftController].pos.minCutoffHz != lowerSensitivityCutoff,
		"the live sensitivity update should change the applied filter parameters");
	CHECK(stabilizer.GetParams().device[DeviceRightController].pos.minCutoffHz != lowerSensitivityCutoff,
		"the live sensitivity update should apply to both controller histories");
	CHECK(!RefreshControllerPoseSmoothingConfig(stabilizer, true, 100.0, 2, appliedGeneration),
		"re-reading an unchanged settings generation should leave runtime parameters alone");
	CHECK(RefreshControllerPoseSmoothingConfig(stabilizer, true, 100.0, 3, appliedGeneration),
		"a later unrelated settings change should refresh from the complete current smoothing config");
	CHECK(stabilizer.GetParams().enable &&
		stabilizer.GetParams().device[DeviceLeftController].pos.minCutoffHz == stabilizer.GetParams().device[DeviceRightController].pos.minCutoffHz,
		"an unrelated update should preserve the enabled setting and sensitivity for both controllers");

	CHECK(RefreshControllerPoseSmoothingConfig(stabilizer, false, 100.0, 4, appliedGeneration),
		"disabling smoothing should refresh the running stabilizer");
	CHECK(!stabilizer.GetParams().enable, "the running stabilizer should observe smoothing disabled");
	vr::DriverPose_t passthrough = MakeDriverPose(0.123456789, 0.71);
	const vr::DriverPose_t original = passthrough;
	CHECK(!ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.12, passthrough),
		"a live disable update should take effect on the next controller pose");
	CHECK(std::memcmp(&original, &passthrough, sizeof(passthrough)) == 0,
		"live-disabled controller poses should pass through unchanged");
}

static void TestUnchangedSmoothingGenerationSkipsConfigRead() {
	PoseStabilizer stabilizer;
	uint32_t appliedGeneration = 7;
	int configReads = 0;
	const auto readConfig = [&] {
		++configReads;
		return ControllerPoseSmoothingConfigSnapshot{true, 80.0, 8};
	};

	CHECK(!RefreshControllerPoseSmoothingConfigIfChanged(stabilizer, 7, appliedGeneration, readConfig),
		"an unchanged generation must not read the shared config");
	CHECK(configReads == 0, "the fast path must avoid invoking the locked config reader");

	CHECK(RefreshControllerPoseSmoothingConfigIfChanged(stabilizer, 8, appliedGeneration, readConfig),
		"a changed generation should read and apply the current config");
	CHECK(configReads == 1 && appliedGeneration == 8,
		"the changed generation should acquire the config snapshot once");
	CHECK(stabilizer.GetParams().enable,
		"the changed snapshot should update the running stabilizer");
}

static void TestCurrentValidityLossAndRecovery() {
	PoseStabilizer stabilizer;
	stabilizer.SetParams(MakeParams());
	vr::DriverPose_t pose = MakeDriverPose(0.0, 0.0);
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.0, pose);
	const vr::HmdQuaternion_t previousRotation = pose.qRotation;
	pose = MakeDriverPose(1.0, 1.0);
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.01, pose);
	CHECK(pose.vecPosition[0] > 0.0 && pose.vecPosition[0] < 1.0, "position-valid samples should be filtered");
	const Quat previous = {previousRotation.x, previousRotation.y, previousRotation.z, previousRotation.w};
	const Quat rawRotation = {0.0, std::sin(0.5), 0.0, std::cos(0.5)};
	const Quat filteredRotation = {pose.qRotation.x, pose.qRotation.y, pose.qRotation.z, pose.qRotation.w};
	CHECK(AngleBetween(previous, filteredRotation) > 0.0 && AngleBetween(previous, filteredRotation) < AngleBetween(previous, rawRotation),
		"orientation-valid samples should be filtered");

	pose = MakeDriverPose(99.0, 1.2);
	pose.result = vr::TrackingResult_Fallback_RotationOnly;
	pose.vecPosition[0] = pose.vecVelocity[0] = std::numeric_limits<double>::quiet_NaN();
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.02, pose);
	CHECK(std::isnan(pose.vecPosition[0]) && std::isnan(pose.vecVelocity[0]), "rotation-only samples must not read or rewrite invalid position channels");
	CHECK(pose.poseIsValid && pose.result == vr::TrackingResult_Fallback_RotationOnly && std::isfinite(pose.qRotation.w),
		"rotation-only samples retain their current tracking metadata and valid orientation");

	pose = MakeDriverPose(2.0, 1.3);
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.03, pose);
	CHECK(pose.vecPosition[0] == 2.0, "position reacquisition should start from the current raw sample");

	pose = MakeDriverPose(2.1, 1.4);
	pose.poseIsValid = false;
	pose.result = vr::TrackingResult_Running_OutOfRange;
	pose.vecPosition[0] = pose.vecVelocity[0] = std::numeric_limits<double>::quiet_NaN();
	pose.qRotation.x = pose.vecAngularVelocity[0] = std::numeric_limits<double>::quiet_NaN();
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.04, pose);
	CHECK(!pose.poseIsValid && pose.result == vr::TrackingResult_Running_OutOfRange && std::isnan(pose.vecPosition[0]) && std::isnan(pose.qRotation.x),
		"orientation tracking loss must not hold or rewrite invalid pose channels or tracking metadata");

	pose = MakeDriverPose(2.2, 1.5);
	ApplyControllerPoseSmoothing(stabilizer, DeviceLeftController, 0.05, pose);
	CHECK(pose.vecPosition[0] == 2.2, "position reacquisition should initialize from the current raw pose, got %.17g", pose.vecPosition[0]);
	CHECK(Near(pose.qRotation.y, std::sin(0.75)), "orientation reacquisition should initialize from current raw data, got %.17g", pose.qRotation.y);
}

static void TestDriverPoseMetadataAndModelTransformsPreserved() {
	PoseStabilizer stabilizer;
	stabilizer.SetParams(MakeParams());
	vr::DriverPose_t pose = MakeDriverPose(0.0, 0.0);
	ApplyControllerPoseSmoothing(stabilizer, DeviceRightController, 0.0, pose);
	pose = MakeDriverPose(1.0, 0.9);
	const bool connected = pose.deviceIsConnected;
	const bool valid = pose.poseIsValid;
	const vr::ETrackingResult result = pose.result;
	const double poseTimeOffset = pose.poseTimeOffset;
	const double worldTranslation[3] = {pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]};
	const vr::HmdQuaternion_t worldRotation = pose.qWorldFromDriverRotation;
	const double modelTranslation[3] = {pose.vecDriverFromHeadTranslation[0], pose.vecDriverFromHeadTranslation[1], pose.vecDriverFromHeadTranslation[2]};
	const vr::HmdQuaternion_t modelRotation = pose.qDriverFromHeadRotation;
	ApplyControllerPoseSmoothing(stabilizer, DeviceRightController, 0.01, pose);
	CHECK(pose.deviceIsConnected == connected && pose.poseIsValid == valid && pose.result == result && pose.poseTimeOffset == poseTimeOffset,
		"filtering must preserve device connection, validity, tracking result and timestamp");
	CHECK(std::memcmp(worldTranslation, pose.vecWorldFromDriverTranslation, sizeof(worldTranslation)) == 0 &&
		std::memcmp(&worldRotation, &pose.qWorldFromDriverRotation, sizeof(worldRotation)) == 0 &&
		std::memcmp(modelTranslation, pose.vecDriverFromHeadTranslation, sizeof(modelTranslation)) == 0 &&
		std::memcmp(&modelRotation, &pose.qDriverFromHeadRotation, sizeof(modelRotation)) == 0,
		"filtering must preserve world, driver, head and controller-model transforms");
}

static void TestIndependentControllerState() {
	PoseStabilizer combined;
	PoseStabilizer rightOnly;
	combined.SetParams(MakeParams());
	rightOnly.SetParams(MakeParams());
	vr::DriverPose_t combinedLeft{}, combinedRight{}, isolatedRight{};
	for (int i = 0; i < 180; ++i) {
		const double time = i / 90.0;
		combinedLeft = MakeDriverPose(3.0 + 0.02 * i, 1.8);
		ApplyControllerPoseSmoothing(combined, DeviceLeftController, time, combinedLeft);
		const double rightX = 0.2 + 0.001 * std::sin(i * 0.7);
		const double rightAngle = 0.001 * std::sin(i * 0.5);
		combinedRight = MakeDriverPose(rightX, rightAngle);
		isolatedRight = MakeDriverPose(rightX, rightAngle);
		ApplyControllerPoseSmoothing(combined, DeviceRightController, time, combinedRight);
		ApplyControllerPoseSmoothing(rightOnly, DeviceRightController, time, isolatedRight);
		CHECK(std::memcmp(combinedRight.vecPosition, isolatedRight.vecPosition, sizeof(combinedRight.vecPosition)) == 0 &&
			std::memcmp(&combinedRight.qRotation, &isolatedRight.qRotation, sizeof(combinedRight.qRotation)) == 0,
			"left-controller history must not affect right-controller output at sample %d", i);
	}
}

static void TestDisconnectReset() {
	PoseStabilizer stabilizer;
	stabilizer.SetParams(MakeParams());
	vr::DriverPose_t pose{};
	for (int i = 0; i < 20; ++i) {
		pose = MakeDriverPose(i * 0.01, 0.1 * i);
		ApplyControllerPoseSmoothing(stabilizer, DeviceRightController, i / 90.0, pose);
	}
	stabilizer.ResetDevice(DeviceRightController);
	pose = MakeDriverPose(5.25, 0.42);
	ApplyControllerPoseSmoothing(stabilizer, DeviceRightController, 1.0, pose);
	CHECK(pose.vecPosition[0] == 5.25 && Near(pose.qRotation.y, std::sin(0.21)),
		"disconnect reset should start from the first reacquired raw pose");
}

int RunControllerPoseSmoothingTests() {
	TestControllerRoleRouting();
	TestHmdAndDisabledPassthrough();
	TestRuntimeSettingsRefreshWithoutRestart();
	TestUnchangedSmoothingGenerationSkipsConfigRead();
	TestCurrentValidityLossAndRecovery();
	TestDriverPoseMetadataAndModelTransformsPreserved();
	TestIndependentControllerState();
	TestDisconnectReset();
	std::printf("Controller pose smoothing: %d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
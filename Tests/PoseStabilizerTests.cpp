#include "../CustomHeadsetOpenVR/src/Config/PoseSmoothingMigration.h"
#include "../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.h"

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

static Sample MakeSample(double time, double x, double angle) {
	Sample sample;
	sample.time = time;
	sample.position = {x, 0.0, 0.0};
	sample.rotation = FromAxisAngle({0.0, 1.0, 0.0}, angle);
	sample.velocity = {};
	sample.angularVelocity = {};
	return sample;
}

static bool Same(const Vec3& a, const Vec3& b) { return std::memcmp(&a, &b, sizeof(Vec3)) == 0; }
static bool Same(const Quat& a, const Quat& b) { return std::memcmp(&a, &b, sizeof(Quat)) == 0; }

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

static PoseSmoothingMigration::LegacyController MakeLegacyController(PoseSmoothingMigration::Level level) {
	using namespace PoseSmoothingMigration;
	LegacyController controller;
	controller.present = true;
	controller.enabledKnown = true;
	controller.enabled = true;
	controller.filterPositionKnown = controller.filterRotationKnown = true;
	controller.filterPosition = controller.filterRotation = true;
	controller.positionMinCutoffKnown = controller.positionBetaKnown = true;
	controller.rotationMinCutoffKnown = controller.rotationBetaKnown = true;
	switch (level) {
	case Level::Light:
		controller.positionMinCutoff = 2.5; controller.positionBeta = 60.0;
		controller.rotationMinCutoff = 3.0; controller.rotationBeta = 6.0;
		break;
	case Level::Medium:
		controller.positionMinCutoff = 1.5; controller.positionBeta = 50.0;
		controller.rotationMinCutoff = 2.0; controller.rotationBeta = 5.0;
		break;
	case Level::Strong:
		controller.positionMinCutoff = 0.8; controller.positionBeta = 30.0;
		controller.rotationMinCutoff = 1.0; controller.rotationBeta = 3.0;
		break;
	default:
		controller.positionMinCutoff = 99.0;
		break;
	}
	return controller;
}

static PoseSmoothingMigration::LegacyConfig MakeLegacyConfig() {
	PoseSmoothingMigration::LegacyConfig legacy;
	legacy.enabledKnown = true;
	legacy.enabled = true;
	legacy.left = MakeLegacyController(PoseSmoothingMigration::Level::Medium);
	legacy.right = MakeLegacyController(PoseSmoothingMigration::Level::Medium);
	return legacy;
}

static void TestSensitivityAnchorsAndMigrationParity() {
	const DeviceParams light = ControllerParamsForSensitivity(0.0);
	const DeviceParams medium = ControllerParamsForSensitivity(50.0);
	const DeviceParams strong = ControllerParamsForSensitivity(100.0);
	CHECK(light.pos.minCutoffHz == 2.5 && light.pos.beta == 60.0 && light.rot.minCutoffHz == 3.0 && light.rot.beta == 6.0,
		"sensitivity 0 should match the light anchor");
	CHECK(medium.pos.minCutoffHz == 1.5 && medium.pos.beta == 50.0 && medium.rot.minCutoffHz == 2.0 && medium.rot.beta == 5.0,
		"sensitivity 50 should match the medium anchor");
	CHECK(strong.pos.minCutoffHz == 0.8 && strong.pos.beta == 30.0 && strong.rot.minCutoffHz == 1.0 && strong.rot.beta == 3.0,
		"sensitivity 100 should match the strong anchor");

	using namespace PoseSmoothingMigration;
	LegacyConfig legacy = MakeLegacyConfig();
	Settings migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 50.0, "matching medium legacy settings should migrate to sensitivity 50");
	legacy.intensity = 1.0 - 0.5e-9;
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 50.0, "lower inside-boundary intensity should recognize the default anchor");
	legacy.intensity = 1.0 + 0.5e-9;
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 50.0, "upper inside-boundary intensity should recognize the default anchor");
	legacy.intensity = 1.0 - 2e-9;
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 0.0, "outside-boundary intensity should migrate conservatively");
	legacy.intensity = 1.0 + 2e-9;
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 0.0, "upper outside-boundary intensity should migrate conservatively");
	legacy.intensity = 1.0;
	legacy.right = MakeLegacyController(Level::Strong);
	migrated = Migrate(legacy);
	CHECK(migrated.enable && migrated.sensitivity == 50.0, "mismatched levels should choose the less aggressive level");
	legacy.right.enabled = false;
	migrated = Migrate(legacy);
	CHECK(!migrated.enable, "either disabled controller should disable the shared setting");
}

static void TestDisabledAndHmdPassthrough() {
	PoseStabilizer stabilizer;
	stabilizer.SetParams(MakeParams());
	Sample sample = MakeSample(0.1, 0.123456789, 0.71);
	sample.velocity = {0.1, -0.2, 0.3};
	sample.angularVelocity = {-0.3, 0.2, 0.1};
	Output output;
	CHECK(!stabilizer.Update(DeviceHmd, sample, output), "HMD must not enter the stabilizer");
	CHECK(Same(output.position, sample.position) && Same(output.rotation, sample.rotation) &&
		Same(output.velocity, sample.velocity) && Same(output.angularVelocity, sample.angularVelocity),
		"HMD numerical pose and velocities must be bit-identical passthrough");

	StabilizerParams disabled;
	stabilizer.SetParams(disabled);
	CHECK(!stabilizer.Update(DeviceLeftController, sample, output), "disabled smoothing should report passthrough");
	CHECK(Same(output.position, sample.position) && Same(output.rotation, sample.rotation) &&
		Same(output.velocity, sample.velocity) && Same(output.angularVelocity, sample.angularVelocity),
		"disabled smoothing must pass all numerical pose values through bit-identically");
}

static void TestCurrentValidityLossAndRecovery() {
	PoseStabilizer stabilizer;
	stabilizer.SetParams(MakeParams());
	Output output;
	Sample sample = MakeSample(0.0, 0.0, 0.0);
	stabilizer.Update(DeviceLeftController, sample, output);
	const Output initial = output;

	sample = MakeSample(0.01, 1.0, 1.0);
	stabilizer.Update(DeviceLeftController, sample, output);
	CHECK(output.position.x > 0.0 && output.position.x < sample.position.x, "position-valid samples should be filtered");
	CHECK(AngleBetween(initial.rotation, output.rotation) > 0.0 &&
		AngleBetween(initial.rotation, output.rotation) < AngleBetween(initial.rotation, sample.rotation),
		"orientation-valid samples should be filtered");

	sample.time = 0.02;
	sample.position.x = std::numeric_limits<double>::quiet_NaN();
	sample.positionValid = false;
	sample.rotation = FromAxisAngle({0.0, 1.0, 0.0}, 1.2);
	stabilizer.Update(DeviceLeftController, sample, output);
	CHECK(std::isnan(output.position.x), "position-invalid sample must not be held or fed through position filtering");
	CHECK(std::isfinite(output.rotation.w), "valid orientation should continue independently of position loss");

	sample = MakeSample(0.03, 2.0, 1.3);
	stabilizer.Update(DeviceLeftController, sample, output);
	CHECK(Same(output.position, sample.position), "position reacquisition should start from the current raw sample");

	sample.time = 0.04;
	sample.rotation = {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, std::numeric_limits<double>::quiet_NaN()};
	sample.rotationValid = false;
	sample.position.x = 2.1;
	stabilizer.Update(DeviceLeftController, sample, output);
	CHECK(std::isnan(output.rotation.x), "orientation-invalid sample must not be held or filtered");
	CHECK(std::isfinite(output.position.x), "valid position should continue independently of orientation loss");
	const double filteredPositionBeforeOrientationReacquisition = output.position.x;

	sample = MakeSample(0.05, 2.2, 1.5);
	stabilizer.Update(DeviceLeftController, sample, output);
	CHECK(output.position.x > filteredPositionBeforeOrientationReacquisition && output.position.x < sample.position.x && output.position.y == sample.position.y && output.position.z == sample.position.z &&
		std::fabs(output.rotation.x - sample.rotation.x) < 1e-12 && std::fabs(output.rotation.y - sample.rotation.y) < 1e-12 &&
		std::fabs(output.rotation.z - sample.rotation.z) < 1e-12 && std::fabs(output.rotation.w - sample.rotation.w) < 1e-12,
		"continuous position should remain filtered while orientation reacquires from the current raw sample");
}

static void TestIndependentControllerState() {
	PoseStabilizer combined;
	PoseStabilizer rightOnly;
	combined.SetParams(MakeParams());
	rightOnly.SetParams(MakeParams());
	Output combinedLeft, combinedRight, isolatedRight;
	for (int i = 0; i < 180; ++i) {
		const double time = i / 90.0;
		combined.Update(DeviceLeftController, MakeSample(time, 3.0 + 0.02 * i, 1.8), combinedLeft);
		const Sample right = MakeSample(time, 0.2 + 0.001 * std::sin(i * 0.7), 0.001 * std::sin(i * 0.5));
		combined.Update(DeviceRightController, right, combinedRight);
		rightOnly.Update(DeviceRightController, right, isolatedRight);
		CHECK(Same(combinedRight.position, isolatedRight.position) && Same(combinedRight.rotation, isolatedRight.rotation),
			"left-controller history must not affect right-controller output at sample %d", i);
	}
}

static void TestDisconnectReset() {
	PoseStabilizer stabilizer;
	stabilizer.SetParams(MakeParams());
	Output output;
	for (int i = 0; i < 20; ++i) stabilizer.Update(DeviceRightController, MakeSample(i / 90.0, i * 0.01, 0.1 * i), output);
	const Sample reconnected = MakeSample(1.0, 5.25, 0.42);
	stabilizer.ResetDevice(DeviceRightController);
	const bool enabled = stabilizer.Update(DeviceRightController, reconnected, output);
	CHECK(enabled && Same(output.position, reconnected.position) && AngleBetween(output.rotation, reconnected.rotation) < 1e-8,
		"disconnect reset should initialize from the first reacquired raw pose");
}

int RunPoseStabilizerTests() {
	TestSensitivityAnchorsAndMigrationParity();
	TestDisabledAndHmdPassthrough();
	TestCurrentValidityLossAndRecovery();
	TestIndependentControllerState();
	TestDisconnectReset();
	std::printf("PoseStabilizer: %d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
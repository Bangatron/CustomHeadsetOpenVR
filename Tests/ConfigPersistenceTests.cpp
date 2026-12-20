#include "../CustomHeadsetOpenVR/src/Config/ConfigJson.h"

#include <cstdio>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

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

static void TestDefaultPrunedEnabledSettingRoundTrips() {
	PoseSmoothingConfig missing;
	parsePoseSmoothingConfig(json::object(), missing);
	CHECK(!missing.enable && missing.sensitivity == 0.0, "missing settings should retain native defaults");

	const json persisted = json::parse(R"({"enable":true})");
	PoseSmoothingConfig loaded;
	parsePoseSmoothingConfig(persisted, loaded);
	CHECK(loaded.enable, "an enabled setting without default sensitivity must remain enabled");
	CHECK(loaded.sensitivity == 0.0, "omitted default sensitivity should use zero");
}

static void TestSensitivityRoundTripsAndClamps() {
	const PoseSmoothingConfig original{true, 73.5};
	const json persisted = {{"enable", original.enable}, {"sensitivity", original.sensitivity}};
	PoseSmoothingConfig loaded;
	parsePoseSmoothingConfig(json::parse(persisted.dump()), loaded);
	CHECK(loaded.enable == original.enable && loaded.sensitivity == original.sensitivity,
		"enabled state and sensitivity should survive JSON serialization and parsing");

	parsePoseSmoothingConfig(json{{"enable", true}, {"sensitivity", 120}}, loaded);
	CHECK(loaded.sensitivity == 100.0, "native parsing should clamp sensitivity to the slider maximum");
	parsePoseSmoothingConfig(json{{"enable", true}, {"sensitivity", -2}}, loaded);
	CHECK(loaded.sensitivity == 0.0, "native parsing should clamp sensitivity to the slider minimum");
}

static void TestLegacySettingsMigrate() {
	const json controller = {
		{"enable", true}, {"filterPosition", true}, {"filterRotation", true},
		{"positionMinCutoffHz", 1.5}, {"positionBeta", 50.0},
		{"rotationMinCutoffHz", 2.0}, {"rotationBeta", 5.0},
	};
	const json legacy = {
		{"enable", true}, {"intensity", 1.0}, {"mode", "adaptive"},
		{"leftController", controller}, {"rightController", controller},
	};
	PoseSmoothingConfig migrated;
	parsePoseSmoothingConfig(legacy, migrated);
	CHECK(migrated.enable && migrated.sensitivity == 50.0, "native legacy migration should preserve the matching medium preset");

	json customLegacy = legacy;
	customLegacy["rightController"]["positionBeta"] = 47.0;
	parsePoseSmoothingConfig(customLegacy, migrated);
	CHECK(migrated.enable && migrated.sensitivity == 0.0,
		"native migration should preserve enabled state but use default sensitivity for an unknown legacy profile");
}

static void TestModeOnlyIncompleteLegacySettingsDisableSmoothing() {
	const json incomplete = json::parse(R"({"enable":true,"mode":"adaptive"})");
	PoseSmoothingConfig migrated;
	parsePoseSmoothingConfig(incomplete, migrated);
	CHECK(!migrated.enable && migrated.sensitivity == 0.0,
		"native migration should disable smoothing for mode-only incomplete legacy settings");
}

int RunConfigPersistenceTests() {
	TestDefaultPrunedEnabledSettingRoundTrips();
	TestSensitivityRoundTripsAndClamps();
	TestLegacySettingsMigrate();
	TestModeOnlyIncompleteLegacySettingsDisableSmoothing();
	std::printf("Config persistence: %d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
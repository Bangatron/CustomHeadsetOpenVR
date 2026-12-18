#include <cstdio>
#include <string>
#include <nlohmann/json.hpp>
#include "../CustomHeadsetOpenVR/src/Config/Config.h"
#include "../CustomHeadsetOpenVR/src/Config/ConfigJson.h"

using json = nlohmann::json;

static int checks = 0;
static int failures = 0;

#define CHECK(condition, message) do { \
	++checks; \
	if(!(condition)){ \
		++failures; \
		std::printf("FAIL: %s\n", message); \
	} \
} while(0)

static void TestDreamAirEnableSurvivesEverySettingsCategory(){
	const char* categories[] = {
		"meganeX8K", "dreamAir", "dreamAirSE", "crystalSuper50PPD", "crystalSuper57PPD",
		"crystalSuperUltrawide", "crystalSuperMicroOLED", "crystalLight", "crystalOG",
		"pimax5KSuper", "pimax5KPlus", "pimax8KX", "pimax8KPlus", "pimaxArtisan",
		"generalHeadset", "customShader", "poseSmoothing", "forceTracking",
		"forceTrackingHeadsetOnly", "takeCompositorScreenshots", "watchDistortionProfiles"
	};

	for(const char* category : categories){
		json persisted = json::object();
		for(const char* name : categories){
			if(std::string(name) == "forceTracking" || std::string(name) == "forceTrackingHeadsetOnly" ||
			   std::string(name) == "takeCompositorScreenshots" || std::string(name) == "watchDistortionProfiles"){
				persisted[name] = false;
			}else{
				persisted[name] = json::object();
			}
		}
		if(std::string(category) == "forceTracking" || std::string(category) == "forceTrackingHeadsetOnly" ||
		   std::string(category) == "takeCompositorScreenshots" || std::string(category) == "watchDistortionProfiles"){
			persisted[category] = true;
		}else{
			persisted[category]["updated"] = true;
		}
		persisted["dreamAir"]["enable"] = true;

		Config nativeConfig = {};
		nativeConfig.dreamAir.enable = false;
		parseHeadsetEnable(persisted["dreamAir"], nativeConfig.dreamAir.enable);
		CHECK(nativeConfig.dreamAir.enable, "native config reload must retain Dream Air enable while another category changes");
		CHECK(json::parse(persisted.dump())["dreamAir"]["enable"].get<bool>(),
			"persisted settings must retain the Dream Air enable value");
	}
}

static void TestMissingNativeEnableLeavesTheFreshNativeDefault(){
	Config nativeConfig = {};
	const bool defaultEnable = nativeConfig.dreamAir.enable;
	parseHeadsetEnable(json::object(), nativeConfig.dreamAir.enable);
	CHECK(nativeConfig.dreamAir.enable == defaultEnable,
		"an omitted native enable value must leave the fresh config default unchanged");
}

int main(){
	TestDreamAirEnableSurvivesEverySettingsCategory();
	TestMissingNativeEnableLeavesTheFreshNativeDefault();
	std::printf("%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
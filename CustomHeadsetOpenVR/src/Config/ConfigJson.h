#pragma once

#include "Config.h"

template <typename Json>
void parseHeadsetEnable(const Json& headsetData, bool& enable){
	if(headsetData.contains("enable") && headsetData["enable"].is_boolean()){
		enable = headsetData["enable"].template get<bool>();
	}
}

template <typename Json>
void parsePoseSmoothingConfig(const Json& smoothingData, PoseSmoothingConfig& smoothingConfig){
	if(smoothingData.contains("enable") && smoothingData["enable"].is_boolean()){
		smoothingConfig.enable = smoothingData["enable"].template get<bool>();
	}
	if(smoothingData.contains("sensitivity") && smoothingData["sensitivity"].is_number()){
		const double sensitivity = smoothingData["sensitivity"].template get<double>();
		smoothingConfig.sensitivity = sensitivity < 0.0 ? 0.0 : (sensitivity > 100.0 ? 100.0 : sensitivity);
	}
}
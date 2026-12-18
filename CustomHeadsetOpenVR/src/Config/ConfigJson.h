#pragma once

template <typename Json>
void parseHeadsetEnable(const Json& headsetData, bool& enable){
	if(headsetData.contains("enable") && headsetData["enable"].is_boolean()){
		enable = headsetData["enable"].template get<bool>();
	}
}
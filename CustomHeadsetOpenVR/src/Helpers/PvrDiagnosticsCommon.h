#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace PvrDiagnostics {

inline bool Enabled() {
	static const bool enabled = [] {
		char* value = nullptr;
		size_t valueSize = 0;
		if (_dupenv_s(&value, &valueSize, "CUSTOMHEADSET_PVR_DIAGNOSTICS") != 0 || !value) return false;
		const bool isEnabled = value[0] == '1' && value[1] == '\0';
		std::free(value);
		return isEnabled;
	}();
	return enabled;
}

struct Range {
	uint64_t count = 0;
	double sum = 0.0;
	double minimum = 0.0;
	double maximum = 0.0;

	void Add(double value) {
		if (!std::isfinite(value)) return;
		if (count == 0) {
			minimum = maximum = value;
		}
		else {
			if (value < minimum) minimum = value;
			if (value > maximum) maximum = value;
		}
		++count;
		sum += value;
	}

	double Average() const {
		return count == 0 ? 0.0 : sum / count;
	}
};

}
#pragma once

#include "PvrDiagnosticsCommon.h"
#include <cmath>

namespace PvrDiagnostics {

inline double PositionDelta(const double left[3], const double right[3]) {
	const double x = left[0] - right[0];
	const double y = left[1] - right[1];
	const double z = left[2] - right[2];
	return std::sqrt(x * x + y * y + z * z);
}

inline double RotationDeltaDegrees(const double left[4], const double right[4]) {
	double dot = 0.0;
	double leftLength = 0.0;
	double rightLength = 0.0;
	for (int i = 0; i < 4; ++i) {
		dot += left[i] * right[i];
		leftLength += left[i] * left[i];
		rightLength += right[i] * right[i];
	}
	const double denominator = std::sqrt(leftLength * rightLength);
	if (denominator == 0.0 || !std::isfinite(denominator)) return 0.0;
	double cosine = std::fabs(dot / denominator);
	if (cosine > 1.0) cosine = 1.0;
	return 2.0 * std::acos(cosine) * 57.29577951308232;
}

struct ControllerSample {
	bool isLeft = false;
	uint32_t pvrIndex = 0;
	uint32_t deviceIndex = 0;
	double hostTimeSeconds = 0.0;
	double sourceTimeSeconds = 0.0;
	double pvrTimeAtConversion = 0.0;
	double pvrTimeAtPublication = 0.0;
	double poseTimeOffset = 0.0;
	uint32_t statusFlags = 0;
	bool positionTracked = false;
	bool orientationTracked = false;
	double rawPosition[3] = {};
	double rawOrientation[4] = {0.0, 0.0, 0.0, 1.0};
	bool publishedValid = false;
	bool publishedRunningOk = false;
	bool publishedRotationOnly = false;
	double publishedPosition[3] = {};
	double publishedOrientation[4] = {0.0, 0.0, 0.0, 1.0};
	double driverFromHeadTranslation[3] = {};
	double driverFromHeadRotation[4] = {0.0, 0.0, 0.0, 1.0};
};

struct ControllerPositionPeak {
	bool available = false;
	double stepMeters = 0.0;
	ControllerSample sample;
};

struct TrackingResultWindow {
	uint64_t polls = 0;
	uint64_t errors = 0;
	uint32_t lastResult = 0;

	void Observe(uint32_t result, uint32_t successResult) {
		++polls;
		lastResult = result;
		if (result != successResult) ++errors;
	}

	void ResetWindow() {
		polls = errors = 0;
		lastResult = 0;
	}
};

class ControllerWindow {
public:
	uint64_t pollCount = 0;
	uint64_t distinctSourceSamples = 0;
	uint64_t repeatedSourceSamples = 0;
	uint64_t outOfOrderSourceSamples = 0;
	uint64_t positionValidPolls = 0;
	uint64_t orientationValidPolls = 0;
	uint64_t publishedValidPolls = 0;
	uint64_t positionValidityTransitions = 0;
	uint64_t orientationValidityTransitions = 0;
	uint64_t publishedValidityTransitions = 0;
	uint64_t poseValidityMismatches = 0;
	uint64_t fullTrackingMismatches = 0;
	uint64_t publishedRunningOkPolls = 0;
	uint64_t publishedRotationOnlyPolls = 0;

	Range pollIntervalMs;
	Range sourceIntervalMs;
	Range publicationAgeMs;
	Range poseTimestampConsistencyMs;
	Range rawPositionStepMeters;
	Range rawRotationStepDegrees;
	Range publishedPositionStepMeters;
	Range publishedRotationStepDegrees;
	ControllerPositionPeak rawPositionPeak;
	ControllerPositionPeak publishedPositionPeak;

	void Observe(const ControllerSample& sample) {
		++pollCount;
		if (hasHostTime_) pollIntervalMs.Add((sample.hostTimeSeconds - lastHostTime_) * 1000.0);
		lastHostTime_ = sample.hostTimeSeconds;
		hasHostTime_ = true;

		bool sourceChanged = !hasSourceTime_ || sample.sourceTimeSeconds != lastSourceTime_;
		if (!hasSourceTime_) {
			++distinctSourceSamples;
		}
		else if (sample.sourceTimeSeconds > lastSourceTime_) {
			++distinctSourceSamples;
			sourceIntervalMs.Add((sample.sourceTimeSeconds - lastSourceTime_) * 1000.0);
		}
		else if (sample.sourceTimeSeconds == lastSourceTime_) {
			++repeatedSourceSamples;
			sourceChanged = false;
		}
		else {
			++outOfOrderSourceSamples;
		}
		lastSourceTime_ = sample.sourceTimeSeconds;
		hasSourceTime_ = true;

		if (hasValidity_) {
			if (sample.positionTracked != lastPositionTracked_) ++positionValidityTransitions;
			if (sample.orientationTracked != lastOrientationTracked_) ++orientationValidityTransitions;
			if (sample.publishedValid != lastPublishedValid_) ++publishedValidityTransitions;
		}
		lastPositionTracked_ = sample.positionTracked;
		lastOrientationTracked_ = sample.orientationTracked;
		lastPublishedValid_ = sample.publishedValid;
		hasValidity_ = true;

		if (sample.positionTracked) ++positionValidPolls;
		if (sample.orientationTracked) ++orientationValidPolls;
		if (sample.publishedValid) ++publishedValidPolls;
		if (sample.publishedRunningOk) ++publishedRunningOkPolls;
		if (sample.publishedRotationOnly) ++publishedRotationOnlyPolls;
		if (sample.publishedValid != sample.orientationTracked) ++poseValidityMismatches;
		if (sample.publishedRunningOk != (sample.positionTracked && sample.orientationTracked)) {
			++fullTrackingMismatches;
		}

		publicationAgeMs.Add((sample.pvrTimeAtPublication - sample.sourceTimeSeconds) * 1000.0);
		poseTimestampConsistencyMs.Add(
			(sample.poseTimeOffset - (sample.sourceTimeSeconds - sample.pvrTimeAtConversion)) * 1000.0);

		if (sourceChanged && sample.positionTracked) {
			if (hasRawPosition_) {
				const double stepMeters = PositionDelta(sample.rawPosition, lastRawPosition_);
				rawPositionStepMeters.Add(stepMeters);
				ObservePositionPeak(rawPositionPeak, stepMeters, sample);
			}
			Copy3(sample.rawPosition, lastRawPosition_);
			hasRawPosition_ = true;
		}
		else if (!sample.positionTracked) {
			hasRawPosition_ = false;
		}
		if (sourceChanged && sample.orientationTracked) {
			if (hasRawOrientation_) rawRotationStepDegrees.Add(RotationDeltaDegrees(sample.rawOrientation, lastRawOrientation_));
			Copy4(sample.rawOrientation, lastRawOrientation_);
			hasRawOrientation_ = true;
		}
		else if (!sample.orientationTracked) {
			hasRawOrientation_ = false;
		}

		if (sample.publishedRunningOk) {
			if (hasPublishedPosition_) {
				const double stepMeters = PositionDelta(sample.publishedPosition, lastPublishedPosition_);
				publishedPositionStepMeters.Add(stepMeters);
				ObservePositionPeak(publishedPositionPeak, stepMeters, sample);
			}
			Copy3(sample.publishedPosition, lastPublishedPosition_);
			hasPublishedPosition_ = true;
		}
		else {
			hasPublishedPosition_ = false;
		}
		if (sample.publishedValid) {
			if (hasPublishedOrientation_) {
				publishedRotationStepDegrees.Add(RotationDeltaDegrees(sample.publishedOrientation, lastPublishedOrientation_));
			}
			Copy4(sample.publishedOrientation, lastPublishedOrientation_);
			hasPublishedOrientation_ = true;
		}
		else {
			hasPublishedOrientation_ = false;
		}
	}

	double SourceRateHz() const {
		return sourceIntervalMs.sum > 0.0 ? sourceIntervalMs.count * 1000.0 / sourceIntervalMs.sum : 0.0;
	}

	void ResetWindow() {
		pollCount = distinctSourceSamples = repeatedSourceSamples = outOfOrderSourceSamples = 0;
		positionValidPolls = orientationValidPolls = publishedValidPolls = 0;
		positionValidityTransitions = orientationValidityTransitions = publishedValidityTransitions = 0;
		poseValidityMismatches = fullTrackingMismatches = 0;
		publishedRunningOkPolls = publishedRotationOnlyPolls = 0;
		pollIntervalMs = sourceIntervalMs = publicationAgeMs = poseTimestampConsistencyMs = {};
		rawPositionStepMeters = rawRotationStepDegrees = {};
		publishedPositionStepMeters = publishedRotationStepDegrees = {};
		rawPositionPeak = publishedPositionPeak = {};
	}

	void ResetAll() {
		ResetWindow();
		hasHostTime_ = hasSourceTime_ = hasValidity_ = false;
		hasRawPosition_ = hasRawOrientation_ = hasPublishedPosition_ = hasPublishedOrientation_ = false;
	}

private:
	static void ObservePositionPeak(ControllerPositionPeak& peak, double stepMeters, const ControllerSample& sample) {
		if (!peak.available || stepMeters > peak.stepMeters) {
			peak.available = true;
			peak.stepMeters = stepMeters;
			peak.sample = sample;
		}
	}

	static void Copy3(const double source[3], double destination[3]) {
		for (int i = 0; i < 3; ++i) destination[i] = source[i];
	}
	static void Copy4(const double source[4], double destination[4]) {
		for (int i = 0; i < 4; ++i) destination[i] = source[i];
	}

	bool hasHostTime_ = false;
	bool hasSourceTime_ = false;
	bool hasValidity_ = false;
	bool hasRawPosition_ = false;
	bool hasRawOrientation_ = false;
	bool hasPublishedPosition_ = false;
	bool hasPublishedOrientation_ = false;
	bool lastPositionTracked_ = false;
	bool lastOrientationTracked_ = false;
	bool lastPublishedValid_ = false;
	double lastHostTime_ = 0.0;
	double lastSourceTime_ = 0.0;
	double lastRawPosition_[3] = {};
	double lastRawOrientation_[4] = {0.0, 0.0, 0.0, 1.0};
	double lastPublishedPosition_[3] = {};
	double lastPublishedOrientation_[4] = {0.0, 0.0, 0.0, 1.0};
};

}
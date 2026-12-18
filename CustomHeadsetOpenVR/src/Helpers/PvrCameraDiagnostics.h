#pragma once

#include "PvrDiagnosticsCommon.h"

namespace PvrDiagnostics {

class FrameSequenceWindow {
public:
	uint64_t observations = 0;
	uint64_t distinctFrames = 0;
	uint64_t repeatedFrames = 0;
	uint64_t skippedFrames = 0;
	uint64_t outOfOrderFrames = 0;

	void Observe(uint32_t frameIndex) {
		++observations;
		if (!hasLastFrame_) {
			++distinctFrames;
			hasLastFrame_ = true;
		}
		else if (frameIndex == lastFrameIndex_) {
			++repeatedFrames;
		}
		else if (frameIndex > lastFrameIndex_) {
			++distinctFrames;
			skippedFrames += frameIndex - lastFrameIndex_ - 1;
		}
		else {
			++distinctFrames;
			++outOfOrderFrames;
		}
		lastFrameIndex_ = frameIndex;
	}

	void ResetWindow() {
		observations = distinctFrames = repeatedFrames = skippedFrames = outOfOrderFrames = 0;
	}

	void ResetAll() {
		ResetWindow();
		hasLastFrame_ = false;
		lastFrameIndex_ = 0;
	}

private:
	bool hasLastFrame_ = false;
	uint32_t lastFrameIndex_ = 0;
};

inline bool IsCameraFrameDeliverable(bool acquisitionSucceeded, bool hasBuffer, bool formatSupported) {
	return acquisitionSucceeded && hasBuffer && formatSupported;
}

struct CameraWindow {
	uint64_t runCalls = 0;
	uint64_t acquisitionFailures = 0;
	uint64_t pvrErrors = 0;
	uint64_t nullBuffers = 0;
	uint64_t unsupportedFormats = 0;
	uint64_t queueDeliveries = 0;
	uint64_t queueFailures = 0;
	uint64_t callbacks = 0;
	uint64_t exposureValueRepeats = 0;
	uint64_t exposureValueChanges = 0;
	uint32_t lastPvrResult = 0;
	uint32_t lastPvrFormat = 0;
	uint32_t lastFrameWidth = 0;
	uint32_t lastFrameHeight = 0;
	uint32_t lastFrameStride = 0;
	double lastExposureTimeRaw = 0.0;
	double lastDriverDeliveryTimeSeconds = 0.0;
	bool hasExposureTime = false;

	FrameSequenceWindow sourceFrames;
	Range runIntervalMs;
	Range pvrAcquisitionMs;
	Range formatLookupMs;
	Range conversionCopyMs;
	Range queueAcquireMs;
	Range queueCopyMs;
	Range apiReturnToQueueMs;
	Range runDurationMs;
	Range sinkCallbackMs;
	Range exposureValueDeltaRaw;

	void ObserveExposure(double value) {
		if (hasExposureTime) {
			const double delta = value - lastExposureTimeRaw;
			if (delta == 0.0) ++exposureValueRepeats;
			else {
				++exposureValueChanges;
				exposureValueDeltaRaw.Add(delta);
			}
		}
		lastExposureTimeRaw = value;
		hasExposureTime = true;
	}

	void ResetWindow() {
		runCalls = acquisitionFailures = pvrErrors = nullBuffers = unsupportedFormats = 0;
		queueDeliveries = queueFailures = callbacks = 0;
		exposureValueRepeats = exposureValueChanges = 0;
		sourceFrames.ResetWindow();
		runIntervalMs = pvrAcquisitionMs = {};
		formatLookupMs = conversionCopyMs = queueAcquireMs = queueCopyMs = {};
		apiReturnToQueueMs = runDurationMs = sinkCallbackMs = exposureValueDeltaRaw = {};
	}

	void ResetAll() {
		ResetWindow();
		sourceFrames.ResetAll();
		hasExposureTime = false;
		lastExposureTimeRaw = 0.0;
		lastDriverDeliveryTimeSeconds = 0.0;
		lastPvrResult = lastPvrFormat = lastFrameWidth = lastFrameHeight = lastFrameStride = 0;
	}
};

}
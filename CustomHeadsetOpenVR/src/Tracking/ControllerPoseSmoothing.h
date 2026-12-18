#pragma once

#include "PoseStabilizer.h"
#include <openvr_driver.h>

namespace PoseStab {

inline bool ApplyControllerPoseSmoothing(PoseStabilizer& stabilizer, int device, double sampleTime, vr::DriverPose_t& pose) {
	if (device != DeviceLeftController && device != DeviceRightController) return false;

	const bool orientationValid = pose.poseIsValid &&
		(pose.result == vr::TrackingResult_Running_OK || pose.result == vr::TrackingResult_Fallback_RotationOnly);
	const bool positionValid = orientationValid && pose.result == vr::TrackingResult_Running_OK;
	Sample sample;
	sample.time = sampleTime;
	sample.positionValid = positionValid;
	sample.rotationValid = orientationValid;
	if (positionValid) {
		sample.position = {pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]};
		sample.velocity = {pose.vecVelocity[0], pose.vecVelocity[1], pose.vecVelocity[2]};
	}
	if (orientationValid) {
		sample.rotation = {pose.qRotation.x, pose.qRotation.y, pose.qRotation.z, pose.qRotation.w};
		sample.angularVelocity = {pose.vecAngularVelocity[0], pose.vecAngularVelocity[1], pose.vecAngularVelocity[2]};
	}

	Output output;
	if (!stabilizer.Update(device, sample, output)) return false;
	if (positionValid) {
		pose.vecPosition[0] = output.position.x;
		pose.vecPosition[1] = output.position.y;
		pose.vecPosition[2] = output.position.z;
		pose.vecVelocity[0] = output.velocity.x;
		pose.vecVelocity[1] = output.velocity.y;
		pose.vecVelocity[2] = output.velocity.z;
	}
	if (orientationValid) {
		pose.qRotation.x = output.rotation.x;
		pose.qRotation.y = output.rotation.y;
		pose.qRotation.z = output.rotation.z;
		pose.qRotation.w = output.rotation.w;
		pose.vecAngularVelocity[0] = output.angularVelocity.x;
		pose.vecAngularVelocity[1] = output.angularVelocity.y;
		pose.vecAngularVelocity[2] = output.angularVelocity.z;
	}
	return true;
}

}  // namespace PoseStab
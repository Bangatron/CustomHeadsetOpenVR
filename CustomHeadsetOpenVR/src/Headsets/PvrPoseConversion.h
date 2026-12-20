#pragma once

#include <DirectXMath.h>

#include <cstdint>

namespace PvrPoseConversion {

constexpr uint32_t kOrientationTracked = 0x0001;
constexpr uint32_t kPositionTracked = 0x0002;

enum class TrackingResult {
	OutOfRange,
	RotationOnly,
	RunningOk
};

struct Vector3 {
	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;
};

struct Quaternion {
	float x = 0.0f;
	float y = 0.0f;
	float z = 0.0f;
	float w = 1.0f;
};

struct PoseSample {
	uint32_t statusFlags = 0;
	Vector3 position;
	Quaternion orientation;
	Vector3 linearVelocity;
	Vector3 angularVelocity;
	double timeInSeconds = 0.0;
};

struct ConvertedPose {
	bool deviceIsConnected = false;
	bool poseIsValid = false;
	TrackingResult result = TrackingResult::OutOfRange;
	Vector3 position;
	Quaternion orientation;
	Vector3 linearVelocity;
	Vector3 angularVelocity;
	double poseTimeOffset = 0.0;
};

struct RigidTransform {
	Vector3 translation;
	Quaternion rotation;
};

inline uint32_t ControllerIndexForRole(bool isLeft) {
	return isLeft ? 0u : 1u;
}

inline ConvertedPose ConvertPose(const PoseSample& sample, bool wasConnected, double pvrNow) {
	ConvertedPose result;
	const bool orientationTracked = (sample.statusFlags & kOrientationTracked) != 0;
	const bool positionTracked = (sample.statusFlags & kPositionTracked) != 0;
	result.deviceIsConnected = wasConnected || orientationTracked;

	if (orientationTracked) {
		result.poseIsValid = true;
		result.orientation = sample.orientation;
		result.angularVelocity = sample.angularVelocity;
		result.poseTimeOffset = sample.timeInSeconds - pvrNow;
		if (positionTracked) {
			result.result = TrackingResult::RunningOk;
			result.position = sample.position;
			result.linearVelocity = sample.linearVelocity;
		}
		else {
			result.result = TrackingResult::RotationOnly;
		}
	}

	return result;
}

inline ConvertedPose DisconnectedPose() {
	return {};
}

inline DirectX::XMMATRIX ToMatrix(const RigidTransform& transform) {
	using namespace DirectX;
	XMMATRIX matrix = XMMatrixRotationQuaternion(XMVectorSet(
		transform.rotation.x,
		transform.rotation.y,
		transform.rotation.z,
		transform.rotation.w));
	matrix.r[3] = XMVectorSet(
		transform.translation.x,
		transform.translation.y,
		transform.translation.z,
		1.0f);
	return matrix;
}

inline RigidTransform InverseRigidTransform(DirectX::FXMMATRIX transform) {
	using namespace DirectX;
	const XMMATRIX inverse = XMMatrixInverse(nullptr, transform);
	XMVECTOR scale;
	XMVECTOR rotation;
	XMVECTOR translation;
	XMMatrixDecompose(&scale, &rotation, &translation, inverse);

	XMFLOAT3 positionValues;
	XMFLOAT4 rotationValues;
	XMStoreFloat3(&positionValues, translation);
	XMStoreFloat4(&rotationValues, rotation);
	return {
		{positionValues.x, positionValues.y, positionValues.z},
		{rotationValues.x, rotationValues.y, rotationValues.z, rotationValues.w}
	};
}

}
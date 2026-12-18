#include "PimaxSlam.h"

#ifdef PVR_EXISTS

#include "../Helpers/EyeTrackingOutput.h"
#include "../Helpers/PimaxCamera.h"
#include "../Helpers/PimaxHandTracking.h"
#include "../Helpers/MiscHelper.h"
#include "../Helpers/vr_blockqueue.h"
#include "PvrPoseConversion.h"
#include "../Tracking/ControllerPoseSmoothing.h"
#include "../Helpers/PvrRuntimeDiagnostics.h"

#include <DirectXMath.h>
#include <filesystem>
#include <memory>
#include "nlohmann/json.hpp"
#include <PVR_Math.h>
#include <shared_mutex>

// Matches driver_aapvr.
static constexpr uint64_t k_UniverseId = 30;

static_assert(PvrPoseConversion::kOrientationTracked == pvrStatus_OrientationTracked);
static_assert(PvrPoseConversion::kPositionTracked == pvrStatus_PositionTracked);

static PoseStab::PoseStabilizer s_poseStabilizer;
static std::atomic<bool> s_poseStabilizerResetRequested[2] = {};
static uint32_t s_poseStabilizerConfigGeneration = UINT32_MAX;
static bool s_pvrDiagnosticsEnabled = false;
static PvrDiagnostics::ControllerWindow s_controllerDiagnosticWindows[2];
static double s_controllerSampleLogTimes[2] = {};
static double s_controllerSummaryTimes[2] = {};
static uint64_t s_trackingStatePolls = 0;
static PvrDiagnostics::TrackingResultWindow s_trackingStateResultWindow;
static double s_trackingSummaryTime = 0.0;
static double s_lastTrackingPollTime = 0.0;
static PvrDiagnostics::Range s_trackingPollIntervalsMs;
static PvrDiagnostics::Range s_trackingLockWaitMs;
static PvrDiagnostics::Range s_trackingCallMs;
static uint64_t s_driverFrameCount = 0;
static double s_driverFrameSummaryTime = 0.0;
static double s_lastDriverFrameTime = 0.0;
static PvrDiagnostics::Range s_driverFrameIntervalsMs;
static PvrDiagnostics::Range s_driverFrameDurationMs;
static PvrDiagnostics::Range s_driverFramePvrLockWaitMs;
static PvrDiagnostics::Range s_driverFramePvrLockHoldMs;

static double PvrDiagnosticsHostTimeSeconds() {
	static const double frequency = [] {
		LARGE_INTEGER value = {};
		QueryPerformanceFrequency(&value);
		return static_cast<double>(value.QuadPart);
	}();
	LARGE_INTEGER value = {};
	QueryPerformanceCounter(&value);
	return value.QuadPart / frequency;
}

static double PvrDiagnosticsElapsedMilliseconds(const LARGE_INTEGER& start, const LARGE_INTEGER& end) {
	static const double frequency = [] {
		LARGE_INTEGER value = {};
		QueryPerformanceFrequency(&value);
		return static_cast<double>(value.QuadPart);
	}();
	return (end.QuadPart - start.QuadPart) * 1000.0 / frequency;
}

static void LogControllerPositionPeak(const char* type, const PvrDiagnostics::ControllerPositionPeak& peak) {
	if (!peak.available) return;
	const auto& sample = peak.sample;
	DriverLog(
		"PVR_DIAG controller peak type=%s role=%s handIndex=%u device=%u stepM=%.5f hostQpc=%.6f sourceTime=%.6f ageMs=%.3f flags=0x%08X tracked(pos=%d,rot=%d) published(valid=%d,full=%d,rotationOnly=%d) rawPos=(%.4f,%.4f,%.4f) rawQ=(%.5f,%.5f,%.5f,%.5f) publishedPos=(%.4f,%.4f,%.4f) publishedQ=(%.5f,%.5f,%.5f,%.5f) driverFromHead=(%.4f,%.4f,%.4f) driverFromHeadQ=(%.5f,%.5f,%.5f,%.5f)",
		type,
		sample.isLeft ? "left" : "right",
		sample.pvrIndex,
		sample.deviceIndex,
		peak.stepMeters,
		sample.hostTimeSeconds,
		sample.sourceTimeSeconds,
		(sample.pvrTimeAtPublication - sample.sourceTimeSeconds) * 1000.0,
		sample.statusFlags,
		sample.positionTracked ? 1 : 0,
		sample.orientationTracked ? 1 : 0,
		sample.publishedValid ? 1 : 0,
		sample.publishedRunningOk ? 1 : 0,
		sample.publishedRotationOnly ? 1 : 0,
		sample.rawPosition[0], sample.rawPosition[1], sample.rawPosition[2],
		sample.rawOrientation[0], sample.rawOrientation[1], sample.rawOrientation[2], sample.rawOrientation[3],
		sample.publishedPosition[0], sample.publishedPosition[1], sample.publishedPosition[2],
		sample.publishedOrientation[0], sample.publishedOrientation[1], sample.publishedOrientation[2], sample.publishedOrientation[3],
		sample.driverFromHeadTranslation[0], sample.driverFromHeadTranslation[1], sample.driverFromHeadTranslation[2],
		sample.driverFromHeadRotation[0], sample.driverFromHeadRotation[1], sample.driverFromHeadRotation[2], sample.driverFromHeadRotation[3]);
}

static void RecordDriverFrameDiagnostics(
	const LARGE_INTEGER& frameStart,
	const LARGE_INTEGER& pvrLockWaitStart,
	const LARGE_INTEGER& pvrLockAcquired) {
	LARGE_INTEGER finished = {};
	QueryPerformanceCounter(&finished);
	const double finishedSeconds = PvrDiagnosticsHostTimeSeconds();
	if (s_lastDriverFrameTime > 0.0) {
		s_driverFrameIntervalsMs.Add((finishedSeconds - s_lastDriverFrameTime) * 1000.0);
	}
	s_lastDriverFrameTime = finishedSeconds;
	++s_driverFrameCount;
	s_driverFrameDurationMs.Add(PvrDiagnosticsElapsedMilliseconds(frameStart, finished));
	s_driverFramePvrLockWaitMs.Add(PvrDiagnosticsElapsedMilliseconds(pvrLockWaitStart, pvrLockAcquired));
	s_driverFramePvrLockHoldMs.Add(PvrDiagnosticsElapsedMilliseconds(pvrLockAcquired, finished));

	if (s_driverFrameSummaryTime == 0.0) s_driverFrameSummaryTime = finishedSeconds;
	if (finishedSeconds - s_driverFrameSummaryTime < 1.0) return;
	const double elapsed = finishedSeconds - s_driverFrameSummaryTime;
	DriverLog(
		"PVR_DIAG driverFrame hostQpc=%.6f runHz=%.1f frames=%llu intervalMs(avg/min/max)=%.3f/%.3f/%.3f durationMs(avg/max)=%.3f/%.3f pvrLockWaitMs(avg/max)=%.3f/%.3f pvrLockHoldMs(avg/max)=%.3f/%.3f",
		finishedSeconds,
		s_driverFrameCount / elapsed,
		static_cast<unsigned long long>(s_driverFrameCount),
		s_driverFrameIntervalsMs.Average(), s_driverFrameIntervalsMs.minimum, s_driverFrameIntervalsMs.maximum,
		s_driverFrameDurationMs.Average(), s_driverFrameDurationMs.maximum,
		s_driverFramePvrLockWaitMs.Average(), s_driverFramePvrLockWaitMs.maximum,
		s_driverFramePvrLockHoldMs.Average(), s_driverFramePvrLockHoldMs.maximum);
	s_driverFrameCount = 0;
	s_driverFrameIntervalsMs = {};
	s_driverFrameDurationMs = {};
	s_driverFramePvrLockWaitMs = {};
	s_driverFramePvrLockHoldMs = {};
	s_driverFrameSummaryTime = finishedSeconds;
}

static int ControllerSideForRole(vr::ETrackedControllerRole role) {
	return role == vr::TrackedControllerRole_LeftHand ? 0 : 1;
}

static int StabilizerDeviceForSide(int side) {
	return side == 0 ? PoseStab::DeviceLeftController : PoseStab::DeviceRightController;
}

static void RequestControllerStabilizerReset(vr::ETrackedControllerRole role) {
	s_poseStabilizerResetRequested[ControllerSideForRole(role)].store(true, std::memory_order_relaxed);
}

static void RefreshPoseStabilizerConfig() {
	const uint32_t observedGeneration = driverConfigGeneration.load(std::memory_order_relaxed);
	PoseStab::RefreshControllerPoseSmoothingConfigIfChanged(
		s_poseStabilizer,
		observedGeneration,
		s_poseStabilizerConfigGeneration,
		[] {
			PoseSmoothingConfig smoothingConfig;
			uint32_t generation;
			{
				std::lock_guard<std::mutex> lock(driverConfigLock);
				smoothingConfig = driverConfig.poseSmoothing;
				generation = driverConfigGeneration.load(std::memory_order_relaxed);
			}
			return PoseStab::ControllerPoseSmoothingConfigSnapshot{
				smoothingConfig.enable,
				smoothingConfig.sensitivity,
				generation};
		});
}

static void ResetRequestedControllerFilters() {
	for (int side = 0; side < 2; ++side) {
		if (s_poseStabilizerResetRequested[side].exchange(false, std::memory_order_relaxed)) {
			s_poseStabilizer.ResetDevice(StabilizerDeviceForSide(side));
		}
	}
}

static PvrPoseConversion::PoseSample ConvertPvrPose(const pvrPoseStatef& poseState) {
	return {
		poseState.StatusFlags,
		{poseState.ThePose.Position.x, poseState.ThePose.Position.y, poseState.ThePose.Position.z},
		{poseState.ThePose.Orientation.x, poseState.ThePose.Orientation.y, poseState.ThePose.Orientation.z, poseState.ThePose.Orientation.w},
		{poseState.LinearVelocity.x, poseState.LinearVelocity.y, poseState.LinearVelocity.z},
		{poseState.AngularVelocity.x, poseState.AngularVelocity.y, poseState.AngularVelocity.z},
		poseState.TimeInSeconds
	};
}

static vr::ETrackingResult ToOpenVrTrackingResult(PvrPoseConversion::TrackingResult result) {
	switch (result) {
	case PvrPoseConversion::TrackingResult::RotationOnly:
		return vr::TrackingResult_Fallback_RotationOnly;
	case PvrPoseConversion::TrackingResult::RunningOk:
		return vr::TrackingResult_Running_OK;
	default:
		return vr::TrackingResult_Running_OutOfRange;
	}
}

static void CopyPoseToDriverPose(const PvrPoseConversion::ConvertedPose& source, vr::DriverPose_t& destination) {
	destination.poseIsValid = source.poseIsValid;
	destination.result = ToOpenVrTrackingResult(source.result);
	destination.vecPosition[0] = source.position.x;
	destination.vecPosition[1] = source.position.y;
	destination.vecPosition[2] = source.position.z;
	destination.qRotation.x = source.orientation.x;
	destination.qRotation.y = source.orientation.y;
	destination.qRotation.z = source.orientation.z;
	destination.qRotation.w = source.orientation.w;
	destination.vecVelocity[0] = source.linearVelocity.x;
	destination.vecVelocity[1] = source.linearVelocity.y;
	destination.vecVelocity[2] = source.linearVelocity.z;
	destination.vecAngularVelocity[0] = source.angularVelocity.x;
	destination.vecAngularVelocity[1] = source.angularVelocity.y;
	destination.vecAngularVelocity[2] = source.angularVelocity.z;
	destination.poseTimeOffset = source.poseTimeOffset;
}

// A driver for Pimax Crystal controllers.
class PimaxCrystalControllerDriver : public vr::ITrackedDeviceServerDriver {
public:
	PimaxCrystalControllerDriver(vr::ETrackedControllerRole role) : role(role) {
	}

	vr::EVRInitError Activate(uint32_t unObjectId) override {
		deviceIndex = unObjectId;
		RequestControllerStabilizerReset(role);

		const bool isLeft = role == vr::TrackedControllerRole_LeftHand;

		const vr::PropertyContainerHandle_t container =
			vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);

		vr::VRProperties()->SetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, role);

		// Purely emulate an Oculus Touch controller for compatibility.
		vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, "oculus");
		vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, "Oculus");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_ModelNumber_String, isLeft ? "Oculus Quest2 (Left Controller)" : "Oculus Quest2 (Right Controller)");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_InputProfilePath_String, "{oculus}/input/touch_profile.json");
		vr::VRProperties()->SetStringProperty(container, vr::Prop_ControllerType_String, "oculus_touch");
		if(k_UniverseId){
			vr::VRProperties()->SetUint64Property(container, vr::Prop_CurrentUniverseId_Uint64, k_UniverseId);
		}

		{
			using json = nlohmann::json;
			using namespace DirectX;

			std::filesystem::path renderModelPath = "{aapvr}/rendermodels/";
			std::string renderModel = isLeft ? "crystal_controller_left" : "crystal_controller_right";
			renderModelPath /= renderModel;

			vr::VRProperties()->SetStringProperty(
				container, vr::Prop_RenderModelName_String, renderModelPath.string().c_str());

			// SteamVR expects the pose at the origin of the render model.
			// Retrieve the tip transform from the rendermodel, and reverse it.
			const uint32_t length = vr::VRResources()->LoadSharedResource(
				(renderModelPath / (renderModel + ".json")).string().c_str(), nullptr, 0);
			std::string content;
			content.resize(length);
			vr::VRResources()->LoadSharedResource(
				(renderModelPath / (renderModel + ".json")).string().c_str(), content.data(), length);
			try {
				const auto modelJson = json::parse(content.cbegin(), content.cend(), nullptr, true, true);
				const auto componentLocal = modelJson["components"]["tip"]["component_local"];
				const auto orientation = componentLocal["rotate_xyz"].get<std::vector<float>>();
				const auto origin = componentLocal["origin"].get<std::vector<float>>();

				XMMATRIX modelFromDevice = XMMatrixRotationRollPitchYaw(
					orientation[0] * 3.1415926f / 180,
					orientation[1] * 3.1415926f / 180,
					orientation[2] * 3.1415926f / 180);
				modelFromDevice.r[3] = XMVectorSet(origin[0], origin[1], origin[2], 1.f);
				poseOffset = PvrPoseConversion::InverseRigidTransform(modelFromDevice);
			}
			catch (std::exception& exc) {
				DriverLog("Error parsing render model %s: %s", renderModel.c_str(), exc.what());
			}
		}

		// Setup the icons.
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceOff_String, "{aapvr}/icons/crystal_controller_status_off.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceSearching_String, "{aapvr}/icons/crystal_controller_status_searching.gif");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceSearchingAlert_String, "{aapvr}/icons/crystal_controller_status_searching_alert.gif");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceReady_String, "{aapvr}/icons/crystal_controller_status_ready.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceReadyAlert_String, "{aapvr}/icons/crystal_controller_status_ready_alert.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceNotReady_String, "{aapvr}/icons/crystal_controller_status_error.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceAlertLow_String, "{aapvr}/icons/crystal_controller_status_ready_low.png");

		// Create the input components.
		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/trigger/value",
			&components[ComponentTrigger],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedOneSided);
		vr::VRProperties()->SetInt32Property(
			container, vr::Prop_Axis1Type_Int32, vr::EVRControllerAxisType::k_eControllerAxis_Trigger);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/trigger/click", &components[ComponentTriggerClick]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/trigger/touch", &components[ComponentTriggerTouch]);
		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/grip/value",
			&components[ComponentGrip],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedOneSided);
		vr::VRProperties()->SetInt32Property(
			container, vr::Prop_Axis3Type_Int32, vr::EVRControllerAxisType::k_eControllerAxis_Trigger);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/grip/click", &components[ComponentGripClick]);

		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/joystick/x",
			&components[ComponentThumbstickX],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedTwoSided);
		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/joystick/y",
			&components[ComponentThumbstickY],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedTwoSided);
		vr::VRProperties()->SetInt32Property(
			container, vr::Prop_Axis2Type_Int32, vr::EVRControllerAxisType::k_eControllerAxis_Joystick);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/joystick/click", &components[ComponentThumbstickClick]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/joystick/touch", &components[ComponentThumbstickTouch]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/thumbrest/touch", &components[ComponentThumbrestTouch]);

		// The input profile does not support the system button on the right hand, however it still appears to work
		// in SteamVR to invoke the dashboard. It's a happy accident.
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/system/click", &components[ComponentMenu]);

		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/y/click" : "/input/b/click", &components[ComponentButton1]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/y/touch" : "/input/b/touch", &components[ComponentButton1Touch]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/x/click" : "/input/a/click", &components[ComponentButton2]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/x/touch" : "/input/a/touch", &components[ComponentButton2Touch]);

		vr::VRInputComponentHandle_t componentHaptics;
		vr::VRDriverInput()->CreateHapticComponent(container, "/output/haptic", &componentHaptics);

		return vr::VRInitError_None;
	}

	void Deactivate() override {
		RequestControllerStabilizerReset(role);
		deviceIndex = vr::k_unTrackedDeviceIndexInvalid;
	}

	void EnterStandby() override {
	}

	void* GetComponent(const char* pchComponentNameAndVersion) override {
		return nullptr;
	}

	vr::DriverPose_t GetPose() override {
		// This method is not used by SteamVR.
		return {};
	}

	void DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unResponseBufferSize) override {
		if (unResponseBufferSize >= 1) {
			pchResponseBuffer[0] = 0;
		}
	}

	void BroadcastHapticEvent(const vr::VREvent_HapticVibration_t& data) {
		if (deviceIndex != vr::k_unTrackedDeviceIndexInvalid) {
			const vr::PropertyContainerHandle_t container =
				vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);

			// Only pick the events applicable to us.
			if (container == data.containerHandle) {
				shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
				pvr_triggerHapticPulse(PimaxCommon::GetPvrSession(),
					role == vr::TrackedControllerRole_LeftHand ? pvrTrackedDevice_LeftController : pvrTrackedDevice_RightController,
					data.fAmplitude,
					data.fDurationSeconds > 0.02f ? data.fDurationSeconds : 0.02f,
					data.fFrequency);
			}
		}
	}

	void UpdateInputState(const pvrInputState& inputState) {
		const auto pvrNow = PimaxCommon::GetPvrTime();
		const auto side = PvrPoseConversion::ControllerIndexForRole(role == vr::TrackedControllerRole_LeftHand);

		if (deviceIndex != vr::k_unTrackedDeviceIndexInvalid) {
			const vr::PropertyContainerHandle_t container =
				vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);

			const auto timeOffset = inputState.TimeInSeconds - pvrNow;

			// Update the state of each input component.
			vr::VRDriverInput()->UpdateScalarComponent(
				components[ComponentTrigger], inputState.Trigger[side], timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentTriggerClick], inputState.HandButtons[side] & pvrButton_Trigger, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentTriggerTouch], inputState.HandTouches[side] & pvrButton_Trigger, timeOffset);
			vr::VRDriverInput()->UpdateScalarComponent(
				components[ComponentGrip], inputState.Grip[side], timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentGripClick], inputState.HandButtons[side] & pvrButton_Grip, timeOffset);

			vr::VRDriverInput()->UpdateScalarComponent(
				components[ComponentThumbstickX], inputState.JoyStick[side].x, timeOffset);
			vr::VRDriverInput()->UpdateScalarComponent(
				components[ComponentThumbstickY], inputState.JoyStick[side].y, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentThumbstickClick], inputState.HandButtons[side] & pvrButton_JoyStick, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentThumbstickTouch], inputState.HandTouches[side] & pvrButton_JoyStick, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentThumbrestTouch], inputState.HandTouches[side] & pvrButton_TouchPad, timeOffset);

			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentButton1], inputState.HandButtons[side] & pvrButton_B, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentButton2], inputState.HandButtons[side] & pvrButton_A, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentButton1Touch], inputState.HandTouches[side] & pvrButton_B, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentButton2Touch], inputState.HandTouches[side] & pvrButton_A, timeOffset);
			vr::VRDriverInput()->UpdateBooleanComponent(
				components[ComponentMenu], inputState.HandButtons[side] & pvrButton_ApplicationMenu, timeOffset);

			// Update the battery level.
			shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
			const int batteryPercentage = pvr_getTrackedDeviceIntProperty(
				PimaxCommon::GetPvrSession(),
				role == vr::TrackedControllerRole_LeftHand ? pvrTrackedDevice_LeftController : pvrTrackedDevice_RightController,
				pvrTrackedDeviceProp_BatteryPercent_int,
				-1);
			if (batteryPercentage > 0) {
				vr::VRProperties()->SetFloatProperty(
					container, vr::Prop_DeviceBatteryPercentage_Float, batteryPercentage / 100.f);
				vr::VRProperties()->SetBoolProperty(
					container, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
			}
		}
	}

	void UpdateTrackingState(const pvrPoseStatef& poseState) {
		const auto pvrNow = PimaxCommon::GetPvrTime();

		vr::DriverPose_t pose = {};
		pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = pose.qRotation.w = 1.0;
		if (deviceIndex != vr::k_unTrackedDeviceIndexInvalid) {
			const auto convertedPose = PvrPoseConversion::ConvertPose(ConvertPvrPose(poseState), isConnected, pvrNow);
			isConnected = convertedPose.deviceIsConnected;
			pose.deviceIsConnected = convertedPose.deviceIsConnected;
			CopyPoseToDriverPose(convertedPose, pose);

			if (isConnected) {
				// Add the offset to align with the controller model.
				pose.vecDriverFromHeadTranslation[0] = poseOffset.translation.x;
				pose.vecDriverFromHeadTranslation[1] = poseOffset.translation.y;
				pose.vecDriverFromHeadTranslation[2] = poseOffset.translation.z;
				pose.qDriverFromHeadRotation.x = poseOffset.rotation.x;
				pose.qDriverFromHeadRotation.y = poseOffset.rotation.y;
				pose.qDriverFromHeadRotation.z = poseOffset.rotation.z;
				pose.qDriverFromHeadRotation.w = poseOffset.rotation.w;
			}
			PoseStab::ApplyControllerPoseSmoothing(
				s_poseStabilizer,
				role == vr::TrackedControllerRole_LeftHand ? PoseStab::DeviceLeftController : PoseStab::DeviceRightController,
				poseState.TimeInSeconds,
				pose);
			vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose));

			if (s_pvrDiagnosticsEnabled) {
				const double hostTime = PvrDiagnosticsHostTimeSeconds();
				const double pvrPublicationTime = PimaxCommon::GetPvrTime();
				const bool isLeft = role == vr::TrackedControllerRole_LeftHand;
				const int side = isLeft ? 0 : 1;
				PvrDiagnostics::ControllerSample sample;
				sample.isLeft = isLeft;
				sample.pvrIndex = PvrPoseConversion::ControllerIndexForRole(isLeft);
				sample.deviceIndex = deviceIndex;
				sample.hostTimeSeconds = hostTime;
				sample.sourceTimeSeconds = poseState.TimeInSeconds;
				sample.pvrTimeAtConversion = pvrNow;
				sample.pvrTimeAtPublication = pvrPublicationTime;
				sample.poseTimeOffset = pose.poseTimeOffset;
				sample.statusFlags = poseState.StatusFlags;
				sample.positionTracked = (poseState.StatusFlags & pvrStatus_PositionTracked) != 0;
				sample.orientationTracked = (poseState.StatusFlags & pvrStatus_OrientationTracked) != 0;
				sample.rawPosition[0] = poseState.ThePose.Position.x;
				sample.rawPosition[1] = poseState.ThePose.Position.y;
				sample.rawPosition[2] = poseState.ThePose.Position.z;
				sample.rawOrientation[0] = poseState.ThePose.Orientation.x;
				sample.rawOrientation[1] = poseState.ThePose.Orientation.y;
				sample.rawOrientation[2] = poseState.ThePose.Orientation.z;
				sample.rawOrientation[3] = poseState.ThePose.Orientation.w;
				sample.publishedValid = pose.poseIsValid;
				sample.publishedRunningOk = pose.result == vr::TrackingResult_Running_OK;
				sample.publishedRotationOnly = pose.result == vr::TrackingResult_Fallback_RotationOnly;
				for (int axis = 0; axis < 3; ++axis) sample.publishedPosition[axis] = pose.vecPosition[axis];
				sample.publishedOrientation[0] = pose.qRotation.x;
				sample.publishedOrientation[1] = pose.qRotation.y;
				sample.publishedOrientation[2] = pose.qRotation.z;
				sample.publishedOrientation[3] = pose.qRotation.w;
				for (int axis = 0; axis < 3; ++axis) sample.driverFromHeadTranslation[axis] = pose.vecDriverFromHeadTranslation[axis];
				sample.driverFromHeadRotation[0] = pose.qDriverFromHeadRotation.x;
				sample.driverFromHeadRotation[1] = pose.qDriverFromHeadRotation.y;
				sample.driverFromHeadRotation[2] = pose.qDriverFromHeadRotation.z;
				sample.driverFromHeadRotation[3] = pose.qDriverFromHeadRotation.w;

				auto& window = s_controllerDiagnosticWindows[side];
				window.Observe(sample);
				if (s_controllerSampleLogTimes[side] == 0.0 || hostTime - s_controllerSampleLogTimes[side] >= 0.5) {
					DriverLog(
						"PVR_DIAG controller sample role=%s handIndex=%u device=%u hostQpc=%.6f flags=0x%08X sourceTime=%.6f ageMs=%.3f poseOffsetMs=%.3f rawPos=(%.4f,%.4f,%.4f) rawQ=(%.5f,%.5f,%.5f,%.5f) valid=%d result=%d publishedPos=(%.4f,%.4f,%.4f) publishedQ=(%.5f,%.5f,%.5f,%.5f) driverFromHead=(%.4f,%.4f,%.4f) driverFromHeadQ=(%.5f,%.5f,%.5f,%.5f)",
						isLeft ? "left" : "right",
						sample.pvrIndex,
						sample.deviceIndex,
						sample.hostTimeSeconds,
						sample.statusFlags,
						sample.sourceTimeSeconds,
						(sample.pvrTimeAtPublication - sample.sourceTimeSeconds) * 1000.0,
						sample.poseTimeOffset * 1000.0,
						sample.rawPosition[0], sample.rawPosition[1], sample.rawPosition[2],
						sample.rawOrientation[0], sample.rawOrientation[1], sample.rawOrientation[2], sample.rawOrientation[3],
						sample.publishedValid ? 1 : 0,
						static_cast<int>(pose.result),
						sample.publishedPosition[0], sample.publishedPosition[1], sample.publishedPosition[2],
						sample.publishedOrientation[0], sample.publishedOrientation[1], sample.publishedOrientation[2], sample.publishedOrientation[3],
						sample.driverFromHeadTranslation[0], sample.driverFromHeadTranslation[1], sample.driverFromHeadTranslation[2],
						sample.driverFromHeadRotation[0], sample.driverFromHeadRotation[1], sample.driverFromHeadRotation[2], sample.driverFromHeadRotation[3]);
					s_controllerSampleLogTimes[side] = hostTime;
				}

				if (hostTime - s_controllerSummaryTimes[side] >= 1.0) {
					const double elapsed = hostTime - s_controllerSummaryTimes[side];
					const auto& poll = window.pollIntervalMs;
					const auto& source = window.sourceIntervalMs;
					const auto& age = window.publicationAgeMs;
					const auto& rawPosition = window.rawPositionStepMeters;
					const auto& publishedPosition = window.publishedPositionStepMeters;
					const auto& rawRotation = window.rawRotationStepDegrees;
					const auto& publishedRotation = window.publishedRotationStepDegrees;
					DriverLog(
						"PVR_DIAG controller role=%s handIndex=%u device=%u hostQpc=%.6f publishHz=%.1f rawHz=%.1f polls=%llu new=%llu repeated=%llu outOfOrder=%llu validity(pos=%llu/%llu trans=%llu rot=%llu/%llu trans=%llu published=%llu trans=%llu result(run=%llu,rotationOnly=%llu) mismatches=%llu/%llu) ageMs(avg/max)=%.3f/%.3f pollMs(avg/min/max)=%.3f/%.3f/%.3f sampleMs(avg/min/max)=%.3f/%.3f/%.3f rawPosStepM(avg/max)=%.5f/%.5f outputPosStepM(avg/max)=%.5f/%.5f rawRotStepDeg(avg/max)=%.3f/%.3f outputRotStepDeg(avg/max)=%.3f/%.3f timestampErrorMs(avg/max)=%.4f/%.4f",
						isLeft ? "left" : "right",
						sample.pvrIndex,
						sample.deviceIndex,
						hostTime,
						window.pollCount / elapsed,
						window.SourceRateHz(),
						static_cast<unsigned long long>(window.pollCount),
						static_cast<unsigned long long>(window.distinctSourceSamples),
						static_cast<unsigned long long>(window.repeatedSourceSamples),
						static_cast<unsigned long long>(window.outOfOrderSourceSamples),
						static_cast<unsigned long long>(window.positionValidPolls),
						static_cast<unsigned long long>(window.pollCount),
						static_cast<unsigned long long>(window.positionValidityTransitions),
						static_cast<unsigned long long>(window.orientationValidPolls),
						static_cast<unsigned long long>(window.pollCount),
						static_cast<unsigned long long>(window.orientationValidityTransitions),
						static_cast<unsigned long long>(window.publishedValidPolls),
						static_cast<unsigned long long>(window.publishedValidityTransitions),
						static_cast<unsigned long long>(window.publishedRunningOkPolls),
						static_cast<unsigned long long>(window.publishedRotationOnlyPolls),
						static_cast<unsigned long long>(window.poseValidityMismatches),
						static_cast<unsigned long long>(window.fullTrackingMismatches),
						age.Average(), age.maximum,
						poll.Average(), poll.minimum, poll.maximum,
						source.Average(), source.minimum, source.maximum,
						rawPosition.Average(), rawPosition.maximum,
						publishedPosition.Average(), publishedPosition.maximum,
						rawRotation.Average(), rawRotation.maximum,
						publishedRotation.Average(), publishedRotation.maximum,
						window.poseTimestampConsistencyMs.Average(), window.poseTimestampConsistencyMs.maximum);
					LogControllerPositionPeak("raw", window.rawPositionPeak);
					LogControllerPositionPeak("published", window.publishedPositionPeak);
					window.ResetWindow();
					s_controllerSummaryTimes[side] = hostTime;
				}
			}
		}
	}

	void Disconnect() {
		RequestControllerStabilizerReset(role);
		vr::DriverPose_t pose = {};
		pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = pose.qRotation.w = 1.0;
		const auto disconnectedPose = PvrPoseConversion::DisconnectedPose();
		isConnected = disconnectedPose.deviceIsConnected;
		pose.deviceIsConnected = disconnectedPose.deviceIsConnected;
		CopyPoseToDriverPose(disconnectedPose, pose);
		vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose));
	}

private:
	enum Components {
		ComponentTrigger,
		ComponentTriggerClick,
		ComponentTriggerTouch,
		ComponentGrip,
		ComponentGripClick,
		ComponentThumbstickX,
		ComponentThumbstickY,
		ComponentThumbstickClick,
		ComponentThumbstickTouch,
		ComponentThumbrestTouch,
		ComponentButton1,
		ComponentButton1Touch,
		ComponentButton2,
		ComponentButton2Touch,
		ComponentMenu,

		ComponentCount,
	};

	const vr::ETrackedControllerRole role;
	vr::TrackedDeviceIndex_t deviceIndex = vr::k_unTrackedDeviceIndexInvalid;
	vr::VRInputComponentHandle_t components[ComponentCount] = {};
	bool isConnected = false;

	PvrPoseConversion::RigidTransform poseOffset;
};


static std::unique_ptr<PimaxCrystalControllerDriver> s_controllerDriver[2];
static std::shared_mutex s_controllerDriverMutex;
static std::unique_ptr<PimaxCamera> s_cameraDriver;

PimaxSlamDriver::PimaxSlamDriver() {
	// Setting up the camera component must be done early, prior to any GetComponent().
	s_cameraDriver = PimaxCamera::TryCreatePassthrough();
}

bool PimaxSlamDriver::IsDesiredHeadset(std::string model, vr::PropertyContainerHandle_t container) {
	return true;
}

Config::BaseHeadsetConfig& PimaxSlamDriver::GetConfig(){
	return GetHeadsetConfig();
}

Config::BaseHeadsetConfig& PimaxSlamDriver::GetConfigOld(){
	return GetHeadsetConfigOld();
}

void PimaxSlamDriver::PosTrackedDeviceGetComponent(const char*& pchComponentNameAndVersion, void*& returnComponent) {
	BaseHeadsetShim::PosTrackedDeviceGetComponent(pchComponentNameAndVersion, returnComponent);
	if (strcmp(pchComponentNameAndVersion, vr::IVRCameraComponent_Version) == 0 && s_cameraDriver) {
		returnComponent = s_cameraDriver.get();
	}
}

void PimaxSlamDriver::PosTrackedDeviceActivate(uint32_t& unObjectId, vr::EVRInitError& returnValue) {
	vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);

	vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, "aapvr");
	vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, "Pimax");
	vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String, GetHmdInfo().ProductName);
	vr::VRProperties()->SetStringProperty(container, vr::Prop_RenderModelName_String, "generic_hmd");
	if(k_UniverseId){
		vr::VRProperties()->SetUint64Property(container, vr::Prop_CurrentUniverseId_Uint64, k_UniverseId);
	}

	vr::VRProperties()->SetStringProperty(
		container, vr::Prop_InputProfilePath_String, ("{" + driverConfigLoader.info.driverName + "}/input/pimaxhmd_profile.json").c_str());
	vr::VRDriverInput()->CreateBooleanComponent(
		container, "/input/system/click", &inputComponents[ComponentSystemClick]);
	vr::VRDriverInput()->CreateBooleanComponent(container, "/input/tap/click", &inputComponents[ComponentTap]);
	
	shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
	
	// We need to set this config value before UpdateSettings() runs.
	// This is only necessary when using the PimaxDistortionProfile.
	pvr_setIntConfig(GetPvrSession(), "view_rotation_fix", GetConfig().parallelProjection);

	// We need to set the mesh values before UpdateSettings() runs.
	if (GetConfig().hiddenArea.enable && GetConfig().hiddenArea.autoHiddenArea) {
		SetVisibilityMeshes();
	}

	if (HasEyeTracking()) {
		eyeTrackingOutput.Initialize();
	}

	if (s_cameraDriver) {
		s_cameraDriver->Activate(unObjectId);
	}

	returnValue = vr::VRInitError_None;
	BaseHeadsetShim::PosTrackedDeviceActivate(unObjectId, returnValue);
}

void PimaxSlamDriver::SubDeactivate() {
	StopPvrTracking();
	StopEyeTracking();
	pimaxHandTracking.Stop();
}

void PimaxSlamDriver::RunFrame() {
	if(!isActive){
		// don't do anything if not the active device
		return;
	}
	const bool measurePvrLock = PvrDiagnostics::Enabled();
	LARGE_INTEGER frameStart = {};
	LARGE_INTEGER pvrLockWaitStart = {};
	LARGE_INTEGER pvrLockAcquired = {};
	if (measurePvrLock) {
		QueryPerformanceCounter(&frameStart);
		pvrLockWaitStart = frameStart;
	}
	shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
	if (measurePvrLock) QueryPerformanceCounter(&pvrLockAcquired);
	
	if (driverConfig.hasBeenUpdated) {
		// We need to set this config value before UpdateSettings() runs.
		// This is only necessary when using the PimaxDistortionProfile.
		pvr_setIntConfig(GetPvrSession(), "view_rotation_fix", GetConfig().parallelProjection);
	}

	if (driverConfig.hasBeenUpdated &&
		(GetConfig().hiddenArea != GetConfigOld().hiddenArea || GetConfigOld().disableEye != GetConfig().disableEye)) {
		// We need to set the mesh values before UpdateSettings() runs.
		if (GetConfig().hiddenArea.enable && GetConfig().hiddenArea.autoHiddenArea) {
			SetVisibilityMeshes();
		}
	}

	BaseHeadsetShim::RunFrame();

	// Make sure to run BaseHeadsetShim::RunFrame() for housekeeping before checking for lost connection.
	if (CheckPvrDeviceLost()) {
		StopPvrTracking();
		StopEyeTracking();
		if (measurePvrLock) RecordDriverFrameDiagnostics(frameStart, pvrLockWaitStart, pvrLockAcquired);
		return;
	}

	StartPvrTracking();

	

	// Update eye tracking.
	if (HasEyeTracking() && GetConfig().enableEyeTracking) {
		StartEyeTracking();
	}
	else {
		StopEyeTracking();
	}
	eyeTrackingOutput.ipd = (float)(GetConfig().ipd + GetConfig().ipdOffset);
	eyeTrackingOutput.RunFrame();

	

	if (s_cameraDriver) {
		s_cameraDriver->RunFrame();
	}
	if (measurePvrLock) RecordDriverFrameDiagnostics(frameStart, pvrLockWaitStart, pvrLockAcquired);
}

void PimaxSlamDriver::RunPvrBackground() {
	pvr_setIntConfig(GetPvrSession(), "view_rotation_fix", GetConfig().parallelProjection);
	
	// Update controller state and buttons.
	pvrInputState inputState = {};
	pvr_getInputState(GetPvrSession(), &inputState);

	for (uint32_t side = 0; side < 2; side++) {
		// Detect controllers.
		const auto controllerType = pvr_getTrackedDeviceStringPropertyHelper(
			GetPvrSession(),
			side == 0 ? pvrTrackedDevice_LeftController : pvrTrackedDevice_RightController,
			pvrTrackedDeviceProp_ControllerType_String);
		const bool isActive = !controllerType.empty();
		{
			// Protects creation of s_controllerDriver[] and setting the isConnected flag inside PimaxCrystalControllerDriver.
			std::unique_lock lock(s_controllerDriverMutex);

			if (isActive) {
				if (!s_controllerDriver[side]) {
					const bool isPimaxController = controllerType == "pimax_crystal";
					if (isPimaxController) {
						s_controllerDriver[side] = std::make_unique<PimaxCrystalControllerDriver>(
							side == 0 ? vr::TrackedControllerRole_LeftHand : vr::TrackedControllerRole_RightHand);

						vr::VRServerDriverHost()->TrackedDeviceAdded(
							side == 0 ? "PIMAXLEFT" : "PIMAXRIGHT", vr::TrackedDeviceClass_Controller, s_controllerDriver[side].get());
					}
				}
			}
			else if (s_controllerDriver[side]) {
				s_controllerDriver[side]->Disconnect();
			}
		}

		if (s_controllerDriver[side]) {
			s_controllerDriver[side]->UpdateInputState(inputState);
		}
	}
	
	// Update the hand tracking state.
	pimaxHandTracking.RunBackground();

	// Update proximity sensor.
	pvrHmdStatus hmdStatus = {};
	if(GetConfig().proximitySensorType == Config::ProximitySensorType::ProximitySensorTypeHardware){
		pvrHmdStatus hmdStatus = {};
		pvr_getHmdStatus(GetPvrSession(), &hmdStatus);
		if(inputComponents[ComponentProximity]){
			SetProximity(hmdStatus.HmdMounted);
		}
	}
	// Update the buttons state.
	bool systemClick = false, doubleTap = false;
	GetHmdButtonsState(systemClick, doubleTap);
	if(inputComponents[ComponentSystemClick]){
		vr::VRDriverInput()->UpdateBooleanComponent(inputComponents[ComponentSystemClick], systemClick, 0);
	}
	if(inputComponents[ComponentTap]){
		vr::VRDriverInput()->UpdateBooleanComponent(inputComponents[ComponentTap], doubleTap, 0);
	}
	
	
	if(GetInfo().headsetType == Config::HeadsetType::CrystalOG){
		// Update the battery level (Crystal OG).
		const vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);
		const int batteryPercentage = pvr_getTrackedDeviceIntProperty(
			GetPvrSession(), pvrTrackedDevice_HMD, pvrTrackedDeviceProp_BatteryPercent_int, -1);
		if (batteryPercentage > 0) {
			vr::VRProperties()->SetFloatProperty(container, vr::Prop_DeviceBatteryPercentage_Float, batteryPercentage / 100.f);
			vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
		}
	}

	PollMagicAttach();
}

void PimaxSlamDriver::HandleEvent(const vr::VREvent_t& event) {
	switch (event.eventType) {
	case vr::VREvent_Input_HapticVibration:
		// CustomHeadsetDeviceProvider invokes this call back from the same context as RunFrame(). No need to acquire s_controllerDriverMutex.
		for (uint32_t side = 0; side < 2; side++) {
			if (s_controllerDriver[side]) {
				s_controllerDriver[side]->BroadcastHapticEvent(event.data.hapticVibration);
			}
		}
		break;
	case vr::VREvent_SceneApplicationChanged:
		SetSceneApplicationProcess(event.data.process.pid);
		break;
	}
}

void PimaxSlamDriver::StartPvrTracking() {
	shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
	if (GetPvrSession() && !pvrTrackingRunning.exchange(true) ) {
		DriverLog("Starting PVR tracking thread");
		pvrTrackingThread = std::thread(&PimaxSlamDriver::PvrTrackingThread, this);
	}
}

void PimaxSlamDriver::StopPvrTracking() {
	if (pvrTrackingRunning.exchange(false) && pvrTrackingThread.joinable()) {
		DriverLog("Stopping PVR tracking thread");
		pvrTrackingThread.join();
		pvrTrackingThread = {};
	}
}

void PimaxSlamDriver::PvrTrackingThread() {
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
	s_pvrDiagnosticsEnabled = PvrDiagnostics::Enabled();
	if (s_pvrDiagnosticsEnabled) {
		for (int side = 0; side < 2; ++side) {
			s_controllerDiagnosticWindows[side].ResetAll();
			s_controllerSampleLogTimes[side] = 0.0;
			s_controllerSummaryTimes[side] = PvrDiagnosticsHostTimeSeconds();
		}
		s_trackingStatePolls = 0;
		s_trackingStateResultWindow.ResetWindow();
		s_trackingSummaryTime = PvrDiagnosticsHostTimeSeconds();
		s_lastTrackingPollTime = 0.0;
		s_trackingPollIntervalsMs = {};
		s_trackingLockWaitMs = {};
		s_trackingCallMs = {};
		DriverLog("PVR_DIAG enabled via CUSTOMHEADSET_PVR_DIAGNOSTICS=1; restart SteamVR with the variable unset to disable");
	}

	const HANDLE timer = CreateWaitableTimer(nullptr, false, nullptr);
	const LARGE_INTEGER noDelay = {};
	// TODO: Make sure this is a reasonable value. 500Hz is quite high, but it doesn't seem to largely increase CPU/GPU utilization.
	const LONG periodMs = 2;
	SetWaitableTimer(timer, &noDelay, periodMs, nullptr, nullptr, true);
	
	bool hasRecentered = false;
	double trackingSinceTime = 0;
	s_poseStabilizer.ResetAll();
	s_poseStabilizerConfigGeneration = UINT32_MAX;

	while (true) {
		WaitForSingleObject(timer, 100);
		if (!pvrTrackingRunning) {
			break;
		}

		const auto pvrNow = GetPvrTime();
		RefreshPoseStabilizerConfig();

		pvrTrackingState trackingState = {};
		double pollWaitStart = 0.0;
		double lockAcquired = 0.0;
		double trackingCallFinished = 0.0;
		pvrResult trackingResult = pvr_failed;
		if (s_pvrDiagnosticsEnabled) pollWaitStart = PvrDiagnosticsHostTimeSeconds();
		{
			shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
			if (s_pvrDiagnosticsEnabled) lockAcquired = PvrDiagnosticsHostTimeSeconds();
			trackingResult = pvr_getTrackingState(GetPvrSession(), pvrNow, &trackingState);
			if (s_pvrDiagnosticsEnabled) trackingCallFinished = PvrDiagnosticsHostTimeSeconds();
		}
		if (s_pvrDiagnosticsEnabled) {
			const double pollFinished = PvrDiagnosticsHostTimeSeconds();
			++s_trackingStatePolls;
			s_trackingStateResultWindow.Observe(
				static_cast<uint32_t>(trackingResult), static_cast<uint32_t>(pvr_success));
			if (s_lastTrackingPollTime > 0.0) {
				s_trackingPollIntervalsMs.Add((pollFinished - s_lastTrackingPollTime) * 1000.0);
			}
			s_lastTrackingPollTime = pollFinished;
			s_trackingLockWaitMs.Add((lockAcquired - pollWaitStart) * 1000.0);
			s_trackingCallMs.Add((trackingCallFinished - lockAcquired) * 1000.0);
			if (pollFinished - s_trackingSummaryTime >= 1.0) {
				const double elapsed = pollFinished - s_trackingSummaryTime;
				DriverLog(
					"PVR_DIAG trackingState hostQpc=%.6f pollHz=%.1f polls=%llu result=%u errors=%llu pollMs(avg/min/max)=%.3f/%.3f/%.3f pvrLockWaitMs(avg/max)=%.3f/%.3f pvrCallMs(avg/max)=%.3f/%.3f",
					pollFinished,
					s_trackingStatePolls / elapsed,
					static_cast<unsigned long long>(s_trackingStatePolls),
					s_trackingStateResultWindow.lastResult,
					static_cast<unsigned long long>(s_trackingStateResultWindow.errors),
					s_trackingPollIntervalsMs.Average(), s_trackingPollIntervalsMs.minimum, s_trackingPollIntervalsMs.maximum,
					s_trackingLockWaitMs.Average(), s_trackingLockWaitMs.maximum,
					s_trackingCallMs.Average(), s_trackingCallMs.maximum);
				s_trackingStatePolls = 0;
				s_trackingStateResultWindow.ResetWindow();
				s_trackingPollIntervalsMs = {};
				s_trackingLockWaitMs = {};
				s_trackingCallMs = {};
				s_trackingSummaryTime = pollFinished;
			}
		}
		
		if((trackingState.HeadPose.StatusFlags & pvrStatus_PositionTracked) == 0 || trackingSinceTime == 0){
			// reset whenever the headset is not in 6dof mode
			trackingSinceTime = pvrNow;
		}
		
		// Recenter after fully tracking for two seconds
		if(!hasRecentered && GetHeadsetConfig().recenterPimaxPlayspace && pvrNow - trackingSinceTime > 2){
			// Doing an auto-recenter is not ideal, but it's better than PVR spawning us in the middle of nowhere.
			// Players tend to start from a similar location at every boot.
			pvr_setTrackingOriginType(GetPvrSession(), pvrTrackingOrigin_FloorLevel);
			pvr_recenterTrackingOrigin(GetPvrSession());
			DriverLog("Recentered PVR tracking");
			hasRecentered = true;
		}

		// Update the headset pose.
		{
			vr::DriverPose_t pose = {};
			pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = pose.qRotation.w = 1.0;
			CopyPoseToDriverPose(
				PvrPoseConversion::ConvertPose(ConvertPvrPose(trackingState.HeadPose), true, pvrNow), pose);
			pose.deviceIsConnected = true;
			vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose));
		}

		{
			std::shared_lock lock(s_controllerDriverMutex);
			ResetRequestedControllerFilters();

			for (uint32_t side = 0; side < 2; side++) {
				if (s_controllerDriver[side]) {
					s_controllerDriver[side]->UpdateTrackingState(trackingState.HandPoses[side]);
				}
			}
		}

		// Update the hand tracking state.
		pimaxHandTracking.RunFrame();
	}

	CloseHandle(timer);

	DriverLog("PVR tracking thread stopped");
}

#endif // PVR_EXISTS

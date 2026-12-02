// SPDX-License-Identifier: AGPL-3.0-only
// Modified by Shinyflvres, 2026-08-23. Part of SpaceSync, a modified version of OpenVR-SpaceOverride by Nyabsi (AGPL-3.0). See NOTICE.md

#pragma once

#include <Core>
#include <openvr.h>
#include <vector>
#include <string>
#include <iostream>

#include "Protocol.h"

// Append-to-file mirror of the in-app Log tab. Implemented in
// Calibration.cpp so this header doesn't drag in Windows/filesystem
// headers. Safe to call before any state is initialised — the first call
// lazily opens %LOCALAPPDATA%\SpaceSync\spacesync_overlay.log.
void PersistOverlayLog(const char* msg);

// One-line roll-up for the overlay log at clean shutdown: session
// duration + continuous-recal cycle counts + end-of-session drift
// sigmas. Written to the same persistent file as PersistOverlayLog.
void WriteSessionSummary(double runtimeSec);

enum class CalibrationState
{
	None,
	Begin,
	Detect,
	Sampling,
	Editing,
};

struct CalibrationContext
{
	CalibrationState state = CalibrationState::None;
	uint32_t targetID;

	Eigen::Vector3d calibratedRotation;
	Eigen::Vector3d calibratedTranslation;
	double calibratedScale = 1.0;
	double targetModelScale = 1.0;
	double hmdScale = 1.0;
	bool calibrationLatencyValid = false;
	double calibrationLatencyRot = 0.0;
	double calibrationLatencyPos = 0.0;
	bool calibrationSpotValid = false;
	Eigen::Vector3d calibrationSpot = Eigen::Vector3d::Zero();
	bool calibratedNoTracker = false;

	vr::HmdQuaternion_t relativeRotation = { 1, 0, 0, 0 };
	vr::HmdVector3d_t relativeTranslation = { 0, 0, 0 };
	bool validRelativeOffset = false;

	std::string targetTrackingSystem;

	std::string hmdSerial;
	std::string trackerSerial;

	bool enabled = false;
	bool validProfile = false;
	bool lastCalibrationOk = false;   // did the last calibration run succeed
	protocol::DriverStatus driverStatus = {};
	bool refinementDirty = false;
	bool mountRefined = false;
	// Latest snapshot of the FrameLink UDP listener (issue #18 Steam Frame
	// integration). Refreshed by the calibration tick, read by the overlay
	// Frame Link tab.
	protocol::FrameLinkStatus frameLinkStatus = {};
	std::vector<Eigen::Vector3d> tiltHistory;
	std::string tiltFingerprint;
	int tiltSessionEntry = -1;
	uint32_t tiltStepsRecorded = 0;
	double timeRefinementSaved = 0.0;
	double timeLastTick = 0, timeLastScan = 0;
	double wantedUpdateInterval = 1.0;

	bool fallbackToSlam = true;
	bool enableAngularVelocity = false;
	bool continuousSync = false;
	bool followSlamHmd = true;
	bool noHeadTracker = false;
	bool hideHeadTracker = true;
	bool stayAligned = false;
	bool lockBaseStations = false;
	bool openHouse = false;
	double timeLastOpenHouseCheck = -1e9;
	bool lockCommitPending = false;
	float predictionTime = 1.0f;
	float uiScale = 1.25f;            // UI content scale

	bool headFilterEnabled = false;
	protocol::OneEuroParams headFilterParams = { 5.0, 0.8, 1.0 };
	protocol::OneEuroParams driftFilterParams = { 3.0, 1.3, 0.6 };
	double lighthouseSmoothing = 0.0;
	double latencyCompensation = 40.0;
	bool dynamicBasestationPower = false;
	int dynamicPowerMode = 0;
	bool basestationManagement = true;
	bool allowSameSpaceCalibration = false;
	// #18 Steam Frame link: use raw unpredicted Frame HMD poses + confidence
	// during calibration when the driver reports data. Silently inactive if
	// the Frame service isn't running.
	bool useFrameLink = true;
	double frameLinkMinConfidence = 0.5;
	bool lockRotationToGravity = true;
	bool disableVoiceHelp = false;
	int language = 0;

	vr::VRNotificationId notificationId = 0;

	// Follow mode without a head tracker: set while the body looks detached
	// from the headset (see CheckFollowAlignment). Main shows a notification.
	bool alignmentLost = false;

	enum Speed
	{
		FAST = 0,
		SLOW = 1,
		VERY_SLOW = 2
	};
	Speed calibrationSpeed = FAST;

	vr::TrackedDevicePose_t devicePoses[vr::k_unMaxTrackedDeviceCount];

	struct Chaperone
	{
		bool valid = false;
		bool autoApply = true;
		std::vector<vr::HmdQuad_t> geometry;
		vr::HmdMatrix34_t standingCenter;
		vr::HmdVector2_t playSpaceSize;
		// The tracking universe the snapshot was taken in (0 = unknown, e.g.
		// a profile saved before this was recorded). Auto-apply only puts the
		// snapshot back in that same universe: applied in another one (a
		// different headset, a Steam Frame session, another driver), its
		// standing pose is a stale room that the headset keeps reverting,
		// so SteamVR flips between the two rooms and the dashboard opens out
		// of reach.
		uint64_t universe = 0;
	} chaperone;

	// Continuous recalibration. Default on during the pre-PR test window
	// so new builds exercise the feature without the user having to flip
	// the toggle — will revert to opt-in before merging upstream.
	bool continuousRecal = true;
	double continuousRecalIntervalSeconds = 60.0;  // 1 minute (test default)
	double continuousRecalSampleHz = 10.0;          // sample ingestion rate
	double continuousRecalMaxYawDeltaDeg = 2.0;     // reject suspicious shifts
	double continuousRecalMaxTransDeltaM = 0.05;    // reject suspicious shifts
	size_t continuousRecalBufferMax = 600;          // ~60 s at 10 Hz
	double continuousRecalTimeLast = 0.0;
	double continuousRecalTimeLastSample = 0.0;
	uint32_t continuousRecalApplied = 0;
	uint32_t continuousRecalRejected = 0;
	uint32_t continuousRecalAttempted = 0;
	double continuousRecalLastYawDeltaDeg = 0.0;
	double continuousRecalLastTransDeltaM = 0.0;
	// Backing deque lives in Calibration.cpp to keep the header lean.

	void Clear()
	{
		chaperone.geometry.clear();
		chaperone.standingCenter = vr::HmdMatrix34_t();
		chaperone.playSpaceSize = vr::HmdVector2_t();
		chaperone.valid = false;
		chaperone.universe = 0;

		calibratedRotation = Eigen::Vector3d();
		calibratedTranslation = Eigen::Vector3d();
		calibratedScale = 1.0;
		targetModelScale = 1.0;
		hmdScale = 1.0;
		calibrationLatencyValid = false;
		calibrationLatencyRot = 0.0;
		calibrationLatencyPos = 0.0;
		calibrationSpotValid = false;
		calibrationSpot = Eigen::Vector3d::Zero();
		calibratedNoTracker = false;
		relativeRotation = { 1, 0, 0, 0 };
		relativeTranslation = { 0, 0, 0 };
		validRelativeOffset = false;
		mountRefined = false;
		tiltHistory.clear();
		tiltFingerprint.clear();
		tiltSessionEntry = -1;
		tiltStepsRecorded = 0;
		targetTrackingSystem = "";
		hmdSerial = "";
		trackerSerial = "";
		enabled = false;
		validProfile = false;
		continuousSync = false;
	}

	// The look-around sequence drives both the wizard and the voice cues, one second per step.
	static const int SequenceCycle = 8;
	static constexpr double StepSeconds = 1.5;

	double sequenceStart = 0.0;
	int sequenceStep = 0;
	int sequenceSteps = 0;

	int SequencePasses() const
	{
		switch (calibrationSpeed)
		{
		case FAST:
			return 1;
		case SLOW:
			return 2;
		case VERY_SLOW:
			return 3;
		}
		return 1;
	}

	int SequenceStepCount() const { return SequenceCycle * SequencePasses(); }
	double SequenceSeconds() const { return SequenceStepCount() * StepSeconds; }

	struct Message
	{
		enum Type
		{
			String,
			Progress
		} type = String;

		Message(Type type) : type(type) { }

		std::string str;
		int progress, target;
	};

	std::vector<Message> messages;

	void Log(const std::string &msg)
	{
		if (messages.empty() || messages.back().type == Message::Progress)
			messages.push_back(Message(Message::String));

		messages.back().str += msg;
		std::cerr << msg;
		PersistOverlayLog(msg.c_str());
	}

	void Progress(int current, int target)
	{
		if (messages.empty() || messages.back().type == Message::String)
			messages.push_back(Message(Message::Progress));

		messages.back().progress = current;
		messages.back().target = target;
	}
};

extern CalibrationContext CalCtx;

void InitCalibrator();
bool DriverConnected();
// Returns the device index of the hip/waist (preferred) or chest tracker
// if either is connected, otherwise vr::k_unTrackedDeviceIndexInvalid.
// Used by SendHmdTrackerCommand to pick a Stay Aligned hip source, and
// by the UI to warn when Stay Aligned is enabled without one.
uint32_t FindBodyTracker();
void CalibrationTick(double time);
void UpdateOpenHouseDetection(double time);
void StartCalibration();
void CancelCalibration();   // abort a running calibration, restore the saved profile
uint64_t CurrentUniverseId();
void LoadChaperoneBounds();
void ApplyChaperoneBounds();
void SendOneEuroParams();
void SendUniverseLock();
void SendTrackingSpaceEvent(uint32_t eventType, uint64_t universeId, bool bySystemMenu);
void KeepCalibrationSpotAfterRotationEdit(const Eigen::Vector3d &previousRotation);
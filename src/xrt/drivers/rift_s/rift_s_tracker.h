/*
 * Copyright 2013, Fredrik Hultin.
 * Copyright 2013, Jakob Bornecrantz.
 * Copyright 2016 Philipp Zabel
 * Copyright 2019-2022 Jan Schmidt
 * SPDX-License-Identifier: BSL-1.0
 */

/*!
 * @file
 * @brief  HMD tracker handling
 * @author Jan Schmidt <jan@centricular.com>
 * @ingroup drv_rift_s
 */

#pragma once

#include "math/m_imu_3dof.h"
#include "math/m_relation_history.h"
#include "os/os_threading.h"
#include "util/u_var.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_device.h"

#include "tracking/t_tracking.h"
#include "tracking/t_constellation_tracking.h"

#include "rift_s_firmware.h"
#include "rift_s_slam_guard.h"
#include "rift_s_world_anchor.h"

/* Oculus Rift S HMD Tracking */
#ifndef RIFT_S_TRACKER_H
#define RIFT_S_TRACKER_H

struct rift_s_hmd_config;

struct rift_s_world_diagnostics
{
	uint64_t attempts, usable;
	//! First failing usability gate per unusable attempt: paused/standby state, missing SLAM sample,
	//! late sample, invalid position flags, stale session, or gravity disagreement with the IMU.
	uint64_t fail_paused, fail_sample, fail_gap, fail_flags, fail_generation, fail_guard;
	timepoint_ns capture_ns, sample_ns;
	bool pose_valid;
	uint32_t pose_flags;
	enum m_relation_history_result history_result;
	struct rift_s_world_anchor_result result;
};

enum rift_s_tracker_pose
{
	RIFT_S_TRACKER_POSE_IMU,
	RIFT_S_TRACKER_POSE_LEFT_CAMERA,
	RIFT_S_TRACKER_POSE_DEVICE,
};

//! Head tracking statistics over one window while worn, for the periodic health warning in vrserver.txt.
struct rift_s_slam_health
{
	timepoint_ns start_ns;
	timepoint_ns last_query_ns;
	//! Camera frame sets submitted to SLAM and the longest gap between them.
	uint32_t frames;
	timepoint_ns last_frame_ns;
	timepoint_ns max_frame_gap_ns;
	//! Distinct SLAM samples seen by pose queries and their worst age.
	uint32_t poses;
	timepoint_ns last_sample_ts;
	double max_sample_age_ms;
	//! Feature counts of distinct SLAM poses.
	uint32_t feature_samples;
	timepoint_ns last_feature_ts;
	int64_t feature_sum[XRT_TRACKING_MAX_SLAM_CAMS];
	uint32_t feature_cameras;
	int min_features;
	//! Time the published head position was not tracked.
	timepoint_ns held_ns;
	uint32_t restarts;
	uint32_t feature_losses;
	float max_head_speed_dps;
	//! Tracked head pose of the newest query, and its jumps away from the pose its velocities predicted.
	struct xrt_space_relation last_pose;
	timepoint_ns last_pose_ns;
	float max_snap_deg;
	float max_snap_mm;
	//! Largest angle between SLAM's and the IMU's gravity direction.
	float max_tilt_deg;
	uint32_t snaps;
};

struct rift_s_tracker
{
	struct xrt_device base;

	//! Protects shared access to 3dof and pose storage
	struct os_mutex mutex;

	//! Serializes camera submission and SLAM session replacement.
	struct os_mutex slam_mutex;
	//! Latest-frame queue; feature matching never blocks USB, SLAM or controller ingestion.
	struct os_thread_helper world_thread;
	bool world_thread_initialized;
	struct rift_s_world_anchor *world_anchor;
	struct xrt_frame *world_frames[RIFT_S_CAMERA_COUNT];
	timepoint_ns world_last_queued_ns;
	bool world_setup;
	bool world_map_available;
	bool world_storage_failed;
	bool world_alignment_changed;
	uint64_t world_command_id;
	uint32_t world_confirmations;
	struct xrt_pose world_candidate;
	uint64_t world_candidate_generation;
	timepoint_ns world_candidate_ns;
	struct rift_s_world_diagnostics world_diagnostics;
	//! World worker's rate limit for native diagnostics while a worn room is unrecognized.
	timepoint_ns world_last_diagnostic_ns;
	//! Last processed capture while the room is localized; bounds verification cost once recognized.
	timepoint_ns world_last_verify_ns;

	//! Camera arrival watchdog uses the host clock, not predicted pose time.
	timepoint_ns last_camera_arrival_ns;
	//! Proximity sensor reports the headset off-head.
	bool standby;
	//! SLAM input stopped (standby or camera timeout).
	bool slam_paused;
	//! Re-initialise SLAM before submitting the next fresh camera frame.
	bool slam_restart_pending;
	//! Why the pending restart was requested ("standby", "guard", ...), and the guard's last rejection.
	const char *slam_restart_cause;
	enum rift_s_slam_guard_reason slam_restart_guard_reason;
	uint32_t slam_restarts;
	uint64_t slam_generation;
	timepoint_ns slam_min_sample_ns;
	//! Newest SLAM sample seen by a pose query and when it arrived, to tell a late backend from a
	//! stalled one. Under @ref mutex.
	timepoint_ns slam_newest_sample_ns;
	timepoint_ns slam_sample_arrived_ns;

	//! Whether the SLAM cameras see enough features. Under @ref mutex.
	struct rift_s_slam_feature_gate feature_gate;
	//! When the feature gate last reported a loss. Under @ref mutex.
	timepoint_ns features_lost_ns;
	//! Under @ref mutex.
	struct rift_s_slam_health health;

	//! Last published IMU pose, frozen while the head pose is held.
	bool have_published_imu_pose;
	timepoint_ns last_published_pose_log_ns;
	struct xrt_pose published_imu_pose;
	//! Published head position tracking, for the loss/recovery warnings in vrserver.txt.
	bool head_tracked;
	bool head_loss_logged;
	uint32_t head_losses;
	timepoint_ns head_change_ns;
	timepoint_ns head_log_ns;

	//! Don't process IMU / video until started
	bool ready_for_data;

	struct
	{
		//! Main fusion calculator.
		struct m_imu_3dof i3dof;
		struct m_relation_history *history;

		//! The last angular velocity from the IMU, for prediction.
		struct xrt_vec3 last_angular_velocity;

		//! When did we get the last IMU sample, device clock
		uint64_t last_imu_timestamp_ns;

		//! Last IMU sample local system clock
		timepoint_ns last_imu_local_timestamp_ns;
	} fusion;

	//! Fields related to camera-based tracking (SLAM and hand tracking)
	struct
	{
		//! SLAM tracker.
		//! @todo Right now, we are not consistent in how we interface with
		//! trackers. In particular, we have a @ref xrt_tracked_slam field but not
		//! an equivalent for hand tracking.
		struct xrt_tracked_slam *slam;

		//! Set at start. Whether the SLAM tracker was initialized.
		bool slam_enabled;

		//! Set at start. Whether the hand tracker was initialized.
		bool hand_enabled;

	} tracking;

	// Correction offset poses from firmware
	struct xrt_pose device_from_imu;
	struct xrt_pose left_cam_from_imu;

	//!< Estimated offset from HMD device timestamp to local monotonic clock
	uint64_t valid_clock_observations;
	bool have_hw2mono;
	time_duration_ns hw2mono;
	timepoint_ns last_frame_time;

	//! Adjustment to apply to camera timestamps to bring them into the
	// same 32-bit range as the IMU times
	int64_t camera_ts_offset;

	//! Whether to track the HMD with 6dof SLAM or fallback to the `fusion` 3dof tracker
	bool slam_over_3dof;

	//! Last tracked pose
	struct xrt_pose pose;

	//! Rejects diverged SLAM poses and holds the position while falling back to 3DoF. Under @ref mutex.
	struct rift_s_slam_guard slam_guard;

	/* Stereo calibration for the front 2 cameras */
	struct t_stereo_camera_calibration *stereo_calib;
	struct t_slam_calibration slam_calib;

	/* Input sinks that the camera delivers SLAM frames to */
	struct xrt_slam_sinks in_slam_sinks;

	/* SLAM/HT sinks we deliver imu and frame data to */
	struct xrt_slam_sinks slam_sinks;

	struct xrt_device *handtracker;

	//! Calibration data for constellation tracking
	struct t_constellation_camera_group constellation_calib;
	// Constellation tracker
	struct t_constellation_tracker *controller_tracker;
	struct xrt_frame_sink *controller_sink; //!< Sink to send controller frames to tracker

	struct
	{
		struct u_var_button hmd_screen_enable_btn;
		struct u_var_button switch_tracker_btn;
		char hand_status[128];
		char slam_status[128];
	} gui;
};

#ifdef __cplusplus
extern "C" {
#endif

struct rift_s_tracker *
rift_s_tracker_create(struct xrt_tracking_origin *origin,
                      struct xrt_frame_context *xfctx,
                      struct rift_s_hmd_config *hmd_config);
void
rift_s_tracker_start(struct rift_s_tracker *t);
//! Join consumers and release queued camera frames before destroying the frame context.
void
rift_s_tracker_stop(struct rift_s_tracker *t);
//! USB device loss before the camera frameserver stops. Tracker and SLAM/constellation xfctx are retained.
//!
//! Marks ready_for_data=false, pauses tracking with a pending SLAM restart via the existing restart path,
//! resets the hardware clock map and device-epoch state for the post-reconnect counter reset, invalidates the
//! world candidate/generation so joined worker results cannot publish, and joins the world worker.
//! Saved world map/anchor state is preserved. The passthrough pointer stays stable. Parent owns any
//! camera-only xfctx teardown and calls @ref rift_s_tracker_start after reinit to resume.
//! Must not be called with slam_mutex held.
void
rift_s_tracker_device_lost(struct rift_s_tracker *t);
void
rift_s_tracker_set_standby(struct rift_s_tracker *t, bool standby);
void
rift_s_tracker_destroy(struct rift_s_tracker *t);

//! Count jumps of the published head pose from what the previous query's velocities predicted.
//! Older queries, such as controller fits at camera capture time, are ignored.
void
rift_s_slam_health_track_snap(struct rift_s_slam_health *h, const struct xrt_space_relation *rel, timepoint_ns at_ns);
void
rift_s_tracker_add_debug_ui(struct rift_s_tracker *t, void *root);

struct t_constellation_tracked_device_connection *
rift_s_tracker_add_controller(struct rift_s_tracker *t,
                              struct xrt_device *xdev,
                              struct t_constellation_tracked_device_callbacks *cb);

struct xrt_slam_sinks *
rift_s_tracker_get_slam_sinks(struct rift_s_tracker *t);
struct xrt_device *
rift_s_tracker_get_hand_tracking_device(struct rift_s_tracker *t);

void
rift_s_tracker_clock_update(struct rift_s_tracker *t, uint64_t device_timestamp_ns, timepoint_ns local_timestamp_ns);

void
rift_s_tracker_imu_update(struct rift_s_tracker *t,
                          uint64_t device_timestamp_ns,
                          const struct xrt_vec3 *accel,
                          const struct xrt_vec3 *gyro);

void
rift_s_tracker_imu_finish(struct rift_s_tracker *t);

void
rift_s_tracker_push_slam_frames(struct rift_s_tracker *t,
                                uint64_t frame_ts_ns,
                                struct xrt_frame *frames[RIFT_S_CAMERA_COUNT]);

void
rift_s_tracker_push_controller_frameset(struct rift_s_tracker *t, uint64_t frame_ts_ns, struct xrt_frame *frameset);

void
rift_s_tracker_get_tracked_pose(struct rift_s_tracker *t,
                                enum rift_s_tracker_pose pose,
                                uint64_t at_timestamp_ns,
                                struct xrt_space_relation *out_relation);

#ifdef __cplusplus
}
#endif

#endif

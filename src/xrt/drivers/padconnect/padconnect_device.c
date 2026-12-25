// Copyright 2019-2020, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  TODO.
 * @author Pete Black <pete.black@collabora.com>
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @author Myst33d <myst33d@gmail.com>
 * @ingroup drv_padconnect
 */

#include "xrt/xrt_compiler.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_tracking.h"

#include "os/os_time.h"
#include "os/os_threading.h"

#include "util/u_debug.h"
#include "util/u_device.h"
#include "util/u_logging.h"

#include "tracking/t_imu.h"

#include "padconnect_interface.h"

#include <errno.h>
#include <netinet/in.h>
#include <stdio.h>
#include <assert.h>
#include <sys/poll.h>
#include <sys/socket.h>
#include <unistd.h>

#define PACKET_TYPE_INPUT 0
#define PACKET_TYPE_LATENCY 2
#define PACKET_TYPE_IMU 3

#define INPUT_A (0x1000)
#define INPUT_B (0x2000)
#define INPUT_LT (7)
#define INPUT_RT (9)
#define INPUT_LB (0x0100)
#define INPUT_RB (0x0200)

DEBUG_GET_ONCE_LOG_OPTION(padconnect_log, "PADCONNECT_LOG", U_LOGGING_WARN)

#define PADCONNECT_TRACE(d, ...) U_LOG_XDEV_IFL_T(&d->base, d->log_level, __VA_ARGS__)
#define PADCONNECT_DEBUG(d, ...) U_LOG_XDEV_IFL_D(&d->base, d->log_level, __VA_ARGS__)
#define PADCONNECT_INFO(d, ...) U_LOG_XDEV_IFL_I(&d->base, d->log_level, __VA_ARGS__)
#define PADCONNECT_WARN(d, ...) U_LOG_XDEV_IFL_W(&d->base, d->log_level, __VA_ARGS__)
#define PADCONNECT_ERROR(d, ...) U_LOG_XDEV_IFL_E(&d->base, d->log_level, __VA_ARGS__)

enum padconnect_input_index
{
	PADCONNECT_INDEX_AIM_POSE = 0,
	PADCONNECT_INDEX_GRIP_POSE,
	PADCONNECT_INDEX_SQUEEZE,
	PADCONNECT_INDEX_TRIGGER,
	PADCONNECT_INDEX_A_BUTTON,
	PADCONNECT_INDEX_B_BUTTON,
	PADCONNECT_INDEX_THUMBSTICK,
};

#pragma pack(1)
struct padconnect_input_packet
{
	uint8_t packet_type;
	uint16_t button_mask;
	int16_t left_stick_x;
	int16_t left_stick_y;
	int16_t right_stick_x;
	int16_t right_stick_y;
	uint8_t left_trigger;
	uint8_t right_trigger;
	int64_t timestamp_ns;
};

#pragma pack(1)
struct padconnect_latency_packet
{
	uint8_t packet_type;
	int64_t sent_timestamp_ns;
	int64_t now_timestamp_ns;
};

#pragma pack(1)
struct padconnect_imu_packet
{
	uint8_t packet_type;
	struct xrt_vec3 accelerometer_data;
	struct xrt_vec3 gyroscope_data;
	int64_t timestamp_ns;
};

struct padconnect_device
{
	struct xrt_device base;
	struct os_thread_helper thread_helper;

	int socket_fd;
	int is_left_hand;

	int64_t last_packet_timestamp_ns;

	struct os_mutex lock;

	// struct xrt_frame_context xfctx;
	// struct xrt_tracked_slam *slam;
	// struct xrt_slam_sinks *sinks;

	struct imu_fusion *fusion;

	enum u_logging_level log_level;
};

struct string_part
{
	char *start;
	char *end;
};

static int
split_string(char *s, char delim, struct string_part *parts, size_t parts_len)
{
	struct string_part current_part = {.start = s, .end = s};
	size_t parts_index = 0;
	size_t parts_count = 1;
	while (*s != 0) {
		if (*s == delim) {
			if (parts_index < parts_len) {
				parts[parts_index].start = current_part.start;
				parts[parts_index].end = current_part.end;
				parts_index++;
			}
			current_part.start = s + 1;
			current_part.end = s;
			parts_count++;
		}
		current_part.end++;
		s++;
	}
	if (parts_index < parts_len) {
		parts[parts_index].start = current_part.start;
		parts[parts_index].end = current_part.end;
	}
	return parts_count;
}

static void
padconnect_discover(struct padconnect_device *device, int required_features, unsigned short connect_to_port)
{
	int socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (socket_fd < 0) {
		return;
	}

	struct sockaddr_in bind_addr = {
	    .sin_family = AF_INET,
	    .sin_addr.s_addr = 0,
	    .sin_port = htons(8083),
	};

	int err = bind(socket_fd, (const struct sockaddr *)&bind_addr, sizeof(struct sockaddr_in));
	if (err == -1) {
		close(socket_fd);
		return;
	}

	struct pollfd socket_poll = {
	    .fd = socket_fd,
	    .events = POLLIN,
	};

	while (os_thread_helper_is_running(&device->thread_helper) && err != EAGAIN) {
		err = poll(&socket_poll, 1, 100);
		if (err == -1) {
			break;
		}
		if (err < 1) {
			continue;
		}

		char buffer[64] = {0};
		struct sockaddr_in recv_addr = {0};
		socklen_t recv_addr_len = sizeof(recv_addr);
		err = recvfrom(socket_fd, &buffer, sizeof(buffer), 0, (struct sockaddr *)&recv_addr, &recv_addr_len);
		if (err == -1) {
			err = errno;
			continue;
		}

		struct string_part parts[3];
		int part_count = split_string(buffer, ':', parts, 3);
		if (part_count != 3) {
			continue;
		}

		int version = 0, features = 0;
		version = strtol(parts[1].start, &parts[1].end, 10);
		features = strtol(parts[2].start, &parts[2].end, 10);

		if (version < 2 || (features & required_features) != required_features) {
			continue;
		}

		char buf[257] = {0};
		int size = snprintf(buf, 256, "PADCONNECT_HERE:%d:2:%d", connect_to_port, features & required_features);
		sendto(socket_fd, buf, size, 0, (const struct sockaddr *)&recv_addr, sizeof(recv_addr));

		close(socket_fd);
		return;
	}

	close(socket_fd);
	return;
}

static inline struct padconnect_device *
padconnect_device(struct xrt_device *xdev)
{
	return (struct padconnect_device *)xdev;
}

static void
padconnect_handle_imu_packet(struct padconnect_device *device, struct padconnect_imu_packet *packet)
{
	os_mutex_lock(&device->lock);

	struct xrt_vec3 accelerometer_data = packet->accelerometer_data;
	struct xrt_vec3 gyroscope_data = packet->gyroscope_data;

	uint64_t timestamp = os_monotonic_get_ns(); // TODO: Figure out why using packet timestamps breaks everything
	struct xrt_vec3 variance = {0};             // TODO: ???
	imu_fusion_incorporate_gyros_and_accelerometer(device->fusion, timestamp, &gyroscope_data, &variance,
	                                               &accelerometer_data, &variance, NULL);

	os_mutex_unlock(&device->lock);
}

static void
padconnect_handle_input_packet(struct padconnect_device *device,
                               struct padconnect_input_packet *packet,
                               struct sockaddr_in *peer)
{
	device->base.inputs[PADCONNECT_INDEX_SQUEEZE].value.vec1.x =
	    device->is_left_hand ? (packet->button_mask & INPUT_LB) != 0 : (packet->button_mask & INPUT_RB) != 0;

	device->base.inputs[PADCONNECT_INDEX_TRIGGER].value.vec1.x =
	    (float)(device->is_left_hand ? packet->left_trigger : packet->right_trigger) / 255.0f;

	device->base.inputs[PADCONNECT_INDEX_A_BUTTON].value.boolean = (packet->button_mask & INPUT_A) != 0;
	device->base.inputs[PADCONNECT_INDEX_B_BUTTON].value.boolean = (packet->button_mask & INPUT_B) != 0;

	device->base.inputs[PADCONNECT_INDEX_THUMBSTICK].value.vec2.x =
	    (float)(device->is_left_hand ? packet->left_stick_x : packet->right_stick_x) / 32768.0f;
	device->base.inputs[PADCONNECT_INDEX_THUMBSTICK].value.vec2.y =
	    (float)(device->is_left_hand ? packet->left_stick_y : packet->right_stick_y) / 32768.0f;

	// PadConnect app expects to receive latency reports or else it breaks :(
	struct padconnect_latency_packet latency_packet = {
	    .packet_type = PACKET_TYPE_LATENCY,
	    .sent_timestamp_ns = packet->timestamp_ns,
	    .now_timestamp_ns = os_realtime_get_ns(),
	};

	sendto(device->socket_fd, &latency_packet, sizeof(struct padconnect_latency_packet), 0,
	       (const struct sockaddr *)peer, sizeof(struct sockaddr_in));
}

static void *
padconnect_run_thread(void *ptr)
{
	struct padconnect_device *device = (struct padconnect_device *)ptr;

	device->socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
	if (device->socket_fd == -1) {
		PADCONNECT_ERROR(device, "Cannot create socket");
		return NULL;
	}

	struct sockaddr_in bind_addr = {.sin_family = AF_INET};
	int err = bind(device->socket_fd, (const struct sockaddr *)&bind_addr, sizeof(bind_addr));
	if (err == -1) {
		PADCONNECT_ERROR(device, "Cannot bind socket");
		return NULL;
	}

	struct sockaddr_in listening_addr = {0};
	socklen_t listening_addr_len = sizeof(listening_addr);
	getsockname(device->socket_fd, (struct sockaddr *)&listening_addr, &listening_addr_len);

	struct pollfd socket_poll = {
	    .fd = device->socket_fd,
	    .events = POLLIN,
	};

	while (os_thread_helper_is_running(&device->thread_helper)) {
		PADCONNECT_INFO(device, "Searching for device");

		// HACK: Stinky
		static xrt_atomic_s32_t discover_lock_initialized = 0;
		static struct os_mutex discover_lock;
		if (!xrt_atomic_s32_load(&discover_lock_initialized)) {
			PADCONNECT_INFO(device, "Init discover lock");
			os_mutex_init(&discover_lock);
			xrt_atomic_s32_store(&discover_lock_initialized, 1);
		}
		os_mutex_lock(&discover_lock);
		padconnect_discover(device,
		                    PADCONNECT_FEATURE_IMU | (device->is_left_hand ? PADCONNECT_FEATURE_LEFT_HAND
		                                                                   : PADCONNECT_FEATURE_RIGHT_HAND),
		                    ntohs(listening_addr.sin_port));
		os_mutex_unlock(&discover_lock);

		PADCONNECT_INFO(device, "Found device!");

		device->last_packet_timestamp_ns = os_realtime_get_ns();
		err = 0;

		while (os_thread_helper_is_running(&device->thread_helper) && err >= 0) {
			if ((os_realtime_get_ns() - device->last_packet_timestamp_ns) / 1000000 > 3000) {
				PADCONNECT_WARN(device, "Connection lost :(");
				break;
			}

			err = poll(&socket_poll, 1, 100);
			if (err == -1) {
				break;
			}
			if (err < 1) {
				continue;
			}

			char receive_buffer[64] = {0};
			struct sockaddr_in recv_addr = {0};
			socklen_t recv_addr_len = sizeof(recv_addr);

			err = recvfrom(device->socket_fd, receive_buffer, 64, 0, (struct sockaddr *)&recv_addr,
			               &recv_addr_len);
			if (err == -1) {
				err = errno;
				if (err == EAGAIN) {
					err = 0;
				}
				continue;
			}

			int packet_type = receive_buffer[0];
			if (packet_type == PACKET_TYPE_INPUT) {
				padconnect_handle_input_packet(device, (struct padconnect_input_packet *)receive_buffer,
				                               &recv_addr);
			} else if (packet_type == PACKET_TYPE_IMU) {
				padconnect_handle_imu_packet(device, (struct padconnect_imu_packet *)receive_buffer);
			} else {
				PADCONNECT_WARN(device, "Unknown packet!");
			}

			device->last_packet_timestamp_ns = os_realtime_get_ns();
		}
	}

	return NULL;
}

static xrt_result_t
padconnect_device_update_inputs(struct xrt_device *xdev)
{
	struct padconnect_device *device = padconnect_device(xdev);

	uint64_t now = os_monotonic_get_ns();

	os_mutex_lock(&device->lock);

	device->base.inputs[PADCONNECT_INDEX_AIM_POSE].timestamp = now;
	device->base.inputs[PADCONNECT_INDEX_GRIP_POSE].timestamp = now;
	device->base.inputs[PADCONNECT_INDEX_SQUEEZE].timestamp = now;
	device->base.inputs[PADCONNECT_INDEX_TRIGGER].timestamp = now;
	device->base.inputs[PADCONNECT_INDEX_A_BUTTON].timestamp = now;
	device->base.inputs[PADCONNECT_INDEX_B_BUTTON].timestamp = now;
	device->base.inputs[PADCONNECT_INDEX_THUMBSTICK].timestamp = now;

	os_mutex_unlock(&device->lock);

	return XRT_SUCCESS;
}

static xrt_result_t
padconnect_device_get_tracked_pose(struct xrt_device *xdev,
                                   enum xrt_input_name name,
                                   int64_t at_timestamp_ns,
                                   struct xrt_space_relation *out_relation)
{
	struct padconnect_device *device = padconnect_device(xdev);

	os_mutex_lock(&device->lock);

	struct xrt_quat orientation = {0};
	struct xrt_vec3 angular_velocity = {0};
	imu_fusion_get_prediction(device->fusion, os_monotonic_get_ns(), &orientation, &angular_velocity);

	os_mutex_unlock(&device->lock);

	math_quat_rotate_derivative(&orientation, &angular_velocity, &out_relation->angular_velocity);

	// Device points from the back by default, its pretty horrible to use so lets rotate it by 45 degrees so it
	// points from the top
	struct xrt_vec3 correction_rotation = {1.5707963267948966, 0.0, 0.0};
	struct xrt_quat correction_rotation_quat = {0};
	math_quat_from_euler_angles(&correction_rotation, &correction_rotation_quat);
	math_quat_rotate(&orientation, &correction_rotation_quat, &out_relation->pose.orientation);

	out_relation->relation_flags = (enum xrt_space_relation_flags)(
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
	    XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT | XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT);

	return XRT_SUCCESS;
}

static void
padconnect_device_destroy(struct xrt_device *xdev)
{
	struct padconnect_device *device = padconnect_device(xdev);

	os_thread_helper_destroy(&device->thread_helper);
	os_mutex_destroy(&device->lock);

	imu_fusion_destroy(device->fusion);

	close(device->socket_fd);

	free(device);
}

struct xrt_device *
padconnect_device_create(int is_left_hand)
{
	struct padconnect_device *device =
	    U_DEVICE_ALLOCATE(struct padconnect_device, U_DEVICE_ALLOC_TRACKING_NONE, 7, 0);

	device->base.name = XRT_DEVICE_TOUCH_CONTROLLER_QUEST_2;
	device->base.destroy = padconnect_device_destroy;
	device->base.update_inputs = padconnect_device_update_inputs;
	device->base.get_tracked_pose = padconnect_device_get_tracked_pose;
	device->base.inputs[PADCONNECT_INDEX_AIM_POSE].name = XRT_INPUT_TOUCH_AIM_POSE;
	device->base.inputs[PADCONNECT_INDEX_GRIP_POSE].name = XRT_INPUT_TOUCH_GRIP_POSE;
	device->base.inputs[PADCONNECT_INDEX_SQUEEZE].name = XRT_INPUT_TOUCH_SQUEEZE_VALUE;
	device->base.inputs[PADCONNECT_INDEX_TRIGGER].name = XRT_INPUT_TOUCH_TRIGGER_VALUE;
	device->base.inputs[PADCONNECT_INDEX_A_BUTTON].name = XRT_INPUT_TOUCH_A_CLICK;
	device->base.inputs[PADCONNECT_INDEX_B_BUTTON].name = XRT_INPUT_TOUCH_B_CLICK;
	device->base.inputs[PADCONNECT_INDEX_THUMBSTICK].name = XRT_INPUT_TOUCH_THUMBSTICK;

	device->is_left_hand = is_left_hand;
	snprintf(device->base.str, XRT_DEVICE_NAME_LEN, "PadConnect %s", device->is_left_hand ? "Left" : "Right");
	snprintf(device->base.serial, XRT_DEVICE_NAME_LEN, "PadConnect %s", device->is_left_hand ? "Left" : "Right");

	device->log_level = debug_get_log_option_padconnect_log();

	device->fusion = imu_fusion_create();

	os_thread_helper_init(&device->thread_helper);
	os_mutex_init(&device->lock);

	int ret = os_thread_helper_start(&device->thread_helper, padconnect_run_thread, device);
	if (ret != 0) {
		PADCONNECT_ERROR(device, "Failed to start thread!");
		padconnect_device_destroy(&device->base);
		return NULL;
	}

	// peeslam
	// struct t_slam_tracker_config slam_config = {0};
	// t_slam_fill_default_config(&slam_config);
	// slam_config.cam_count = 0;

	// int err = t_slam_create(&device->xfctx, &slam_config, &device->slam, &device->sinks);
	// if (err == -1) {
	// 	PADCONNECT_ERROR(device, "no peeslam :(");
	// 	padconnect_device_destroy(&device->base);
	// 	return NULL;
	// }

	device->base.supported.orientation_tracking = true;
	device->base.supported.position_tracking = false;
	device->base.device_type =
	    device->is_left_hand ? XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER : XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER;

	PADCONNECT_DEBUG(device, "Created device!");

	return &device->base;
}

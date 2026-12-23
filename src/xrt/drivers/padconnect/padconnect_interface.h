#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#define PADCONNECT_FEATURE_LATENCY (1 << 1)
#define PADCONNECT_FEATURE_IMU (1 << 2)
#define PADCONNECT_FEATURE_LEFT_HAND (1 << 3)
#define PADCONNECT_FEATURE_RIGHT_HAND (1 << 4)

struct xrt_auto_prober *
padconnect_create_auto_prober(void);

struct xrt_device *
padconnect_device_create(int is_left_hand);

#ifdef __cplusplus
}
#endif

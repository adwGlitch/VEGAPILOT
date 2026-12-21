#ifndef VP_QUAT_H
#define VP_QUAT_H

#include <stdbool.h>
#include "vp_types.h"

#define VP_PI_F         3.14159265358979323846f
#define VP_RAD_TO_DEG_F (180.0f / VP_PI_F)
#define VP_DEG_TO_RAD_F (VP_PI_F / 180.0f)
#define VP_QUAT_MIN_NORM_F 1e-6f

/*
 * Scalar-first Hamilton quaternion q = [w, x, y, z] representing rotation R(q)
 * from Body FRD (+X Forward, +Y Right, +Z Down) to World NED (+X North, +Y East, +Z Down):
 *   v_ned = R(q) * v_body
 */
typedef struct {
    float w;
    float x;
    float y;
    float z;
} vp_quat_t;

vp_quat_t vp_quat_identity(void);
bool vp_quat_is_finite(const vp_quat_t *q);
vp_status_t vp_quat_norm(const vp_quat_t *q, float *out_norm);
vp_status_t vp_quat_normalize(const vp_quat_t *q, vp_quat_t *out);
vp_status_t vp_quat_conjugate(const vp_quat_t *q, vp_quat_t *out);
vp_status_t vp_quat_multiply(const vp_quat_t *a, const vp_quat_t *b, vp_quat_t *out);

/* Intrinsic ZYX (Yaw -> Pitch -> Roll) aerospace Euler angles */
vp_status_t vp_quat_from_euler_rad(float roll_rad, float pitch_rad, float yaw_rad, vp_quat_t *out);
vp_status_t vp_quat_to_euler_rad(const vp_quat_t *q, float *roll_rad, float *pitch_rad, float *yaw_rad);
vp_status_t vp_quat_to_euler_deg(const vp_quat_t *q, float *roll_deg, float *pitch_deg, float *yaw_deg);

/* Rotate 3-vector between Body FRD and World NED (safe for in-place aliasing) */
vp_status_t vp_quat_rotate_vec(const vp_quat_t *q, const float v_body[3], float v_ned[3]);
vp_status_t vp_quat_rotate_vec_inv(const vp_quat_t *q, const float v_ned[3], float v_body[3]);

/* Exact exponential-map quaternion increment for angular velocity omega_rps over dt_s > 0 */
vp_status_t vp_quat_integrate_gyro(const vp_quat_t *q, const float omega_rps[3], float dt_s, vp_quat_t *out);

#endif /* VP_QUAT_H */

#include "vp_quat.h"
#include <math.h>
#include <stddef.h>

static float clamp_unit_f32(float v) {
    if (v > 1.0f) {
        return 1.0f;
    }
    if (v < -1.0f) {
        return -1.0f;
    }
    return v;
}

vp_quat_t vp_quat_identity(void) {
    vp_quat_t q = { 1.0f, 0.0f, 0.0f, 0.0f };
    return q;
}

bool vp_quat_is_finite(const vp_quat_t *q) {
    if (q == NULL) {
        return false;
    }
    return isfinite(q->w) && isfinite(q->x) && isfinite(q->y) && isfinite(q->z);
}

vp_status_t vp_quat_norm(const vp_quat_t *q, float *out_norm) {
    if (q == NULL || out_norm == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!vp_quat_is_finite(q)) {
        return VP_ERR_NAN;
    }
    float n2 = (q->w * q->w) + (q->x * q->x) + (q->y * q->y) + (q->z * q->z);
    if (!isfinite(n2)) {
        return VP_ERR_NAN;
    }
    *out_norm = sqrtf(n2);
    return isfinite(*out_norm) ? VP_OK : VP_ERR_NAN;
}

vp_status_t vp_quat_normalize(const vp_quat_t *q, vp_quat_t *out) {
    if (q == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    float n = 0.0f;
    vp_status_t st = vp_quat_norm(q, &n);
    if (st != VP_OK) {
        return st;
    }
    if (n < VP_QUAT_MIN_NORM_F) {
        return VP_ERR_STATE;
    }
    float inv_n = 1.0f / n;
    vp_quat_t res = {
        q->w * inv_n,
        q->x * inv_n,
        q->y * inv_n,
        q->z * inv_n
    };
    if (!vp_quat_is_finite(&res)) {
        return VP_ERR_NAN;
    }
    *out = res;
    return VP_OK;
}

vp_status_t vp_quat_conjugate(const vp_quat_t *q, vp_quat_t *out) {
    if (q == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!vp_quat_is_finite(q)) {
        return VP_ERR_NAN;
    }
    vp_quat_t res = { q->w, -q->x, -q->y, -q->z };
    *out = res;
    return VP_OK;
}

vp_status_t vp_quat_multiply(const vp_quat_t *a, const vp_quat_t *b, vp_quat_t *out) {
    if (a == NULL || b == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!vp_quat_is_finite(a) || !vp_quat_is_finite(b)) {
        return VP_ERR_NAN;
    }
    vp_quat_t res;
    res.w = (a->w * b->w) - (a->x * b->x) - (a->y * b->y) - (a->z * b->z);
    res.x = (a->w * b->x) + (a->x * b->w) + (a->y * b->z) - (a->z * b->y);
    res.y = (a->w * b->y) - (a->x * b->z) + (a->y * b->w) + (a->z * b->x);
    res.z = (a->w * b->z) + (a->x * b->y) - (a->y * b->x) + (a->z * b->w);
    if (!vp_quat_is_finite(&res)) {
        return VP_ERR_NAN;
    }
    *out = res;
    return VP_OK;
}

vp_status_t vp_quat_from_euler_rad(float roll_rad, float pitch_rad, float yaw_rad, vp_quat_t *out) {
    if (out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(roll_rad) || !isfinite(pitch_rad) || !isfinite(yaw_rad)) {
        return VP_ERR_NAN;
    }
    float hr = 0.5f * roll_rad;
    float hp = 0.5f * pitch_rad;
    float hy = 0.5f * yaw_rad;

    float cr = cosf(hr);
    float sr = sinf(hr);
    float cp = cosf(hp);
    float sp = sinf(hp);
    float cy = cosf(hy);
    float sy = sinf(hy);

    vp_quat_t q;
    q.w = (cr * cp * cy) + (sr * sp * sy);
    q.x = (sr * cp * cy) - (cr * sp * sy);
    q.y = (cr * sp * cy) + (sr * cp * sy);
    q.z = (cr * cp * sy) - (sr * sp * cy);
    return vp_quat_normalize(&q, out);
}

vp_status_t vp_quat_to_euler_rad(const vp_quat_t *q, float *roll_rad, float *pitch_rad, float *yaw_rad) {
    if (q == NULL || roll_rad == NULL || pitch_rad == NULL || yaw_rad == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_quat_t u;
    vp_status_t st = vp_quat_normalize(q, &u);
    if (st != VP_OK) {
        return st;
    }

    float sinp = clamp_unit_f32(2.0f * ((u.w * u.y) - (u.z * u.x)));
    float pitch = asinf(sinp);
    float roll = 0.0f;
    float yaw = 0.0f;

    if (fabsf(sinp) >= 0.99999f) {
        /* Gimbal-lock branch: keep roll=0 and resolve azimuth deterministically */
        float r01 = 2.0f * ((u.x * u.y) - (u.w * u.z));
        float r11 = 1.0f - 2.0f * ((u.x * u.x) + (u.z * u.z));
        roll = 0.0f;
        yaw = atan2f(-r01, r11);
    } else {
        float sinr_cosp = 2.0f * ((u.w * u.x) + (u.y * u.z));
        float cosr_cosp = 1.0f - 2.0f * ((u.x * u.x) + (u.y * u.y));
        roll = atan2f(sinr_cosp, cosr_cosp);

        float siny_cosp = 2.0f * ((u.w * u.z) + (u.x * u.y));
        float cosy_cosp = 1.0f - 2.0f * ((u.y * u.y) + (u.z * u.z));
        yaw = atan2f(siny_cosp, cosy_cosp);
    }

    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
        return VP_ERR_NAN;
    }
    *roll_rad = roll;
    *pitch_rad = pitch;
    *yaw_rad = yaw;
    return VP_OK;
}

vp_status_t vp_quat_to_euler_deg(const vp_quat_t *q, float *roll_deg, float *pitch_deg, float *yaw_deg) {
    if (roll_deg == NULL || pitch_deg == NULL || yaw_deg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    float r = 0.0f;
    float p = 0.0f;
    float y = 0.0f;
    vp_status_t st = vp_quat_to_euler_rad(q, &r, &p, &y);
    if (st != VP_OK) {
        return st;
    }
    *roll_deg = r * VP_RAD_TO_DEG_F;
    *pitch_deg = p * VP_RAD_TO_DEG_F;
    *yaw_deg = y * VP_RAD_TO_DEG_F;
    return VP_OK;
}

vp_status_t vp_quat_rotate_vec(const vp_quat_t *q, const float v_body[3], float v_ned[3]) {
    if (q == NULL || v_body == NULL || v_ned == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(v_body[0]) || !isfinite(v_body[1]) || !isfinite(v_body[2])) {
        return VP_ERR_NAN;
    }
    vp_quat_t u;
    vp_status_t st = vp_quat_normalize(q, &u);
    if (st != VP_OK) {
        return st;
    }

    float vx = v_body[0];
    float vy = v_body[1];
    float vz = v_body[2];

    float r00 = 1.0f - 2.0f * ((u.y * u.y) + (u.z * u.z));
    float r01 = 2.0f * ((u.x * u.y) - (u.w * u.z));
    float r02 = 2.0f * ((u.x * u.z) + (u.w * u.y));

    float r10 = 2.0f * ((u.x * u.y) + (u.w * u.z));
    float r11 = 1.0f - 2.0f * ((u.x * u.x) + (u.z * u.z));
    float r12 = 2.0f * ((u.y * u.z) - (u.w * u.x));

    float r20 = 2.0f * ((u.x * u.z) - (u.w * u.y));
    float r21 = 2.0f * ((u.y * u.z) + (u.w * u.x));
    float r22 = 1.0f - 2.0f * ((u.x * u.x) + (u.y * u.y));

    v_ned[0] = (r00 * vx) + (r01 * vy) + (r02 * vz);
    v_ned[1] = (r10 * vx) + (r11 * vy) + (r12 * vz);
    v_ned[2] = (r20 * vx) + (r21 * vy) + (r22 * vz);
    return VP_OK;
}

vp_status_t vp_quat_rotate_vec_inv(const vp_quat_t *q, const float v_ned[3], float v_body[3]) {
    if (q == NULL || v_ned == NULL || v_body == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_quat_t conj;
    vp_status_t st = vp_quat_conjugate(q, &conj);
    if (st != VP_OK) {
        return st;
    }
    return vp_quat_rotate_vec(&conj, v_ned, v_body);
}

vp_status_t vp_quat_integrate_gyro(const vp_quat_t *q, const float omega_rps[3], float dt_s, vp_quat_t *out) {
    if (q == NULL || omega_rps == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(dt_s) || !isfinite(omega_rps[0]) || !isfinite(omega_rps[1]) || !isfinite(omega_rps[2])) {
        return VP_ERR_NAN;
    }
    if (dt_s <= 0.0f) {
        return VP_ERR_INVALID_ARG;
    }

    vp_quat_t u;
    vp_status_t st = vp_quat_normalize(q, &u);
    if (st != VP_OK) {
        return st;
    }

    float dx = omega_rps[0] * dt_s;
    float dy = omega_rps[1] * dt_s;
    float dz = omega_rps[2] * dt_s;
    float theta = sqrtf((dx * dx) + (dy * dy) + (dz * dz));
    if (!isfinite(theta)) {
        return VP_ERR_NAN;
    }

    vp_quat_t dq;
    if (theta < 1e-4f) {
        float half = 0.5f;
        float theta2 = theta * theta;
        float scale = half - (theta2 / 48.0f);
        dq.w = 1.0f - (theta2 * 0.125f);
        dq.x = dx * scale;
        dq.y = dy * scale;
        dq.z = dz * scale;
    } else {
        float half_theta = 0.5f * theta;
        float scale = sinf(half_theta) / theta;
        dq.w = cosf(half_theta);
        dq.x = dx * scale;
        dq.y = dy * scale;
        dq.z = dz * scale;
    }

    vp_quat_t next;
    st = vp_quat_multiply(&u, &dq, &next);
    if (st != VP_OK) {
        return st;
    }
    return vp_quat_normalize(&next, out);
}

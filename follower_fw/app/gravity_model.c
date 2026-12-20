#include "gravity_model.h"

#include <math.h>
#include <stddef.h>

/* J0..J5 serial arm, with two independently placed slider bodies. */
enum { ARM = 6, COORDS = 8 };

typedef struct { float m[3][3]; } Matrix;

typedef struct {
    int parent;
    float mass;
    float translation[3];
    float axis[3];
    float com[3];
    Matrix rotation;
} Joint;

/* BEGIN GENERATED GRAVITY CONSTANTS */
/* Generated from the original follower.urdf and follower.gravity.yaml. */
static const Joint joints[COORDS] = {
    { /* J0: j0_Link */
        -1, 1.10926773f,
        {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, {-0.00193255547f, -6.21357586e-05f, 0.0464739266f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
    { /* J1: j1_Link */
        0, 0.971863934f,
        {0.0311f, 0.0f, 0.058f}, {1.0f, 0.0f, 0.0f}, {-0.0192963827f, -0.133264535f, 0.00011944232f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
    { /* J2: j2_Link */
        1, 0.696590368f,
        {-0.0354358351f, -0.255f, 0.0f}, {1.0f, 0.0f, 0.0f}, {-0.00445295367f, 0.0251102824f, 0.00716871852f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
    { /* J3: j3_Link */
        2, 0.545046314f,
        {-4.52898849e-05f, 0.09245f, 0.03827f}, {-1.0f, 0.0f, 0.0f}, {-0.00125309825f, 0.0804743726f, 0.0210356567f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
    { /* J4: j4_Link */
        3, 0.484978976f,
        {-0.000123874995f, 0.08198f, 0.02623f}, {0.0f, -1.0f, 0.0f}, {0.0691353568f, 0.00144529756f, -0.000393137647f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
    { /* J5: j5_Link */
        4, 0.573806021f,
        {0.229550054f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}, {-0.0722605273f, -3.93403629e-05f, 1.17063891e-05f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
    { /* J6L: j6_l_Link */
        5, 0.19988492f,
        {0.0f, 0.0229711915f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.00476611127f, 0.0253008864f, 0.00113765903f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
    { /* J6R: j6_r_Link */
        5, 0.19988492f,
        {0.0f, -0.022971f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.00476611143f, -0.0253006213f, -0.000910108349f},
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},
    },
};
static const float gravity[3] = {0.0f, 0.0f, -9.81f};
static const float base_gains[6] = {0.0f, 1.15f, 1.0f, 1.2f, 1.0f, 0.0f};
static const float payload_gains[6] = {0.0f, 0.4f, 1.2f, 0.7f, 0.9f, 0.0f};
static const float payload_com[3] = {0.0f, 0.0f, 0.0f};
static const float payload_mass = 2.2f;
static const float left_min = -0.058f;
static const float left_max = 0.0f;
/* END GENERATED GRAVITY CONSTANTS */

typedef struct {
    float position[3];
    float axis[3];
    Matrix rotation;
} Pose;

static void rotate(const Matrix *r, const float v[3], float out[3])
{
    for (int i = 0; i < 3; ++i)
        out[i] = r->m[i][0] * v[0] + r->m[i][1] * v[1] + r->m[i][2] * v[2];
}

static void multiply(const Matrix *a, const Matrix *b, Matrix *out)
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            out->m[i][j] = a->m[i][0] * b->m[0][j] + a->m[i][1] * b->m[1][j]
                         + a->m[i][2] * b->m[2][j];
}

static void axis_rotation(const float a[3], float angle, Matrix *out)
{
    const float s = sinf(angle), c = cosf(angle), d = 1.0f - c;
    const float skew[3][3] = {{0.0f, -a[2], a[1]}, {a[2], 0.0f, -a[0]},
                             {-a[1], a[0], 0.0f}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            out->m[i][j] = (i == j ? c : 0.0f) + d * a[i] * a[j] + s * skew[i][j];
}

static void place_joint(int i, float coord, Pose poses[COORDS])
{
    const Joint *joint = &joints[i];
    Pose *pose = &poses[i];
    Matrix neutral;
    if (joint->parent < 0) {
        for (int k = 0; k < 3; ++k)
            pose->position[k] = joint->translation[k];
        neutral = joint->rotation;
    } else {
        const Pose *parent = &poses[joint->parent];
        rotate(&parent->rotation, joint->translation, pose->position);
        for (int k = 0; k < 3; ++k)
            pose->position[k] += parent->position[k];
        multiply(&parent->rotation, &joint->rotation, &neutral);
    }
    rotate(&neutral, joint->axis, pose->axis);
    if (i < ARM) {
        Matrix motion;
        axis_rotation(joint->axis, coord, &motion);
        multiply(&neutral, &motion, &pose->rotation);
    } else {
        for (int k = 0; k < 3; ++k)
            pose->position[k] += coord * pose->axis[k];
        pose->rotation = neutral;
    }
}

/* Oppose the weight at the body COM. Its moment, projected onto each
 * ancestor's world axis, is the contribution to that arm joint's torque. */
static void add_mass(float mass, const float com[3], int body,
                     const Pose poses[COORDS], float torque[ARM])
{
    float point[3], force[3];
    rotate(&poses[body].rotation, com, point);
    for (int k = 0; k < 3; ++k) {
        point[k] += poses[body].position[k];
        force[k] = -mass * gravity[k];
    }
    for (int i = body; i >= 0; i = joints[i].parent) {
        if (i >= ARM)
            continue;
        const Pose *p = &poses[i];
        const float x = point[0] - p->position[0];
        const float y = point[1] - p->position[1];
        const float z = point[2] - p->position[2];
        torque[i] += p->axis[0] * (y * force[2] - z * force[1])
                   + p->axis[1] * (z * force[0] - x * force[2])
                   + p->axis[2] * (x * force[1] - y * force[0]);
    }
}

bool gravity_compute(const float q[6], float left_m, float payload_scale, float out[6])
{
    if (q == NULL || out == NULL || !isfinite(left_m) || left_m < left_min || left_m > left_max
            || !isfinite(payload_scale) || payload_scale < 0.0f || payload_scale > 1.0f)
        return false;
    for (int i = 0; i < ARM; ++i)
        if (!isfinite(q[i]))
            return false;

    Pose poses[COORDS];
    for (int i = 0; i < ARM; ++i)
        place_joint(i, q[i], poses);
    place_joint(ARM, left_m, poses);
    place_joint(ARM + 1, -left_m, poses);

    float base[ARM] = {0}, payload[ARM] = {0};
    for (int i = 0; i < COORDS; ++i)
        add_mass(joints[i].mass, joints[i].com, i, poses, base);
    if (payload_scale != 0.0f)
        add_mass(payload_mass, payload_com, ARM - 1, poses, payload);
    for (int i = 0; i < ARM; ++i) {
        base[i] = base_gains[i] * base[i] + payload_scale * payload_gains[i] * payload[i];
        if (!isfinite(base[i]))
            return false;
    }
    for (int i = 0; i < ARM; ++i)
        out[i] = base[i];
    return true;
}

/*
 * Deterministic room generator. See sim_room.h.
 *
 * Dimensions are typical of a university classroom:
 *   student desk   1.2 x 0.6 m, 4 legs of 35 mm steel tube (detectable)
 *   chair          0.42 x 0.42 m, 4 legs of 20 mm tube ("thin": < 3 cm)
 *   teacher desk   1.6 x 0.8 m, solid panels to the floor
 *   person         0.3 m cylinder
 * The ultrasonic sensor sits ~10 cm above the floor, below table tops, so
 * only legs and panels are modelled.
 */
#include "sim_room.h"

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DESK_LEG_R   0.0175f
#define CHAIR_LEG_R  0.010f
#define CHAIR_SIZE   0.42f

static void walls(sim_world_t *w)
{
    w->room_w = ROOM_W;
    w->room_h = ROOM_H;
    sim_add_segment(w, 0, 0, ROOM_W, 0, TAG_WALL, true);
    sim_add_segment(w, ROOM_W, 0, ROOM_W, ROOM_H, TAG_WALL, true);
    sim_add_segment(w, ROOM_W, ROOM_H, 0, ROOM_H, TAG_WALL, true);
    sim_add_segment(w, 0, ROOM_H, 0, 0, TAG_WALL, true);
}

static void chair(sim_world_t *w, float x, float y, float yaw)
{
    sim_add_legs(w, x, y, CHAIR_SIZE, CHAIR_SIZE, yaw, CHAIR_LEG_R);
}

static void classroom(sim_world_t *w, sim_rng_t *r)
{
    /* teacher's desk at the front (x small), solid */
    sim_add_box(w, 1.2f, 3.0f + sim_rng_range(r, -0.3f, 0.3f), 0.8f, 1.6f,
                0.0f, TAG_FURNITURE);

    /* 3 rows x 3 columns of desks facing the teacher, a chair behind each
     * half of every desk; aisles of ~1 m between columns */
    for (int row = 0; row < 3; row++) {
        for (int col = 0; col < 3; col++) {
            const float x = 3.2f + 1.5f * (float)row + sim_rng_range(r, -0.1f, 0.1f);
            const float y = 1.2f + 1.8f * (float)col + sim_rng_range(r, -0.1f, 0.1f);
            const float yaw = (float)M_PI / 2 + sim_rng_range(r, -0.08f, 0.08f);
            sim_add_legs(w, x, y, 1.2f, 0.6f, yaw, DESK_LEG_R);
            for (int k = -1; k <= 1; k += 2) {
                const float cx = x + 0.55f + sim_rng_range(r, -0.05f, 0.1f);
                const float cy = y + 0.3f * (float)k + sim_rng_range(r, -0.05f, 0.05f);
                chair(w, cx, cy, sim_rng_range(r, -0.3f, 0.3f));
            }
        }
    }

    /* a person pacing in the front aisle */
    const float py = sim_rng_range(r, 0.8f, 5.2f);
    sim_add_person(w, 2.3f, py, 2.3f, ROOM_H - py, w->p.person_speed);
}

static void clutter(sim_world_t *w, sim_rng_t *r)
{
    const int chairs = 8 + (int)(sim_rng_uniform(r) * 6);
    for (int i = 0; i < chairs; i++)
        chair(w, sim_rng_range(r, 0.6f, ROOM_W - 0.6f),
              sim_rng_range(r, 0.6f, ROOM_H - 0.6f), sim_rng_range(r, 0, 3.14f));

    const int boxes = 3 + (int)(sim_rng_uniform(r) * 3);
    for (int i = 0; i < boxes; i++)
        sim_add_box(w, sim_rng_range(r, 0.8f, ROOM_W - 0.8f),
                    sim_rng_range(r, 0.8f, ROOM_H - 0.8f),
                    sim_rng_range(r, 0.3f, 0.8f), sim_rng_range(r, 0.3f, 0.6f),
                    sim_rng_range(r, 0, 3.14f), TAG_FURNITURE);

    const int stools = 3 + (int)(sim_rng_uniform(r) * 4);    /* single posts */
    for (int i = 0; i < stools; i++)
        sim_add_circle(w, sim_rng_range(r, 0.5f, ROOM_W - 0.5f),
                       sim_rng_range(r, 0.5f, ROOM_H - 0.5f),
                       sim_rng_range(r, 0.01f, 0.05f), TAG_LEG);

    const float px = sim_rng_range(r, 1.0f, ROOM_W - 1.0f);
    sim_add_person(w, px, 0.6f, ROOM_W - px, ROOM_H - 0.6f, w->p.person_speed);
}

static void angled(sim_world_t *w, sim_rng_t *r)
{
    /* cabinets and partition panels at 25..65 degrees: smooth surfaces the
     * HC-SR04 tends to miss when hit obliquely */
    for (int i = 0; i < 6; i++) {
        const float x = 1.3f + 1.1f * (float)i + sim_rng_range(r, -0.2f, 0.2f);
        const float y = (i & 1) ? sim_rng_range(r, 1.0f, 2.2f)
                                : sim_rng_range(r, 3.8f, 5.0f);
        const float ang = ((i & 2) ? 1.0f : -1.0f) * sim_rng_range(r, 0.45f, 1.15f);
        if (i % 3 == 2)
            sim_add_segment(w, x - 0.6f * cosf(ang), y - 0.6f * sinf(ang),
                            x + 0.6f * cosf(ang), y + 0.6f * sinf(ang),
                            TAG_FURNITURE, true);           /* thin panel */
        else
            sim_add_box(w, x, y, 1.0f, 0.45f, ang, TAG_FURNITURE);
    }
    /* a chamfered corner */
    sim_add_segment(w, ROOM_W - 1.2f, 0, ROOM_W, 1.2f, TAG_WALL, true);
    for (int i = 0; i < 3; i++)
        chair(w, sim_rng_range(r, 1.0f, 7.0f), sim_rng_range(r, 2.6f, 3.4f),
              sim_rng_range(r, 0, 3.14f));
}

void sim_room_build(sim_world_t *w, sim_room_t layout, uint32_t seed)
{
    sim_rng_t r;
    sim_rng_seed(&r, 0xC1A55u ^ ((uint64_t)seed << 8) ^ (uint64_t)layout);
    sim_clear_obstacles(w);
    walls(w);
    switch (layout) {
    case ROOM_EMPTY:     break;
    case ROOM_CLASSROOM: classroom(w, &r); break;
    case ROOM_CLUTTER:   clutter(w, &r);   break;
    case ROOM_ANGLED:    angled(w, &r);    break;
    default:             break;
    }
}

const char *sim_room_name(sim_room_t layout)
{
    static const char *names[] = { "empty", "classroom", "clutter", "angled" };
    return layout < ROOM_COUNT ? names[layout] : "?";
}

bool sim_room_random_pose(sim_world_t *w, sim_rng_t *rng, float clearance,
                          float *x, float *y, float *yaw)
{
    for (int tries = 0; tries < 500; tries++) {
        const float px = sim_rng_range(rng, 0.4f, w->room_w - 0.4f);
        const float py = sim_rng_range(rng, 0.4f, w->room_h - 0.4f);
        const float pa = sim_rng_range(rng, -(float)M_PI, (float)M_PI);
        if (sim_pose_free(w, px, py, pa, clearance)) {
            *x = px; *y = py; *yaw = pa;
            return true;
        }
    }
    return false;
}

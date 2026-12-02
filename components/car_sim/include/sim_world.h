/*
 * 2-D world + car physics + sensor models, in plain C.
 *
 * Used by hal_sim.c (the QEMU build's "hardware") and by the native
 * harness in sim/. Nothing here knows about the firmware: it only sees
 * motor duties and a servo angle going in, and gyro / ultrasonic / bumper
 * values coming out — exactly the HAL boundary.
 *
 * Geometry: obstacles are line segments (walls, furniture sides) and
 * circles (table/chair legs, the person). The car is an oriented
 * rectangle; its pose (x, y, yaw) is the body centre.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sim_params.h"
#include "sim_rng.h"

#define SIM_MAX_OBS 320

typedef enum { OB_SEGMENT, OB_CIRCLE } sim_ob_kind_t;

typedef enum {
    TAG_WALL = 0,     /* room walls                   */
    TAG_FURNITURE,    /* solid furniture sides        */
    TAG_LEG,          /* desk / chair legs            */
    TAG_PERSON,       /* the (moving) person cylinder */
    TAG_PROBE,        /* scenario-specific targets    */
    TAG_COUNT,
} sim_tag_t;

typedef struct {
    sim_ob_kind_t kind;
    sim_tag_t     tag;
    bool          smooth;          /* hard flat surface: specular echoes */
    float ax, ay, bx, by;          /* segment end points                 */
    float cx, cy, r;               /* circle                             */
    /* ping-pong mover (circles only) */
    bool  moving;
    float m0x, m0y, m1x, m1y;      /* path end points                    */
    float speed;                   /* m/s                                */
    float s;                       /* 0..1 position along the path       */
    int   dir;                     /* +1 / -1                            */
} sim_obstacle_t;

/* Result of a single ray cast. */
typedef struct {
    float dist;          /* metres; INFINITY if nothing hit            */
    int   ob;            /* obstacle index, -1 if none                 */
    float incidence_deg; /* angle between ray and surface normal       */
} sim_hit_t;

/* Ground truth about one ultrasonic shot (for logging / tests). */
typedef struct {
    bool  ignored;       /* triggered too soon after the previous shot  */
    bool  echo;          /* false: no-object pulse                      */
    float true_m;        /* nearest true geometric hit on the beam axis */
    float meas_m;        /* distance the echo encodes (incl. noise)     */
    int   rays_missed;   /* rays that hit something but were dropped    */
    int   echo_ob;       /* obstacle that produced the echo, -1 if none */
} sim_us_info_t;

typedef struct {
    sim_params_t   p;
    sim_obstacle_t ob[SIM_MAX_OBS];
    int            n_ob;
    float          room_w, room_h;

    /* car state */
    float x, y, yaw;          /* body centre pose                          */
    float vl, vr;             /* side ground speeds (m/s)                  */
    float omega;              /* true yaw rate (rad/s)                     */
    float duty_l, duty_r;     /* last motor command                        */
    float pan_deg, pan_cmd_deg;

    /* sensor state */
    float   gyro_drift;       /* random-walk part of the bias (deg/s)      */
    int64_t us_last_trig_us;
    bool    us_triggered;

    /* bookkeeping */
    sim_rng_t rng;
    int64_t   t_us;
    bool      in_contact;
    uint32_t  collisions;     /* contact events while moving               */
    int       last_hit_ob;    /* obstacle of the last collision            */
    uint8_t   bumper;         /* bit0 = left switch, bit1 = right          */
    bool      bumper_on_hit;  /* bumper was pressed at the last collision  */
    float     travelled;      /* path length (m)                           */
} sim_world_t;

#define BUMPER_LEFT  0x1
#define BUMPER_RIGHT 0x2

/* ---- set-up ----------------------------------------------------------- */
void sim_init(sim_world_t *w, const sim_params_t *p);
void sim_clear_obstacles(sim_world_t *w);
int  sim_add_segment(sim_world_t *w, float ax, float ay, float bx, float by,
                     sim_tag_t tag, bool smooth);
int  sim_add_circle(sim_world_t *w, float cx, float cy, float r, sim_tag_t tag);
/* Solid rectangle (4 smooth segments), centre + size + rotation. */
void sim_add_box(sim_world_t *w, float cx, float cy, float len, float wid,
                 float yaw, sim_tag_t tag);
/* Four round legs at the corners of a len x wid rectangle. */
void sim_add_legs(sim_world_t *w, float cx, float cy, float len, float wid,
                  float yaw, float leg_r);
/* The person: 0.3 m cylinder walking back and forth from a to b. */
int  sim_add_person(sim_world_t *w, float ax, float ay, float bx, float by,
                    float speed);
void sim_set_pose(sim_world_t *w, float x, float y, float yaw);
/* True if the car's outline at this pose touches nothing. */
bool sim_pose_free(const sim_world_t *w, float x, float y, float yaw,
                   float clearance);

/* ---- actuators (the HAL writes these) -------------------------------- */
void sim_set_motors(sim_world_t *w, float left, float right);
void sim_set_pan(sim_world_t *w, float deg);

/* ---- time ------------------------------------------------------------ */
void sim_step(sim_world_t *w, float dt);

/* ---- sensors (the HAL reads these) ----------------------------------- */
float   sim_gyro_dps(sim_world_t *w);          /* yaw rate incl. errors     */
uint8_t sim_bumper(const sim_world_t *w);
/* Fire the HC-SR04 now. Returns the echo pulse width in microseconds
 * (38000 for "nothing in range"), or 0 if the trigger was ignored. */
uint32_t sim_ultrasonic(sim_world_t *w, sim_us_info_t *info);

/* ---- geometry / truth helpers ---------------------------------------- */
sim_hit_t sim_raycast(const sim_world_t *w, float ox, float oy, float ang,
                      float max_d);
/* Gap between the front bumper and the nearest obstacle inside the car's
 * straight-ahead corridor (ground truth). */
float sim_front_gap(const sim_world_t *w);
/* Smallest distance from the car outline to any obstacle (ground truth). */
float sim_clearance(const sim_world_t *w);

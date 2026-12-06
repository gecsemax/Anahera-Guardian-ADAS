/*
 * anahera_adas_demo.c - Anahera sudden object alerting / AEB, demo stack
 *
 * Fusion stub -> Anahera -> longitudinal planner, closed loop sim + tests.
 * Max Gecse, v0.3
 *
 * Research / demo code, NOT for use in a vehicle. Not developed to
 * ISO 26262 / 21448 / 21434, parameters are made up.
 *
 * Apache License 2.0, see http://www.apache.org/licenses/LICENSE-2.0
 *
 *   gcc -std=c99 -Wall -Wextra -O2 anahera_adas_demo.c -lm && ./a.out [-v]
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/* ---- interface ---- */

typedef enum {
    ANH_OBJ_TYPE_UNKNOWN = 0,
    ANH_OBJ_TYPE_VEHICLE,
    ANH_OBJ_TYPE_PEDESTRIAN,
    ANH_OBJ_TYPE_CYCLIST,
    ANH_OBJ_TYPE_STATIC_OBSTACLE
} AnaheraObjectType_t;

typedef struct {
    int32_t id;
    float x_m;          /* gap ego bumper -> object rear */
    float y_m;          /* object center, left + */
    float vx_rel_mps;   /* obj - ego, < 0 closing */
    float vy_rel_mps;
    float ax_rel_mps2;  /* 0 if fusion doesn't provide it */
    float length_m;
    float width_m;
    AnaheraObjectType_t type;
    float confidence;
    bool valid;
} AnaheraObject_t;

#define ANH_MAX_OBJECT_COUNT 64

typedef struct {
    AnaheraObject_t objects[ANH_MAX_OBJECT_COUNT];
    uint8_t count;
} AnaheraObjectList_t;

typedef struct {
    float speed_mps;
    float yaw_rate_radps;
    float steering_angle_rad;
    bool abs_active;
    bool aeb_active;
} AnaheraEgoState_t;

typedef struct {
    int32_t lane_id;
    float lane_width_m;
    float center_c0, center_c1, center_c2;    /* y = c0 + c1 x + c2 x^2 */
    float half_width_left_m;                  /* >0 overrides width/2 */
    float half_width_right_m;
    bool valid;
} AnaheraLaneModel_t;

typedef enum {
    ANH_ALERT_LEVEL_NONE = 0,
    ANH_ALERT_LEVEL_WARNING,
    ANH_ALERT_LEVEL_BRAKE_SOFT,
    ANH_ALERT_LEVEL_BRAKE_HARD
} AnaheraAlertLevel_t;

typedef enum {
    ANH_STATUS_OK = 0,
    ANH_STATUS_DEGRADED,
    ANH_STATUS_FAILED
} AnaheraStatus_t;

typedef struct {
    AnaheraAlertLevel_t level;
    float requested_decel_mps2;   /* < 0 = brake */
    int32_t object_id;            /* -1 if none */
    float ttc_s;                  /* -1 if none */
    bool valid;
    bool sudden;
    bool lane_fallback;
    AnaheraStatus_t status;
    uint32_t watchdog_counter;
    bool redundancy_mismatch;
} AnaheraAlert_t;

typedef struct {
    float min_speed_mps, max_speed_mps;   /* activation band */
    float max_detection_distance_m;
    float min_confidence;
    float ttc_warn_s, ttc_brake_soft_s, ttc_brake_hard_s;

    float safety_margin_m;      /* gap we want left at standstill */
    float ego_half_width_m;     /* for the no-map corridor */
    float lateral_margin_m;

    float soft_decel_min_mps2, hard_decel_min_mps2, max_decel_mps2;
    float decel_gain;

    uint8_t confirm_cycles;
    uint8_t release_cycles;
    uint8_t sudden_window_cycles;
    float standstill_speed_mps;

    float max_lane_width_m;
    float max_abs_obj_distance_m;
    float max_abs_speed_mps;
    float max_abs_accel_mps2;

    bool redundancy_enabled;
    uint8_t redundancy_max_level_diff;
} AnaheraConfig_t;

bool Anahera_Init(const AnaheraConfig_t *cfg);
void Anahera_Update(const AnaheraObjectList_t *objs, const AnaheraEgoState_t *ego,
                    const AnaheraLaneModel_t *lane, AnaheraAlert_t *out);
bool Anahera_ConfigureAndInit(void);
void Anahera_Task_20ms(const AnaheraObjectList_t *objs, const AnaheraEgoState_t *ego,
                       const AnaheraLaneModel_t *lane);
const AnaheraAlert_t *Anahera_GetLastAlert(void);


/* ---- anahera internals ---- */

#define TRACK_TABLE_SIZE 96
#define TRACK_MAX_MISSED 5
#define CLOSING_EPS      0.1f

typedef struct {
    int32_t id;
    bool in_use;
    bool seen;
    uint16_t age;
    uint8_t missed;
} Track_t;

typedef struct {
    AnaheraAlertLevel_t level;
    int32_t latched_id;
    uint8_t escalate_cnt, release_cnt, lost_cnt;
    float last_decel;
} AlertSm_t;

typedef struct {
    const AnaheraObject_t *obj;
    AnaheraAlertLevel_t level;
    float ttc;
    bool sudden;
} Candidate_t;

static AnaheraConfig_t cfg;
static bool initialized;
static uint32_t wd_counter;
static Track_t tracks[TRACK_TABLE_SIZE];
static AlertSm_t sm;
static AnaheraAlert_t last_alert;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float maxf(float a, float b) { return a > b ? a : b; }

/*
 * Track table. Only used to know how long we've been seeing an object,
 * so that something showing up with a critical TTC can brake without
 * waiting for confirm_cycles.
 */
static Track_t *track_find(int32_t id)
{
    for (int i = 0; i < TRACK_TABLE_SIZE; i++)
        if (tracks[i].in_use && tracks[i].id == id)
            return &tracks[i];
    return NULL;
}

static Track_t *track_alloc(int32_t id)
{
    Track_t *t = NULL;

    for (int i = 0; i < TRACK_TABLE_SIZE && !t; i++)
        if (!tracks[i].in_use)
            t = &tracks[i];

    if (!t) {
        /* full - kick out whatever has been missing the longest */
        for (int i = 0; i < TRACK_TABLE_SIZE; i++)
            if (!tracks[i].seen && (!t || tracks[i].missed > t->missed))
                t = &tracks[i];
    }
    if (t) {
        memset(t, 0, sizeof(*t));
        t->id = id;
        t->in_use = true;
    }
    return t;
}

static uint16_t track_observe(int32_t id)
{
    Track_t *t = track_find(id);
    if (!t)
        t = track_alloc(id);
    if (!t)
        return UINT16_MAX;  /* shouldn't happen with 96 > 64 */

    if (!t->seen) {
        t->seen = true;
        t->missed = 0;
        if (t->age < UINT16_MAX)
            t->age++;
    }
    return t->age;
}

static void tracks_age_out(void)
{
    for (int i = 0; i < TRACK_TABLE_SIZE; i++) {
        Track_t *t = &tracks[i];
        if (t->in_use && !t->seen && ++t->missed > TRACK_MAX_MISSED)
            t->in_use = false;
        t->seen = false;
    }
}

static bool config_ok(const AnaheraConfig_t *c)
{
    if (!c)
        return false;
    if (c->min_speed_mps < 0 || c->max_speed_mps <= c->min_speed_mps)
        return false;
    if (!(c->ttc_brake_hard_s > 0 && c->ttc_brake_hard_s < c->ttc_brake_soft_s &&
          c->ttc_brake_soft_s < c->ttc_warn_s))
        return false;
    if (!(c->soft_decel_min_mps2 > 0 && c->hard_decel_min_mps2 >= c->soft_decel_min_mps2 &&
          c->max_decel_mps2 >= c->hard_decel_min_mps2))
        return false;
    if (c->decel_gain < 1.0f || c->confirm_cycles == 0 || c->release_cycles == 0)
        return false;
    if (c->max_detection_distance_m <= 0 || c->max_abs_obj_distance_m < c->max_detection_distance_m)
        return false;
    if (c->ego_half_width_m <= 0 || c->max_lane_width_m <= 0 ||
        c->max_abs_speed_mps <= 0 || c->max_abs_accel_mps2 <= 0)
        return false;
    return c->min_confidence >= 0 && c->min_confidence <= 1;
}

static bool ego_ok(const AnaheraEgoState_t *e)
{
    return isfinite(e->speed_mps) && isfinite(e->yaw_rate_radps) &&
           e->speed_mps >= -1.0f && e->speed_mps <= cfg.max_abs_speed_mps;
}

static bool lane_ok(const AnaheraLaneModel_t *l)
{
    if (!isfinite(l->lane_width_m) || !isfinite(l->center_c0) || !isfinite(l->center_c1) ||
        !isfinite(l->center_c2) || !isfinite(l->half_width_left_m) || !isfinite(l->half_width_right_m))
        return false;
    return l->lane_width_m > 0 && l->lane_width_m <= cfg.max_lane_width_m &&
           l->half_width_left_m <= cfg.max_lane_width_m &&
           l->half_width_right_m <= cfg.max_lane_width_m;
}

static bool object_ok(const AnaheraObject_t *o)
{
    float d = cfg.max_abs_obj_distance_m;

    if (!isfinite(o->x_m) || !isfinite(o->y_m) || !isfinite(o->vx_rel_mps) ||
        !isfinite(o->ax_rel_mps2) || !isfinite(o->width_m) || !isfinite(o->confidence))
        return false;

    return o->x_m >= -1.0f && o->x_m <= d && fabsf(o->y_m) <= d &&
           fabsf(o->vx_rel_mps) <= cfg.max_abs_speed_mps &&
           fabsf(o->ax_rel_mps2) <= cfg.max_abs_accel_mps2 &&
           o->width_m >= 0 && o->width_m <= 10.0f &&
           o->confidence >= 0 && o->confidence <= 1;
}

/* Ego path at distance x. Map lane if we have one, otherwise a circle
 * from yaw rate. Returns false when the fallback was used. */
static bool path_at(const AnaheraLaneModel_t *lane, const AnaheraEgoState_t *ego,
                    float x, float *yc, float *hw_l, float *hw_r)
{
    if (lane->valid) {
        *yc = lane->center_c0 + lane->center_c1 * x + lane->center_c2 * x * x;
        *hw_l = lane->half_width_left_m > 0 ? lane->half_width_left_m : lane->lane_width_m / 2;
        *hw_r = lane->half_width_right_m > 0 ? lane->half_width_right_m : lane->lane_width_m / 2;
        return true;
    }

    float k = ego->speed_mps > 1.0f ? ego->yaw_rate_radps / ego->speed_mps : 0.0f;
    *yc = 0.5f * k * x * x;
    *hw_l = *hw_r = cfg.ego_half_width_m + cfg.lateral_margin_m;
    return false;
}

static bool in_path(const AnaheraObject_t *o, const AnaheraLaneModel_t *lane,
                    const AnaheraEgoState_t *ego)
{
    float yc, hw_l, hw_r;

    if (o->x_m <= 0)
        return false;

    path_at(lane, ego, o->x_m, &yc, &hw_l, &hw_r);
    float dy = o->y_m - yc;
    float half_w = o->width_m / 2;
    /* any overlap counts, not just the center */
    return dy - half_w < hw_l && dy + half_w > -hw_r;
}

/* first t > 0 where d + v t + a t^2 / 2 = 0, -1 if it never happens */
static float ttc(float d, float v, float a)
{
    if (d <= 0)
        return 0;

    if (fabsf(a) < 0.05f)
        return v < -CLOSING_EPS ? d / -v : -1.0f;

    float disc = v * v - 2 * a * d;
    if (disc < 0)
        return -1.0f;   /* relative motion stops before we touch */

    float sq = sqrtf(disc);
    float t1 = (-v - sq) / a, t2 = (-v + sq) / a;
    float t = -1.0f;
    if (t1 > 0) t = t1;
    if (t2 > 0 && (t < 0 || t2 < t)) t = t2;
    return t;
}

static AnaheraAlertLevel_t level_from_ttc(float t)
{
    if (t < 0)                     return ANH_ALERT_LEVEL_NONE;
    if (t <= cfg.ttc_brake_hard_s) return ANH_ALERT_LEVEL_BRAKE_HARD;
    if (t <= cfg.ttc_brake_soft_s) return ANH_ALERT_LEVEL_BRAKE_SOFT;
    if (t <= cfg.ttc_warn_s)       return ANH_ALERT_LEVEL_WARNING;
    return ANH_ALERT_LEVEL_NONE;
}

/* decel to kill the closing speed with safety_margin_m left.
 * TODO: assumes the target keeps its speed, a braking lead is only
 * caught through the TTC. */
static float required_decel(const AnaheraObject_t *o)
{
    float vc = -o->vx_rel_mps;
    float d = o->x_m - cfg.safety_margin_m;

    if (vc <= 0)
        return 0;
    if (d < 0.5f)
        return cfg.max_decel_mps2;
    return vc * vc / (2 * d);
}

static float decel_request(AnaheraAlertLevel_t lvl, float a_req)
{
    float floor_;

    if (lvl == ANH_ALERT_LEVEL_BRAKE_HARD)
        floor_ = cfg.hard_decel_min_mps2;
    else if (lvl == ANH_ALERT_LEVEL_BRAKE_SOFT)
        floor_ = cfg.soft_decel_min_mps2;
    else
        return 0;

    return -clampf(maxf(floor_, cfg.decel_gain * a_req), 0, cfg.max_decel_mps2);
}

/*
 * Second opinion, deliberately done differently: constant velocity TTC,
 * center point in lane, no tracking/sudden logic. Only compared against
 * the primary raw level.
 */
static AnaheraAlertLevel_t secondary_level(const AnaheraObjectList_t *objs, int n,
                                           const AnaheraEgoState_t *ego,
                                           const AnaheraLaneModel_t *lane)
{
    AnaheraAlertLevel_t best = ANH_ALERT_LEVEL_NONE;

    for (int i = 0; i < n; i++) {
        const AnaheraObject_t *o = &objs->objects[i];
        float yc, l, r;

        if (!o->valid || !object_ok(o) || o->confidence < cfg.min_confidence ||
            o->type == ANH_OBJ_TYPE_UNKNOWN || o->x_m <= 0 ||
            o->x_m > cfg.max_detection_distance_m)
            continue;

        path_at(lane, ego, o->x_m, &yc, &l, &r);
        float dy = o->y_m - yc;
        if (dy < -r || dy > l)
            continue;

        AnaheraAlertLevel_t lvl = level_from_ttc(ttc(o->x_m, o->vx_rel_mps, 0));
        if (lvl > best)
            best = lvl;
    }
    return best;
}

static void sm_reset(void)
{
    memset(&sm, 0, sizeof(sm));
    sm.latched_id = -1;
}

/*
 * Once we brake we stay braking until standstill, until the object
 * stops closing in, or until it's been gone for release_cycles.
 * Earlier version released whenever TTC went up, which of course
 * happens as soon as the brake bites -> pumping.
 */
static void sm_step(AnaheraAlertLevel_t raw, const Candidate_t *best,
                    const AnaheraObject_t *latched, bool standstill)
{
    if (sm.level >= ANH_ALERT_LEVEL_BRAKE_SOFT) {
        bool release = false;

        if (standstill) {
            release = true;
        } else if (latched) {
            sm.lost_cnt = 0;
            release = latched->vx_rel_mps >= -CLOSING_EPS;
        } else if (++sm.lost_cnt >= cfg.release_cycles) {
            release = true;
        }

        if (!release) {
            /* already braking, no need to debounce an escalation */
            if (raw >= sm.level && best->obj) {
                sm.level = raw;
                sm.latched_id = best->obj->id;
            }
            return;
        }

        AnaheraAlertLevel_t next = raw >= ANH_ALERT_LEVEL_WARNING ?
                                   ANH_ALERT_LEVEL_WARNING : ANH_ALERT_LEVEL_NONE;
        sm_reset();
        sm.level = next;
        return;
    }

    if (raw > sm.level) {
        sm.release_cnt = 0;
        if (raw == ANH_ALERT_LEVEL_WARNING) {
            sm.level = raw;
            sm.escalate_cnt = 0;
        } else if (best->sudden || ++sm.escalate_cnt >= cfg.confirm_cycles) {
            sm.level = raw;
            sm.latched_id = best->obj->id;
            sm.escalate_cnt = 0;
            sm.lost_cnt = 0;
        } else {
            sm.level = ANH_ALERT_LEVEL_WARNING;  /* warn while confirming */
        }
    } else if (raw < sm.level) {
        sm.escalate_cnt = 0;
        if (++sm.release_cnt >= cfg.release_cycles) {
            sm.level = raw;
            sm.release_cnt = 0;
        }
    } else {
        sm.escalate_cnt = 0;
        sm.release_cnt = 0;
    }
}

bool Anahera_Init(const AnaheraConfig_t *c)
{
    initialized = false;
    if (!config_ok(c))
        return false;

    cfg = *c;
    memset(tracks, 0, sizeof(tracks));
    sm_reset();
    wd_counter = 0;
    memset(&last_alert, 0, sizeof(last_alert));
    initialized = true;
    return true;
}

void Anahera_Update(const AnaheraObjectList_t *objs, const AnaheraEgoState_t *ego,
                    const AnaheraLaneModel_t *lane, AnaheraAlert_t *out)
{
    AnaheraLaneModel_t ln;
    Candidate_t best = { NULL, ANH_ALERT_LEVEL_NONE, -1.0f, false };
    const AnaheraObject_t *latched = NULL;
    bool degraded = false;

    if (!out)
        return;

    memset(out, 0, sizeof(*out));
    out->object_id = -1;
    out->ttc_s = -1.0f;
    out->status = ANH_STATUS_FAILED;
    out->watchdog_counter = wd_counter;

    if (!initialized || !objs || !ego || !ego_ok(ego)) {
        /* failed -> no request at all */
        sm_reset();
        last_alert = *out;
        return;
    }

    /* bad / missing map lane: keep going on the yaw rate corridor */
    if (lane)
        ln = *lane;
    else
        memset(&ln, 0, sizeof(ln));
    if (ln.valid && !lane_ok(&ln))
        ln.valid = false;
    if (!ln.valid) {
        out->lane_fallback = true;
        degraded = true;
    }

    int n = objs->count;
    if (n > ANH_MAX_OBJECT_COUNT) {
        n = ANH_MAX_OBJECT_COUNT;
        degraded = true;
    }

    for (int i = 0; i < n; i++) {
        const AnaheraObject_t *o = &objs->objects[i];

        if (!o->valid)
            continue;
        if (!object_ok(o)) {
            degraded = true;   /* drop this one, keep the rest */
            continue;
        }

        /* age every object, not only in-lane ones, otherwise a pedestrian
         * walking in from the side would look "sudden" */
        uint16_t age = track_observe(o->id);

        if (o->confidence < cfg.min_confidence || o->type == ANH_OBJ_TYPE_UNKNOWN ||
            o->x_m > cfg.max_detection_distance_m || !in_path(o, &ln, ego))
            continue;

        if (o->id == sm.latched_id)
            latched = o;

        float t = ttc(o->x_m, o->vx_rel_mps, o->ax_rel_mps2);
        AnaheraAlertLevel_t lvl = level_from_ttc(t);

        if (lvl > best.level || (lvl == best.level && lvl != ANH_ALERT_LEVEL_NONE && t < best.ttc)) {
            best.obj = o;
            best.level = lvl;
            best.ttc = t;
            best.sudden = age <= cfg.sudden_window_cycles;
        }
    }
    tracks_age_out();

    if (cfg.redundancy_enabled) {
        int diff = (int)secondary_level(objs, n, ego, &ln) - (int)best.level;
        if (diff > cfg.redundancy_max_level_diff || -diff > cfg.redundancy_max_level_diff) {
            out->redundancy_mismatch = true;
            degraded = true;
        }
    }

    /* speed band only decides whether we may start, never stops an
     * ongoing intervention */
    AnaheraAlertLevel_t raw = best.level;
    if (sm.level < ANH_ALERT_LEVEL_BRAKE_SOFT &&
        (ego->speed_mps < cfg.min_speed_mps || ego->speed_mps > cfg.max_speed_mps))
        raw = ANH_ALERT_LEVEL_NONE;

    sm_step(raw, &best, latched, ego->speed_mps < cfg.standstill_speed_mps);

    out->status = degraded ? ANH_STATUS_DEGRADED : ANH_STATUS_OK;
    out->level = sm.level;
    out->valid = sm.level != ANH_ALERT_LEVEL_NONE;

    const AnaheraObject_t *rep;
    if (sm.level >= ANH_ALERT_LEVEL_BRAKE_SOFT) {
        if (!latched && best.obj && best.obj->id == sm.latched_id)
            latched = best.obj;   /* latched just now */
        if (latched)
            sm.last_decel = decel_request(sm.level, required_decel(latched));
        /* else lost for a few cycles, hold the last request */
        out->requested_decel_mps2 = sm.last_decel;
        rep = latched;
    } else {
        sm.last_decel = 0;
        rep = best.obj;
    }

    if (out->valid && rep) {
        out->object_id = rep->id;
        out->ttc_s = ttc(rep->x_m, rep->vx_rel_mps, rep->ax_rel_mps2);
        out->sudden = rep == best.obj && best.sudden;
    } else if (out->valid) {
        out->object_id = sm.latched_id;
    }

    out->watchdog_counter = ++wd_counter;
    last_alert = *out;
}

/* example calibration, 30..260 km/h */
bool Anahera_ConfigureAndInit(void)
{
    AnaheraConfig_t c = {
        .min_speed_mps = 30 / 3.6f,
        .max_speed_mps = 260 / 3.6f,
        .max_detection_distance_m = 120,
        .min_confidence = 0.6f,
        .ttc_warn_s = 3.0f,
        .ttc_brake_soft_s = 2.0f,
        .ttc_brake_hard_s = 1.0f,

        .safety_margin_m = 2.0f,
        .ego_half_width_m = 1.0f,
        .lateral_margin_m = 0.3f,

        .soft_decel_min_mps2 = 3.0f,
        .hard_decel_min_mps2 = 6.0f,
        .max_decel_mps2 = 9.5f,
        .decel_gain = 1.2f,

        .confirm_cycles = 2,
        .release_cycles = 5,
        .sudden_window_cycles = 5,   /* 100 ms */
        .standstill_speed_mps = 0.3f,

        .max_lane_width_m = 5,
        .max_abs_obj_distance_m = 250,
        .max_abs_speed_mps = 90,
        .max_abs_accel_mps2 = 30,

        .redundancy_enabled = true,
        .redundancy_max_level_diff = 1,
    };
    return Anahera_Init(&c);
}

void Anahera_Task_20ms(const AnaheraObjectList_t *objs, const AnaheraEgoState_t *ego,
                       const AnaheraLaneModel_t *lane)
{
    AnaheraAlert_t a;
    Anahera_Update(objs, ego, lane, &a);   /* consumers use Anahera_GetLastAlert() */
}

const AnaheraAlert_t *Anahera_GetLastAlert(void)
{
    return &last_alert;
}


/* ---- fusion env + planner ---- */

typedef struct {
    AnaheraObjectList_t object_list;
    AnaheraLaneModel_t ego_lane;
    AnaheraEgoState_t ego_state;
    uint64_t timestamp_ms;
    bool vision_valid, radar_valid, lidar_valid, map_valid;
} Fusion_Environment_t;

void Fusion_GetEnvironment(Fusion_Environment_t *env);

typedef enum {
    LONGI_SOURCE_NONE = 0,
    LONGI_SOURCE_ACC,
    LONGI_SOURCE_AEB,
    LONGI_SOURCE_DRIVER
} LongiSource_t;

typedef struct {
    Fusion_Environment_t env;
    AnaheraAlert_t anahera_alert;
} LongiPlannerInput_t;

typedef struct {
    float target_decel_mps2;
    bool brake_active;
    bool driver_warning;
    LongiSource_t source;
} LongiPlannerOutput_t;

#define PLANNER_DT        0.02f
#define JERK_APPLY        50.0f   /* m/s^3 */
#define JERK_RELEASE      20.0f

static float planner_prev;

void LongiPlanner_Reset(void) { planner_prev = 0; }

void Anahera_Task_FromFusion(const Fusion_Environment_t *env, AnaheraAlert_t *out)
{
    if (!out)
        return;

    if (!env || (!env->vision_valid && !env->radar_valid && !env->lidar_valid)) {
        Anahera_Update(NULL, NULL, NULL, out);   /* gives a clean FAILED output */
        return;
    }

    AnaheraLaneModel_t lane = env->ego_lane;
    if (!env->map_valid)
        lane.valid = false;

    Anahera_Update(&env->object_list, &env->ego_state, &lane, out);
}

/* AEB wins over ACC. TODO: driver override (pedal / steering) */
void LongiPlanner_Update(const LongiPlannerInput_t *in, LongiPlannerOutput_t *out)
{
    if (!in || !out)
        return;

    const AnaheraAlert_t *a = &in->anahera_alert;
    bool usable = a->valid && a->status != ANH_STATUS_FAILED;
    float target = 0;

    out->source = LONGI_SOURCE_NONE;
    if (usable && a->level >= ANH_ALERT_LEVEL_BRAKE_SOFT && a->requested_decel_mps2 < 0) {
        target = a->requested_decel_mps2;
        out->source = LONGI_SOURCE_AEB;
    }
    /* TODO: ACC request goes here */

    float next;
    if (target < planner_prev)
        next = maxf(target, planner_prev - JERK_APPLY * PLANNER_DT);
    else
        next = fminf(target, planner_prev + JERK_RELEASE * PLANNER_DT);
    planner_prev = next;

    out->target_decel_mps2 = next;
    out->brake_active = next < -0.01f;
    out->driver_warning = usable && a->level >= ANH_ALERT_LEVEL_WARNING;
}


/* ---- sim + tests ---- */

typedef struct {
    const char *name;
    float v_ego_kmh;
    float gap_m;
    float y_m;
    float v_obj_kmh;
    float width_m;
    AnaheraObjectType_t type;
    uint32_t appear_ms;
    bool map_valid;
    bool expect_brake;
    bool must_not_hit;
} Scenario_t;

static const Scenario_t *scn;
static struct {
    float ego_v, ego_a, gap, obj_v;
    uint64_t t_ms;
} sim;

#define SIM_DT       0.02f
#define BRAKE_TAU    0.15f    /* first order brake lag */
#define SIM_STEPS    1000     /* 20 s */

static bool obj_present(void) { return sim.t_ms >= scn->appear_ms; }

void Fusion_GetEnvironment(Fusion_Environment_t *env)
{
    if (!env)
        return;
    memset(env, 0, sizeof(*env));

    env->ego_state.speed_mps = sim.ego_v;
    env->ego_lane.lane_id = 1;
    env->ego_lane.lane_width_m = 3.5f;
    env->ego_lane.valid = true;

    if (obj_present()) {
        AnaheraObject_t *o = &env->object_list.objects[0];
        env->object_list.count = 1;
        o->id = 0;
        o->x_m = sim.gap;
        o->y_m = scn->y_m;
        o->vx_rel_mps = sim.obj_v - sim.ego_v;
        o->ax_rel_mps2 = -sim.ego_a;
        o->length_m = 4.5f;
        o->width_m = scn->width_m;
        o->type = scn->type;
        o->confidence = 0.9f;
        o->valid = true;
    }

    env->vision_valid = true;
    env->radar_valid = true;
    env->map_valid = scn->map_valid;
    env->timestamp_ms = sim.t_ms;
}

static void sim_step(float decel_cmd)
{
    sim.ego_a += (decel_cmd - sim.ego_a) * SIM_DT / BRAKE_TAU;
    sim.ego_v += sim.ego_a * SIM_DT;
    if (sim.ego_v <= 0) {
        sim.ego_v = 0;
        sim.ego_a = 0;
    }
    if (obj_present())
        sim.gap += (sim.obj_v - sim.ego_v) * SIM_DT;
    sim.t_ms += 20;
}

static const char *lvl_str[] = { "NONE", "WARN", "SOFT", "HARD" };
static const char *status_str[] = { "OK", "DEGRADED", "FAILED" };

static bool run_scenario(const Scenario_t *s, bool verbose)
{
    Fusion_Environment_t env;
    AnaheraAlert_t alert;
    LongiPlannerInput_t pin;
    LongiPlannerOutput_t pout;
    int prev_lvl = -1;
    bool braked = false, hit = false, passed = false;
    float hit_kmh = 0, min_gap = 1e9f;

    scn = s;
    sim.ego_v = s->v_ego_kmh / 3.6f;
    sim.ego_a = 0;
    sim.gap = s->gap_m;
    sim.obj_v = s->v_obj_kmh / 3.6f;
    sim.t_ms = 0;
    LongiPlanner_Reset();
    if (!Anahera_ConfigureAndInit()) {
        printf("bad config\n");
        return false;
    }

    printf("\n--- %s\n", s->name);

    for (int step = 0; step < SIM_STEPS; step++) {
        Fusion_GetEnvironment(&env);
        Anahera_Task_FromFusion(&env, &alert);
        pin.env = env;
        pin.anahera_alert = alert;
        LongiPlanner_Update(&pin, &pout);

        if ((int)alert.level != prev_lvl || (verbose && step % 5 == 0)) {
            printf("%5llu ms  v=%6.1f km/h  gap=%6.1f  %s  ttc=%5.2f  req=%5.2f  out=%5.2f  %s%s%s\n",
                   (unsigned long long)env.timestamp_ms, sim.ego_v * 3.6f,
                   obj_present() ? sim.gap : -1.0f, lvl_str[alert.level], alert.ttc_s,
                   alert.requested_decel_mps2, pout.target_decel_mps2,
                   status_str[alert.status], alert.sudden ? " sudden" : "",
                   alert.lane_fallback ? " no-map" : "");
            prev_lvl = alert.level;
        }

        braked |= pout.brake_active;
        sim_step(pout.target_decel_mps2);

        if (obj_present()) {
            bool overlap = fabsf(s->y_m) < 1.0f + s->width_m / 2;
            if (overlap && sim.gap < min_gap)
                min_gap = sim.gap;
            if (overlap && sim.gap <= 0) {
                hit = true;
                hit_kmh = (sim.ego_v - sim.obj_v) * 3.6f;
                break;
            }
            if (sim.gap < -20) {
                passed = true;
                break;
            }
        }
        if (sim.ego_v < 0.05f && pout.target_decel_mps2 > -0.01f)
            break;
    }

    if (hit)
        printf("=> hit at %.1f km/h\n", hit_kmh);
    else if (passed)
        printf("=> passed the object\n");
    else
        printf("=> stopped/ok, v=%.1f km/h, min gap %.1f m\n", sim.ego_v * 3.6f,
               min_gap < 1e8f ? min_gap : -1.0f);

    bool ok = braked == s->expect_brake && !(s->must_not_hit && hit);
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* a few edge cases that aren't covered by the scenarios */
static int run_edge_cases(void)
{
    AnaheraObjectList_t objs = {0};
    AnaheraEgoState_t ego = { .speed_mps = 20 };
    AnaheraLaneModel_t lane = { .lane_width_m = 3.5f, .valid = true };
    AnaheraAlert_t a;
    AnaheraConfig_t bad = {0};
    int fails = 0;

    printf("\n--- edge cases\n");
    Anahera_ConfigureAndInit();

    objs.count = 2;
    objs.objects[0] = (AnaheraObject_t){ .id = 7, .x_m = NAN, .confidence = 0.9f,
                                         .type = ANH_OBJ_TYPE_VEHICLE, .valid = true };
    objs.objects[1] = (AnaheraObject_t){ .id = 8, .x_m = 30, .vx_rel_mps = -20, .width_m = 1.8f,
                                         .confidence = 0.9f, .type = ANH_OBJ_TYPE_VEHICLE,
                                         .valid = true };
    Anahera_Update(&objs, &ego, &lane, &a);
    bool ok = a.status == ANH_STATUS_DEGRADED && a.level >= ANH_ALERT_LEVEL_WARNING;
    printf("NaN object ignored, rest still works: %s\n", ok ? "PASS" : "FAIL");
    fails += !ok;

    objs.count = 200;
    Anahera_Update(&objs, &ego, &lane, &a);
    ok = a.status != ANH_STATUS_FAILED;
    printf("count > 64: %s\n", ok ? "PASS" : "FAIL");
    fails += !ok;

    Anahera_Init(&bad);
    objs.count = 2;
    Anahera_Update(&objs, &ego, &lane, &a);
    ok = a.status == ANH_STATUS_FAILED && a.requested_decel_mps2 == 0;
    printf("bad config -> FAILED, no brake: %s\n", ok ? "PASS" : "FAIL");
    fails += !ok;

    return fails;
}

int main(int argc, char **argv)
{
    static const Scenario_t scenarios[] = {
        { "stationary car, 50 km/h", 50, 60, 0, 0, 1.8f, ANH_OBJ_TYPE_VEHICLE, 0, true, true, true },
        { "pedestrian pops up 20 m ahead, 40 km/h", 40, 20, 0.3f, 0, 0.6f, ANH_OBJ_TYPE_PEDESTRIAN, 500, true, true, true },
        { "lead 160 km/h, ego 220 km/h", 220, 80, 0, 160, 1.9f, ANH_OBJ_TYPE_VEHICLE, 0, true, true, true },
        { "parked car in next lane, 70 km/h", 70, 60, 3.5f, 0, 1.8f, ANH_OBJ_TYPE_VEHICLE, 0, true, false, true },
        { "no map, 50 km/h", 50, 60, 0, 0, 1.8f, ANH_OBJ_TYPE_VEHICLE, 0, false, true, true },
        /* below 30 km/h we don't act, hit is expected */
        { "20 km/h, below range", 20, 30, 0, 0, 1.8f, ANH_OBJ_TYPE_VEHICLE, 0, true, false, false },
    };
    bool verbose = argc > 1 && !strcmp(argv[1], "-v");
    int fails = 0;

    for (size_t i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++)
        fails += !run_scenario(&scenarios[i], verbose);
    fails += run_edge_cases();

    printf("\n%d failed\n", fails);
    return fails ? 1 : 0;
}

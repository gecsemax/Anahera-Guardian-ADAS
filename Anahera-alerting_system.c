/* Anahera Alerting System – Integrated ADAS Demo Stack
 * Author: Max Gecse
 *
 * Version: 0.3 (reworked Fusion -> Anahera -> Planner demo)
 * Date: 2026-12-07
 *
 * DESCRIPTION
 * ===========
 * Experimental ADAS demo stack for a central ECU.
 *
 *  - Anahera sudden-object alerting / AEB module
 *    * Detects objects in the ego path (HD-map ego lane, or a yaw-rate
 *      based corridor as a degraded fallback when the map is unavailable).
 *    * Track-age based "sudden appearance" detection: objects that appear
 *      in the path with an already critical TTC skip the confirmation delay.
 *    * Acceleration-aware TTC, required-deceleration based brake request.
 *    * Alert state machine with confirmation, hysteresis and brake latch
 *      (once braking, hold until standstill or the threat stops closing).
 *    * Diverse redundant path (constant-velocity, point-in-lane check).
 *    * Active from 30 km/h to 260 km/h (activation only; an active brake
 *      intervention is not aborted when speed drops below 30 km/h).
 *
 *  - Sensor-fusion environment stub fed by a closed-loop simulation
 *    (ego braking actually slows the vehicle).
 *
 *  - Longitudinal planner stub: AEB overrides ACC, jerk-limited output.
 *
 *  - Scenario-based test harness with PASS/FAIL checks.
 *    Build:  gcc -std=c99 -Wall -Wextra -pedantic -O2 anahera_adas_demo.c -lm
 *    Run:    ./a.out        (add -v for a 100 ms trace)
 *
 * CHANGES vs 0.2 (summary)
 * ========================
 *  - FIX: "sudden" logic never worked (seen flags were cleared every cycle,
 *         and the filter had no effect on the result). Replaced by track age.
 *  - FIX: test scenario object never approached (relative motion ignored).
 *  - FIX: simulation was open loop (braking did not slow the ego vehicle).
 *  - FIX: alert struct left uninitialized on sensor-failure path.
 *  - FIX: objects->count was not clamped to the array size (overflow).
 *  - FIX: object ID 0 collided with the "empty slot" marker in history.
 *  - FIX: brake request dropped as soon as speed fell below 30 km/h or
 *         TTC grew during braking (brake "pumping"). Now latched.
 *  - One implausible object no longer disables the whole function; it is
 *    dropped and status becomes DEGRADED. NaN/Inf inputs are rejected.
 *  - Invalid HD map no longer silently disables detection (fallback corridor).
 *  - Object width is considered for lane overlap.
 *  - Config is validated at init; uninitialized module reports FAILED.
 *
 * SAFETY NOTICE
 * =============
 * This code is experimental concept code for research and education.
 * It is not safety-certified and must not be used in real vehicles
 * or other safety-critical systems without full validation, safety
 * engineering (ISO 26262, ISO 21448/SOTIF), cybersecurity engineering
 * (ISO/SAE 21434) and certification by qualified experts.
 * Parameters are illustrative only.
 *
 * LICENSE
 * =======
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at:
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/* ================== Public Types and API ================== */

typedef enum
{
    ANH_OBJ_TYPE_UNKNOWN          = 0,
    ANH_OBJ_TYPE_VEHICLE          = 1,
    ANH_OBJ_TYPE_PEDESTRIAN       = 2,
    ANH_OBJ_TYPE_CYCLIST          = 3,
    ANH_OBJ_TYPE_STATIC_OBSTACLE  = 4
} AnaheraObjectType_t;

typedef struct
{
    int32_t             id;           /* stable track ID (any value, incl. 0) */
    float               x_m;          /* gap: ego front bumper -> object nearest edge (m) */
    float               y_m;          /* lateral position of object center, left positive (m) */
    float               vx_rel_mps;   /* relative longitudinal speed, negative = closing (m/s) */
    float               vy_rel_mps;   /* relative lateral speed (m/s) */
    float               ax_rel_mps2;  /* relative longitudinal acceleration (m/s^2), 0 if unknown */
    float               length_m;
    float               width_m;
    AnaheraObjectType_t type;
    float               confidence;   /* 0.0–1.0 */
    bool                valid;
} AnaheraObject_t;

#define ANH_MAX_OBJECT_COUNT   64U

typedef struct
{
    AnaheraObject_t objects[ANH_MAX_OBJECT_COUNT];
    uint8_t         count;
} AnaheraObjectList_t;

typedef struct
{
    float speed_mps;
    float yaw_rate_radps;
    float steering_angle_rad;
    bool  abs_active;
    bool  aeb_active;
} AnaheraEgoState_t;

typedef struct
{
    int32_t lane_id;
    float   lane_width_m;
    /* y_center(x) = c0 + c1*x + c2*x^2 in ego frame */
    float   center_c0;
    float   center_c1;
    float   center_c2;
    float   half_width_left_m;   /* > 0 overrides lane_width_m/2 */
    float   half_width_right_m;  /* > 0 overrides lane_width_m/2 */
    bool    valid;
} AnaheraLaneModel_t;

typedef enum
{
    ANH_ALERT_LEVEL_NONE       = 0,
    ANH_ALERT_LEVEL_WARNING    = 1,
    ANH_ALERT_LEVEL_BRAKE_SOFT = 2,
    ANH_ALERT_LEVEL_BRAKE_HARD = 3
} AnaheraAlertLevel_t;

typedef enum
{
    ANH_STATUS_OK = 0,
    ANH_STATUS_DEGRADED,
    ANH_STATUS_FAILED
} AnaheraStatus_t;

typedef struct
{
    AnaheraAlertLevel_t level;
    float               requested_decel_mps2;   /* 0 = none, negative = braking */
    int32_t             object_id;              /* most critical object, or -1 */
    float               ttc_s;                  /* -1 if not applicable */
    bool                valid;                  /* true if an alert is active */
    bool                sudden;                 /* critical object appeared suddenly */
    bool                lane_fallback;          /* yaw-rate corridor used instead of map lane */

    AnaheraStatus_t     status;
    uint32_t            watchdog_counter;       /* incremented each successful call */
    bool                redundancy_mismatch;
} AnaheraAlert_t;

typedef struct
{
    /* Operating range (activation) */
    float   min_speed_mps;
    float   max_speed_mps;
    float   max_detection_distance_m;
    float   min_confidence;

    /* TTC thresholds */
    float   ttc_warn_s;
    float   ttc_brake_soft_s;
    float   ttc_brake_hard_s;

    /* Geometry */
    float   safety_margin_m;        /* desired remaining gap at standstill */
    float   ego_half_width_m;       /* fallback corridor half width */
    float   lateral_margin_m;       /* added to fallback corridor */

    /* Brake request shaping */
    float   soft_decel_min_mps2;
    float   hard_decel_min_mps2;
    float   max_decel_mps2;
    float   decel_gain;             /* safety factor on required decel (>= 1) */

    /* State machine */
    uint8_t confirm_cycles;         /* cycles to confirm a brake level */
    uint8_t release_cycles;         /* cycles before de-escalation / lost-object release */
    uint8_t sudden_window_cycles;   /* track age counted as "sudden" */
    float   standstill_speed_mps;

    /* Plausibility */
    float   max_lane_width_m;
    float   max_abs_obj_distance_m;
    float   max_abs_speed_mps;
    float   max_abs_accel_mps2;

    /* Redundancy */
    bool    redundancy_enabled;
    uint8_t redundancy_max_level_diff;
} AnaheraConfig_t;

bool Anahera_Init(const AnaheraConfig_t* cfg);
void Anahera_Update(const AnaheraObjectList_t* objs,
                    const AnaheraEgoState_t*   ego,
                    const AnaheraLaneModel_t*  lane,
                    AnaheraAlert_t*            outAlert);
bool Anahera_ConfigureAndInit(void);
void Anahera_Task_20ms(const AnaheraObjectList_t* objs,
                       const AnaheraEgoState_t*   ego,
                       const AnaheraLaneModel_t*  lane);
const AnaheraAlert_t* Anahera_GetLastAlert(void);

/* ================== Internal Implementation (Anahera) ================== */

#define ANH_TRACK_TABLE_SIZE   96U
#define ANH_TRACK_MAX_MISSED   5U
#define ANH_EPS_CLOSING_MPS    0.1f

typedef struct
{
    int32_t  obj_id;
    bool     in_use;
    bool     seen;
    uint16_t age_cycles;     /* number of cycles the track was observed */
    uint8_t  missed_cycles;
} AnaheraTrack_t;

typedef struct
{
    AnaheraAlertLevel_t level;
    int32_t             latched_obj_id;
    uint8_t             escalate_count;
    uint8_t             release_count;
    uint8_t             lost_count;
    float               last_decel_mps2;
} AnaheraStateMachine_t;

typedef struct
{
    const AnaheraObject_t* obj;
    AnaheraAlertLevel_t    level;
    float                  ttc_s;
    bool                   sudden;
} AnaheraCandidate_t;

static AnaheraConfig_t       g_anhCfg;
static bool                  g_anhInitialized = false;
static uint32_t              g_anhWatchdogCounter = 0U;
static AnaheraTrack_t        g_anhTracks[ANH_TRACK_TABLE_SIZE];
static AnaheraStateMachine_t g_anhSm;
static AnaheraAlert_t        g_anhLastAlert;

/* ---------- small helpers ---------- */

static float Anh_Clamp(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static float Anh_Max(float a, float b)
{
    return (a > b) ? a : b;
}

static bool Anh_Finite(float v)
{
    return isfinite(v) != 0;
}

/* ---------- track table (sudden-appearance detection) ---------- */

static void Anahera_TracksReset(void)
{
    (void)memset(g_anhTracks, 0, sizeof(g_anhTracks));
}

static void Anahera_TracksBeginCycle(void)
{
    uint8_t i;
    for (i = 0U; i < ANH_TRACK_TABLE_SIZE; ++i)
    {
        g_anhTracks[i].seen = false;
    }
}

static void Anahera_TracksEndCycle(void)
{
    uint8_t i;
    for (i = 0U; i < ANH_TRACK_TABLE_SIZE; ++i)
    {
        AnaheraTrack_t* t = &g_anhTracks[i];
        if (t->in_use && !t->seen)
        {
            t->missed_cycles++;
            if (t->missed_cycles > ANH_TRACK_MAX_MISSED)
            {
                t->in_use = false;
            }
        }
    }
}

static AnaheraTrack_t* Anahera_TrackFind(int32_t id)
{
    uint8_t i;
    for (i = 0U; i < ANH_TRACK_TABLE_SIZE; ++i)
    {
        if (g_anhTracks[i].in_use && (g_anhTracks[i].obj_id == id))
        {
            return &g_anhTracks[i];
        }
    }
    return NULL;
}

static AnaheraTrack_t* Anahera_TrackAlloc(int32_t id)
{
    AnaheraTrack_t* victim = NULL;
    uint8_t i;

    for (i = 0U; i < ANH_TRACK_TABLE_SIZE; ++i)
    {
        if (!g_anhTracks[i].in_use)
        {
            victim = &g_anhTracks[i];
            break;
        }
    }

    if (victim == NULL)
    {
        /* Evict the stalest entry that was not observed in this cycle */
        for (i = 0U; i < ANH_TRACK_TABLE_SIZE; ++i)
        {
            AnaheraTrack_t* t = &g_anhTracks[i];
            if (!t->seen && ((victim == NULL) || (t->missed_cycles > victim->missed_cycles)))
            {
                victim = t;
            }
        }
    }

    if (victim != NULL)
    {
        victim->obj_id        = id;
        victim->in_use        = true;
        victim->seen          = false;
        victim->age_cycles    = 0U;
        victim->missed_cycles = 0U;
    }
    return victim;
}

/* Marks the track as seen and returns its age (1 = first cycle). */
static uint16_t Anahera_TrackObserve(int32_t id)
{
    AnaheraTrack_t* t = Anahera_TrackFind(id);

    if (t == NULL)
    {
        t = Anahera_TrackAlloc(id);
        if (t == NULL)
        {
            return UINT16_MAX; /* table exhausted: treat as established */
        }
    }

    if (!t->seen)
    {
        t->seen = true;
        t->missed_cycles = 0U;
        if (t->age_cycles < UINT16_MAX)
        {
            t->age_cycles++;
        }
    }
    return t->age_cycles;
}

/* ---------- plausibility ---------- */

static bool Anahera_ConfigValid(const AnaheraConfig_t* c)
{
    return (c != NULL) &&
           (c->min_speed_mps >= 0.0f) && (c->max_speed_mps > c->min_speed_mps) &&
           (c->max_detection_distance_m > 0.0f) &&
           (c->min_confidence >= 0.0f) && (c->min_confidence <= 1.0f) &&
           (c->ttc_brake_hard_s > 0.0f) &&
           (c->ttc_brake_hard_s < c->ttc_brake_soft_s) &&
           (c->ttc_brake_soft_s < c->ttc_warn_s) &&
           (c->safety_margin_m >= 0.0f) &&
           (c->ego_half_width_m > 0.0f) && (c->lateral_margin_m >= 0.0f) &&
           (c->soft_decel_min_mps2 > 0.0f) &&
           (c->hard_decel_min_mps2 >= c->soft_decel_min_mps2) &&
           (c->max_decel_mps2 >= c->hard_decel_min_mps2) &&
           (c->decel_gain >= 1.0f) &&
           (c->confirm_cycles >= 1U) && (c->release_cycles >= 1U) &&
           (c->standstill_speed_mps >= 0.0f) &&
           (c->max_lane_width_m > 0.0f) &&
           (c->max_abs_obj_distance_m >= c->max_detection_distance_m) &&
           (c->max_abs_speed_mps > 0.0f) && (c->max_abs_accel_mps2 > 0.0f);
}

static bool Anahera_IsEgoPlausible(const AnaheraEgoState_t* ego)
{
    return Anh_Finite(ego->speed_mps) && Anh_Finite(ego->yaw_rate_radps) &&
           (ego->speed_mps >= -1.0f) && (ego->speed_mps <= g_anhCfg.max_abs_speed_mps);
}

static bool Anahera_IsLanePlausible(const AnaheraLaneModel_t* l)
{
    return Anh_Finite(l->lane_width_m) && Anh_Finite(l->center_c0) &&
           Anh_Finite(l->center_c1) && Anh_Finite(l->center_c2) &&
           Anh_Finite(l->half_width_left_m) && Anh_Finite(l->half_width_right_m) &&
           (l->lane_width_m > 0.0f) && (l->lane_width_m <= g_anhCfg.max_lane_width_m) &&
           (l->half_width_left_m <= g_anhCfg.max_lane_width_m) &&
           (l->half_width_right_m <= g_anhCfg.max_lane_width_m);
}

static bool Anahera_IsObjectPlausible(const AnaheraObject_t* o)
{
    const float d = g_anhCfg.max_abs_obj_distance_m;
    const float v = g_anhCfg.max_abs_speed_mps;
    const float a = g_anhCfg.max_abs_accel_mps2;

    if (!Anh_Finite(o->x_m) || !Anh_Finite(o->y_m) || !Anh_Finite(o->vx_rel_mps) ||
        !Anh_Finite(o->ax_rel_mps2) || !Anh_Finite(o->width_m) || !Anh_Finite(o->confidence))
    {
        return false;
    }

    return (o->x_m >= -1.0f) && (o->x_m <= d) &&
           (o->y_m >= -d) && (o->y_m <= d) &&
           (o->vx_rel_mps >= -v) && (o->vx_rel_mps <= v) &&
           (o->ax_rel_mps2 >= -a) && (o->ax_rel_mps2 <= a) &&
           (o->width_m >= 0.0f) && (o->width_m <= 10.0f) &&
           (o->confidence >= 0.0f) && (o->confidence <= 1.0f);
}

/* ---------- geometry & kinematics ---------- */

/* Ego path at longitudinal distance x. Returns true if the map lane was used. */
static bool Anahera_GetPathAtX(const AnaheraLaneModel_t* lane,
                               const AnaheraEgoState_t*  ego,
                               float x, float* yc, float* left_hw, float* right_hw)
{
    if (lane->valid)
    {
        *yc       = lane->center_c0 + (lane->center_c1 * x) + (lane->center_c2 * x * x);
        *left_hw  = (lane->half_width_left_m  > 0.0f) ? lane->half_width_left_m  : (0.5f * lane->lane_width_m);
        *right_hw = (lane->half_width_right_m > 0.0f) ? lane->half_width_right_m : (0.5f * lane->lane_width_m);
        return true;
    }

    /* Fallback: constant-curvature path predicted from yaw rate */
    {
        float k = 0.0f;
        if (ego->speed_mps > 1.0f)
        {
            k = ego->yaw_rate_radps / ego->speed_mps;
        }
        *yc       = 0.5f * k * x * x;
        *left_hw  = g_anhCfg.ego_half_width_m + g_anhCfg.lateral_margin_m;
        *right_hw = *left_hw;
    }
    return false;
}

/* Primary path: lateral overlap of the object's full width with the path */
static bool Anahera_IsObjectInPath(const AnaheraObject_t*    o,
                                   const AnaheraLaneModel_t* lane,
                                   const AnaheraEgoState_t*  ego)
{
    float yc, left_hw, right_hw, dy, half_w;

    if (o->x_m <= 0.0f)
    {
        return false;
    }

    (void)Anahera_GetPathAtX(lane, ego, o->x_m, &yc, &left_hw, &right_hw);
    half_w = 0.5f * o->width_m;
    dy = o->y_m - yc;

    return ((dy - half_w) < left_hw) && ((dy + half_w) > -right_hw);
}

/* Smallest positive t with d + v*t + 0.5*a*t^2 = 0, or -1 if none. */
static float Anahera_ComputeTtc(float d, float v, float a)
{
    if (d <= 0.0f)
    {
        return 0.0f;
    }

    if (fabsf(a) < 0.05f)
    {
        return (v >= -ANH_EPS_CLOSING_MPS) ? -1.0f : (d / (-v));
    }

    {
        const float disc = (v * v) - (2.0f * a * d);
        float sq, t1, t2, t = -1.0f;

        if (disc < 0.0f)
        {
            return -1.0f; /* relative motion stops before contact */
        }
        sq = sqrtf(disc);
        t1 = (-v - sq) / a;
        t2 = (-v + sq) / a;
        if (t1 > 0.0f) { t = t1; }
        if ((t2 > 0.0f) && ((t < 0.0f) || (t2 < t))) { t = t2; }
        return t;
    }
}

static AnaheraAlertLevel_t Anahera_LevelFromTtc(float ttc_s)
{
    if (ttc_s < 0.0f)                     { return ANH_ALERT_LEVEL_NONE; }
    if (ttc_s <= g_anhCfg.ttc_brake_hard_s) { return ANH_ALERT_LEVEL_BRAKE_HARD; }
    if (ttc_s <= g_anhCfg.ttc_brake_soft_s) { return ANH_ALERT_LEVEL_BRAKE_SOFT; }
    if (ttc_s <= g_anhCfg.ttc_warn_s)       { return ANH_ALERT_LEVEL_WARNING; }
    return ANH_ALERT_LEVEL_NONE;
}

/* Deceleration needed to stop the closing motion with safety_margin_m left.
 * Assumes the object keeps its speed (limitation: lead-vehicle braking is
 * only reflected through the TTC, not here). */
static float Anahera_RequiredDecel(const AnaheraObject_t* o)
{
    const float vc = -o->vx_rel_mps;
    const float d  = o->x_m - g_anhCfg.safety_margin_m;

    if (vc <= 0.0f)
    {
        return 0.0f;
    }
    if (d < 0.5f)
    {
        return g_anhCfg.max_decel_mps2;
    }
    return (vc * vc) / (2.0f * d);
}

static float Anahera_DecelForLevel(AnaheraAlertLevel_t level, float a_req)
{
    float floor_decel;

    if (level == ANH_ALERT_LEVEL_BRAKE_HARD)
    {
        floor_decel = g_anhCfg.hard_decel_min_mps2;
    }
    else if (level == ANH_ALERT_LEVEL_BRAKE_SOFT)
    {
        floor_decel = g_anhCfg.soft_decel_min_mps2;
    }
    else
    {
        return 0.0f;
    }

    return -Anh_Clamp(Anh_Max(floor_decel, g_anhCfg.decel_gain * a_req),
                      0.0f, g_anhCfg.max_decel_mps2);
}

/* ---------- redundant (diverse) path ---------- */

/* Constant-velocity TTC, object center point only. */
static AnaheraAlertLevel_t Anahera_SecondaryPath(const AnaheraObjectList_t* objs,
                                                 uint8_t                    n,
                                                 const AnaheraEgoState_t*   ego,
                                                 const AnaheraLaneModel_t*  lane)
{
    AnaheraAlertLevel_t best = ANH_ALERT_LEVEL_NONE;
    uint8_t i;

    for (i = 0U; i < n; ++i)
    {
        const AnaheraObject_t* o = &objs->objects[i];
        float yc, l, r, dy;
        AnaheraAlertLevel_t lvl;

        if (!o->valid || !Anahera_IsObjectPlausible(o) ||
            (o->confidence < g_anhCfg.min_confidence) ||
            (o->type == ANH_OBJ_TYPE_UNKNOWN) ||
            (o->x_m <= 0.0f) || (o->x_m > g_anhCfg.max_detection_distance_m))
        {
            continue;
        }

        (void)Anahera_GetPathAtX(lane, ego, o->x_m, &yc, &l, &r);
        dy = o->y_m - yc;
        if ((dy < -r) || (dy > l))
        {
            continue;
        }

        lvl = Anahera_LevelFromTtc(Anahera_ComputeTtc(o->x_m, o->vx_rel_mps, 0.0f));
        if (lvl > best)
        {
            best = lvl;
        }
    }
    return best;
}

/* ---------- alert state machine ---------- */

static void Anahera_SmReset(void)
{
    g_anhSm.level           = ANH_ALERT_LEVEL_NONE;
    g_anhSm.latched_obj_id  = -1;
    g_anhSm.escalate_count  = 0U;
    g_anhSm.release_count   = 0U;
    g_anhSm.lost_count      = 0U;
    g_anhSm.last_decel_mps2 = 0.0f;
}

static void Anahera_SmStep(AnaheraAlertLevel_t raw, const AnaheraCandidate_t* best,
                           const AnaheraObject_t* latched, bool ego_standstill)
{
    AnaheraStateMachine_t* sm = &g_anhSm;

    if (sm->level >= ANH_ALERT_LEVEL_BRAKE_SOFT)
    {
        /* Active intervention: hold until standstill or the threat is resolved */
        bool release = false;

        if (ego_standstill)
        {
            release = true;
        }
        else if (latched != NULL)
        {
            sm->lost_count = 0U;
            if (latched->vx_rel_mps >= -ANH_EPS_CLOSING_MPS)
            {
                release = true; /* no longer closing in */
            }
        }
        else
        {
            sm->lost_count++;
            if (sm->lost_count >= g_anhCfg.release_cycles)
            {
                release = true; /* object left the path / disappeared */
            }
        }

        if (!release)
        {
            /* Already braking: escalate or switch target without debounce */
            if ((raw >= sm->level) && (best->obj != NULL))
            {
                sm->level = raw;
                sm->latched_obj_id = best->obj->id;
            }
            return;
        }

        {
            const AnaheraAlertLevel_t next =
                (raw >= ANH_ALERT_LEVEL_WARNING) ? ANH_ALERT_LEVEL_WARNING : ANH_ALERT_LEVEL_NONE;
            Anahera_SmReset();
            sm->level = next;
        }
        return;
    }

    if (raw > sm->level)
    {
        sm->release_count = 0U;
        if (raw == ANH_ALERT_LEVEL_WARNING)
        {
            sm->level = raw;
            sm->escalate_count = 0U;
        }
        else
        {
            sm->escalate_count++;
            if (best->sudden || (sm->escalate_count >= g_anhCfg.confirm_cycles))
            {
                sm->level          = raw;
                sm->latched_obj_id = best->obj->id;
                sm->escalate_count = 0U;
                sm->lost_count     = 0U;
            }
            else
            {
                sm->level = ANH_ALERT_LEVEL_WARNING; /* warn while confirming */
            }
        }
    }
    else if (raw < sm->level)
    {
        sm->escalate_count = 0U;
        sm->release_count++;
        if (sm->release_count >= g_anhCfg.release_cycles)
        {
            sm->level = raw;
            sm->release_count = 0U;
        }
    }
    else
    {
        sm->escalate_count = 0U;
        sm->release_count  = 0U;
    }
}

/* ---------- public API ---------- */

bool Anahera_Init(const AnaheraConfig_t* cfg)
{
    g_anhInitialized = false;

    if (!Anahera_ConfigValid(cfg))
    {
        return false;
    }

    g_anhCfg = *cfg;
    Anahera_TracksReset();
    Anahera_SmReset();
    g_anhWatchdogCounter = 0U;
    (void)memset(&g_anhLastAlert, 0, sizeof(g_anhLastAlert));
    g_anhInitialized = true;
    return true;
}

void Anahera_Update(const AnaheraObjectList_t* objs,
                    const AnaheraEgoState_t*   ego,
                    const AnaheraLaneModel_t*  lane,
                    AnaheraAlert_t*            outAlert)
{
    AnaheraLaneModel_t     lane_used;
    AnaheraCandidate_t     best = { NULL, ANH_ALERT_LEVEL_NONE, -1.0f, false };
    const AnaheraObject_t* latched = NULL;
    const AnaheraObject_t* report;
    AnaheraAlertLevel_t    raw;
    bool                   degraded = false;
    uint8_t                n, i;

    if (outAlert == NULL)
    {
        return;
    }

    (void)memset(outAlert, 0, sizeof(*outAlert));
    outAlert->level            = ANH_ALERT_LEVEL_NONE;
    outAlert->object_id        = -1;
    outAlert->ttc_s            = -1.0f;
    outAlert->status           = ANH_STATUS_FAILED;
    outAlert->watchdog_counter = g_anhWatchdogCounter;

    /* FAILED => safe state: no brake request, state machine reset */
    if (!g_anhInitialized || (objs == NULL) || (ego == NULL) || !Anahera_IsEgoPlausible(ego))
    {
        Anahera_SmReset();
        g_anhLastAlert = *outAlert;
        return;
    }

    /* Lane: an invalid/implausible map lane degrades to the yaw-rate corridor */
    if (lane != NULL)
    {
        lane_used = *lane;
    }
    else
    {
        (void)memset(&lane_used, 0, sizeof(lane_used));
    }
    if (lane_used.valid && !Anahera_IsLanePlausible(&lane_used))
    {
        lane_used.valid = false;
    }
    if (!lane_used.valid)
    {
        outAlert->lane_fallback = true;
        degraded = true;
    }

    n = objs->count;
    if (n > ANH_MAX_OBJECT_COUNT)
    {
        n = (uint8_t)ANH_MAX_OBJECT_COUNT;
        degraded = true;
    }

    /* === Primary path === */
    Anahera_TracksBeginCycle();

    for (i = 0U; i < n; ++i)
    {
        const AnaheraObject_t* o = &objs->objects[i];
        uint16_t age;
        float ttc;
        AnaheraAlertLevel_t level;

        if (!o->valid)
        {
            continue;
        }
        if (!Anahera_IsObjectPlausible(o))
        {
            degraded = true; /* drop this object only */
            continue;
        }

        /* Track age for every valid object, independent of lane membership,
         * so an object that walks in from the side is not "sudden". */
        age = Anahera_TrackObserve(o->id);

        if ((o->confidence < g_anhCfg.min_confidence) ||
            (o->type == ANH_OBJ_TYPE_UNKNOWN) ||
            (o->x_m > g_anhCfg.max_detection_distance_m) ||
            !Anahera_IsObjectInPath(o, &lane_used, ego))
        {
            continue;
        }

        if (o->id == g_anhSm.latched_obj_id)
        {
            latched = o;
        }

        ttc   = Anahera_ComputeTtc(o->x_m, o->vx_rel_mps, o->ax_rel_mps2);
        level = Anahera_LevelFromTtc(ttc);

        if ((level > best.level) ||
            ((level == best.level) && (level != ANH_ALERT_LEVEL_NONE) && (ttc < best.ttc_s)))
        {
            best.obj    = o;
            best.level  = level;
            best.ttc_s  = ttc;
            best.sudden = (age <= g_anhCfg.sudden_window_cycles);
        }
    }

    Anahera_TracksEndCycle();

    /* === Redundant path (raw levels compared, before gating) === */
    if (g_anhCfg.redundancy_enabled)
    {
        const AnaheraAlertLevel_t sec = Anahera_SecondaryPath(objs, n, ego, &lane_used);
        const int diff = (int)sec - (int)best.level;
        if ((diff > (int)g_anhCfg.redundancy_max_level_diff) ||
            (-diff > (int)g_anhCfg.redundancy_max_level_diff))
        {
            outAlert->redundancy_mismatch = true;
            degraded = true;
        }
    }

    /* Speed band gates activation only, never an ongoing intervention */
    raw = best.level;
    if ((g_anhSm.level < ANH_ALERT_LEVEL_BRAKE_SOFT) &&
        ((ego->speed_mps < g_anhCfg.min_speed_mps) || (ego->speed_mps > g_anhCfg.max_speed_mps)))
    {
        raw = ANH_ALERT_LEVEL_NONE;
    }

    Anahera_SmStep(raw, &best, latched, ego->speed_mps < g_anhCfg.standstill_speed_mps);

    /* === Output === */
    outAlert->status = degraded ? ANH_STATUS_DEGRADED : ANH_STATUS_OK;
    outAlert->level  = g_anhSm.level;
    outAlert->valid  = (g_anhSm.level != ANH_ALERT_LEVEL_NONE);

    if (g_anhSm.level >= ANH_ALERT_LEVEL_BRAKE_SOFT)
    {
        /* If the latched object is the "best" one it was just (re)latched */
        if ((latched == NULL) && (best.obj != NULL) && (best.obj->id == g_anhSm.latched_obj_id))
        {
            latched = best.obj;
        }

        if (latched != NULL)
        {
            g_anhSm.last_decel_mps2 =
                Anahera_DecelForLevel(g_anhSm.level, Anahera_RequiredDecel(latched));
        }
        /* else: object briefly lost -> hold last request */
        outAlert->requested_decel_mps2 = g_anhSm.last_decel_mps2;
        report = latched;
    }
    else
    {
        g_anhSm.last_decel_mps2 = 0.0f;
        report = best.obj;
    }

    if (outAlert->valid && (report != NULL))
    {
        outAlert->object_id = report->id;
        outAlert->ttc_s     = Anahera_ComputeTtc(report->x_m, report->vx_rel_mps, report->ax_rel_mps2);
        outAlert->sudden    = (report == best.obj) && best.sudden;
    }
    else if (outAlert->valid)
    {
        outAlert->object_id = g_anhSm.latched_obj_id;
    }

    g_anhWatchdogCounter++;
    outAlert->watchdog_counter = g_anhWatchdogCounter;
    g_anhLastAlert = *outAlert;
}

/* Example calibration: 30–260 km/h */
bool Anahera_ConfigureAndInit(void)
{
    AnaheraConfig_t cfg;

    cfg.min_speed_mps             = 30.0f / 3.6f;
    cfg.max_speed_mps             = 260.0f / 3.6f;
    cfg.max_detection_distance_m  = 120.0f;
    cfg.min_confidence            = 0.6f;

    cfg.ttc_warn_s                = 3.0f;
    cfg.ttc_brake_soft_s          = 2.0f;
    cfg.ttc_brake_hard_s          = 1.0f;

    cfg.safety_margin_m           = 2.0f;
    cfg.ego_half_width_m          = 1.0f;
    cfg.lateral_margin_m          = 0.3f;

    cfg.soft_decel_min_mps2       = 3.0f;
    cfg.hard_decel_min_mps2       = 6.0f;
    cfg.max_decel_mps2            = 9.5f;
    cfg.decel_gain                = 1.2f;

    cfg.confirm_cycles            = 2U;
    cfg.release_cycles            = 5U;
    cfg.sudden_window_cycles      = 5U;   /* 100 ms */
    cfg.standstill_speed_mps      = 0.3f;

    cfg.max_lane_width_m          = 5.0f;
    cfg.max_abs_obj_distance_m    = 250.0f;
    cfg.max_abs_speed_mps         = 90.0f;
    cfg.max_abs_accel_mps2        = 30.0f;

    cfg.redundancy_enabled        = true;
    cfg.redundancy_max_level_diff = 1U;

    return Anahera_Init(&cfg);
}

void Anahera_Task_20ms(const AnaheraObjectList_t* objs,
                       const AnaheraEgoState_t*   ego,
                       const AnaheraLaneModel_t*  lane)
{
    AnaheraAlert_t alert;
    Anahera_Update(objs, ego, lane, &alert); /* result kept via Anahera_GetLastAlert() */
}

const AnaheraAlert_t* Anahera_GetLastAlert(void)
{
    return &g_anhLastAlert;
}

/* ================== Fusion Environment & Planner ================== */

typedef struct
{
    AnaheraObjectList_t object_list;
    AnaheraLaneModel_t  ego_lane;
    AnaheraEgoState_t   ego_state;
    uint64_t            timestamp_ms;
    bool                vision_valid;
    bool                radar_valid;
    bool                lidar_valid;
    bool                map_valid;
} Fusion_Environment_t;

void Fusion_GetEnvironment(Fusion_Environment_t* env_out);

typedef enum
{
    LONGI_SOURCE_NONE   = 0,
    LONGI_SOURCE_ACC    = 1,
    LONGI_SOURCE_AEB    = 2,
    LONGI_SOURCE_DRIVER = 3
} LongiSource_t;

typedef struct
{
    Fusion_Environment_t env;
    AnaheraAlert_t       anahera_alert;
} LongiPlannerInput_t;

typedef struct
{
    float         target_decel_mps2;
    bool          brake_active;
    bool          driver_warning;
    LongiSource_t source;
} LongiPlannerOutput_t;

#define PLANNER_DT_S              0.02f
#define PLANNER_JERK_APPLY_MPS3   50.0f
#define PLANNER_JERK_RELEASE_MPS3 20.0f

static float g_plannerPrevDecel = 0.0f;

void LongiPlanner_Reset(void)
{
    g_plannerPrevDecel = 0.0f;
}

/* Binding: sensor/map health -> Anahera */
void Anahera_Task_FromFusion(const Fusion_Environment_t* env,
                             AnaheraAlert_t*              alert_out)
{
    AnaheraLaneModel_t lane;

    if (alert_out == NULL)
    {
        return;
    }

    if ((env == NULL) || (!env->vision_valid && !env->radar_valid && !env->lidar_valid))
    {
        Anahera_Update(NULL, NULL, NULL, alert_out); /* fully initialized FAILED output */
        return;
    }

    lane = env->ego_lane;
    if (!env->map_valid)
    {
        lane.valid = false;
    }

    Anahera_Update(&env->object_list, &env->ego_state, &lane, alert_out);
}

/* AEB overrides ACC; output is jerk limited */
void LongiPlanner_Update(const LongiPlannerInput_t* in,
                         LongiPlannerOutput_t*      out)
{
    const AnaheraAlert_t* a;
    float target = 0.0f;
    float next;

    if ((in == NULL) || (out == NULL))
    {
        return;
    }

    a = &in->anahera_alert;
    out->source = LONGI_SOURCE_NONE;

    if (a->valid && (a->status != ANH_STATUS_FAILED) &&
        (a->level >= ANH_ALERT_LEVEL_BRAKE_SOFT) && (a->requested_decel_mps2 < 0.0f))
    {
        target = a->requested_decel_mps2;
        out->source = LONGI_SOURCE_AEB;
    }
    /* else: ACC request would be arbitrated here (not part of this demo) */

    if (target < g_plannerPrevDecel)
    {
        next = Anh_Max(target, g_plannerPrevDecel - (PLANNER_JERK_APPLY_MPS3 * PLANNER_DT_S));
    }
    else
    {
        next = target;
        if (next > g_plannerPrevDecel + (PLANNER_JERK_RELEASE_MPS3 * PLANNER_DT_S))
        {
            next = g_plannerPrevDecel + (PLANNER_JERK_RELEASE_MPS3 * PLANNER_DT_S);
        }
    }
    g_plannerPrevDecel = next;

    out->target_decel_mps2 = next;
    out->brake_active      = (next < -0.01f);
    out->driver_warning    = a->valid && (a->status != ANH_STATUS_FAILED) &&
                             (a->level >= ANH_ALERT_LEVEL_WARNING);
}

/* ================== Closed-loop Simulation + Test Harness ================== */

typedef struct
{
    const char*         name;
    float               ego_speed_kmh;
    float               obj_gap_m;
    float               obj_y_m;
    float               obj_speed_kmh;
    float               obj_width_m;
    AnaheraObjectType_t obj_type;
    uint32_t            obj_appear_ms;
    bool                map_valid;
    bool                expect_brake;
    bool                expect_no_collision;
} TestScenario_t;

typedef struct
{
    float    ego_v;
    float    ego_a;
    float    obj_gap;
    float    obj_v;
    uint64_t t_ms;
} SimState_t;

#define SIM_DT_S          0.02f
#define SIM_BRAKE_TAU_S   0.15f
#define SIM_MAX_STEPS     1000U   /* 20 s */

static const TestScenario_t* g_scn;
static SimState_t            g_sim;

static bool Sim_ObjectPresent(void)
{
    return g_sim.t_ms >= g_scn->obj_appear_ms;
}

void Fusion_GetEnvironment(Fusion_Environment_t* env_out)
{
    if (env_out == NULL)
    {
        return;
    }

    (void)memset(env_out, 0, sizeof(*env_out));

    env_out->ego_state.speed_mps = g_sim.ego_v;

    env_out->ego_lane.lane_id      = 1;
    env_out->ego_lane.lane_width_m = 3.5f;
    env_out->ego_lane.valid        = true;

    if (Sim_ObjectPresent())
    {
        AnaheraObject_t* o = &env_out->object_list.objects[0];
        env_out->object_list.count = 1U;
        o->id          = 0; /* ID 0 on purpose: was a sentinel bug in v0.2 */
        o->x_m         = g_sim.obj_gap;
        o->y_m         = g_scn->obj_y_m;
        o->vx_rel_mps  = g_sim.obj_v - g_sim.ego_v;
        o->ax_rel_mps2 = 0.0f - g_sim.ego_a;
        o->length_m    = 4.5f;
        o->width_m     = g_scn->obj_width_m;
        o->type        = g_scn->obj_type;
        o->confidence  = 0.9f;
        o->valid       = true;
    }

    env_out->vision_valid = true;
    env_out->radar_valid  = true;
    env_out->lidar_valid  = false;
    env_out->map_valid    = g_scn->map_valid;
    env_out->timestamp_ms = g_sim.t_ms;
}

static void Sim_Step(float decel_cmd)
{
    g_sim.ego_a += (decel_cmd - g_sim.ego_a) * (SIM_DT_S / SIM_BRAKE_TAU_S);
    g_sim.ego_v += g_sim.ego_a * SIM_DT_S;
    if (g_sim.ego_v <= 0.0f)
    {
        g_sim.ego_v = 0.0f;
        g_sim.ego_a = 0.0f;
    }
    if (Sim_ObjectPresent())
    {
        g_sim.obj_gap += (g_sim.obj_v - g_sim.ego_v) * SIM_DT_S;
    }
    g_sim.t_ms += 20U;
}

static const char* LevelName(AnaheraAlertLevel_t l)
{
    static const char* const names[] = { "NONE", "WARNING", "BRAKE_SOFT", "BRAKE_HARD" };
    return ((unsigned)l < 4U) ? names[l] : "?";
}

static const char* StatusName(AnaheraStatus_t s)
{
    return (s == ANH_STATUS_OK) ? "OK" : ((s == ANH_STATUS_DEGRADED) ? "DEGRADED" : "FAILED");
}

static bool Run_Scenario(const TestScenario_t* s, bool verbose)
{
    Fusion_Environment_t env;
    AnaheraAlert_t       alert;
    LongiPlannerInput_t  pin;
    LongiPlannerOutput_t pout;
    int      prev_level = -1;
    bool     braked = false, collided = false, passed_obj = false, ok;
    float    impact_kmh = 0.0f, min_gap = 1.0e9f;
    uint32_t step;

    g_scn = s;
    g_sim.ego_v   = s->ego_speed_kmh / 3.6f;
    g_sim.ego_a   = 0.0f;
    g_sim.obj_gap = s->obj_gap_m;
    g_sim.obj_v   = s->obj_speed_kmh / 3.6f;
    g_sim.t_ms    = 0U;
    LongiPlanner_Reset();
    if (!Anahera_ConfigureAndInit())
    {
        printf("config invalid\n");
        return false;
    }

    printf("\n=== %s ===\n", s->name);

    for (step = 0U; step < SIM_MAX_STEPS; ++step)
    {
        Fusion_GetEnvironment(&env);
        Anahera_Task_FromFusion(&env, &alert);
        pin.env = env;
        pin.anahera_alert = alert;
        LongiPlanner_Update(&pin, &pout);

        if (((int)alert.level != prev_level) || (verbose && ((step % 5U) == 0U)))
        {
            printf("t=%5llu ms | v=%6.1f km/h | gap=%6.1f m | %-10s ttc=%5.2f s | "
                   "req=%5.2f out=%5.2f m/s2 | %s%s%s\n",
                   (unsigned long long)env.timestamp_ms, g_sim.ego_v * 3.6f,
                   Sim_ObjectPresent() ? g_sim.obj_gap : -1.0f,
                   LevelName(alert.level), alert.ttc_s,
                   alert.requested_decel_mps2, pout.target_decel_mps2,
                   StatusName(alert.status),
                   alert.sudden ? " SUDDEN" : "",
                   alert.lane_fallback ? " LANE_FALLBACK" : "");
            prev_level = (int)alert.level;
        }

        braked = braked || pout.brake_active;
        Sim_Step(pout.target_decel_mps2);

        if (Sim_ObjectPresent())
        {
            const bool lateral_overlap =
                fabsf(s->obj_y_m) < (1.0f + (0.5f * s->obj_width_m));

            if (lateral_overlap && (g_sim.obj_gap < min_gap))
            {
                min_gap = g_sim.obj_gap;
            }
            if (lateral_overlap && (g_sim.obj_gap <= 0.0f))
            {
                collided = true;
                impact_kmh = (g_sim.ego_v - g_sim.obj_v) * 3.6f;
                break;
            }
            if (g_sim.obj_gap < -20.0f)
            {
                passed_obj = true;
                break;
            }
        }
        if ((g_sim.ego_v < 0.05f) && (pout.target_decel_mps2 > -0.01f))
        {
            break;
        }
    }

    if (collided)
    {
        printf("Result: COLLISION at %.1f km/h relative speed\n", impact_kmh);
    }
    else if (passed_obj)
    {
        printf("Result: object passed, no collision\n");
    }
    else
    {
        printf("Result: no collision, final speed %.1f km/h, min gap %.1f m\n",
               g_sim.ego_v * 3.6f, (min_gap < 1.0e8f) ? min_gap : -1.0f);
    }

    ok = (braked == s->expect_brake) && (!s->expect_no_collision || !collided);
    printf("Check: %s (expected brake=%s, braked=%s)\n", ok ? "PASS" : "FAIL",
           s->expect_brake ? "yes" : "no", braked ? "yes" : "no");
    return ok;
}

static void Run_PlausibilityTests(int* fails)
{
    AnaheraObjectList_t objs;
    AnaheraEgoState_t   ego;
    AnaheraLaneModel_t  lane;
    AnaheraAlert_t      a;
    AnaheraConfig_t     bad;

    printf("\n=== Unit checks ===\n");

    (void)Anahera_ConfigureAndInit();
    (void)memset(&objs, 0, sizeof(objs));
    (void)memset(&ego, 0, sizeof(ego));
    (void)memset(&lane, 0, sizeof(lane));
    ego.speed_mps = 20.0f;
    lane.lane_width_m = 3.5f;
    lane.valid = true;

    /* NaN in one object must not crash or disable the function */
    objs.count = 2U;
    objs.objects[0].valid = true; objs.objects[0].id = 7;
    objs.objects[0].x_m = NAN;    objs.objects[0].confidence = 0.9f;
    objs.objects[0].type = ANH_OBJ_TYPE_VEHICLE;
    objs.objects[1].valid = true; objs.objects[1].id = 8; objs.objects[1].x_m = 30.0f;
    objs.objects[1].vx_rel_mps = -20.0f; objs.objects[1].width_m = 1.8f;
    objs.objects[1].confidence = 0.9f; objs.objects[1].type = ANH_OBJ_TYPE_VEHICLE;
    Anahera_Update(&objs, &ego, &lane, &a);
    printf("NaN object dropped, other still evaluated: %s (status=%s, level=%s)\n",
           ((a.status == ANH_STATUS_DEGRADED) && (a.level >= ANH_ALERT_LEVEL_WARNING)) ? "PASS" : "FAIL",
           StatusName(a.status), LevelName(a.level));
    if (!((a.status == ANH_STATUS_DEGRADED) && (a.level >= ANH_ALERT_LEVEL_WARNING))) { (*fails)++; }

    /* count larger than the array must be clamped */
    objs.count = 200U;
    Anahera_Update(&objs, &ego, &lane, &a);
    printf("Object count clamped: %s\n", (a.status != ANH_STATUS_FAILED) ? "PASS" : "FAIL");
    if (a.status == ANH_STATUS_FAILED) { (*fails)++; }

    /* Invalid config is rejected and module reports FAILED */
    (void)memset(&bad, 0, sizeof(bad));
    Anahera_Init(&bad);
    objs.count = 2U;
    Anahera_Update(&objs, &ego, &lane, &a);
    printf("Invalid config -> FAILED, no brake: %s\n",
           ((a.status == ANH_STATUS_FAILED) && (a.requested_decel_mps2 == 0.0f)) ? "PASS" : "FAIL");
    if (a.status != ANH_STATUS_FAILED) { (*fails)++; }
}

int main(int argc, char** argv)
{
    static const TestScenario_t scenarios[] =
    {
        /* name                                          v_ego  gap   y    v_obj  w    type                        appear map  brake  nocoll */
        { "Stationary car ahead, 50 km/h",                50.0f, 60.0f, 0.0f,   0.0f, 1.8f, ANH_OBJ_TYPE_VEHICLE,      0U,  true,  true,  true  },
        { "Sudden pedestrian 20 m ahead, 40 km/h",        40.0f, 20.0f, 0.3f,   0.0f, 0.6f, ANH_OBJ_TYPE_PEDESTRIAN, 500U,  true,  true,  true  },
        { "Slower lead 160 km/h, ego 220 km/h",          220.0f, 80.0f, 0.0f, 160.0f, 1.9f, ANH_OBJ_TYPE_VEHICLE,      0U,  true,  true,  true  },
        { "Stationary car in adjacent lane, 70 km/h",     70.0f, 60.0f, 3.5f,   0.0f, 1.8f, ANH_OBJ_TYPE_VEHICLE,      0U,  true,  false, true  },
        { "No HD map (fallback corridor), 50 km/h",       50.0f, 60.0f, 0.0f,   0.0f, 1.8f, ANH_OBJ_TYPE_VEHICLE,      0U,  false, true,  true  },
        { "Below operating range, 20 km/h (by design)",   20.0f, 30.0f, 0.0f,   0.0f, 1.8f, ANH_OBJ_TYPE_VEHICLE,      0U,  true,  false, false },
    };
    const bool verbose = (argc > 1) && (strcmp(argv[1], "-v") == 0);
    int fails = 0;
    size_t i;

    for (i = 0U; i < (sizeof(scenarios) / sizeof(scenarios[0])); ++i)
    {
        if (!Run_Scenario(&scenarios[i], verbose))
        {
            fails++;
        }
    }

    Run_PlausibilityTests(&fails);

    printf("\n%s (%d failure(s))\n", (fails == 0) ? "ALL TESTS PASSED" : "SOME TESTS FAILED", fails);
    return (fails == 0) ? 0 : 1;
}

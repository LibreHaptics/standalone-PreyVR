/**
 * LibreHaptics (Loom Engine) Spatial Telemetry & Synthesis Bridge for PreyVR
 * File: VrLibreHaptics.cpp (ABI v1.1 + LHFX v1.1)
 *
 * Implements:
 *   - Gravity-aware 3D TCS projection using local orthonormal torso basis
 *     (torsoForward, torsoRight, torsoUp = -gravityNormal)
 *   - Directional 3D damage synthesis (12 Prey damage kinds + headshots + Death)
 *   - Full Prey arsenal synthesis with vr_weaponHand L/R & 2H stabilisation
 *   - Spirit Walk, Deathwalk, Portals, Gravity Flip, Wall-Walk, Shuttle & Turrets
 *   - Environment shocks (Explosion3D, ScreenShake, JumpPad, ForcefieldBump,
 *     Landing, optional Footstep) & Vitals (HeartbeatLub/Dub, HealthSpore,
 *     HealthBasin, Pickups)
 *   - Console commands `lh_status` and `lh_test <effect>`
 *   - Pure standalone host-testable build mode (-DLH_STANDALONE_TEST)
 */

#ifndef LH_STANDALONE_TEST
#include "../idlib/precompiled.h"
#pragma hdrstop

#include "Prey/prey_local.h"
#include "Vr.h"
/* idlib/Str.h poisons snprintf -> use_idStr_snPrintf; restore standard snprintf for lh_udp_client.h */
#ifdef snprintf
#undef snprintf
#endif
#define LH_UDP_IMPLEMENTATION
#include "VrLibreHaptics.h"
#else
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#define LH_UDP_IMPLEMENTATION
#include "VrLibreHaptics.h"
#endif

#include <math.h>
#include <string.h>
#include <ctype.h>
#include <stdio.h>
#include <time.h>
#include <mutex>

#if defined(__ANDROID__) && !defined(LH_STANDALONE_TEST)
#include <android/log.h>
#define LH_PREY_LOG(...) __android_log_print(ANDROID_LOG_INFO, "PreyVR-LH", __VA_ARGS__)
#else
#define LH_PREY_LOG(...) ((void)0)
#endif

/* ============================================================================
 * Internal Utilities (zero heap allocations, pure stack/static)
 * ============================================================================ */

static float lh_clampf(float v, float lo, float hi) {
    if (!isfinite(v)) return lo;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static bool lh_vec3_finite(LH_Prey_Vec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static float lh_dot3(LH_Prey_Vec3 a, LH_Prey_Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static LH_Prey_Vec3 lh_cross3(LH_Prey_Vec3 a, LH_Prey_Vec3 b) {
    LH_Prey_Vec3 r;
    r.x = a.y * b.z - a.z * b.y;
    r.y = a.z * b.x - a.x * b.z;
    r.z = a.x * b.y - a.y * b.x;
    return r;
}

static LH_Prey_Vec3 lh_sub3(LH_Prey_Vec3 a, LH_Prey_Vec3 b) {
    LH_Prey_Vec3 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    return r;
}

static LH_Prey_Vec3 lh_scale3(LH_Prey_Vec3 a, float s) {
    LH_Prey_Vec3 r;
    r.x = a.x * s;
    r.y = a.y * s;
    r.z = a.z * s;
    return r;
}

static bool lh_normalize3(LH_Prey_Vec3 in, LH_Prey_Vec3 *out) {
    if (!lh_vec3_finite(in)) return false;
    float len2 = lh_dot3(in, in);
    if (!isfinite(len2) || len2 < 1e-8f) return false;
    float inv = 1.0f / sqrtf(len2);
    out->x = in.x * inv;
    out->y = in.y * inv;
    out->z = in.z * inv;
    return true;
}

static uint64_t lh_prey_now_ms(void);

#ifdef LH_STANDALONE_TEST
static uint64_t g_lh_test_now_ms = 0ULL;
extern "C" void LH_Prey_SetTestNowMs(uint64_t now_ms) {
    g_lh_test_now_ms = now_ms;
}
#endif

static uint64_t lh_prey_now_ms(void) {
#ifdef LH_STANDALONE_TEST
    if (g_lh_test_now_ms != 0ULL) {
        return g_lh_test_now_ms;
    }
#endif
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return static_cast<uint64_t>(ts.tv_sec) * 1000ULL +
               static_cast<uint64_t>(ts.tv_nsec) / 1000000ULL;
    }
    return 0ULL;
}

static bool lh_str_contains_ci(const char *haystack, const char *needle) {
    if (!haystack || !needle || !needle[0]) return false;
    size_t nlen = strlen(needle);
    for (const char *p = haystack; *p != '\0'; ++p) {
        size_t i = 0;
        while (i < nlen && p[i] != '\0' &&
               tolower(static_cast<unsigned char>(p[i])) ==
               tolower(static_cast<unsigned char>(needle[i]))) {
            ++i;
        }
        if (i == nlen) return true;
    }
    return false;
}

static bool lh_streq_ci(const char *a, const char *b) {
    if (!a || !b) return false;
    while (*a && *b) {
        if (tolower(static_cast<unsigned char>(*a)) !=
            tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return (*a == '\0' && *b == '\0');
}

/* ============================================================================
 * Persistent Bridge State (Static, Main Thread Only)
 * ============================================================================ */

typedef struct {
    bool     initialized;
    bool     has_prev_frame;

    /* Rate-limiter monotonic timestamps (ms) */
    uint64_t last_acid_spray_ms;
    uint64_t last_leech_drain_ms;
    uint64_t last_leech_beam_ms;
    uint64_t last_bow_draw_ms;
    uint64_t last_portal_ms;
    uint64_t last_gravity_flip_ms;
    uint64_t last_wallwalk_ms;
    uint64_t last_shuttle_fire_ms;
    uint64_t last_shuttle_tractor_ms;
    uint64_t last_shuttle_impact_ms;
    uint64_t last_explosion_ms;
    uint64_t last_shake_ms;
    uint64_t last_jumppad_ms;
    uint64_t last_forcefield_ms;
    uint64_t last_landing_ms;
    uint64_t last_footstep_ms;
    uint64_t last_spirit_low_ms;
    uint64_t last_heal_source_ms;
    uint64_t last_spirit_body_hit_ms;
    uint64_t last_pickup_health_ms;
    uint64_t last_pickup_spirit_ms;
    uint64_t last_pickup_weapon_ms;
    uint64_t last_pickup_ammo_ms;

    /* Anti-Tetanus EMS pacing & Wave 6 sustained loops */
    uint64_t last_leech_lightning_ems_ms;
    uint64_t last_leech_sunbeam_ems_ms;
    uint32_t active_sustained_mask;
    uint64_t sustained_last_tick_ms[2];

    /* Heartbeat lub-dub state machine */
    uint64_t next_heartbeat_lub_ms;
    uint64_t pending_heartbeat_dub_ms;
    float    pending_heartbeat_dub_energy;
    bool     heartbeat_dub_pending;

    /* Tracked per-frame player telemetry (for edge detection & lh_status) */
    int      last_health;
    int      last_spirit_power;
    int      last_max_spirit;
    bool     last_spirit_walking;
    bool     last_death_walking;
    bool     last_in_vehicle;
    bool     last_wall_walking;
    bool     last_left_handed;
    bool     last_stabilised;
    LH_Prey_Vec3 prev_gravity_normal;
} LH_Prey_State;

enum {
    LH_PREY_SUST_LEECH_LIGHTNING = 1u << 0,
    LH_PREY_SUST_LEECH_SUNBEAM   = 1u << 1
};

static const uint64_t LH_PREY_EMS_PULSE_MIN_INTERVAL_MS = 285ULL;

static std::recursive_mutex g_lh_mutex;

static LH_Prey_State g_lh = {
    false, false,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0,
    0, 0, 0u, { 0, 0 },
    0, 0, 0.0f, false,
    100, 100, 100,
    false, false, false, false, false, false,
    { 0.0f, 0.0f, -1.0f }
};

static bool lh_rate_allow(uint64_t *last_ms, uint64_t now_ms, uint64_t min_interval_ms) {
    if (*last_ms != 0ULL && now_ms >= *last_ms && (now_ms - *last_ms) < min_interval_ms) {
        return false;
    }
    *last_ms = now_ms;
    return true;
}

static void lh_fill_packet(
    LH_EventPacket *pkt,
    uint8_t bus_id,
    uint8_t zone_hint,
    float x, float y, float z,
    float spread_radius,
    float energy,
    float attack_sharpness,
    float base_freq_hz,
    float freq_glide_hz,
    float decay_ms,
    uint8_t wave_shape,
    uint16_t flags,
    const char *effect_tag
) {
    memset(pkt, 0, sizeof(*pkt));
    pkt->target_display_time_ns       = 0ULL;
    pkt->sequence_id                  = 0u; /* Assigned atomically by lh_udp_send_batch */
    pkt->bus_id                       = bus_id;
    pkt->payload_type                 = static_cast<uint8_t>(LH_PAYLOAD_PARAMETRIC);
    pkt->zone_hint                    = zone_hint;
    pkt->reserved_byte                = 0u;
    pkt->flags                        = flags;
    pkt->reserved_flags               = 0u;
    pkt->entry_pos[0]                 = isfinite(x) ? x : 0.0f;
    pkt->entry_pos[1]                 = isfinite(y) ? y : 0.0f;
    pkt->entry_pos[2]                 = isfinite(z) ? z : 1.0f;
    pkt->spread_radius                = lh_clampf(spread_radius, 0.05f, 2.50f);
    pkt->payload.synth.energy         = lh_clampf(energy, 0.0f, 2.0f);
    pkt->payload.synth.attack_sharpness = lh_clampf(attack_sharpness, 0.0f, 1.0f);
    pkt->payload.synth.base_freq_hz   = lh_clampf(base_freq_hz, 5.0f, 500.0f);
    pkt->payload.synth.freq_glide_hz  = isfinite(freq_glide_hz) ? lh_clampf(freq_glide_hz, -400.0f, 400.0f) : 0.0f;
    pkt->payload.synth.decay_ms       = lh_clampf(decay_ms, 5.0f, 2000.0f);
    pkt->payload.synth.wave_shape     = wave_shape;
    pkt->payload.synth.effect_hash    = lh_fnv1a_hash(effect_tag);
}

#ifndef LH_STANDALONE_TEST
static void lh_sync_cvars(void);
#else
static void lh_sync_cvars(void) {}
#endif

static bool lh_emit_one(const LH_EventPacket *pkt) {
    lh_sync_cvars();
    return lh_udp_send(pkt);
}

static bool lh_emit_batch(const LH_EventPacket *pkts, size_t count) {
    lh_sync_cvars();
    return lh_udp_send_batch(pkts, count);
}

static const char *const k_prey_sustained_tags[2] = {
    "LeechLightning",
    "LeechSunbeam"
};

static void lh_mark_sustained_active(uint32_t bit, uint64_t now_ms) {
    g_lh.active_sustained_mask |= bit;
    for (int i = 0; i < 2; ++i) {
        if ((bit & (1u << i)) != 0u) {
            g_lh.sustained_last_tick_ms[i] = now_ms;
        }
    }
}

static bool lh_stop_sustained_mask(uint32_t stop_mask) {
    uint32_t to_stop = g_lh.active_sustained_mask & stop_mask;
    if (to_stop == 0u) {
        return false;
    }
    LH_EventPacket stops[2];
    size_t count = 0;
    for (int i = 0; i < 2; ++i) {
        uint32_t bit = (1u << i);
        if ((to_stop & bit) != 0u) {
            stops[count++] = lh_make_stop_by_hash(lh_fnv1a_hash(k_prey_sustained_tags[i]), true);
            g_lh.sustained_last_tick_ms[i] = 0ULL;
        }
    }
    g_lh.active_sustained_mask &= ~to_stop;
    return (count > 0) ? lh_udp_send_batch(stops, count) : false;
}

extern "C" bool LH_Prey_StopAllSustained(void) {
    return lh_stop_sustained_mask(0x03u);
}

extern "C" uint32_t LH_Prey_GetActiveSustainedMask(void) {
    return g_lh.active_sustained_mask;
}

/* ============================================================================
 * Lifecycle
 * ============================================================================ */

extern "C" void LH_Prey_ResetState(void) {
    bool was_init = g_lh.initialized;
    if (was_init && g_lh.active_sustained_mask != 0u) {
        (void)LH_Prey_StopAllSustained();
    }
    memset(&g_lh, 0, sizeof(g_lh));
    g_lh.initialized = was_init;
    g_lh.last_health = 100;
    g_lh.last_spirit_power = 100;
    g_lh.last_max_spirit = 100;
    g_lh.prev_gravity_normal.x = 0.0f;
    g_lh.prev_gravity_normal.y = 0.0f;
    g_lh.prev_gravity_normal.z = -1.0f;
}

extern "C" void LH_Prey_Init(void) {
    LH_Prey_ResetState();
#ifndef LH_STANDALONE_TEST
    const char *host = lh_host.GetString();
    int port = lh_port.GetInteger();
    if (!host || !host[0]) host = LH_UDP_DEFAULT_HOST;
    if (port < 1 || port > 65535) port = LH_UDP_DEFAULT_PORT;
    lh_udp_init(host, static_cast<uint16_t>(port));
    lh_udp_set_enabled(lh_enable.GetBool());
    lh_udp_set_intensity(lh_intensity.GetFloat());
    if (lh_enable.GetBool()) {
        (void)lh_udp_send_set_active_game("standalone-PreyVR");
    }
    LH_PREY_LOG("LibreHaptics ABI v1.1 initialized (%s:%d, enabled=%d, intensity=%.2f)",
                host, port, lh_enable.GetBool() ? 1 : 0, lh_intensity.GetFloat());
#else
    LH_UdpStats st;
    lh_udp_get_stats(&st);
    if (!st.socket_ready) {
        lh_udp_init(LH_UDP_DEFAULT_HOST, LH_UDP_DEFAULT_PORT);
    }
    (void)lh_udp_send_set_active_game("standalone-PreyVR");
#endif
    g_lh.initialized = true;
}

extern "C" void LH_Prey_Shutdown(void) {
    (void)LH_Prey_StopAllSustained();
    LH_Prey_ResetState();
    lh_udp_shutdown();
    g_lh.initialized = false;
}

/* ============================================================================
 * Variable-Gravity 3D TCS Projection (Prey Floor / Wall-Walk / Ceiling / Sphere)
 * ============================================================================ */

extern "C" LH_Prey_TcsHitPoint LH_Prey_ProjectWorldDelta(
    LH_Prey_Vec3 world_delta,
    LH_Prey_Vec3 view_forward,
    LH_Prey_Vec3 view_left,
    LH_Prey_Vec3 gravity_normal,
    bool has_exact_height,
    bool force_headshot
) {
    LH_Prey_TcsHitPoint out;
    out.x = 0.0f;
    out.y = 0.15f;
    out.z = 1.0f;
    out.zone_hint = static_cast<uint8_t>(LH_ZONE_TORSO);
    out.is_headshot = force_headshot;

    /* 1. Compute local torsoUp = -normalize(gravity_normal) (default +Z). */
    LH_Prey_Vec3 g_norm;
    LH_Prey_Vec3 torso_up;
    if (lh_normalize3(gravity_normal, &g_norm)) {
        torso_up = lh_scale3(g_norm, -1.0f);
    } else {
        torso_up.x = 0.0f;
        torso_up.y = 0.0f;
        torso_up.z = 1.0f;
    }

    /* 2. Build orthonormal local torso basis (torso_fwd, torso_right, torso_up).
     *    In idTech 4 normal gravity (torso_up = +Z, yaw=0 -> fwd=+X, left=+Y):
     *    Cross(torso_fwd, torso_up) = Cross(+X, +Z) = -Y (player's RIGHT). */
    LH_Prey_Vec3 torso_fwd;
    LH_Prey_Vec3 torso_right;
    bool basis_ok = false;

    if (lh_vec3_finite(view_forward)) {
        LH_Prey_Vec3 proj = lh_sub3(view_forward, lh_scale3(torso_up, lh_dot3(view_forward, torso_up)));
        if (lh_normalize3(proj, &torso_fwd)) {
            LH_Prey_Vec3 raw_right = lh_cross3(torso_fwd, torso_up);
            if (lh_normalize3(raw_right, &torso_right)) {
                basis_ok = true;
            }
        }
    }

    /* Fallback if looking directly along +/-torso_up: recover basis from view_left. */
    if (!basis_ok && lh_vec3_finite(view_left)) {
        LH_Prey_Vec3 proj_l = lh_sub3(view_left, lh_scale3(torso_up, lh_dot3(view_left, torso_up)));
        LH_Prey_Vec3 torso_left;
        if (lh_normalize3(proj_l, &torso_left)) {
            torso_right = lh_scale3(torso_left, -1.0f);
            LH_Prey_Vec3 raw_fwd = lh_cross3(torso_up, torso_right);
            if (lh_normalize3(raw_fwd, &torso_fwd)) {
                basis_ok = true;
            }
        }
    }

    /* Final deterministic orthogonal fallback if both view vectors were degenerate. */
    if (!basis_ok) {
        LH_Prey_Vec3 ref;
        if (fabsf(torso_up.x) < 0.9f) {
            ref.x = 1.0f; ref.y = 0.0f; ref.z = 0.0f;
        } else {
            ref.x = 0.0f; ref.y = 1.0f; ref.z = 0.0f;
        }
        LH_Prey_Vec3 proj = lh_sub3(ref, lh_scale3(torso_up, lh_dot3(ref, torso_up)));
        lh_normalize3(proj, &torso_fwd);
        lh_normalize3(lh_cross3(torso_fwd, torso_up), &torso_right);
    }

    /* 3. Validate delta; fallback safely to center-front torso (or head if headshot). */
    if (!lh_vec3_finite(world_delta) || lh_dot3(world_delta, world_delta) < 1e-8f) {
        if (force_headshot) {
            out.y = 1.35f;
            out.zone_hint = static_cast<uint8_t>(LH_ZONE_HEAD);
            out.is_headshot = true;
        }
        return out;
    }

    /* 4. Project world delta onto local torso frame. */
    float local_fwd   = lh_dot3(world_delta, torso_fwd);
    float local_right = lh_dot3(world_delta, torso_right);
    float local_up    = lh_dot3(world_delta, torso_up);

    float horiz_len = sqrtf(local_right * local_right + local_fwd * local_fwd);
    float ux = 0.0f;
    float uz = 1.0f;
    if (horiz_len > 1e-3f) {
        ux = local_right / horiz_len;
        uz = local_fwd / horiz_len;
    }

    /* Pure normalized unit torso cylinder (ux^2 + uz^2 == 1.0, no Z flattening). */
    out.x = lh_clampf(ux, -1.0f, 1.0f);
    out.z = lh_clampf(uz, -1.0f, 1.0f);

    /* 5. Vertical elevation & Headshot detection. */
    bool overhead_head = has_exact_height && (local_up > 20.0f) && (horiz_len < 24.0f);
    if (force_headshot || overhead_head) {
        out.y = 1.35f;
        out.zone_hint = static_cast<uint8_t>(LH_ZONE_HEAD);
        out.is_headshot = true;
    } else if (has_exact_height) {
        out.y = lh_clampf(0.15f + (local_up / 28.0f), -0.85f, 0.90f);
        out.zone_hint = static_cast<uint8_t>(LH_ZONE_TORSO);
        out.is_headshot = false;
    } else {
        /* Fallback unit-direction mode (local_up is in [-1, +1]). */
        out.y = lh_clampf(0.15f + (local_up * 0.55f), -0.75f, 0.85f);
        out.zone_hint = static_cast<uint8_t>(LH_ZONE_TORSO);
        out.is_headshot = false;
    }

    return out;
}

/* ============================================================================
 * Damage Classification & Synthesis (LH_BUS_CRITICAL_IMPACT)
 * ============================================================================ */

extern "C" LH_Prey_DamageKind LH_Prey_ClassifyDamageDef(
    const char *damage_def_name,
    bool dict_burn,
    bool dict_has_radius,
    bool attacker_is_world
) {
    if (damage_def_name && damage_def_name[0]) {
        if (lh_str_contains_ci(damage_def_name, "fall") ||
            lh_str_contains_ci(damage_def_name, "fellonto")) {
            return LH_PREY_DMG_FALL;
        }
        if (lh_str_contains_ci(damage_def_name, "acid") ||
            lh_str_contains_ci(damage_def_name, "sludge") ||
            lh_str_contains_ci(damage_def_name, "spit")) {
            return LH_PREY_DMG_ACID;
        }
        if (lh_str_contains_ci(damage_def_name, "freeze") ||
            lh_str_contains_ci(damage_def_name, "frost") ||
            lh_str_contains_ci(damage_def_name, "cryo") ||
            lh_str_contains_ci(damage_def_name, "ice")) {
            return LH_PREY_DMG_FREEZE;
        }
        if (lh_str_contains_ci(damage_def_name, "fire") ||
            lh_str_contains_ci(damage_def_name, "burn") ||
            lh_str_contains_ci(damage_def_name, "flame") ||
            lh_str_contains_ci(damage_def_name, "lava")) {
            return LH_PREY_DMG_FIRE;
        }
        if (lh_str_contains_ci(damage_def_name, "lightning") ||
            lh_str_contains_ci(damage_def_name, "shock") ||
            lh_str_contains_ci(damage_def_name, "elec") ||
            lh_str_contains_ci(damage_def_name, "tesla") ||
            lh_str_contains_ci(damage_def_name, "forcefield")) {
            return LH_PREY_DMG_LIGHTNING;
        }
        if (lh_str_contains_ci(damage_def_name, "splash") ||
            lh_str_contains_ci(damage_def_name, "explod") ||
            lh_str_contains_ci(damage_def_name, "explosion") ||
            lh_str_contains_ci(damage_def_name, "rocket") ||
            lh_str_contains_ci(damage_def_name, "grenade") ||
            lh_str_contains_ci(damage_def_name, "crawler") ||
            lh_str_contains_ci(damage_def_name, "mine") ||
            lh_str_contains_ci(damage_def_name, "blast")) {
            return LH_PREY_DMG_EXPLOSION;
        }
        if (lh_str_contains_ci(damage_def_name, "plasma")) {
            return LH_PREY_DMG_PLASMA;
        }
        if (lh_str_contains_ci(damage_def_name, "sunbeam") ||
            lh_str_contains_ci(damage_def_name, "rail") ||
            lh_str_contains_ci(damage_def_name, "beam") ||
            lh_str_contains_ci(damage_def_name, "energy") ||
            lh_str_contains_ci(damage_def_name, "laser") ||
            lh_str_contains_ci(damage_def_name, "spirit") ||
            lh_str_contains_ci(damage_def_name, "arrow") ||
            lh_str_contains_ci(damage_def_name, "wraith") ||
            lh_str_contains_ci(damage_def_name, "harvester")) {
            return LH_PREY_DMG_ENERGY;
        }
        if (lh_str_contains_ci(damage_def_name, "melee") ||
            lh_str_contains_ci(damage_def_name, "claw") ||
            lh_str_contains_ci(damage_def_name, "bite") ||
            lh_str_contains_ci(damage_def_name, "swipe") ||
            lh_str_contains_ci(damage_def_name, "wrench") ||
            lh_str_contains_ci(damage_def_name, "punch") ||
            lh_str_contains_ci(damage_def_name, "crush") ||
            lh_str_contains_ci(damage_def_name, "bonk") ||
            lh_str_contains_ci(damage_def_name, "collision")) {
            return LH_PREY_DMG_MELEE;
        }
        if (lh_str_contains_ci(damage_def_name, "rifle") ||
            lh_str_contains_ci(damage_def_name, "sniper")) {
            return LH_PREY_DMG_RIFLE;
        }
    }

    if (dict_burn) return LH_PREY_DMG_FIRE;
    if (dict_has_radius) return LH_PREY_DMG_EXPLOSION;
    if (attacker_is_world) return LH_PREY_DMG_MELEE;
    return LH_PREY_DMG_BULLET;
}

static LH_Prey_Vec3 lh_resolve_world_delta(
    const float source_pos[3],
    const float fallback_dir_to_player[3],
    const float player_chest_pos[3],
    bool *has_exact_height_inout
) {
    LH_Prey_Vec3 delta = { 0.0f, 0.0f, 0.0f };
    if (source_pos && player_chest_pos) {
        LH_Prey_Vec3 s = { source_pos[0], source_pos[1], source_pos[2] };
        LH_Prey_Vec3 p = { player_chest_pos[0], player_chest_pos[1], player_chest_pos[2] };
        if (lh_vec3_finite(s) && lh_vec3_finite(p)) {
            delta = lh_sub3(s, p);
            if (lh_dot3(delta, delta) > 1e-4f) {
                return delta;
            }
        }
    }
    if (fallback_dir_to_player) {
        /* idTech 4 damage dir points along attack travel (attacker -> player),
         * so the vector from player toward attacker is -fallback_dir_to_player. */
        LH_Prey_Vec3 f = {
            -fallback_dir_to_player[0],
            -fallback_dir_to_player[1],
            -fallback_dir_to_player[2]
        };
        if (lh_vec3_finite(f) && lh_dot3(f, f) > 1e-6f) {
            *has_exact_height_inout = false;
            return f;
        }
    }
    *has_exact_height_inout = false;
    return delta;
}

static void lh_compute_torso_basis(
    LH_Prey_Vec3 view_forward,
    LH_Prey_Vec3 view_left,
    LH_Prey_Vec3 gravity_normal,
    LH_Prey_Vec3 *out_fwd,
    LH_Prey_Vec3 *out_right,
    LH_Prey_Vec3 *out_up
) {
    LH_Prey_Vec3 g_norm;
    LH_Prey_Vec3 torso_up = { 0.0f, 0.0f, 1.0f };
    if (lh_normalize3(gravity_normal, &g_norm)) {
        torso_up = lh_scale3(g_norm, -1.0f);
    }

    LH_Prey_Vec3 torso_fwd = { 1.0f, 0.0f, 0.0f };
    LH_Prey_Vec3 torso_right = { 0.0f, -1.0f, 0.0f };
    bool basis_ok = false;

    if (lh_vec3_finite(view_forward)) {
        LH_Prey_Vec3 proj = lh_sub3(view_forward, lh_scale3(torso_up, lh_dot3(view_forward, torso_up)));
        if (lh_normalize3(proj, &torso_fwd)) {
            LH_Prey_Vec3 raw_right = lh_cross3(torso_fwd, torso_up);
            if (lh_normalize3(raw_right, &torso_right)) {
                basis_ok = true;
            }
        }
    }
    if (!basis_ok && lh_vec3_finite(view_left)) {
        LH_Prey_Vec3 proj_l = lh_sub3(view_left, lh_scale3(torso_up, lh_dot3(view_left, torso_up)));
        LH_Prey_Vec3 torso_left;
        if (lh_normalize3(proj_l, &torso_left)) {
            torso_right = lh_scale3(torso_left, -1.0f);
            LH_Prey_Vec3 raw_fwd = lh_cross3(torso_up, torso_right);
            if (lh_normalize3(raw_fwd, &torso_fwd)) {
                basis_ok = true;
            }
        }
    }
    if (!basis_ok) {
        LH_Prey_Vec3 ref = (fabsf(torso_up.x) < 0.9f)
            ? LH_Prey_Vec3{ 1.0f, 0.0f, 0.0f }
            : LH_Prey_Vec3{ 0.0f, 1.0f, 0.0f };
        LH_Prey_Vec3 proj = lh_sub3(ref, lh_scale3(torso_up, lh_dot3(ref, torso_up)));
        lh_normalize3(proj, &torso_fwd);
        lh_normalize3(lh_cross3(torso_fwd, torso_up), &torso_right);
    }
    *out_fwd = torso_fwd;
    *out_right = torso_right;
    *out_up = torso_up;
}

extern "C" bool LH_Prey_ProcessDamage(
    int damage_amount,
    LH_Prey_DamageKind kind,
    bool is_headshot_location,
    const float source_pos[3],
    const float fallback_dir_to_player[3],
    const float player_chest_pos[3],
    const float view_forward[3],
    const float view_left[3],
    const float gravity_normal[3],
    bool has_exact_source_height
) {
    if (damage_amount <= 0) return false;

    float severity = lh_clampf(0.35f + static_cast<float>(damage_amount) / 42.0f, 0.35f, 1.32f);

    /* Fall damage: bilateral feet impact (Y = -1.25) + waist shockwave. */
    if (kind == LH_PREY_DMG_FALL) {
        LH_EventPacket batch[2];
        lh_fill_packet(&batch[0], LH_BUS_CRITICAL_IMPACT, LH_ZONE_FEET,
                       0.0f, -1.25f, 0.20f, 0.70f,
                       lh_clampf(0.46f + severity * 0.45f, 0.46f, 1.25f),
                       0.85f, 76.0f, -44.0f, 190.0f, LH_WAVE_IMPULSE,
                       static_cast<uint16_t>(LH_FLAG_SUPPRESS_EMS) |
                       (damage_amount >= 40 ? static_cast<uint16_t>(LH_FLAG_BYPASS_LIMITER) : 0u), "DamageFall");
        lh_fill_packet(&batch[1], LH_BUS_CRITICAL_IMPACT, LH_ZONE_TORSO,
                       0.0f, -0.60f, 0.0f, 0.75f,
                       lh_clampf(0.35f + severity * 0.38f, 0.35f, 1.00f),
                       0.70f, 60.0f, -32.0f, 165.0f, LH_WAVE_SINE,
                       LH_FLAG_SUPPRESS_EMS, "DamageFall");
        return lh_emit_batch(batch, 2);
    }

    if (kind == LH_PREY_DMG_BODY_IN_SPIRIT) {
        return LH_Prey_ProcessBodyInSpiritDamage(
            damage_amount, source_pos, fallback_dir_to_player,
            player_chest_pos, view_forward, view_left, gravity_normal,
            has_exact_source_height
        );
    }

    LH_Prey_Vec3 vfwd  = view_forward   ? LH_Prey_Vec3{ view_forward[0],   view_forward[1],   view_forward[2]   } : LH_Prey_Vec3{ 1.0f, 0.0f, 0.0f };
    LH_Prey_Vec3 vleft = view_left      ? LH_Prey_Vec3{ view_left[0],      view_left[1],      view_left[2]      } : LH_Prey_Vec3{ 0.0f, 1.0f, 0.0f };
    LH_Prey_Vec3 gnorm = gravity_normal ? LH_Prey_Vec3{ gravity_normal[0], gravity_normal[1], gravity_normal[2] } : LH_Prey_Vec3{ 0.0f, 0.0f, -1.0f };

    bool exact_h = has_exact_source_height;
    LH_Prey_Vec3 delta = lh_resolve_world_delta(source_pos, fallback_dir_to_player, player_chest_pos, &exact_h);

    bool allow_headshot = (kind != LH_PREY_DMG_EXPLOSION &&
                           kind != LH_PREY_DMG_FIRE &&
                           kind != LH_PREY_DMG_ACID &&
                           kind != LH_PREY_DMG_FREEZE);
    LH_Prey_TcsHitPoint hit = LH_Prey_ProjectWorldDelta(
        delta, vfwd, vleft, gnorm, exact_h, allow_headshot && is_headshot_location
    );
    if (!allow_headshot && (hit.is_headshot || hit.zone_hint == static_cast<uint8_t>(LH_ZONE_HEAD))) {
        hit.is_headshot = false;
        hit.zone_hint = static_cast<uint8_t>(LH_ZONE_TORSO);
        hit.y = lh_clampf(hit.y, -0.85f, 0.80f);
    }

    const char *tag   = "DamageBullet";
    float radius      = 0.38f;
    float sharpness   = 0.92f;
    float base_hz     = 175.0f;
    float glide_hz    = -105.0f;
    float decay_ms    = 115.0f;
    uint8_t wave      = static_cast<uint8_t>(LH_WAVE_IMPULSE);
    uint16_t flags    = static_cast<uint16_t>(LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS);

    switch (kind) {
        case LH_PREY_DMG_RIFLE:
            tag = "DamageRifle";
            radius = 0.36f; sharpness = 0.96f;
            base_hz = 195.0f; glide_hz = -120.0f; decay_ms = 115.0f;
            wave = static_cast<uint8_t>(LH_WAVE_IMPULSE);
            flags = static_cast<uint16_t>(LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_MELEE:
            tag = "DamageMelee";
            radius = 0.60f; sharpness = 0.78f;
            base_hz = 125.0f; glide_hz = -82.0f; decay_ms = 175.0f;
            wave = static_cast<uint8_t>(LH_WAVE_NOISE);
            flags = static_cast<uint16_t>(LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_PLASMA:
            tag = "DamagePlasma";
            radius = 0.52f; sharpness = 0.84f;
            base_hz = 180.0f; glide_hz = -125.0f; decay_ms = 155.0f;
            wave = static_cast<uint8_t>(LH_WAVE_SQUARE);
            flags = static_cast<uint16_t>(LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_ENERGY:
            tag = "DamageEnergy";
            radius = 0.48f; sharpness = 0.88f;
            base_hz = 210.0f; glide_hz = -125.0f; decay_ms = 140.0f;
            wave = static_cast<uint8_t>(LH_WAVE_SQUARE);
            flags = static_cast<uint16_t>(LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_LIGHTNING:
            tag = "DamageLightning";
            radius = 0.56f; sharpness = 0.95f;
            base_hz = 245.0f; glide_hz = -110.0f; decay_ms = 150.0f;
            wave = static_cast<uint8_t>(LH_WAVE_SQUARE);
            flags = static_cast<uint16_t>(LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_ACID:
            tag = "DamageAcid";
            radius = 0.68f; sharpness = 0.45f;
            base_hz = 148.0f; glide_hz = -52.0f; decay_ms = 215.0f;
            wave = static_cast<uint8_t>(LH_WAVE_NOISE);
            flags = static_cast<uint16_t>(LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_FIRE:
            tag = "DamageFire";
            radius = 0.72f; sharpness = 0.42f;
            base_hz = 120.0f; glide_hz = -55.0f; decay_ms = 225.0f;
            wave = static_cast<uint8_t>(LH_WAVE_NOISE);
            flags = static_cast<uint16_t>(LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_FREEZE:
            tag = "DamageFreeze";
            radius = 0.64f; sharpness = 0.55f;
            base_hz = 235.0f; glide_hz = -60.0f; decay_ms = 215.0f;
            wave = static_cast<uint8_t>(LH_WAVE_TRIANGLE);
            flags = static_cast<uint16_t>(LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_EXPLOSION:
            tag = "DamageExplosion";
            radius = 1.05f; sharpness = 0.68f;
            base_hz = 75.0f; glide_hz = -48.0f; decay_ms = 285.0f;
            wave = static_cast<uint8_t>(LH_WAVE_NOISE);
            flags = static_cast<uint16_t>(LH_FLAG_BYPASS_LIMITER | LH_FLAG_SUPPRESS_EMS);
            break;
        case LH_PREY_DMG_BULLET:
        default:
            tag = "DamageBullet";
            radius = 0.38f; sharpness = 0.92f;
            base_hz = 175.0f; glide_hz = -105.0f; decay_ms = 112.0f;
            wave = static_cast<uint8_t>(LH_WAVE_IMPULSE);
            flags = static_cast<uint16_t>(LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS);
            break;
    }

    if (damage_amount >= 45) {
        flags |= static_cast<uint16_t>(LH_FLAG_BYPASS_LIMITER);
    }

    if (hit.is_headshot) {
        flags |= static_cast<uint16_t>(LH_FLAG_HEADSHOT | LH_FLAG_BYPASS_LIMITER);
        radius = 0.46f;
        severity = lh_clampf(severity + 0.16f, 0.55f, 1.38f);
    }

    /* Heavy piercing Rifle / Sniper hit on torso uses ABI v1.1 C.2 Trajectory */
    bool emit_c2 = (
        kind == LH_PREY_DMG_RIFLE &&
        !hit.is_headshot &&
        hit.zone_hint == static_cast<uint8_t>(LH_ZONE_TORSO) &&
        damage_amount >= 45 &&
        lh_dot3(delta, delta) > 1e-4f
    );

    if (emit_c2) {
        LH_Prey_Vec3 tfwd, tright, tup;
        lh_compute_torso_basis(vfwd, vleft, gnorm, &tfwd, &tright, &tup);
        LH_Prey_Vec3 travel = lh_scale3(delta, -1.0f);
        float exit_x = lh_dot3(travel, tright);
        float exit_y = lh_dot3(travel, tup);
        float exit_z = lh_dot3(travel, tfwd);
        float depth  = lh_clampf(0.50f + static_cast<float>(damage_amount - 45) / 70.0f, 0.55f, 0.98f);
        float exit_e = lh_clampf(severity * 0.85f, 0.50f, 1.32f);

        LH_EventPacket c2 = lh_make_penetration_packet(
            hit.x, hit.y, hit.z,
            exit_x, exit_y, exit_z,
            depth, exit_e, 0.16f,
            LH_BUS_CRITICAL_IMPACT, LH_ZONE_TORSO,
            static_cast<uint16_t>(flags & ~static_cast<uint16_t>(LH_FLAG_HEADSHOT))
        );
        return lh_emit_one(&c2);
    }

    if (hit.is_headshot) {
        LH_EventPacket batch[2];
        lh_fill_packet(&batch[0], LH_BUS_CRITICAL_IMPACT, hit.zone_hint,
                       hit.x, hit.y, hit.z, radius,
                       severity, sharpness, base_hz, glide_hz, decay_ms,
                       wave, flags, tag);
        lh_fill_packet(&batch[1], LH_BUS_CRITICAL_IMPACT, LH_ZONE_TORSO,
                       lh_clampf(hit.x * 0.65f, -0.55f, 0.55f),
                       0.60f,
                       (hit.z >= 0.0f) ? 0.92f : -0.92f,
                       0.48f,
                       lh_clampf(severity * 0.58f, 0.35f, 0.85f),
                       0.78f, 115.0f, -45.0f, 105.0f,
                       LH_WAVE_TRIANGLE,
                       static_cast<uint16_t>(LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS),
                       tag);
        return lh_emit_batch(batch, 2);
    }

    /* Strictly 1 packet for non-headshot directional torso impacts on pure unit cylinder. */
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_CRITICAL_IMPACT, hit.zone_hint,
                   hit.x, hit.y, hit.z, radius,
                   severity, sharpness, base_hz, glide_hz, decay_ms,
                   wave, flags, tag);
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessBodyInSpiritDamage(
    int damage_amount,
    const float source_pos[3],
    const float fallback_dir_to_player[3],
    const float body_chest_pos[3],
    const float body_forward[3],
    const float body_left[3],
    const float gravity_normal[3],
    bool has_exact_source_height
) {
    float sev = lh_clampf(0.62f + static_cast<float>(damage_amount) / 40.0f, 0.62f, 1.32f);
    LH_Prey_Vec3 vfwd  = body_forward   ? LH_Prey_Vec3{ body_forward[0],   body_forward[1],   body_forward[2]   } : LH_Prey_Vec3{ 1.0f, 0.0f, 0.0f };
    LH_Prey_Vec3 vleft = body_left      ? LH_Prey_Vec3{ body_left[0],      body_left[1],      body_left[2]      } : LH_Prey_Vec3{ 0.0f, 1.0f, 0.0f };
    LH_Prey_Vec3 gnorm = gravity_normal ? LH_Prey_Vec3{ gravity_normal[0], gravity_normal[1], gravity_normal[2] } : LH_Prey_Vec3{ 0.0f, 0.0f, -1.0f };

    bool exact_h = has_exact_source_height;
    LH_Prey_Vec3 delta = lh_resolve_world_delta(source_pos, fallback_dir_to_player, body_chest_pos, &exact_h);
    LH_Prey_TcsHitPoint hit = LH_Prey_ProjectWorldDelta(delta, vfwd, vleft, gnorm, exact_h, false);

    /* Distinct torso urgent warning (SUPPRESS_EMS on torso): physical body struck while Spirit Walking. */
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_CRITICAL_IMPACT, LH_ZONE_TORSO,
                   hit.x, hit.y, hit.z, 0.95f,
                   sev, 0.88f, 195.0f, -110.0f, 200.0f, LH_WAVE_SQUARE,
                   static_cast<uint16_t>(LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS),
                   "DamageBodyInSpirit");
    g_lh.last_spirit_body_hit_ms = lh_prey_now_ms();
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessPlayerDeath(void) {
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_CRITICAL_IMPACT, LH_ZONE_TORSO,
                   0.0f, 0.25f, 0.0f, 1.35f,
                   1.25f, 0.60f, 68.0f, -46.0f, 520.0f, LH_WAVE_NOISE,
                   LH_FLAG_BYPASS_LIMITER | LH_FLAG_SUPPRESS_EMS,
                   "PlayerDeath");
    bool ok = lh_emit_one(&pkt);
    (void)LH_Prey_StopAllSustained();
    return ok;
}

/* ============================================================================
 * Prey Arsenal Synthesis (LH_BUS_WEAPON_RECOIL / LH_BUS_UI_FEEDBACK)
 * ============================================================================ */

static uint8_t lh_arm_zone(bool is_left) {
    return static_cast<uint8_t>(is_left ? LH_ZONE_ARM_LEFT : LH_ZONE_ARM_RIGHT);
}

static float lh_arm_x(bool is_left) {
    return is_left ? -1.40f : 1.40f;
}

static float lh_shoulder_x(bool is_left) {
    return is_left ? -0.55f : 0.55f;
}

extern "C" bool LH_Prey_ProcessWeaponFire(
    LH_Prey_WeaponId weapon,
    bool is_left_hand,
    bool is_stabilised,
    float power_scale
) {
    uint64_t now = lh_prey_now_ms();
    float scale = lh_clampf(power_scale, 0.35f, 1.40f);
    uint8_t dom_zone = lh_arm_zone(is_left_hand);
    uint8_t off_zone = lh_arm_zone(!is_left_hand);
    float dom_x = lh_arm_x(is_left_hand);
    float off_x = lh_arm_x(!is_left_hand);
    float sh_x  = lh_shoulder_x(is_left_hand);

    LH_EventPacket batch[5];
    size_t count = 0;

    switch (weapon) {
        case LH_PREY_WEAP_WRENCH:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.30f,
                           0.38f * scale, 0.55f, 95.0f, -40.0f, 70.0f, LH_WAVE_TRIANGLE,
                           LH_FLAG_SUPPRESS_EMS, "WrenchSwing");
            count = 1;
            break;

        case LH_PREY_WEAP_RIFLE:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.34f,
                           0.68f * scale, 0.90f, 165.0f, -97.0f, 68.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "Rifle");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.48f,
                           (is_stabilised ? 0.52f : 0.30f) * scale, 0.78f, 115.0f, -67.0f, 88.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "Rifle");
            count = 2;
            if (is_stabilised) {
                lh_fill_packet(&batch[2], LH_BUS_WEAPON_RECOIL, off_zone,
                               off_x, 0.35f, 0.25f, 0.30f,
                               0.38f * scale, 0.82f, 148.0f, -84.0f, 62.0f, LH_WAVE_IMPULSE,
                               LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "Rifle");
                count = 3;
            }
            break;

        case LH_PREY_WEAP_RIFLE_SNIPER:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.42f,
                           1.08f * scale, 0.98f, 192.0f, -148.0f, 125.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "RifleSniper");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.95f,
                           (is_stabilised ? 1.02f : 0.78f) * scale, 0.92f, 130.0f, -96.0f, 155.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "RifleSniper");
            count = 2;
            if (is_stabilised) {
                lh_fill_packet(&batch[2], LH_BUS_WEAPON_RECOIL, off_zone,
                               off_x, 0.35f, 0.25f, 0.36f,
                               0.68f * scale, 0.88f, 165.0f, -120.0f, 110.0f, LH_WAVE_IMPULSE,
                               LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "RifleSniper");
                count = 3;
            }
            break;

        case LH_PREY_WEAP_CRAWLER_THROW:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.34f,
                           0.55f * scale, 0.65f, 110.0f, -58.0f, 88.0f, LH_WAVE_TRIANGLE,
                           LH_FLAG_SUPPRESS_EMS, "CrawlerThrow");
            count = 1;
            break;

        case LH_PREY_WEAP_AUTOCANNON:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.40f,
                           0.82f * scale, 0.92f, 145.0f, -92.0f, 64.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "AutoCannon");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.62f,
                           (is_stabilised ? 0.68f : 0.50f) * scale, 0.84f, 98.0f, -60.0f, 88.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "AutoCannon");
            count = 2;
            if (is_stabilised) {
                lh_fill_packet(&batch[2], LH_BUS_WEAPON_RECOIL, off_zone,
                               off_x, 0.35f, 0.25f, 0.36f,
                               0.56f * scale, 0.85f, 130.0f, -82.0f, 60.0f, LH_WAVE_IMPULSE,
                               LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "AutoCannon");
                count = 3;
            }
            break;

        case LH_PREY_WEAP_AUTOCANNON_GRENADE:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.50f,
                           1.02f * scale, 0.78f, 82.0f, -54.0f, 165.0f, LH_WAVE_SINE,
                           LH_FLAG_SUPPRESS_EMS, "AutoCannonGrenade");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.64f,
                           (is_stabilised ? 0.98f : 0.76f) * scale, 0.72f, 68.0f, -44.0f, 195.0f, LH_WAVE_SINE,
                           LH_FLAG_SUPPRESS_EMS, "AutoCannonGrenade");
            count = 2;
            if (is_stabilised) {
                lh_fill_packet(&batch[2], LH_BUS_WEAPON_RECOIL, off_zone,
                               off_x, 0.35f, 0.25f, 0.42f,
                               0.68f * scale, 0.72f, 78.0f, -48.0f, 145.0f, LH_WAVE_SINE,
                               LH_FLAG_SUPPRESS_EMS, "AutoCannonGrenade");
                count = 3;
            }
            break;

        case LH_PREY_WEAP_ACID_SPRAYER:
            if (!lh_rate_allow(&g_lh.last_acid_spray_ms, now, 85ULL)) {
                return false;
            }
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.38f,
                           0.60f * scale, 0.52f, 136.0f, -54.0f, 84.0f, LH_WAVE_NOISE,
                           LH_FLAG_SUPPRESS_EMS, "AcidSprayer");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.42f,
                           (is_stabilised ? 0.42f : 0.26f) * scale, 0.46f, 96.0f, -38.0f, 88.0f, LH_WAVE_NOISE,
                           LH_FLAG_SUPPRESS_EMS, "AcidSprayer");
            count = 2;
            break;

        case LH_PREY_WEAP_ACID_BOMB:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.48f,
                           0.98f * scale, 0.76f, 96.0f, -62.0f, 155.0f, LH_WAVE_NOISE,
                           LH_FLAG_SUPPRESS_EMS, "AcidBomb");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.60f,
                           (is_stabilised ? 0.92f : 0.72f) * scale, 0.70f, 74.0f, -46.0f, 180.0f, LH_WAVE_SINE,
                           LH_FLAG_SUPPRESS_EMS, "AcidBomb");
            count = 2;
            if (is_stabilised) {
                lh_fill_packet(&batch[2], LH_BUS_WEAPON_RECOIL, off_zone,
                               off_x, 0.35f, 0.25f, 0.40f,
                               0.60f * scale, 0.68f, 88.0f, -52.0f, 135.0f, LH_WAVE_NOISE,
                               LH_FLAG_SUPPRESS_EMS, "AcidBomb");
                count = 3;
            }
            break;

        case LH_PREY_WEAP_LEECH_PLASMA:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.38f,
                           0.78f * scale, 0.88f, 178.0f, -116.0f, 84.0f, LH_WAVE_SQUARE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "LeechPlasma");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.48f,
                           (is_stabilised ? 0.54f : 0.36f) * scale, 0.78f, 128.0f, -76.0f, 92.0f, LH_WAVE_SQUARE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "LeechPlasma");
            count = 2;
            break;

        case LH_PREY_WEAP_LEECH_FREEZE:
            if (!lh_rate_allow(&g_lh.last_leech_beam_ms, now, 80ULL)) {
                return false;
            }
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.36f,
                           0.56f * scale, 0.42f, 228.0f, -62.0f, 92.0f, LH_WAVE_TRIANGLE,
                           LH_FLAG_SUPPRESS_EMS, "LeechFreeze");
            count = 1;
            if (is_stabilised) {
                lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, off_zone,
                               off_x, 0.35f, 0.25f, 0.32f,
                               0.38f * scale, 0.40f, 212.0f, -55.0f, 88.0f, LH_WAVE_TRIANGLE,
                               LH_FLAG_SUPPRESS_EMS, "LeechFreeze");
                count = 2;
            }
            break;

        case LH_PREY_WEAP_LEECH_LIGHTNING: {
            if (!lh_rate_allow(&g_lh.last_leech_beam_ms, now, 45ULL)) {
                return false;
            }
            if ((g_lh.active_sustained_mask & LH_PREY_SUST_LEECH_SUNBEAM) != 0u) {
                (void)lh_stop_sustained_mask(LH_PREY_SUST_LEECH_SUNBEAM);
            }
            bool emit_ems = (g_lh.last_leech_lightning_ems_ms == 0ULL) ||
                            (now - g_lh.last_leech_lightning_ems_ms >= LH_PREY_EMS_PULSE_MIN_INTERVAL_MS);
            if (emit_ems) {
                g_lh.last_leech_lightning_ems_ms = now;
            }
            const uint16_t vibro_sust_flags = static_cast<uint16_t>(
                LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS | LH_FLAG_REPLACE_BY_HASH | LH_FLAG_SUSTAINED
            );
            lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.40f,
                           0.88f * scale, 0.96f, 255.0f, -115.0f, 110.0f, LH_WAVE_SQUARE,
                           vibro_sust_flags, "LeechLightning");
            lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.46f,
                           (is_stabilised ? 0.64f : 0.45f) * scale, 0.90f, 220.0f, -105.0f, 115.0f, LH_WAVE_SQUARE,
                           vibro_sust_flags, "LeechLightning");
            if (emit_ems) {
                lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, dom_zone,
                               dom_x, 0.35f, 0.25f, 0.40f,
                               0.86f * scale, 0.98f, 260.0f, -115.0f, 55.0f, LH_WAVE_SQUARE,
                               LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS | LH_FLAG_SUPPRESS_VIBRO,
                               "LeechLightning");
            }
            lh_mark_sustained_active(LH_PREY_SUST_LEECH_LIGHTNING, now);
            break;
        }

        case LH_PREY_WEAP_LEECH_SUNBEAM: {
            if (!lh_rate_allow(&g_lh.last_leech_beam_ms, now, 45ULL)) {
                return false;
            }
            if ((g_lh.active_sustained_mask & LH_PREY_SUST_LEECH_LIGHTNING) != 0u) {
                (void)lh_stop_sustained_mask(LH_PREY_SUST_LEECH_LIGHTNING);
            }
            bool emit_ems = (g_lh.last_leech_sunbeam_ems_ms == 0ULL) ||
                            (now - g_lh.last_leech_sunbeam_ems_ms >= LH_PREY_EMS_PULSE_MIN_INTERVAL_MS);
            if (emit_ems) {
                g_lh.last_leech_sunbeam_ems_ms = now;
            }
            const uint16_t vibro_sust_flags = static_cast<uint16_t>(
                LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS | LH_FLAG_REPLACE_BY_HASH | LH_FLAG_SUSTAINED
            );
            lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.48f,
                           1.04f * scale, 0.88f, 165.0f, -112.0f, 120.0f, LH_WAVE_SQUARE,
                           vibro_sust_flags, "LeechSunbeam");
            lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.72f,
                           (is_stabilised ? 0.96f : 0.76f) * scale, 0.82f, 115.0f, -78.0f, 135.0f, LH_WAVE_SINE,
                           vibro_sust_flags, "LeechSunbeam");
            if (is_stabilised) {
                lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, off_zone,
                               off_x, 0.35f, 0.25f, 0.40f,
                               0.70f * scale, 0.82f, 145.0f, -96.0f, 115.0f, LH_WAVE_SQUARE,
                               vibro_sust_flags, "LeechSunbeam");
            }
            if (emit_ems) {
                const uint16_t ems_pulse_flags = static_cast<uint16_t>(
                    LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS | LH_FLAG_SUPPRESS_VIBRO
                );
                lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, dom_zone,
                               dom_x, 0.35f, 0.25f, 0.48f,
                               0.92f * scale, 0.90f, 170.0f, -112.0f, 55.0f, LH_WAVE_SQUARE,
                               ems_pulse_flags, "LeechSunbeam");
                if (is_stabilised) {
                    lh_fill_packet(&batch[count++], LH_BUS_WEAPON_RECOIL, off_zone,
                                   off_x, 0.35f, 0.25f, 0.40f,
                                   0.66f * scale, 0.84f, 150.0f, -96.0f, 55.0f, LH_WAVE_SQUARE,
                                   ems_pulse_flags, "LeechSunbeam");
                }
            }
            lh_mark_sustained_active(LH_PREY_SUST_LEECH_SUNBEAM, now);
            break;
        }

        case LH_PREY_WEAP_HIDER:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.42f,
                           0.85f * scale, 0.86f, 150.0f, -95.0f, 105.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "HiderWeapon");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.56f,
                           (is_stabilised ? 0.66f : 0.48f) * scale, 0.78f, 105.0f, -65.0f, 115.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "HiderWeapon");
            count = 2;
            break;

        case LH_PREY_WEAP_SPIRIT_BOW:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                           dom_x, 0.35f, 0.25f, 0.36f,
                           0.76f * scale, 0.92f, 198.0f, -106.0f, 86.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "SpiritBowFire");
            lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                           sh_x, 0.55f, 0.90f, 0.44f,
                           0.44f * scale, 0.80f, 155.0f, -78.0f, 92.0f, LH_WAVE_TRIANGLE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "SpiritBowFire");
            count = 2;
            break;

        case LH_PREY_WEAP_UNKNOWN:
        default:
            return false;
    }

    return lh_emit_batch(batch, count);
}

extern "C" bool LH_Prey_ProcessWrenchHit(bool is_left_hand, bool hit_flesh) {
    uint8_t dom_zone = lh_arm_zone(is_left_hand);
    float dom_x = lh_arm_x(is_left_hand);
    float sh_x  = lh_shoulder_x(is_left_hand);

    if (hit_flesh) {
        LH_EventPacket batch[2];
        lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, dom_zone,
                       dom_x, 0.35f, 0.25f, 0.44f,
                       0.94f, 0.90f, 130.0f, -88.0f, 115.0f, LH_WAVE_IMPULSE,
                       LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "WrenchHitFlesh");
        lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                       sh_x, 0.55f, 0.90f, 0.46f,
                       0.56f, 0.78f, 92.0f, -58.0f, 110.0f, LH_WAVE_TRIANGLE,
                       LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "WrenchHitFlesh");
        return lh_emit_batch(batch, 2);
    }

    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_WEAPON_RECOIL, dom_zone,
                   dom_x, 0.35f, 0.25f, 0.40f,
                   0.96f, 0.98f, 248.0f, -138.0f, 92.0f, LH_WAVE_IMPULSE,
                   LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "WrenchHitMetal");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessLeechDrain(bool is_left_hand, float progress_norm) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_leech_drain_ms, now, 105ULL)) {
        return false;
    }
    float p = lh_clampf(progress_norm, 0.0f, 1.0f);
    uint8_t dom_zone = lh_arm_zone(is_left_hand);
    float dom_x = lh_arm_x(is_left_hand);

    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_WEAPON_RECOIL, dom_zone,
                   dom_x, 0.35f, 0.25f, 0.36f,
                   0.34f + p * 0.52f,
                   0.40f + p * 0.35f,
                   95.0f + p * 105.0f,
                   30.0f + p * 25.0f,
                   98.0f, LH_WAVE_TRIANGLE,
                   LH_FLAG_SUPPRESS_EMS, "LeechDrain");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessSpiritBowDraw(bool is_left_hand, float draw_norm) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_bow_draw_ms, now, 110ULL)) {
        return false;
    }
    float d = lh_clampf(draw_norm, 0.0f, 1.0f);
    LH_EventPacket batch[2];
    lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, lh_arm_zone(is_left_hand),
                   lh_arm_x(is_left_hand), 0.35f, 0.25f, 0.32f,
                   0.28f + d * 0.38f, 0.35f,
                   115.0f + d * 65.0f, 30.0f, 95.0f, LH_WAVE_TRIANGLE,
                   LH_FLAG_SUPPRESS_EMS, "SpiritBowDraw");
    lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, lh_arm_zone(!is_left_hand),
                   lh_arm_x(!is_left_hand), 0.35f, 0.25f, 0.30f,
                   0.22f + d * 0.32f, 0.32f,
                   105.0f + d * 55.0f, 25.0f, 95.0f, LH_WAVE_TRIANGLE,
                   LH_FLAG_SUPPRESS_EMS, "SpiritBowDraw");
    return lh_emit_batch(batch, 2);
}

extern "C" bool LH_Prey_ProcessWeaponAction(
    LH_Prey_WeaponAction action,
    bool is_left_hand,
    bool is_stabilised
) {
    LH_EventPacket batch[2];
    switch (action) {
        case LH_PREY_WACT_LIGHTER_OPEN:
            /* Zippo lighter is held in off-hand. */
            lh_fill_packet(&batch[0], LH_BUS_UI_FEEDBACK, lh_arm_zone(!is_left_hand),
                           lh_arm_x(!is_left_hand), 0.35f, 0.25f, 0.24f,
                           0.40f, 0.92f, 230.0f, -80.0f, 38.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "LighterOpen");
            return lh_emit_one(&batch[0]);

        case LH_PREY_WACT_LIGHTER_CLOSE:
            lh_fill_packet(&batch[0], LH_BUS_UI_FEEDBACK, lh_arm_zone(!is_left_hand),
                           lh_arm_x(!is_left_hand), 0.35f, 0.25f, 0.24f,
                           0.36f, 0.90f, 175.0f, -80.0f, 36.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "LighterClose");
            return lh_emit_one(&batch[0]);

        case LH_PREY_WACT_CRAWLER_PRIME:
            lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, lh_arm_zone(is_left_hand),
                           lh_arm_x(is_left_hand), 0.35f, 0.25f, 0.34f,
                           0.68f, 0.94f, 205.0f, -118.0f, 65.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "CrawlerPrime");
            return lh_emit_one(&batch[0]);

        case LH_PREY_WACT_RELOAD:
            (void)LH_Prey_StopAllSustained();
            lh_fill_packet(&batch[0], LH_BUS_UI_FEEDBACK, lh_arm_zone(is_left_hand),
                           lh_arm_x(is_left_hand), 0.35f, 0.25f, 0.30f,
                           0.44f, 0.72f, 135.0f, -50.0f, 68.0f, LH_WAVE_TRIANGLE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "WeaponReload");
            if (is_stabilised) {
                lh_fill_packet(&batch[1], LH_BUS_UI_FEEDBACK, lh_arm_zone(!is_left_hand),
                               lh_arm_x(!is_left_hand), 0.35f, 0.25f, 0.26f,
                               0.32f, 0.68f, 150.0f, -40.0f, 60.0f, LH_WAVE_TRIANGLE,
                               LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "WeaponReload");
                return lh_emit_batch(batch, 2);
            }
            return lh_emit_one(&batch[0]);

        case LH_PREY_WACT_SWITCH:
            (void)LH_Prey_StopAllSustained();
            lh_fill_packet(&batch[0], LH_BUS_UI_FEEDBACK, lh_arm_zone(is_left_hand),
                           lh_arm_x(is_left_hand), 0.35f, 0.25f, 0.26f,
                           0.30f, 0.85f, 160.0f, -40.0f, 40.0f, LH_WAVE_IMPULSE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "WeaponSwitch");
            if (is_stabilised) {
                lh_fill_packet(&batch[1], LH_BUS_UI_FEEDBACK, LH_ZONE_TORSO,
                               lh_shoulder_x(is_left_hand), 0.55f, 0.90f, 0.32f,
                               0.22f, 0.72f, 125.0f, -30.0f, 48.0f, LH_WAVE_TRIANGLE,
                               LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "WeaponSwitch");
                return lh_emit_batch(batch, 2);
            }
            return lh_emit_one(&batch[0]);

        default:
            return false;
    }
}

/* ============================================================================
 * Prey Mechanics: Spirit Walk, Deathwalk, Portals, Gravity, Shuttle, Turrets
 * ============================================================================ */

extern "C" bool LH_Prey_ProcessSpiritWalkEnter(void) {
    /* Ethereal separation wave expanding out symmetrically through front and back chest. */
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, 0.28f, 0.0f, 1.20f,
                   0.74f, 0.35f, 145.0f, 75.0f, 280.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "SpiritWalkEnter");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessSpiritWalkExit(void) {
    /* Re-converging snap-back impulse back into physical chest (symmetric Z = 0.0f). */
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, 0.22f, 0.0f, 1.20f,
                   0.72f, 0.65f, 210.0f, -128.0f, 220.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "SpiritWalkExit");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessSpiritLow(int spirit_pct) {
    float urgency = lh_clampf(1.0f - static_cast<float>(spirit_pct) / 25.0f, 0.2f, 1.0f);
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                   0.0f, 0.45f, 0.95f, 0.58f,
                   0.32f + urgency * 0.30f, 0.38f,
                   155.0f, -45.0f, 145.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "SpiritLow");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessDeathwalkEnter(void) {
    LH_EventPacket batch[2];
    lh_fill_packet(&batch[0], LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, 0.35f, 0.90f, 1.15f,
                   0.92f, 0.48f, 95.0f, -59.0f, 420.0f, LH_WAVE_SINE,
                   LH_FLAG_BYPASS_LIMITER | LH_FLAG_SUPPRESS_EMS, "DeathwalkEnter");
    lh_fill_packet(&batch[1], LH_BUS_ENVIRONMENT, LH_ZONE_HEAD,
                   0.0f, 1.35f, 0.25f, 0.72f,
                   0.60f, 0.42f, 140.0f, -78.0f, 360.0f, LH_WAVE_SINE,
                   LH_FLAG_BYPASS_LIMITER | LH_FLAG_SUPPRESS_EMS, "DeathwalkEnter");
    return lh_emit_batch(batch, 2);
}

extern "C" bool LH_Prey_ProcessDeathwalkWraithHit(int damage_amount) {
    float sev = lh_clampf(0.50f + static_cast<float>(damage_amount) / 28.0f, 0.50f, 1.05f);
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_CRITICAL_IMPACT, LH_ZONE_TORSO,
                   0.0f, 0.25f, 0.95f, 0.72f,
                   sev, 0.85f, 210.0f, -115.0f, 165.0f, LH_WAVE_SQUARE,
                   LH_FLAG_SUPPRESS_EMS, "DeathwalkWraithHit");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessDeathwalkRevive(void) {
    /* Surging revival wave back into the living world. */
    LH_EventPacket batch[2];
    lh_fill_packet(&batch[0], LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                   0.0f, 0.25f, 0.95f, 1.05f,
                   0.86f, 0.42f, 65.0f, 120.0f, 340.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "DeathwalkRevive");
    lh_fill_packet(&batch[1], LH_BUS_PLAYER_VITALS, LH_ZONE_HEAD,
                   0.0f, 1.35f, 0.20f, 0.68f,
                   0.58f, 0.40f, 95.0f, 115.0f, 280.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "DeathwalkRevive");
    return lh_emit_batch(batch, 2);
}

extern "C" bool LH_Prey_ProcessPortalTraverse(bool portal_fx_enabled) {
    if (!portal_fx_enabled) return false;
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_portal_ms, now, 350ULL)) {
        return false;
    }
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, 0.20f, 0.0f, 1.20f,
                   0.72f, 0.40f, 115.0f, 80.0f, 235.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "PortalTraverse");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessGravityFlip(bool gravity_fx_enabled, float angle_deg) {
    if (!gravity_fx_enabled) return false;
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_gravity_flip_ms, now, 350ULL)) {
        return false;
    }
    float strength = lh_clampf(0.50f + (angle_deg / 180.0f) * 0.48f, 0.50f, 1.00f);
    LH_EventPacket batch[2];
    lh_fill_packet(&batch[0], LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, 0.15f, 0.85f, 1.05f,
                   strength, 0.65f, 78.0f, -44.0f, 260.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "GravityFlip");
    lh_fill_packet(&batch[1], LH_BUS_ENVIRONMENT, LH_ZONE_FEET,
                   0.0f, -1.25f, 0.15f, 0.78f,
                   strength * 0.80f, 0.70f, 92.0f, -48.0f, 200.0f, LH_WAVE_TRIANGLE,
                   LH_FLAG_SUPPRESS_EMS, "GravityFlip");
    return lh_emit_batch(batch, 2);
}

extern "C" bool LH_Prey_ProcessWallWalkEngage(bool gravity_fx_enabled) {
    if (!gravity_fx_enabled) return false;
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_wallwalk_ms, now, 380ULL)) {
        return false;
    }
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_FEET,
                   0.0f, -1.25f, 0.15f, 0.68f,
                   0.62f, 0.72f, 125.0f, -67.0f, 145.0f, LH_WAVE_TRIANGLE,
                   LH_FLAG_SUPPRESS_EMS, "WallWalkEngage");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessShuttleFire(void) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_shuttle_fire_ms, now, 85ULL)) {
        return false;
    }
    LH_EventPacket batch[2];
    lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, LH_ZONE_ARM_LEFT,
                   -1.40f, 0.35f, 0.25f, 0.40f,
                   0.68f, 0.86f, 148.0f, -92.0f, 82.0f, LH_WAVE_IMPULSE,
                   LH_FLAG_PREFER_EMS, "ShuttleFire");
    lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_ARM_RIGHT,
                   1.40f, 0.35f, 0.25f, 0.40f,
                   0.68f, 0.86f, 148.0f, -92.0f, 82.0f, LH_WAVE_IMPULSE,
                   LH_FLAG_PREFER_EMS, "ShuttleFire");
    return lh_emit_batch(batch, 2);
}

extern "C" bool LH_Prey_ProcessShuttleTractor(float intensity_norm) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_shuttle_tractor_ms, now, 130ULL)) {
        return false;
    }
    float inten = lh_clampf(0.28f + intensity_norm * 0.30f, 0.26f, 0.62f);
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, 0.15f, 0.90f, 0.85f,
                   inten, 0.25f, 72.0f, 16.0f, 125.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "ShuttleTractor");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessShuttleImpact(
    float impact_norm,
    const float impact_pos[3],
    const float fallback_dir[3],
    const float player_chest_pos[3],
    const float view_forward[3],
    const float view_left[3],
    const float gravity_normal[3],
    bool has_exact_pos
) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_shuttle_impact_ms, now, 140ULL)) {
        return false;
    }
    float sev = lh_clampf(0.42f + impact_norm * 0.68f, 0.42f, 1.15f);

    LH_Prey_Vec3 vfwd  = view_forward   ? LH_Prey_Vec3{ view_forward[0],   view_forward[1],   view_forward[2]   } : LH_Prey_Vec3{ 1.0f, 0.0f, 0.0f };
    LH_Prey_Vec3 vleft = view_left      ? LH_Prey_Vec3{ view_left[0],      view_left[1],      view_left[2]      } : LH_Prey_Vec3{ 0.0f, 1.0f, 0.0f };
    LH_Prey_Vec3 gnorm = gravity_normal ? LH_Prey_Vec3{ gravity_normal[0], gravity_normal[1], gravity_normal[2] } : LH_Prey_Vec3{ 0.0f, 0.0f, -1.0f };

    bool exact_h = has_exact_pos;
    LH_Prey_Vec3 delta = lh_resolve_world_delta(impact_pos, fallback_dir, player_chest_pos, &exact_h);
    LH_Prey_TcsHitPoint hit = LH_Prey_ProjectWorldDelta(delta, vfwd, vleft, gnorm, exact_h, false);

    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_CRITICAL_IMPACT, LH_ZONE_TORSO,
                   hit.x, hit.y, hit.z, 0.85f,
                   sev, 0.78f, 84.0f, -54.0f, 195.0f, LH_WAVE_NOISE,
                   LH_FLAG_SUPPRESS_EMS, "ShuttleImpact");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessMountedGunFire(void) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_shuttle_fire_ms, now, 85ULL)) {
        return false;
    }
    LH_EventPacket batch[3];
    lh_fill_packet(&batch[0], LH_BUS_WEAPON_RECOIL, LH_ZONE_ARM_LEFT,
                   -1.40f, 0.35f, 0.25f, 0.42f,
                   0.80f, 0.90f, 138.0f, -90.0f, 90.0f, LH_WAVE_IMPULSE,
                   LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "MountedGunFire");
    lh_fill_packet(&batch[1], LH_BUS_WEAPON_RECOIL, LH_ZONE_ARM_RIGHT,
                   1.40f, 0.35f, 0.25f, 0.42f,
                   0.80f, 0.90f, 138.0f, -90.0f, 90.0f, LH_WAVE_IMPULSE,
                   LH_FLAG_ACTIVE_BRAKING | LH_FLAG_PREFER_EMS, "MountedGunFire");
    lh_fill_packet(&batch[2], LH_BUS_WEAPON_RECOIL, LH_ZONE_TORSO,
                   0.0f, 0.35f, 0.92f, 0.58f,
                   0.62f, 0.82f, 92.0f, -58.0f, 105.0f, LH_WAVE_IMPULSE,
                   LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "MountedGunFire");
    return lh_emit_batch(batch, 3);
}

/* ============================================================================
 * Environment, Explosions, Movement & Vitals
 * ============================================================================ */

extern "C" bool LH_Prey_ProcessExplosion(
    const float explosion_pos[3],
    float radius,
    float dmg_power,
    const float player_chest_pos[3],
    const float view_forward[3],
    const float view_left[3],
    const float gravity_normal[3]
) {
    if (!explosion_pos || !player_chest_pos) return false;
    LH_Prey_Vec3 ep = { explosion_pos[0], explosion_pos[1], explosion_pos[2] };
    LH_Prey_Vec3 pp = { player_chest_pos[0], player_chest_pos[1], player_chest_pos[2] };
    if (!lh_vec3_finite(ep) || !lh_vec3_finite(pp)) return false;

    LH_Prey_Vec3 delta = lh_sub3(ep, pp);
    float dist = sqrtf(lh_dot3(delta, delta));
    float max_range = (radius > 10.0f) ? (radius * 2.5f) : 600.0f;
    if (max_range < 450.0f) max_range = 450.0f;
    if (max_range > 900.0f) max_range = 900.0f;
    if (!isfinite(dist) || dist > max_range) return false;

    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_explosion_ms, now, 120ULL)) {
        return false;
    }

    float falloff = 1.0f - (dist / max_range);
    float pscale = lh_clampf(dmg_power / 100.0f, 0.45f, 1.35f);
    float energy = lh_clampf(falloff * falloff * 1.05f * pscale, 0.18f, 1.15f);

    LH_Prey_Vec3 vfwd  = view_forward   ? LH_Prey_Vec3{ view_forward[0],   view_forward[1],   view_forward[2]   } : LH_Prey_Vec3{ 1.0f, 0.0f, 0.0f };
    LH_Prey_Vec3 vleft = view_left      ? LH_Prey_Vec3{ view_left[0],      view_left[1],      view_left[2]      } : LH_Prey_Vec3{ 0.0f, 1.0f, 0.0f };
    LH_Prey_Vec3 gnorm = gravity_normal ? LH_Prey_Vec3{ gravity_normal[0], gravity_normal[1], gravity_normal[2] } : LH_Prey_Vec3{ 0.0f, 0.0f, -1.0f };

    LH_Prey_TcsHitPoint hit = LH_Prey_ProjectWorldDelta(delta, vfwd, vleft, gnorm, true, false);
    float torso_y = lh_clampf(hit.y, -0.80f, 0.80f);

    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   hit.x, torso_y, hit.z, 1.10f,
                   energy, 0.72f, 68.0f, -44.0f, 260.0f, LH_WAVE_NOISE,
                   LH_FLAG_SUPPRESS_EMS, "Explosion3D");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessScreenShake(float shake_volume, float duration_ms) {
    if (!isfinite(shake_volume) || shake_volume < 0.08f) return false;
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_shake_ms, now, 130ULL)) {
        return false;
    }
    float energy = lh_clampf(shake_volume * 0.62f, 0.16f, 0.80f);
    float dur    = lh_clampf(duration_ms, 90.0f, 260.0f);
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, 0.0f, 0.0f, 1.20f,
                   energy, 0.35f, 56.0f, -28.0f, dur, LH_WAVE_NOISE,
                   LH_FLAG_SUPPRESS_EMS, "ScreenShake");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessJumpPad(void) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_jumppad_ms, now, 300ULL)) {
        return false;
    }
    LH_EventPacket batch[2];
    lh_fill_packet(&batch[0], LH_BUS_ENVIRONMENT, LH_ZONE_FEET,
                   0.0f, -1.25f, 0.15f, 0.82f,
                   0.86f, 0.72f, 62.0f, 83.0f, 195.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "JumpPad");
    lh_fill_packet(&batch[1], LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   0.0f, -0.35f, 0.65f, 0.88f,
                   0.58f, 0.55f, 75.0f, 90.0f, 210.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "JumpPad");
    return lh_emit_batch(batch, 2);
}

extern "C" bool LH_Prey_ProcessForcefieldBump(
    const float source_pos[3],
    const float player_chest_pos[3],
    const float view_forward[3],
    const float view_left[3],
    const float gravity_normal[3],
    bool has_source_pos
) {
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_forcefield_ms, now, 250ULL)) {
        return false;
    }

    LH_Prey_TcsHitPoint hit;
    hit.x = 0.0f; hit.y = 0.15f; hit.z = 1.0f;
    hit.zone_hint = static_cast<uint8_t>(LH_ZONE_TORSO);
    hit.is_headshot = false;

    if (has_source_pos && source_pos && player_chest_pos) {
        LH_Prey_Vec3 vfwd  = view_forward   ? LH_Prey_Vec3{ view_forward[0],   view_forward[1],   view_forward[2]   } : LH_Prey_Vec3{ 1.0f, 0.0f, 0.0f };
        LH_Prey_Vec3 vleft = view_left      ? LH_Prey_Vec3{ view_left[0],      view_left[1],      view_left[2]      } : LH_Prey_Vec3{ 0.0f, 1.0f, 0.0f };
        LH_Prey_Vec3 gnorm = gravity_normal ? LH_Prey_Vec3{ gravity_normal[0], gravity_normal[1], gravity_normal[2] } : LH_Prey_Vec3{ 0.0f, 0.0f, -1.0f };
        bool exact_h = true;
        LH_Prey_Vec3 delta = lh_resolve_world_delta(source_pos, NULL, player_chest_pos, &exact_h);
        hit = LH_Prey_ProjectWorldDelta(delta, vfwd, vleft, gnorm, exact_h, false);
    }

    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_TORSO,
                   hit.x, hit.y, hit.z, 0.78f,
                   0.75f, 0.90f, 225.0f, -115.0f, 145.0f, LH_WAVE_SQUARE,
                   LH_FLAG_SUPPRESS_EMS, "ForcefieldBump");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessLanding(float impact_delta) {
    if (!isfinite(impact_delta) || impact_delta < 140.0f) return false;
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_landing_ms, now, 220ULL)) {
        return false;
    }
    float energy = lh_clampf((impact_delta - 120.0f) / 460.0f, 0.24f, 0.80f);
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_FEET,
                   0.0f, -1.25f, 0.20f, 0.68f,
                   energy, 0.78f, 68.0f, -34.0f, 115.0f, LH_WAVE_IMPULSE,
                   LH_FLAG_SUPPRESS_EMS, "Landing");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessFootstep(bool footsteps_enabled, float speed_norm) {
    if (!footsteps_enabled) return false;
    uint64_t now = lh_prey_now_ms();
    if (!lh_rate_allow(&g_lh.last_footstep_ms, now, 240ULL)) {
        return false;
    }
    float energy = lh_clampf(0.15f + speed_norm * 0.18f, 0.15f, 0.34f);
    LH_EventPacket pkt;
    lh_fill_packet(&pkt, LH_BUS_ENVIRONMENT, LH_ZONE_FEET,
                   0.0f, -1.25f, 0.15f, 0.48f,
                   energy, 0.62f, 58.0f, -22.0f, 65.0f, LH_WAVE_SINE,
                   LH_FLAG_SUPPRESS_EMS, "Footstep");
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessHealSource(LH_Prey_HealSource source, int amount) {
    (void)amount;
    g_lh.last_heal_source_ms = lh_prey_now_ms();
    LH_EventPacket pkt;
    if (source == LH_PREY_HEAL_SPORE) {
        lh_fill_packet(&pkt, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                       0.0f, 0.25f, 0.90f, 0.86f,
                       0.56f, 0.35f, 92.0f, 70.0f, 200.0f, LH_WAVE_SINE,
                       LH_FLAG_SUPPRESS_EMS, "HealthSpore");
    } else {
        lh_fill_packet(&pkt, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                       0.0f, 0.30f, 0.92f, 0.95f,
                       0.50f, 0.28f, 76.0f, 72.0f, 240.0f, LH_WAVE_SINE,
                       LH_FLAG_SUPPRESS_EMS, "HealthBasin");
    }
    return lh_emit_one(&pkt);
}

extern "C" bool LH_Prey_ProcessPickup(LH_Prey_PickupKind kind, int amount, bool is_left_hand) {
    uint64_t now = lh_prey_now_ms();
    int clamped_amt = (amount > 0) ? amount : 0;

    /* Deduplicate PickupHealth immediately following HealthSpore/HealthBasin. */
    if (kind == LH_PREY_PICKUP_HEALTH &&
        g_lh.last_heal_source_ms != 0ULL &&
        now >= g_lh.last_heal_source_ms &&
        (now - g_lh.last_heal_source_ms) < 150ULL) {
        return false;
    }

    uint64_t *cat_timer = &g_lh.last_pickup_ammo_ms;
    switch (kind) {
        case LH_PREY_PICKUP_HEALTH: cat_timer = &g_lh.last_pickup_health_ms; break;
        case LH_PREY_PICKUP_SPIRIT: cat_timer = &g_lh.last_pickup_spirit_ms; break;
        case LH_PREY_PICKUP_WEAPON: cat_timer = &g_lh.last_pickup_weapon_ms; break;
        case LH_PREY_PICKUP_AMMO:
        default:                    cat_timer = &g_lh.last_pickup_ammo_ms;   break;
    }

    if (!lh_rate_allow(cat_timer, now, 70ULL)) {
        return false;
    }

    LH_EventPacket pkt;
    switch (kind) {
        case LH_PREY_PICKUP_HEALTH: {
            float energy = lh_clampf(0.36f + static_cast<float>(clamped_amt) * 0.008f, 0.36f, 0.64f);
            lh_fill_packet(&pkt, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                           0.0f, 0.25f, 0.92f, 0.72f,
                           energy, 0.42f, 96.0f, 54.0f, 130.0f, LH_WAVE_SINE,
                           LH_FLAG_SUPPRESS_EMS, "PickupHealth");
            return lh_emit_one(&pkt);
        }

        case LH_PREY_PICKUP_SPIRIT: {
            float energy = lh_clampf(0.38f + static_cast<float>(clamped_amt) * 0.006f, 0.38f, 0.66f);
            lh_fill_packet(&pkt, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                           0.0f, 0.42f, 0.92f, 0.74f,
                           energy, 0.40f, 140.0f, 75.0f, 155.0f, LH_WAVE_SINE,
                           LH_FLAG_SUPPRESS_EMS, "PickupSpirit");
            return lh_emit_one(&pkt);
        }

        case LH_PREY_PICKUP_WEAPON:
            lh_fill_packet(&pkt, LH_BUS_UI_FEEDBACK, lh_arm_zone(is_left_hand),
                           lh_arm_x(is_left_hand), 0.35f, 0.25f, 0.34f,
                           0.48f, 0.78f, 145.0f, -35.0f, 88.0f, LH_WAVE_TRIANGLE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "PickupWeapon");
            return lh_emit_one(&pkt);

        case LH_PREY_PICKUP_AMMO:
        default: {
            float energy = lh_clampf(0.28f + static_cast<float>(clamped_amt) * 0.004f, 0.28f, 0.48f);
            lh_fill_packet(&pkt, LH_BUS_UI_FEEDBACK, lh_arm_zone(is_left_hand),
                           lh_arm_x(is_left_hand), 0.35f, 0.25f, 0.28f,
                           energy, 0.74f, 150.0f, -25.0f, 65.0f, LH_WAVE_TRIANGLE,
                           LH_FLAG_ACTIVE_BRAKING | LH_FLAG_SUPPRESS_EMS, "PickupAmmo");
            return lh_emit_one(&pkt);
        }
    }
}

/* ============================================================================
 * Per-Frame State Tick: Heartbeat, Gravity Flip, Wall-Walk Engage, Spirit Low
 * ============================================================================ */

extern "C" void LH_Prey_ProcessFrameState(
    uint64_t now_ms,
    bool in_game,
    bool is_dead,
    bool in_cinematic,
    int health,
    int spirit_power,
    int max_spirit,
    bool is_spirit_walking,
    bool is_death_walking,
    bool in_vehicle,
    bool is_wall_walking,
    const float gravity_normal[3],
    bool is_left_handed,
    bool is_stabilised,
    bool heartbeat_enabled,
    bool gravity_fx_enabled
) {
    g_lh.last_health = health;
    g_lh.last_spirit_power = spirit_power;
    g_lh.last_max_spirit = (max_spirit > 0) ? max_spirit : 100;
    g_lh.last_spirit_walking = is_spirit_walking;
    g_lh.last_death_walking = is_death_walking;
    g_lh.last_in_vehicle = in_vehicle;
    g_lh.last_left_handed = is_left_handed;
    g_lh.last_stabilised = is_stabilised;

    LH_Prey_Vec3 cur_g = { 0.0f, 0.0f, -1.0f };
    if (gravity_normal) {
        LH_Prey_Vec3 raw_g = { gravity_normal[0], gravity_normal[1], gravity_normal[2] };
        lh_normalize3(raw_g, &cur_g);
    }

    if (!in_game || in_cinematic) {
        LH_Prey_StopAllSustained();
        g_lh.heartbeat_dub_pending = false;
        g_lh.prev_gravity_normal = cur_g;
        g_lh.last_wall_walking = is_wall_walking;
        return;
    }

    if (is_dead || in_vehicle) {
        LH_Prey_StopAllSustained();
    } else if (g_lh.active_sustained_mask != 0u) {
        uint32_t stale_mask = 0u;
        for (int i = 0; i < 2; ++i) {
            uint32_t bit = (1u << i);
            if ((g_lh.active_sustained_mask & bit) != 0u &&
                now_ms >= g_lh.sustained_last_tick_ms[i] &&
                (now_ms - g_lh.sustained_last_tick_ms[i]) >= 90ULL) {
                stale_mask |= bit;
            }
        }
        if (stale_mask != 0u) {
            lh_stop_sustained_mask(stale_mask);
        }
    }

    /* First live frame after map/save load: seed baselines silently to prevent spikes. */
    if (!g_lh.has_prev_frame) {
        g_lh.has_prev_frame = true;
        g_lh.prev_gravity_normal = cur_g;
        g_lh.last_wall_walking = is_wall_walking;
        return;
    }

    /* 1. Wall-Walk magnetic lock-on edge detection. */
    if (is_wall_walking && !g_lh.last_wall_walking && !is_dead && !in_vehicle) {
        LH_Prey_ProcessWallWalkEngage(gravity_fx_enabled);
    }
    g_lh.last_wall_walking = is_wall_walking;

    /* 2. Gravity vector shift detection (> 35 degrees change -> GravityFlip). */
    float dot_g = lh_clampf(lh_dot3(g_lh.prev_gravity_normal, cur_g), -1.0f, 1.0f);
    if (dot_g < 0.819f && !is_dead && !in_vehicle) {
        float angle_deg = acosf(dot_g) * (180.0f / 3.14159265f);
        LH_Prey_ProcessGravityFlip(gravity_fx_enabled, angle_deg);
        g_lh.prev_gravity_normal = cur_g;
    } else if (dot_g < 0.995f) {
        /* Smoothly track gradual spherical gravity zones without false flips. */
        g_lh.prev_gravity_normal = cur_g;
    }

    /* 3. Low spirit power alert during Spirit Walk (<= 20%). */
    if (is_spirit_walking && !is_death_walking && !is_dead) {
        int denom = (max_spirit > 0) ? max_spirit : 100;
        int pct = (spirit_power * 100) / denom;
        if (pct > 0 && pct <= 20) {
            if (lh_rate_allow(&g_lh.last_spirit_low_ms, now_ms, 1400ULL)) {
                LH_Prey_ProcessSpiritLow(pct);
            }
        }
    }

    /* 4. Dynamic lub-dub heartbeat at (-0.30, 0.65, 0.95) when HP <= 30. */
    if (!heartbeat_enabled || is_dead || is_death_walking || health <= 0 || health > 30) {
        g_lh.heartbeat_dub_pending = false;
        return;
    }

    /* Pending DUB beat (~180 ms after LUB). */
    if (g_lh.heartbeat_dub_pending && now_ms >= g_lh.pending_heartbeat_dub_ms) {
        g_lh.heartbeat_dub_pending = false;
        LH_EventPacket dub;
        lh_fill_packet(&dub, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                       -0.30f, 0.65f, 0.95f, 0.40f,
                       g_lh.pending_heartbeat_dub_energy, 0.55f,
                       52.0f, -16.0f, 85.0f, LH_WAVE_SINE,
                       LH_FLAG_SUPPRESS_EMS, "HeartbeatDub");
        lh_emit_one(&dub);
    }

    /* LUB beat: 72 BPM at HP=30 ramping up to 126 BPM at HP=1. */
    if (now_ms >= g_lh.next_heartbeat_lub_ms) {
        float t = lh_clampf(static_cast<float>(30 - health) / 29.0f, 0.0f, 1.0f);
        float bpm = 72.0f + t * 54.0f;
        uint64_t period_ms = static_cast<uint64_t>(60000.0f / bpm);
        float lub_energy = 0.30f + t * 0.38f;
        float dub_energy = lub_energy * 0.72f;

        LH_EventPacket lub;
        lh_fill_packet(&lub, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                       -0.30f, 0.65f, 0.95f, 0.42f,
                       lub_energy, 0.62f,
                       64.0f, -24.0f, 90.0f, LH_WAVE_SINE,
                       LH_FLAG_SUPPRESS_EMS, "HeartbeatLub");
        lh_emit_one(&lub);

        g_lh.next_heartbeat_lub_ms = now_ms + period_ms;
        g_lh.pending_heartbeat_dub_ms = now_ms + 180ULL;
        g_lh.pending_heartbeat_dub_energy = dub_energy;
        g_lh.heartbeat_dub_pending = true;
    }
}

/* ============================================================================
 * Test Effect Dispatcher (`lh_test <effect>`)
 * ============================================================================ */

extern "C" bool LH_Prey_TriggerTestEffect(
    const char *effect_name,
    bool is_left_handed,
    bool is_stabilised
) {
    if (!effect_name || !effect_name[0]) return false;

    const float chest[3]     = { 0.0f, 0.0f, 0.0f };
    const float fwd_x[3]     = { 1.0f, 0.0f, 0.0f };
    const float left_y[3]    = { 0.0f, 1.0f, 0.0f };
    const float grav_norm[3] = { 0.0f, 0.0f, -1.0f };
    const float grav_ceil[3] = { 0.0f, 0.0f,  1.0f };

    if (lh_streq_ci(effect_name, "front")) {
        const float src[3] = { 100.0f, 0.0f, 0.0f };
        return LH_Prey_ProcessDamage(22, LH_PREY_DMG_BULLET, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "back")) {
        const float src[3] = { -100.0f, 0.0f, 0.0f };
        return LH_Prey_ProcessDamage(22, LH_PREY_DMG_BULLET, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "left")) {
        const float src[3] = { 0.0f, 100.0f, 0.0f };
        return LH_Prey_ProcessDamage(22, LH_PREY_DMG_BULLET, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "right")) {
        const float src[3] = { 0.0f, -100.0f, 0.0f };
        return LH_Prey_ProcessDamage(22, LH_PREY_DMG_BULLET, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "ceiling_left")) {
        /* Upside-down on ceiling (gravity +Z, torsoUp -Z), facing +X -> Tommy's left is -Y! */
        const float src[3] = { 0.0f, -100.0f, 0.0f };
        const float ceil_left[3] = { 0.0f, -1.0f, 0.0f };
        return LH_Prey_ProcessDamage(25, LH_PREY_DMG_RIFLE, false, src, NULL, chest, fwd_x, ceil_left, grav_ceil, true);
    }
    if (lh_streq_ci(effect_name, "headshot")) {
        const float src[3] = { 100.0f, 0.0f, 20.0f };
        return LH_Prey_ProcessDamage(35, LH_PREY_DMG_RIFLE, true, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "melee")) {
        const float src[3] = { 60.0f, 15.0f, 0.0f };
        return LH_Prey_ProcessDamage(25, LH_PREY_DMG_MELEE, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "plasma")) {
        const float src[3] = { 100.0f, -20.0f, 5.0f };
        return LH_Prey_ProcessDamage(24, LH_PREY_DMG_PLASMA, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "acid")) {
        const float src[3] = { 90.0f, 10.0f, -4.0f };
        return LH_Prey_ProcessDamage(18, LH_PREY_DMG_ACID, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "freeze")) {
        const float src[3] = { 90.0f, 0.0f, 0.0f };
        return LH_Prey_ProcessDamage(16, LH_PREY_DMG_FREEZE, false, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "explosion")) {
        const float src[3] = { 120.0f, 40.0f, -5.0f };
        g_lh.last_explosion_ms = 0ULL;
        return LH_Prey_ProcessExplosion(src, 220.0f, 100.0f, chest, fwd_x, left_y, grav_norm);
    }
    if (lh_streq_ci(effect_name, "fall")) {
        return LH_Prey_ProcessDamage(28, LH_PREY_DMG_FALL, false, NULL, NULL, chest, fwd_x, left_y, grav_norm, false);
    }
    if (lh_streq_ci(effect_name, "bodyinspirit")) {
        const float src[3] = { 100.0f, 0.0f, 0.0f };
        return LH_Prey_ProcessBodyInSpiritDamage(24, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "wrench")) {
        return LH_Prey_ProcessWrenchHit(is_left_handed, true);
    }
    if (lh_streq_ci(effect_name, "wrench_swing")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_WRENCH, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "wrench_metal")) {
        return LH_Prey_ProcessWrenchHit(is_left_handed, false);
    }
    if (lh_streq_ci(effect_name, "lighter")) {
        return LH_Prey_ProcessWeaponAction(LH_PREY_WACT_LIGHTER_OPEN, is_left_handed, is_stabilised);
    }
    if (lh_streq_ci(effect_name, "lighter_close")) {
        return LH_Prey_ProcessWeaponAction(LH_PREY_WACT_LIGHTER_CLOSE, is_left_handed, is_stabilised);
    }
    if (lh_streq_ci(effect_name, "rifle")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_RIFLE, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "sniper")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_RIFLE_SNIPER, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "crawler")) {
        return LH_Prey_ProcessWeaponAction(LH_PREY_WACT_CRAWLER_PRIME, is_left_handed, is_stabilised);
    }
    if (lh_streq_ci(effect_name, "crawler_throw")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_CRAWLER_THROW, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "autocannon")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_AUTOCANNON, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "autocannon_grenade")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_AUTOCANNON_GRENADE, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "acidsprayer")) {
        g_lh.last_acid_spray_ms = 0ULL;
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_ACID_SPRAYER, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "acidbomb")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_ACID_BOMB, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "hider")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_HIDER, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "leech_plasma")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_PLASMA, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "leech_freeze")) {
        g_lh.last_leech_beam_ms = 0ULL;
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_FREEZE, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "leech_lightning")) {
        g_lh.last_leech_beam_ms = 0ULL;
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_LIGHTNING, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "leech_sunbeam")) {
        g_lh.last_leech_beam_ms = 0ULL;
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_SUNBEAM, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "leech_drain")) {
        g_lh.last_leech_drain_ms = 0ULL;
        return LH_Prey_ProcessLeechDrain(is_left_handed, 0.75f);
    }
    if (lh_streq_ci(effect_name, "spiritbow")) {
        return LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_SPIRIT_BOW, is_left_handed, is_stabilised, 1.0f);
    }
    if (lh_streq_ci(effect_name, "spiritbow_draw")) {
        g_lh.last_bow_draw_ms = 0ULL;
        return LH_Prey_ProcessSpiritBowDraw(is_left_handed, 0.80f);
    }
    if (lh_streq_ci(effect_name, "spiritwalk")) {
        return LH_Prey_ProcessSpiritWalkEnter();
    }
    if (lh_streq_ci(effect_name, "spiritwalk_exit")) {
        return LH_Prey_ProcessSpiritWalkExit();
    }
    if (lh_streq_ci(effect_name, "spiritlow")) {
        return LH_Prey_ProcessSpiritLow(10);
    }
    if (lh_streq_ci(effect_name, "deathwalk")) {
        return LH_Prey_ProcessDeathwalkEnter();
    }
    if (lh_streq_ci(effect_name, "deathwalk_hit")) {
        return LH_Prey_ProcessDeathwalkWraithHit(12);
    }
    if (lh_streq_ci(effect_name, "revive")) {
        return LH_Prey_ProcessDeathwalkRevive();
    }
    if (lh_streq_ci(effect_name, "portal")) {
        g_lh.last_portal_ms = 0ULL;
        return LH_Prey_ProcessPortalTraverse(true);
    }
    if (lh_streq_ci(effect_name, "gravity")) {
        g_lh.last_gravity_flip_ms = 0ULL;
        return LH_Prey_ProcessGravityFlip(true, 180.0f);
    }
    if (lh_streq_ci(effect_name, "wallwalk")) {
        g_lh.last_wallwalk_ms = 0ULL;
        return LH_Prey_ProcessWallWalkEngage(true);
    }
    if (lh_streq_ci(effect_name, "shuttle")) {
        g_lh.last_shuttle_fire_ms = 0ULL;
        return LH_Prey_ProcessShuttleFire();
    }
    if (lh_streq_ci(effect_name, "shuttle_tractor")) {
        g_lh.last_shuttle_tractor_ms = 0ULL;
        return LH_Prey_ProcessShuttleTractor(0.75f);
    }
    if (lh_streq_ci(effect_name, "shuttle_impact")) {
        const float src[3] = { 100.0f, 50.0f, 0.0f };
        g_lh.last_shuttle_impact_ms = 0ULL;
        return LH_Prey_ProcessShuttleImpact(0.80f, src, NULL, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "mountedgun")) {
        g_lh.last_shuttle_fire_ms = 0ULL;
        return LH_Prey_ProcessMountedGunFire();
    }
    if (lh_streq_ci(effect_name, "heal")) {
        return LH_Prey_ProcessHealSource(LH_PREY_HEAL_SPORE, 20);
    }
    if (lh_streq_ci(effect_name, "basin")) {
        return LH_Prey_ProcessHealSource(LH_PREY_HEAL_BASIN, 25);
    }
    if (lh_streq_ci(effect_name, "heartbeat")) {
        LH_EventPacket lub;
        lh_fill_packet(&lub, LH_BUS_PLAYER_VITALS, LH_ZONE_TORSO,
                       -0.30f, 0.65f, 0.95f, 0.42f,
                       0.62f, 0.62f, 64.0f, -24.0f, 90.0f, LH_WAVE_SINE,
                       LH_FLAG_SUPPRESS_EMS, "HeartbeatLub");
        return lh_emit_one(&lub);
    }
    if (lh_streq_ci(effect_name, "death")) {
        return LH_Prey_ProcessPlayerDeath();
    }
    if (lh_streq_ci(effect_name, "jumppad")) {
        g_lh.last_jumppad_ms = 0ULL;
        return LH_Prey_ProcessJumpPad();
    }
    if (lh_streq_ci(effect_name, "forcefield")) {
        const float src[3] = { 100.0f, 0.0f, 0.0f };
        g_lh.last_forcefield_ms = 0ULL;
        return LH_Prey_ProcessForcefieldBump(src, chest, fwd_x, left_y, grav_norm, true);
    }
    if (lh_streq_ci(effect_name, "reload")) {
        return LH_Prey_ProcessWeaponAction(LH_PREY_WACT_RELOAD, is_left_handed, is_stabilised);
    }
    if (lh_streq_ci(effect_name, "switch")) {
        return LH_Prey_ProcessWeaponAction(LH_PREY_WACT_SWITCH, is_left_handed, is_stabilised);
    }

    return false;
}

/* ============================================================================
 * idTech 4 / PreyVR Engine Integration Layer (libgame.so only)
 * ============================================================================ */

#ifndef LH_STANDALONE_TEST

static void lh_sync_cvars(void) {
    if (!g_lh.initialized) {
        return;
    }

    if (lh_host.IsModified() || lh_port.IsModified()) {
        const char *host = lh_host.GetString();
        int port = lh_port.GetInteger();
        if (!host || !host[0]) host = LH_UDP_DEFAULT_HOST;
        if (port < 1 || port > 65535) port = LH_UDP_DEFAULT_PORT;
        lh_udp_configure(host, static_cast<uint16_t>(port));
        lh_udp_send_set_active_game("standalone-PreyVR");
        lh_host.ClearModified();
        lh_port.ClearModified();
    }

    if (lh_enable.IsModified()) {
        bool en = lh_enable.GetBool();
        lh_udp_set_enabled(en);
        if (en) {
            lh_udp_send_set_active_game("standalone-PreyVR");
        }
        lh_enable.ClearModified();
    }

    if (lh_intensity.IsModified()) {
        lh_udp_set_intensity(lh_intensity.GetFloat());
        lh_intensity.ClearModified();
    }
}

static bool lh_is_local_player(const idEntity *ent) {
    if (!ent) return false;
    idPlayer *local = gameLocal.GetLocalPlayer();
    if (!local) return false;
    return ent == local;
}

static bool lh_is_left_handed(void) {
    return vr_weaponHand.GetInteger() != 0;
}

static bool lh_is_stabilised(void) {
    if (!pVRClientInfo) return false;
    return pVRClientInfo->weaponModifier && pVRClientInfo->weaponTwoHand;
}

static void lh_extract_player_frame(
    idPlayer *player,
    float out_chest[3],
    float out_fwd[3],
    float out_left[3],
    float out_grav[3]
) {
    idVec3 grav(0.0f, 0.0f, -1.0f);
    if (player && player->GetPhysics()) {
        idVec3 gn = player->GetPhysics()->GetGravityNormal();
        if (gn.LengthSqr() > 1e-4f) {
            gn.Normalize();
            grav = gn;
        }
    }
    idVec3 torsoUp = -grav;

    idVec3 viewOrg;
    idMat3 viewAxis;
    if (player) {
        player->GetViewPos(viewOrg, viewAxis);
    } else {
        viewOrg.Zero();
        viewAxis.Identity();
    }

    /* Compute chest position 18 units down along local torsoUp from eye position. */
    idVec3 chest = viewOrg - torsoUp * 18.0f;

    out_chest[0] = chest.x;       out_chest[1] = chest.y;       out_chest[2] = chest.z;
    out_fwd[0]   = viewAxis[0].x; out_fwd[1]   = viewAxis[0].y; out_fwd[2]   = viewAxis[0].z;
    out_left[0]  = viewAxis[1].x; out_left[1]  = viewAxis[1].y; out_left[2]  = viewAxis[1].z;
    out_grav[0]  = grav.x;        out_grav[1]  = grav.y;        out_grav[2]  = grav.z;
}

static LH_Prey_WeaponId lh_classify_weapon(hhWeapon *weapon, hhWeaponFireController *controller, bool isAltFire) {
    if (!weapon) return LH_PREY_WEAP_UNKNOWN;

    if (weapon->IsType(hhWeaponRifle::Type)) {
        hhWeaponRifle *rifle = static_cast<hhWeaponRifle *>(weapon);
        bool sniper = isAltFire || weapon->GetAltMode() || rifle->IsZoomed();
        return sniper ? LH_PREY_WEAP_RIFLE_SNIPER : LH_PREY_WEAP_RIFLE;
    }

    if (weapon->IsType(hhWeaponAutoCannon::Type)) {
        return isAltFire ? LH_PREY_WEAP_AUTOCANNON_GRENADE : LH_PREY_WEAP_AUTOCANNON;
    }

    if (weapon->IsType(hhWeaponCrawlerGrenade::Type)) {
        return LH_PREY_WEAP_CRAWLER_THROW;
    }

    if (weapon->IsType(hhWeaponHider::Type)) {
        /* In Prey 2006, weaponobj_hiderweapon (hhWeaponHider) is the Acid Sprayer:
         * primary = projectile_acidspray, alt = projectile_acidcartridge (AcidBomb). */
        return isAltFire ? LH_PREY_WEAP_ACID_BOMB : LH_PREY_WEAP_ACID_SPRAYER;
    }

    if (weapon->IsType(hhWeaponSoulStripper::Type)) {
        hhPlayer *owner = weapon->GetOwner();
        const char *etype = (owner && owner->inventory.energyType.Length() > 0)
                            ? owner->inventory.energyType.c_str()
                            : "";
        if (lh_str_contains_ci(etype, "freeze")) {
            return LH_PREY_WEAP_LEECH_FREEZE;
        }
        if (lh_str_contains_ci(etype, "sunbeam") ||
            (controller && controller->IsType(hhSunbeamFireController::Type))) {
            return LH_PREY_WEAP_LEECH_SUNBEAM;
        }
        if (lh_str_contains_ci(etype, "lightning") ||
            lh_str_contains_ci(etype, "rail") ||
            (controller && controller->IsType(hhBeamBasedFireController::Type))) {
            return LH_PREY_WEAP_LEECH_LIGHTNING;
        }
        if (lh_str_contains_ci(etype, "plasma")) {
            return LH_PREY_WEAP_LEECH_PLASMA;
        }
        /* Inspect fireController intgui fallback ("1"=plasma, "2"=rail/lightning, "3"=sunbeam, "4"=freeze). */
        if (controller) {
            const char *ig = controller->GetString("intgui");
            if (ig && ig[0] == '4') return LH_PREY_WEAP_LEECH_FREEZE;
            if (ig && ig[0] == '3') return LH_PREY_WEAP_LEECH_SUNBEAM;
            if (ig && ig[0] == '2') return LH_PREY_WEAP_LEECH_LIGHTNING;
        }
        return LH_PREY_WEAP_LEECH_PLASMA;
    }

    if (weapon->IsType(hhWeaponSpiritBow::Type)) {
        return LH_PREY_WEAP_SPIRIT_BOW;
    }

    if (weapon->IsType(hhWeaponRocketLauncher::Type)) {
        return LH_PREY_WEAP_AUTOCANNON_GRENADE;
    }

    /* Check weapon dict / spawnArgs name for Wrench (`weaponobj_wrench` uses base hhWeapon). */
    const idDict *wdict = weapon->GetDict();
    const char *wname = wdict ? wdict->GetString("classname") : weapon->spawnArgs.GetString("classname");
    const char *defName = wdict ? wdict->GetString("def_fireInfo") : "";
    if (lh_str_contains_ci(wname, "wrench") || lh_str_contains_ci(defName, "wrench")) {
        return LH_PREY_WEAP_WRENCH;
    }
    if (lh_str_contains_ci(wname, "hider") || lh_str_contains_ci(defName, "hider")) {
        return LH_PREY_WEAP_HIDER;
    }

    return LH_PREY_WEAP_UNKNOWN;
}

void LH_Prey_OnFrame(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    lh_sync_cvars();

    bool inMenu = pVRClientInfo && (pVRClientInfo->inMenu || pVRClientInfo->credits);
    bool inGame = !inMenu && (gameLocal.GameState() == GAMESTATE_ACTIVE);

    float grav[3] = { 0.0f, 0.0f, -1.0f };
    if (player->GetPhysics()) {
        idVec3 gn = player->GetPhysics()->GetGravityNormal();
        if (gn.LengthSqr() > 1e-4f) {
            gn.Normalize();
            grav[0] = gn.x; grav[1] = gn.y; grav[2] = gn.z;
        }
    }

    LH_Prey_ProcessFrameState(
        lh_prey_now_ms(),
        inGame,
        player->health <= 0 && !player->IsDeathWalking(),
        gameLocal.inCinematic,
        player->health,
        player->GetSpiritPower(),
        player->inventory.maxSpirit,
        player->IsSpiritWalking(),
        player->IsDeathWalking(),
        player->InVehicle(),
        player->IsWallWalking(),
        grav,
        lh_is_left_handed(),
        lh_is_stabilised(),
        lh_heartbeat.GetBool(),
        lh_gravity_fx.GetBool()
    );
}

void LH_Prey_OnPlayerDamage(
    idPlayer *player,
    idEntity *inflictor,
    idEntity *attacker,
    const idVec3 &dir,
    const char *damageDefName,
    const idDict *damageDict,
    int damageAmount,
    bool isHeadshotLocation
) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    if (damageAmount <= 0) return;

    /* Suppress immediate duplicate damage forwarded 1ms after DamageBodyInSpirit. */
    uint64_t now = lh_prey_now_ms();
    if (g_lh.last_spirit_body_hit_ms != 0ULL &&
        now >= g_lh.last_spirit_body_hit_ms &&
        (now - g_lh.last_spirit_body_hit_ms) < 120ULL) {
        return;
    }

    bool dictBurn = damageDict && damageDict->GetBool("burn");
    bool dictRadius = damageDict && damageDict->GetBool("radius");
    bool attackerIsWorld = (!attacker || attacker == gameLocal.world);

    LH_Prey_DamageKind kind = LH_Prey_ClassifyDamageDef(
        damageDefName, dictBurn, dictRadius, attackerIsWorld
    );

    float chest[3], fwd[3], left[3], grav[3];
    lh_extract_player_frame(player, chest, fwd, left, grav);

    float src[3] = { 0.0f, 0.0f, 0.0f };
    const float *src_ptr = NULL;
    bool hasExactHeight = false;

    if (inflictor && inflictor != gameLocal.world && inflictor != player) {
        idVec3 p = inflictor->GetPhysics() ? inflictor->GetPhysics()->GetAbsBounds().GetCenter() : inflictor->GetOrigin();
        src[0] = p.x; src[1] = p.y; src[2] = p.z;
        src_ptr = src;
        hasExactHeight = true;
    } else if (attacker && attacker != gameLocal.world && attacker != player) {
        idVec3 p = attacker->GetPhysics() ? attacker->GetPhysics()->GetAbsBounds().GetCenter() : attacker->GetOrigin();
        src[0] = p.x; src[1] = p.y; src[2] = p.z;
        src_ptr = src;
        hasExactHeight = true;
    }

    float fdir[3] = { dir.x, dir.y, dir.z };
    const float *dir_ptr = (dir.LengthSqr() > 1e-6f) ? fdir : NULL;

    bool sent = LH_Prey_ProcessDamage(
        damageAmount, kind, isHeadshotLocation,
        src_ptr, dir_ptr, chest, fwd, left, grav, hasExactHeight
    );

    if (sent && lh_debug.GetBool()) {
        gameLocal.Printf("[LH] Damage def=%s kind=%d dmg=%d head=%d\n",
                         damageDefName ? damageDefName : "?", static_cast<int>(kind),
                         damageAmount, isHeadshotLocation ? 1 : 0);
    }
}

void LH_Prey_OnSpiritDamage(
    hhPlayer *player,
    idEntity *inflictor,
    idEntity *attacker,
    const idVec3 &dir,
    const char *damageDefName,
    const idDict *damageDict,
    int spiritDamage
) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    if (spiritDamage <= 0) return;
    LH_Prey_OnPlayerDamage(player, inflictor, attacker, dir, damageDefName, damageDict, spiritDamage, false);
}

void LH_Prey_OnSpiritProxyDamage(
    hhPlayer *player,
    idEntity *proxyBody,
    idEntity *inflictor,
    idEntity *attacker,
    const idVec3 &dir,
    const char *damageDefName,
    float damageScale
) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;

    int dmg = 20;
    if (damageDefName && damageDefName[0]) {
        const idDict *dd = gameLocal.FindEntityDefDict(damageDefName, false);
        if (dd) {
            dmg = static_cast<int>(dd->GetInt("damage", "20") * damageScale);
        }
    }
    if (dmg < 1) dmg = 1;

    float chest[3], fwd[3], left[3], grav[3];
    if (proxyBody) {
        idVec3 g(0.0f, 0.0f, -1.0f);
        if (proxyBody->GetPhysics()) {
            idVec3 gn = proxyBody->GetPhysics()->GetGravityNormal();
            if (gn.LengthSqr() > 1e-4f) {
                gn.Normalize();
                g = gn;
            }
        }
        idVec3 c = proxyBody->GetPhysics() ? proxyBody->GetPhysics()->GetAbsBounds().GetCenter() : proxyBody->GetOrigin();
        idMat3 ax = proxyBody->GetAxis();
        chest[0] = c.x; chest[1] = c.y; chest[2] = c.z;
        fwd[0] = ax[0].x; fwd[1] = ax[0].y; fwd[2] = ax[0].z;
        left[0] = ax[1].x; left[1] = ax[1].y; left[2] = ax[1].z;
        grav[0] = g.x; grav[1] = g.y; grav[2] = g.z;
    } else {
        lh_extract_player_frame(player, chest, fwd, left, grav);
    }

    float src[3] = { 0.0f, 0.0f, 0.0f };
    const float *src_ptr = NULL;
    bool hasExact = false;
    if (inflictor && inflictor != gameLocal.world && inflictor != proxyBody) {
        idVec3 p = inflictor->GetOrigin();
        src[0] = p.x; src[1] = p.y; src[2] = p.z;
        src_ptr = src;
        hasExact = true;
    } else if (attacker && attacker != gameLocal.world && attacker != proxyBody) {
        idVec3 p = attacker->GetOrigin();
        src[0] = p.x; src[1] = p.y; src[2] = p.z;
        src_ptr = src;
        hasExact = true;
    }
    float fdir[3] = { dir.x, dir.y, dir.z };
    const float *dir_ptr = (dir.LengthSqr() > 1e-6f) ? fdir : NULL;

    LH_Prey_ProcessBodyInSpiritDamage(dmg, src_ptr, dir_ptr, chest, fwd, left, grav, hasExact);
}

void LH_Prey_OnPlayerDeath(hhPlayer *player, bool enteringDeathwalk) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    (void)enteringDeathwalk;
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessPlayerDeath();
}

void LH_Prey_OnSpiritWalkEnter(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessSpiritWalkEnter();
}

void LH_Prey_OnSpiritWalkExit(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessSpiritWalkExit();
}

void LH_Prey_OnDeathwalkEnter(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessDeathwalkEnter();
}

void LH_Prey_OnDeathwalkWraithHit(hhPlayer *player, int amount) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessDeathwalkWraithHit(amount);
}

void LH_Prey_OnDeathwalkRevive(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessDeathwalkRevive();
}

void LH_Prey_OnPortalTraverse(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessPortalTraverse(lh_portal_fx.GetBool());
}

void LH_Prey_OnVehiclePortalTraverse(hhVehicle *vehicle) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !vehicle) return;
    if (!lh_is_local_player(vehicle->GetPilot())) return;
    LH_Prey_ProcessPortalTraverse(lh_portal_fx.GetBool());
}

void LH_Prey_OnGravitySwitch(idEntity *activator, const idVec3 &newGravity) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_gravity_fx.GetBool()) return;
    idPlayer *local = gameLocal.GetLocalPlayer();
    if (!local) return;
    if (activator && activator != local) return;
    if (local->GetPhysics()) {
        idVec3 cur = local->GetPhysics()->GetGravityNormal();
        idVec3 nxt = newGravity;
        if (nxt.LengthSqr() > 1e-4f) {
            nxt.Normalize();
            float d = lh_clampf(cur * nxt, -1.0f, 1.0f);
            float deg = acosf(d) * (180.0f / 3.14159265f);
            if (deg > 25.0f) {
                LH_Prey_ProcessGravityFlip(true, deg);
            }
        }
    }
}

void LH_Prey_OnWeaponFire(hhWeapon *weapon, hhWeaponFireController *controller, bool isAltFire) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !weapon) return;
    hhPlayer *owner = weapon->GetOwner();
    if (!lh_is_local_player(owner)) return;

    LH_Prey_WeaponId wid = lh_classify_weapon(weapon, controller, isAltFire);
    if (wid == LH_PREY_WEAP_UNKNOWN) return;

    bool sent = LH_Prey_ProcessWeaponFire(wid, lh_is_left_handed(), lh_is_stabilised(), 1.0f);
    if (sent && lh_debug.GetBool()) {
        gameLocal.Printf("[LH] WeaponFire wid=%d alt=%d hand=%s 2h=%d\n",
                         static_cast<int>(wid), isAltFire ? 1 : 0,
                         lh_is_left_handed() ? "L" : "R", lh_is_stabilised() ? 1 : 0);
    }
}

void LH_Prey_OnWrenchHit(hhPlayer *owner, bool hitFlesh) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(owner)) return;
    LH_Prey_ProcessWrenchHit(lh_is_left_handed(), hitFlesh);
}

void LH_Prey_OnCrawlerPrime(hhWeapon *weapon) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !weapon) return;
    if (!lh_is_local_player(weapon->GetOwner())) return;
    LH_Prey_ProcessWeaponAction(LH_PREY_WACT_CRAWLER_PRIME, lh_is_left_handed(), lh_is_stabilised());
}

void LH_Prey_OnLeechDrain(hhPlayer *owner, float progressNorm) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(owner)) return;
    LH_Prey_ProcessLeechDrain(lh_is_left_handed(), progressNorm);
}

void LH_Prey_OnSpiritBowDraw(hhWeapon *weapon, float drawNorm) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !weapon) return;
    if (!lh_is_local_player(weapon->GetOwner())) return;
    LH_Prey_ProcessSpiritBowDraw(lh_is_left_handed(), drawNorm);
}

void LH_Prey_OnWeaponReload(hhWeapon *weapon) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !weapon) return;
    if (!lh_is_local_player(weapon->GetOwner())) return;
    LH_Prey_ProcessWeaponAction(LH_PREY_WACT_RELOAD, lh_is_left_handed(), lh_is_stabilised());
}

void LH_Prey_OnWeaponSwitch(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessWeaponAction(LH_PREY_WACT_SWITCH, lh_is_left_handed(), lh_is_stabilised());
}

void LH_Prey_OnLighterToggle(hhPlayer *player, bool opened) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessWeaponAction(
        opened ? LH_PREY_WACT_LIGHTER_OPEN : LH_PREY_WACT_LIGHTER_CLOSE,
        lh_is_left_handed(),
        lh_is_stabilised()
    );
}

void LH_Prey_OnVehicleFire(hhVehicle *vehicle, bool isDockedGun) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !vehicle) return;
    if (!lh_is_local_player(vehicle->GetPilot())) return;
    if (isDockedGun) {
        LH_Prey_ProcessMountedGunFire();
    } else {
        LH_Prey_ProcessShuttleFire();
    }
}

void LH_Prey_OnShuttleTractor(hhVehicle *vehicle) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !vehicle) return;
    if (!lh_is_local_player(vehicle->GetPilot())) return;
    LH_Prey_ProcessShuttleTractor(0.65f);
}

void LH_Prey_OnShuttleImpact(
    hhVehicle *vehicle,
    float impactNorm,
    const idVec3 &impactPos,
    const idVec3 &impactDir,
    bool hasPos
) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !vehicle) return;
    idActor *pilot = vehicle->GetPilot();
    if (!lh_is_local_player(pilot)) return;
    idPlayer *player = static_cast<idPlayer *>(pilot);

    float chest[3], fwd[3], left[3], grav[3];
    lh_extract_player_frame(player, chest, fwd, left, grav);

    float pos[3] = { impactPos.x, impactPos.y, impactPos.z };
    float dir[3] = { impactDir.x, impactDir.y, impactDir.z };
    LH_Prey_ProcessShuttleImpact(
        impactNorm,
        hasPos ? pos : NULL,
        (impactDir.LengthSqr() > 1e-6f) ? dir : NULL,
        chest, fwd, left, grav, hasPos
    );
}

void LH_Prey_OnRadiusExplosion(
    const idVec3 &origin,
    float radius,
    float dmgPower,
    bool localPlayerWasDamaged
) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || localPlayerWasDamaged) return;
    idPlayer *local = gameLocal.GetLocalPlayer();
    if (!local || local->health <= 0) return;

    float chest[3], fwd[3], left[3], grav[3];
    lh_extract_player_frame(local, chest, fwd, left, grav);

    float epos[3] = { origin.x, origin.y, origin.z };
    LH_Prey_ProcessExplosion(epos, radius, dmgPower, chest, fwd, left, grav);
}

void LH_Prey_OnScreenShake(idPlayer *player, float shakeVolume, float durationMs) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessScreenShake(shakeVolume, durationMs);
}

void LH_Prey_OnJumpPad(hhPlayer *player) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessJumpPad();
}

void LH_Prey_OnForcefieldBump(idEntity *hitEntity, const idVec3 &fieldOrigin) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !hitEntity) return;
    idPlayer *local = gameLocal.GetLocalPlayer();
    if (!local) return;

    bool isLocal = (hitEntity == local);
    if (!isLocal && hitEntity->IsType(hhVehicle::Type)) {
        hhVehicle *v = static_cast<hhVehicle *>(hitEntity);
        isLocal = (v->GetPilot() == local);
    }
    if (!isLocal) return;

    float chest[3], fwd[3], left[3], grav[3];
    lh_extract_player_frame(local, chest, fwd, left, grav);
    float src[3] = { fieldOrigin.x, fieldOrigin.y, fieldOrigin.z };
    LH_Prey_ProcessForcefieldBump(src, chest, fwd, left, grav, true);
}

void LH_Prey_OnPlayerCrashLand(hhPlayer *player, float delta, bool dealtDamage) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    if (dealtDamage) return; /* Fall damage path already emits DamageFall. */
    LH_Prey_ProcessLanding(delta);
}

void LH_Prey_OnPlayerFootstep(hhPlayer *player, float horizSpeed) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    float norm = lh_clampf(horizSpeed / 260.0f, 0.0f, 1.0f);
    LH_Prey_ProcessFootstep(lh_footsteps.GetBool(), norm);
}

void LH_Prey_OnHealthSpore(hhPlayer *player, int amount) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessHealSource(LH_PREY_HEAL_SPORE, amount);
}

void LH_Prey_OnHealthBasin(hhPlayer *player, int amount) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessHealSource(LH_PREY_HEAL_BASIN, amount);
}

void LH_Prey_OnPlayerPickup(hhPlayer *player, LH_Prey_PickupKind kind, int amount) {
    std::lock_guard<std::recursive_mutex> lh_lock(g_lh_mutex);
    if (!g_lh.initialized || !lh_is_local_player(player)) return;
    LH_Prey_ProcessPickup(kind, amount, lh_is_left_handed());
}

/* ============================================================================
 * Console Commands (`lh_status` & `lh_test`)
 * ============================================================================ */

void Cmd_LH_Status_f(const idCmdArgs &args) {
    (void)args;
    lh_sync_cvars();

    LH_UdpStats st;
    lh_udp_get_stats(&st);
    gameLocal.Printf("LibreHaptics (PreyVR ABI v1.1 + LHFX v1.1)\n");
    gameLocal.Printf("  Socket     : %s -> %s:%u (enabled=%d, intensity=%.2f)\n",
                     st.socket_ready ? "OPEN" : "CLOSED",
                     st.host, static_cast<unsigned>(st.port),
                     st.enabled ? 1 : 0, st.intensity_scale);
    gameLocal.Printf("  Telemetry  : tx_packets=%llu, tx_errors=%llu\n",
                     static_cast<unsigned long long>(st.packets_sent),
                     static_cast<unsigned long long>(st.send_errors));
    gameLocal.Printf("  VR Controls: hand=%s, two_hand_stabilised=%d\n",
                     lh_is_left_handed() ? "left" : "right",
                     lh_is_stabilised() ? 1 : 0);
    gameLocal.Printf("  Player     : HP=%d, Spirit=%d/%d, SpiritWalk=%d, Deathwalk=%d, Shuttle=%d, WallWalk=%d\n",
                     g_lh.last_health,
                     g_lh.last_spirit_power, g_lh.last_max_spirit,
                     g_lh.last_spirit_walking ? 1 : 0,
                     g_lh.last_death_walking ? 1 : 0,
                     g_lh.last_in_vehicle ? 1 : 0,
                     g_lh.last_wall_walking ? 1 : 0);
    gameLocal.Printf("  Gravity    : (%.2f, %.2f, %.2f)  [heartbeat=%d gravity_fx=%d portal_fx=%d footsteps=%d]\n",
                     g_lh.prev_gravity_normal.x,
                     g_lh.prev_gravity_normal.y,
                     g_lh.prev_gravity_normal.z,
                     lh_heartbeat.GetBool() ? 1 : 0,
                     lh_gravity_fx.GetBool() ? 1 : 0,
                     lh_portal_fx.GetBool() ? 1 : 0,
                     lh_footsteps.GetBool() ? 1 : 0);
}

void Cmd_LH_Test_f(const idCmdArgs &args) {
    lh_sync_cvars();

    if (args.Argc() < 2) {
        gameLocal.Printf("Usage: lh_test <effect>\n");
        gameLocal.Printf("Effects: front back left right ceiling_left headshot melee plasma acid freeze\n");
        gameLocal.Printf("         explosion fall bodyinspirit wrench wrench_swing wrench_metal lighter\n");
        gameLocal.Printf("         rifle sniper crawler crawler_throw autocannon autocannon_grenade\n");
        gameLocal.Printf("         acidsprayer acidbomb hider leech_plasma leech_freeze leech_lightning\n");
        gameLocal.Printf("         leech_sunbeam leech_drain spiritbow spiritbow_draw spiritwalk\n");
        gameLocal.Printf("         spiritwalk_exit spiritlow deathwalk deathwalk_hit revive portal\n");
        gameLocal.Printf("         gravity wallwalk shuttle shuttle_tractor shuttle_impact mountedgun\n");
        gameLocal.Printf("         heal basin heartbeat death jumppad forcefield reload switch\n");
        return;
    }

    const char *eff = args.Argv(1);
    bool ok = LH_Prey_TriggerTestEffect(eff, lh_is_left_handed(), lh_is_stabilised());
    gameLocal.Printf("[LH] lh_test '%s' -> %s\n", eff, ok ? "SENT" : "UNKNOWN OR DISABLED");
}

#endif /* !LH_STANDALONE_TEST */

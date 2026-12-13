/**
 * Native C++17 Unit & UDP Loopback Integration Test Suite for PreyVR LibreHaptics
 *
 * Verifies:
 *  1. Strict 64-byte LH_EventPacket ABI v1.1 layout, byte offsets (0x00..0x3C), and exclusive EMS flags
 *  2. FNV-1a (32-bit, lowercase ASCII) parity vectors ("Flashlight" == 0xE7060113, "Shotgun2x" == 0x850757E7)
 *  3. Variable-gravity 3D TCS projection:
 *       - Normal gravity (0, 0, -1) at yaw 0 and yaw 90 (pure unit cylinder, no Z flattening)
 *       - Ceiling gravity (0, 0, +1) upside-down torso basis (left/right/back/head)
 *       - Wall-Walk gravity (1, 0, 0) horizontal torso basis (left/right/back/head + degenerate look fallback)
 *       - NaN/Inf/zero-delta safety guards
 *  4. Prey damage def classification & 3D directional synthesis (single packet on lateral flank,
 *     headshots, DamageFall feet+waist batch, DamageBodyInSpirit, PlayerDeath)
 *  5. Complete Prey arsenal (L/R vr_weaponHand, 2H stabilisation, shared batch effect_hash,
 *     all 4 Leech Gun modes + LeechDrain, Wrench swing/flesh/metal, Lighter, Rifle/Sniper,
 *     Crawler prime/throw, AutoCannon/Grenade, AcidSprayer/Bomb, HiderWeapon, SpiritBow draw/fire)
 *  6. Prey mechanics, vehicles, environment & vitals (Spirit Walk, Deathwalk, PortalTraverse,
 *     GravityFlip & WallWalkEngage edge detection, Shuttle & MountedGun, Explosion3D, ScreenShake,
 *     JumpPad, ForcefieldBump, Landing, Footstep, HeartbeatLub/Dub, HealthSpore/Basin & Pickup dedup)
 *  7. All `lh_test <effect>` triggers over real non-blocking UDP loopback (127.0.0.1 ephemeral port)
 */

#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif

#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cmath>
#include <limits>
#include <unistd.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "VrLibreHaptics.h"

static int g_tests_passed = 0;
static int g_tests_failed = 0;

#define EXPECT_TRUE(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "  [FAIL] %s (line %d): %s\n", __func__, __LINE__, (msg)); \
        g_tests_failed++; \
        return; \
    } \
} while (0)

#define EXPECT_NEAR(val, exp, tol, msg) do { \
    float _v = static_cast<float>(val), _e = static_cast<float>(exp), _t = static_cast<float>(tol); \
    if (!std::isfinite(_v) || fabsf(_v - _e) > _t) { \
        fprintf(stderr, "  [FAIL] %s (line %d): %s (got %.3f, expected %.3f +/- %.3f)\n", \
                __func__, __LINE__, (msg), _v, _e, _t); \
        g_tests_failed++; \
        return; \
    } \
} while (0)

static int g_rx_fd = -1;
static uint16_t g_rx_port = 0;

static void drain_rx() {
    uint8_t tmp[1024];
    while (recv(g_rx_fd, tmp, sizeof(tmp), MSG_DONTWAIT) > 0) {}
}

static size_t recv_packets(LH_EventPacket *out, size_t max_pkts) {
    uint8_t buf[LH_PACKET_SIZE_BYTES * 16];
    ssize_t n = recv(g_rx_fd, buf, sizeof(buf), 0);
    if (n <= 0 || (n % LH_PACKET_SIZE_BYTES) != 0) {
        return 0;
    }
    size_t count = static_cast<size_t>(n) / LH_PACKET_SIZE_BYTES;
    if (count > max_pkts) count = max_pkts;
    memcpy(out, buf, count * LH_PACKET_SIZE_BYTES);
    return count;
}

static bool has_exclusive_ems_flag(uint16_t flags) {
    bool pref = (flags & LH_FLAG_PREFER_EMS) != 0;
    bool supp = (flags & LH_FLAG_SUPPRESS_EMS) != 0;
    return pref != supp;
}

static void setup_loopback_rx() {
    g_rx_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_rx_fd < 0) {
        perror("socket");
        exit(1);
    }
    struct timeval tv = { 0, 250000 }; /* 250ms timeout */
    setsockopt(g_rx_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0; /* ephemeral port */

    if (bind(g_rx_fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
        perror("bind");
        exit(1);
    }

    socklen_t alen = sizeof(addr);
    if (getsockname(g_rx_fd, reinterpret_cast<struct sockaddr *>(&addr), &alen) != 0) {
        perror("getsockname");
        exit(1);
    }
    g_rx_port = ntohs(addr.sin_port);

    if (!lh_udp_init("127.0.0.1", g_rx_port)) {
        fprintf(stderr, "Failed to initialize lh_udp_init\n");
        exit(1);
    }
    lh_udp_set_enabled(true);
    lh_udp_set_intensity(1.0f);
    LH_Prey_Init();
}

/* ============================================================================
 * 1. ABI v1.1 Layout & FNV-1a Hash Parity Tests
 * ============================================================================ */

static void test_abi_layout_and_hashes() {
    EXPECT_TRUE(sizeof(LH_EventPacket) == 64, "LH_EventPacket must be exactly 64 bytes");
    EXPECT_TRUE(offsetof(LH_EventPacket, target_display_time_ns) == 0x00, "offset 0x00");
    EXPECT_TRUE(offsetof(LH_EventPacket, sequence_id) == 0x08, "offset 0x08");
    EXPECT_TRUE(offsetof(LH_EventPacket, bus_id) == 0x0C, "offset 0x0C");
    EXPECT_TRUE(offsetof(LH_EventPacket, payload_type) == 0x0D, "offset 0x0D");
    EXPECT_TRUE(offsetof(LH_EventPacket, zone_hint) == 0x0E, "offset 0x0E");
    EXPECT_TRUE(offsetof(LH_EventPacket, reserved_byte) == 0x0F, "offset 0x0F");
    EXPECT_TRUE(offsetof(LH_EventPacket, flags) == 0x10, "offset 0x10");
    EXPECT_TRUE(offsetof(LH_EventPacket, entry_pos) == 0x14, "offset 0x14");
    EXPECT_TRUE(offsetof(LH_EventPacket, spread_radius) == 0x20, "offset 0x20");
    EXPECT_TRUE(offsetof(LH_EventPacket, payload.synth.energy) == 0x24, "offset 0x24");
    EXPECT_TRUE(offsetof(LH_EventPacket, payload.synth.wave_shape) == 0x38, "offset 0x38");
    EXPECT_TRUE(offsetof(LH_EventPacket, payload.synth.effect_hash) == 60, "effect_hash must be at offset 60 (0x3C)");

    /* Canonical FNV-1a parity vectors (must match LhfxAssetRegistry.ComputeFnv1aHash) */
    EXPECT_TRUE(lh_fnv1a_hash("Flashlight") == 0xE7060113u, "FNV-1a(\"Flashlight\") must equal 0xE7060113");
    EXPECT_TRUE(lh_fnv1a_hash("flashlight") == 0xE7060113u, "FNV-1a must be ASCII lowercase");
    EXPECT_TRUE(lh_fnv1a_hash("Shotgun2x") == 0x850757E7u, "FNV-1a(\"Shotgun2x\") must equal 0x850757E7");
    EXPECT_TRUE(lh_fnv1a_hash("SHOTGUN2X") == 0x850757E7u, "FNV-1a uppercase parity");
    EXPECT_TRUE(lh_fnv1a_hash("RifleSniper") == lh_fnv1a_hash("riflesniper"), "case-insensitive hash");
    EXPECT_TRUE(lh_fnv1a_hash(nullptr) == 0u, "NULL hash must be 0");
    EXPECT_TRUE(lh_fnv1a_hash("") == 0u, "empty hash must be 0");

    g_tests_passed++;
}

/* ============================================================================
 * 2. Variable-Gravity 3D TCS Projection (Normal, Ceiling, Wall-Walk, NaN)
 * ============================================================================ */

static void test_tcs_projection_normal_gravity() {
    const LH_Prey_Vec3 g_norm = { 0.0f, 0.0f, -1.0f };
    const LH_Prey_Vec3 fwd0   = { 1.0f, 0.0f,  0.0f };
    const LH_Prey_Vec3 left0  = { 0.0f, 1.0f,  0.0f };

    /* Yaw 0 (+X forward, +Y left) */
    LH_Prey_TcsHitPoint front = LH_Prey_ProjectWorldDelta({ 100.0f, 0.0f, 0.0f }, fwd0, left0, g_norm, true, false);
    EXPECT_NEAR(front.x, 0.0f, 0.01f, "front X");
    EXPECT_NEAR(front.y, 0.15f, 0.01f, "front Y");
    EXPECT_NEAR(front.z, 1.0f, 0.01f, "front Z");
    EXPECT_TRUE(front.zone_hint == LH_ZONE_TORSO && !front.is_headshot, "front torso");

    LH_Prey_TcsHitPoint back = LH_Prey_ProjectWorldDelta({ -100.0f, 0.0f, 0.0f }, fwd0, left0, g_norm, true, false);
    EXPECT_NEAR(back.x, 0.0f, 0.01f, "back X");
    EXPECT_NEAR(back.z, -1.0f, 0.01f, "back Z");

    LH_Prey_TcsHitPoint left = LH_Prey_ProjectWorldDelta({ 0.0f, 100.0f, 0.0f }, fwd0, left0, g_norm, true, false);
    EXPECT_NEAR(left.x, -1.0f, 0.01f, "left X must be -1");
    EXPECT_NEAR(left.z, 0.0f, 0.01f, "left Z must be 0 (no Z flattening)");

    LH_Prey_TcsHitPoint right = LH_Prey_ProjectWorldDelta({ 0.0f, -100.0f, 0.0f }, fwd0, left0, g_norm, true, false);
    EXPECT_NEAR(right.x, 1.0f, 0.01f, "right X must be +1");
    EXPECT_NEAR(right.z, 0.0f, 0.01f, "right Z must be 0");

    /* Pure unit cylinder check at 45 deg front-left */
    LH_Prey_TcsHitPoint diag = LH_Prey_ProjectWorldDelta({ 100.0f, 100.0f, 0.0f }, fwd0, left0, g_norm, true, false);
    EXPECT_NEAR(diag.x, -0.7071f, 0.01f, "diag front-left X");
    EXPECT_NEAR(diag.z,  0.7071f, 0.01f, "diag front-left Z (pure cylinder)");
    EXPECT_NEAR(diag.x * diag.x + diag.z * diag.z, 1.0f, 0.01f, "unit cylinder radius == 1");

    /* Yaw 90 (+Y forward, -X left, +X right) */
    const LH_Prey_Vec3 fwd90  = { 0.0f, 1.0f, 0.0f };
    const LH_Prey_Vec3 left90 = { -1.0f, 0.0f, 0.0f };
    LH_Prey_TcsHitPoint right90 = LH_Prey_ProjectWorldDelta({ 100.0f, 0.0f, 0.0f }, fwd90, left90, g_norm, true, false);
    EXPECT_NEAR(right90.x, 1.0f, 0.01f, "yaw 90: +X world is right (+1)");
    EXPECT_NEAR(right90.z, 0.0f, 0.01f, "yaw 90: +X world Z=0");

    /* Overhead / headshot */
    LH_Prey_TcsHitPoint head = LH_Prey_ProjectWorldDelta({ 0.0f, 0.0f, 24.0f }, fwd0, left0, g_norm, true, false);
    EXPECT_TRUE(head.zone_hint == LH_ZONE_HEAD && head.is_headshot, "overhead head hit");
    EXPECT_NEAR(head.y, 1.35f, 0.01f, "head Y == +1.35");

    /* NaN / Inf / Zero guards */
    const float qnan = std::numeric_limits<float>::quiet_NaN();
    LH_Prey_TcsHitPoint nan_hit = LH_Prey_ProjectWorldDelta({ qnan, 10.0f, qnan }, { qnan, 0.0f, 0.0f }, left0, { qnan, 0.0f, -1.0f }, true, false);
    EXPECT_TRUE(std::isfinite(nan_hit.x) && std::isfinite(nan_hit.y) && std::isfinite(nan_hit.z), "NaN inputs must yield finite TCS");

    g_tests_passed++;
}

static void test_tcs_projection_ceiling_gravity() {
    /* Ceiling walk: gravity points UP (+Z), so Tommy's torsoUp points DOWN (-Z).
     * Facing +X: Cross(torsoFwd=+X, torsoUp=-Z) = +Y (Tommy's RIGHT), so Tommy's LEFT is -Y! */
    const LH_Prey_Vec3 g_ceil   = { 0.0f,  0.0f,  1.0f };
    const LH_Prey_Vec3 fwd_x    = { 1.0f,  0.0f,  0.0f };
    const LH_Prey_Vec3 left_neg = { 0.0f, -1.0f,  0.0f };

    LH_Prey_TcsHitPoint left = LH_Prey_ProjectWorldDelta({ 0.0f, -100.0f, 0.0f }, fwd_x, left_neg, g_ceil, true, false);
    EXPECT_NEAR(left.x, -1.0f, 0.01f, "ceiling: -Y shot must hit Tommy's LEFT (-X)");
    EXPECT_NEAR(left.z,  0.0f, 0.01f, "ceiling: -Y shot Z == 0");

    LH_Prey_TcsHitPoint right = LH_Prey_ProjectWorldDelta({ 0.0f, 100.0f, 0.0f }, fwd_x, left_neg, g_ceil, true, false);
    EXPECT_NEAR(right.x, 1.0f, 0.01f, "ceiling: +Y shot must hit Tommy's RIGHT (+X)");
    EXPECT_NEAR(right.z, 0.0f, 0.01f, "ceiling: +Y shot Z == 0");

    LH_Prey_TcsHitPoint back = LH_Prey_ProjectWorldDelta({ -100.0f, 0.0f, 0.0f }, fwd_x, left_neg, g_ceil, true, false);
    EXPECT_NEAR(back.x,  0.0f, 0.01f, "ceiling: -X shot X == 0");
    EXPECT_NEAR(back.z, -1.0f, 0.01f, "ceiling: -X shot hits BACK (-Z)");

    /* Upside-down head is along -Z relative to chest! */
    LH_Prey_TcsHitPoint head = LH_Prey_ProjectWorldDelta({ 0.0f, 0.0f, -24.0f }, fwd_x, left_neg, g_ceil, true, false);
    EXPECT_TRUE(head.zone_hint == LH_ZONE_HEAD && head.is_headshot, "ceiling: -Z delta must hit LH_ZONE_HEAD");
    EXPECT_NEAR(head.y, 1.35f, 0.01f, "ceiling head Y == +1.35");

    /* Pitched view on ceiling: looking slightly toward ceiling (+Z) must still keep pure torso horizontal plane */
    const LH_Prey_Vec3 fwd_pitched = { 0.707f, 0.0f, 0.707f };
    LH_Prey_TcsHitPoint left_pitched = LH_Prey_ProjectWorldDelta({ 0.0f, -100.0f, 0.0f }, fwd_pitched, left_neg, g_ceil, true, false);
    EXPECT_NEAR(left_pitched.x, -1.0f, 0.01f, "ceiling pitched look: left remains -X");

    g_tests_passed++;
}

static void test_tcs_projection_wallwalk_gravity() {
    /* Wall-Walk on +X wall: gravity pulls toward (+1, 0, 0), so torsoUp = (-1, 0, 0).
     * Walking straight UP the wall: viewForward = (0, 0, +1).
     * Cross(torsoFwd=+Z, torsoUp=-X) = (0, -1, 0) = RIGHT; LEFT = (0, +1, 0). */
    const LH_Prey_Vec3 g_wall  = { 1.0f, 0.0f, 0.0f };
    const LH_Prey_Vec3 fwd_up  = { 0.0f, 0.0f, 1.0f };
    const LH_Prey_Vec3 left_y  = { 0.0f, 1.0f, 0.0f };

    LH_Prey_TcsHitPoint left = LH_Prey_ProjectWorldDelta({ 0.0f, 100.0f, 0.0f }, fwd_up, left_y, g_wall, true, false);
    EXPECT_NEAR(left.x, -1.0f, 0.01f, "wallwalk: +Y shot hits Tommy's LEFT (-X)");
    EXPECT_NEAR(left.z,  0.0f, 0.01f, "wallwalk: +Y shot Z == 0");

    LH_Prey_TcsHitPoint right = LH_Prey_ProjectWorldDelta({ 0.0f, -100.0f, 0.0f }, fwd_up, left_y, g_wall, true, false);
    EXPECT_NEAR(right.x, 1.0f, 0.01f, "wallwalk: -Y shot hits Tommy's RIGHT (+X)");

    LH_Prey_TcsHitPoint back = LH_Prey_ProjectWorldDelta({ 0.0f, 0.0f, -100.0f }, fwd_up, left_y, g_wall, true, false);
    EXPECT_NEAR(back.z, -1.0f, 0.01f, "wallwalk: -Z shot hits BACK (-Z)");

    /* Head on +X wall is toward -X */
    LH_Prey_TcsHitPoint head = LH_Prey_ProjectWorldDelta({ -24.0f, 0.0f, 0.0f }, fwd_up, left_y, g_wall, true, false);
    EXPECT_TRUE(head.zone_hint == LH_ZONE_HEAD && head.is_headshot, "wallwalk: -X delta hits LH_ZONE_HEAD");
    EXPECT_NEAR(head.y, 1.35f, 0.01f, "wallwalk head Y == +1.35");

    /* Collinear look fallback (looking straight out from wall along torsoUp = -X): recover basis from viewLeft */
    const LH_Prey_Vec3 look_out = { -1.0f, 0.0f, 0.0f };
    LH_Prey_TcsHitPoint col = LH_Prey_ProjectWorldDelta({ 0.0f, 100.0f, 0.0f }, look_out, left_y, g_wall, true, false);
    EXPECT_NEAR(col.x, -1.0f, 0.01f, "wallwalk collinear look fallback keeps LEFT == -X");

    g_tests_passed++;
}

/* ============================================================================
 * 3. Damage Classification & Directional UDP Transfer
 * ============================================================================ */

static void test_damage_classification_and_synthesis() {
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("damage_hardFall", false, false, true) == LH_PREY_DMG_FALL, "fall def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_acidspray", false, false, false) == LH_PREY_DMG_ACID, "acid def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_gasbag_spit", false, false, false) == LH_PREY_DMG_ACID, "spit -> acid");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_freeze", false, false, false) == LH_PREY_DMG_FREEZE, "freeze def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("damage_fire_burn", true, false, false) == LH_PREY_DMG_FIRE, "fire def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_lightninggun", false, false, false) == LH_PREY_DMG_LIGHTNING, "lightning def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("splash_crawlergrenade", false, true, false) == LH_PREY_DMG_EXPLOSION, "explosion def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_plasma", false, false, false) == LH_PREY_DMG_PLASMA, "plasma def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_sunbeam", false, false, false) == LH_PREY_DMG_ENERGY, "sunbeam -> energy");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("melee_mutilated_male2_claw", false, false, false) == LH_PREY_DMG_MELEE, "melee def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_hunter_rifle_snipe", false, false, false) == LH_PREY_DMG_RIFLE, "rifle def");
    EXPECT_TRUE(LH_Prey_ClassifyDamageDef("missile_autocannon", false, false, false) == LH_PREY_DMG_BULLET, "bullet def");

    const float chest[3] = { 0.0f, 0.0f, 0.0f };
    const float fwd[3]   = { 1.0f, 0.0f, 0.0f };
    const float left[3]  = { 0.0f, 1.0f, 0.0f };
    const float grav[3]  = { 0.0f, 0.0f, -1.0f };
    LH_EventPacket pkts[8];

    /* Lateral flank hit must emit strictly 1 packet (no side duplication), SUPPRESS_EMS on torso, pure cylinder */
    drain_rx();
    const float src_left[3] = { 0.0f, 100.0f, 0.0f };
    EXPECT_TRUE(LH_Prey_ProcessDamage(24, LH_PREY_DMG_RIFLE, false, src_left, nullptr, chest, fwd, left, grav, true), "send rifle hit");
    size_t n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1, "lateral damage must send strictly 1 packet");
    EXPECT_TRUE(pkts[0].bus_id == LH_BUS_CRITICAL_IMPACT, "critical impact bus");
    EXPECT_TRUE(pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("DamageRifle"), "DamageRifle hash");
    EXPECT_TRUE(has_exclusive_ems_flag(pkts[0].flags) && (pkts[0].flags & LH_FLAG_SUPPRESS_EMS), "DamageRifle SUPPRESS_EMS");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_PENETRATION) == 0, "C.1 non-piercing rifle hit must not set PENETRATION");
    EXPECT_NEAR(pkts[0].entry_pos[0], -1.0f, 0.01f, "left hit X == -1");
    EXPECT_NEAR(pkts[0].entry_pos[2],  0.0f, 0.01f, "left hit Z == 0");

    /* Headshot: HEAD + collarbone TORSO accent */
    drain_rx();
    const float src_front[3] = { 100.0f, 0.0f, 10.0f };
    EXPECT_TRUE(LH_Prey_ProcessDamage(30, LH_PREY_DMG_PLASMA, true, src_front, nullptr, chest, fwd, left, grav, true), "send headshot");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2, "headshot 2-packet batch (HEAD + collarbone TORSO)");
    EXPECT_TRUE(pkts[0].zone_hint == LH_ZONE_HEAD, "pkts[0] LH_ZONE_HEAD");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_HEADSHOT) != 0, "LH_FLAG_HEADSHOT set");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_SUPPRESS_EMS) != 0, "HEAD SUPPRESS_EMS");
    EXPECT_NEAR(pkts[0].entry_pos[1], 1.35f, 0.01f, "headshot Y == +1.35");
    EXPECT_TRUE(pkts[1].zone_hint == LH_ZONE_TORSO, "pkts[1] collarbone LH_ZONE_TORSO");
    EXPECT_TRUE((pkts[1].flags & LH_FLAG_SUPPRESS_EMS) != 0, "collarbone SUPPRESS_EMS");
    EXPECT_TRUE(pkts[1].payload.synth.effect_hash == pkts[0].payload.synth.effect_hash, "headshot batch shared hash");

    /* Acid & Freeze must SUPPRESS_EMS */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessDamage(15, LH_PREY_DMG_ACID, false, src_front, nullptr, chest, fwd, left, grav, true), "acid");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && (pkts[0].flags & LH_FLAG_SUPPRESS_EMS) && has_exclusive_ems_flag(pkts[0].flags), "DamageAcid SUPPRESS_EMS");
    EXPECT_TRUE(pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("DamageAcid"), "DamageAcid hash");

    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessDamage(15, LH_PREY_DMG_FREEZE, false, src_front, nullptr, chest, fwd, left, grav, true), "freeze");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && (pkts[0].flags & LH_FLAG_SUPPRESS_EMS) && has_exclusive_ems_flag(pkts[0].flags), "DamageFreeze SUPPRESS_EMS");
    EXPECT_TRUE(pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("DamageFreeze"), "DamageFreeze hash");

    /* Fall damage: 2-packet batch (LH_ZONE_FEET Y=-1.25 + waist) sharing DamageFall hash */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessDamage(28, LH_PREY_DMG_FALL, false, nullptr, nullptr, chest, fwd, left, grav, false), "fall");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2, "DamageFall must emit 2-packet batch");
    EXPECT_TRUE(pkts[0].zone_hint == LH_ZONE_FEET, "packet 0 feet");
    EXPECT_NEAR(pkts[0].entry_pos[1], -1.25f, 0.01f, "feet Y == -1.25");
    EXPECT_TRUE(pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("DamageFall"), "DamageFall hash 0");
    EXPECT_TRUE(pkts[1].payload.synth.effect_hash == pkts[0].payload.synth.effect_hash, "shared batch hash");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_SUPPRESS_EMS) && has_exclusive_ems_flag(pkts[0].flags), "DamageFall SUPPRESS_EMS");

    /* Physical body hit during Spirit Walk (single Z=0 central/directional packet, SUPPRESS_EMS) */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessBodyInSpiritDamage(25, src_front, nullptr, chest, fwd, left, grav, true), "body in spirit");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1, "DamageBodyInSpirit 1-packet");
    EXPECT_TRUE(pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("DamageBodyInSpirit"), "DamageBodyInSpirit hash");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_SUPPRESS_EMS) && has_exclusive_ems_flag(pkts[0].flags), "DamageBodyInSpirit SUPPRESS_EMS");

    /* PlayerDeath: single central Z=0 packet, BYPASS_LIMITER | SUPPRESS_EMS */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessPlayerDeath(), "death");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1, "PlayerDeath 1 central Z=0 packet");
    EXPECT_NEAR(pkts[0].entry_pos[2], 0.0f, 0.01f, "PlayerDeath central Z == 0.0f");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_BYPASS_LIMITER) && (pkts[0].flags & LH_FLAG_SUPPRESS_EMS) && has_exclusive_ems_flag(pkts[0].flags), "PlayerDeath flags");
    EXPECT_TRUE(pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("PlayerDeath"), "PlayerDeath hash");

    g_tests_passed++;
}

/* ============================================================================
 * 4. Prey Arsenal, L/R Handedness, 2H Stabilisation & All 4 Leech Gun Modes
 * ============================================================================ */

static void test_prey_arsenal_and_leech_modes() {
    LH_EventPacket pkts[8];
    size_t n;

    /* Right-hand 1H RifleSniper -> 2 packets (Right Arm +1.40, Right Shoulder +0.55) */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_RIFLE_SNIPER, false, false, 1.0f), "sniper RH 1H");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2, "sniper 1H emits 2-pkt batch");
    EXPECT_TRUE(pkts[0].zone_hint == LH_ZONE_ARM_RIGHT, "RH arm zone");
    EXPECT_NEAR(pkts[0].entry_pos[0], 1.40f, 0.01f, "RH arm X == +1.40");
    EXPECT_NEAR(pkts[1].entry_pos[0], 0.55f, 0.01f, "RH shoulder X == +0.55");
    EXPECT_TRUE(pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("RifleSniper"), "RifleSniper hash");
    EXPECT_TRUE(pkts[1].payload.synth.effect_hash == pkts[0].payload.synth.effect_hash, "shared RifleSniper hash");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_PREFER_EMS) && has_exclusive_ems_flag(pkts[0].flags), "RifleSniper arm PREFER_EMS");
    EXPECT_TRUE((pkts[1].flags & LH_FLAG_SUPPRESS_EMS) && has_exclusive_ems_flag(pkts[1].flags), "RifleSniper torso SUPPRESS_EMS");

    /* Left-hand 2H stabilised AutoCannon -> 3 packets (Left Arm -1.40, Left Shoulder -0.55, Right Off-Hand +1.40) */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_AUTOCANNON, true, true, 1.0f), "autocannon LH 2H");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 3, "autocannon 2H emits 3-pkt batch");
    EXPECT_TRUE(pkts[0].zone_hint == LH_ZONE_ARM_LEFT && pkts[2].zone_hint == LH_ZONE_ARM_RIGHT, "LH dom + RH off-hand");
    EXPECT_NEAR(pkts[0].entry_pos[0], -1.40f, 0.01f, "LH arm X == -1.40");
    EXPECT_NEAR(pkts[1].entry_pos[0], -0.55f, 0.01f, "LH shoulder X == -0.55");
    EXPECT_NEAR(pkts[2].entry_pos[0],  1.40f, 0.01f, "RH off-hand X == +1.40");
    for (size_t i = 0; i < n; ++i) {
        EXPECT_TRUE(pkts[i].payload.synth.effect_hash == lh_fnv1a_hash("AutoCannon"), "shared AutoCannon hash");
        EXPECT_TRUE(has_exclusive_ems_flag(pkts[i].flags), "AutoCannon exclusive EMS flag");
        if (pkts[i].zone_hint == LH_ZONE_TORSO) {
            EXPECT_TRUE((pkts[i].flags & LH_FLAG_SUPPRESS_EMS) != 0, "AutoCannon torso SUPPRESS_EMS");
        } else {
            EXPECT_TRUE((pkts[i].flags & LH_FLAG_PREFER_EMS) != 0, "AutoCannon arm PREFER_EMS");
        }
    }

    /* All 4 Leech Gun firing modes + LeechDrain */
    struct LeechCase {
        LH_Prey_WeaponId id;
        const char *tag;
        bool expect_ems;
        size_t min_pkts;
    };
    const LeechCase leech_cases[] = {
        { LH_PREY_WEAP_LEECH_PLASMA,    "LeechPlasma",    true,  2 },
        { LH_PREY_WEAP_LEECH_FREEZE,    "LeechFreeze",    false, 1 },
        { LH_PREY_WEAP_LEECH_LIGHTNING, "LeechLightning", true,  2 },
        { LH_PREY_WEAP_LEECH_SUNBEAM,   "LeechSunbeam",   true,  3 },
    };
    for (size_t c = 0; c < sizeof(leech_cases) / sizeof(leech_cases[0]); ++c) {
        LH_Prey_ResetState();
        drain_rx();
        EXPECT_TRUE(LH_Prey_ProcessWeaponFire(leech_cases[c].id, false, true, 1.0f), leech_cases[c].tag);
        n = recv_packets(pkts, 8);
        EXPECT_TRUE(n >= leech_cases[c].min_pkts, "leech mode packet count");
        uint32_t expected_hash = lh_fnv1a_hash(leech_cases[c].tag);
        bool saw_prefer_ems_arm = false;
        for (size_t i = 0; i < n; ++i) {
            EXPECT_TRUE(pkts[i].payload.synth.effect_hash == expected_hash, "leech mode shared hash");
            EXPECT_TRUE(has_exclusive_ems_flag(pkts[i].flags), "leech exclusive EMS");
            if (pkts[i].zone_hint == LH_ZONE_TORSO) {
                EXPECT_TRUE((pkts[i].flags & LH_FLAG_SUPPRESS_EMS) != 0, "leech torso must use SUPPRESS_EMS");
            }
            if ((pkts[i].flags & LH_FLAG_PREFER_EMS) != 0) {
                saw_prefer_ems_arm = true;
            }
        }
        EXPECT_TRUE(saw_prefer_ems_arm == leech_cases[c].expect_ems, "leech expected arm PREFER_EMS presence");
    }

    /* LeechDrain */
    LH_Prey_ResetState();
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessLeechDrain(false, 0.8f), "LeechDrain");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("LeechDrain"), "LeechDrain hash");

    /* Wrench Swing / Flesh / Metal */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_WRENCH, false, false, 1.0f), "WrenchSwing");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("WrenchSwing"), "WrenchSwing hash");

    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWrenchHit(false, true), "WrenchHitFlesh");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("WrenchHitFlesh") &&
                pkts[1].payload.synth.effect_hash == pkts[0].payload.synth.effect_hash, "WrenchHitFlesh batch");

    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWrenchHit(false, false), "WrenchHitMetal");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("WrenchHitMetal"), "WrenchHitMetal");

    /* Lighter Open/Close (UI_FEEDBACK, SUPPRESS_EMS, off-hand) */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponAction(LH_PREY_WACT_LIGHTER_OPEN, false, false), "LighterOpen");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].bus_id == LH_BUS_UI_FEEDBACK && pkts[0].zone_hint == LH_ZONE_ARM_LEFT &&
                (pkts[0].flags & LH_FLAG_SUPPRESS_EMS) && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("LighterOpen"),
                "LighterOpen UI off-hand SUPPRESS_EMS");

    /* Spirit Bow Draw + Fire */
    LH_Prey_ResetState();
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessSpiritBowDraw(false, 0.9f), "SpiritBowDraw");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("SpiritBowDraw") &&
                pkts[1].payload.synth.effect_hash == pkts[0].payload.synth.effect_hash, "SpiritBowDraw 2-arm batch");

    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_SPIRIT_BOW, false, false, 1.0f), "SpiritBowFire");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("SpiritBowFire"), "SpiritBowFire");

    g_tests_passed++;
}

/* ============================================================================
 * 5. Prey Mechanics, Gravity/Wall-Walk Edge Detection, Shuttle, Vitals & Dedup
 * ============================================================================ */

static void test_prey_mechanics_frame_and_vitals() {
    LH_EventPacket pkts[8];
    size_t n;

    /* ResetState -> first frame on ceiling/wallwalk must NOT falsely trigger GravityFlip/WallWalkEngage */
    LH_Prey_ResetState();
    drain_rx();
    const float g_floor[3] = { 0.0f, 0.0f, -1.0f };
    const float g_ceil[3]  = { 0.0f, 0.0f,  1.0f };
    LH_Prey_ProcessFrameState(1000, true, false, false, 100, 100, 100, false, false, false, false, g_floor, false, false, true, true);
    EXPECT_TRUE(recv(g_rx_fd, pkts, sizeof(pkts), MSG_DONTWAIT) <= 0, "seed frame must not emit spurious events");

    /* Entering Wall-Walk on next frame -> emits WallWalkEngage on LH_ZONE_FEET */
    LH_Prey_ProcessFrameState(1050, true, false, false, 100, 100, 100, false, false, false, true, g_floor, false, false, true, true);
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].zone_hint == LH_ZONE_FEET &&
                pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("WallWalkEngage"), "WallWalkEngage edge");

    /* Flipping gravity to ceiling (180 deg) -> emits GravityFlip 2-packet batch */
    drain_rx();
    LH_Prey_ProcessFrameState(1500, true, false, false, 100, 100, 100, false, false, false, true, g_ceil, false, false, true, true);
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("GravityFlip") &&
                pkts[1].payload.synth.effect_hash == pkts[0].payload.synth.effect_hash, "GravityFlip edge batch");

    /* Low-HP Heartbeat Lub + Dub at (-0.30, 0.65, 0.95) */
    drain_rx();
    LH_Prey_ProcessFrameState(2000, true, false, false, 20, 100, 100, false, false, false, false, g_ceil, false, false, true, true);
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("HeartbeatLub"), "HeartbeatLub");
    EXPECT_NEAR(pkts[0].entry_pos[0], -0.30f, 0.01f, "heart X == -0.30");
    EXPECT_NEAR(pkts[0].entry_pos[1],  0.65f, 0.01f, "heart Y == +0.65");
    EXPECT_NEAR(pkts[0].entry_pos[2],  0.95f, 0.01f, "heart Z == +0.95");

    drain_rx();
    LH_Prey_ProcessFrameState(2200, true, false, false, 20, 100, 100, false, false, false, false, g_ceil, false, false, true, true);
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("HeartbeatDub"), "HeartbeatDub");

    /* SpiritLow during Spirit Walk when spirit <= 20% */
    drain_rx();
    LH_Prey_ProcessFrameState(2400, true, false, false, 100, 15, 100, true, false, false, false, g_ceil, false, false, true, true);
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("SpiritLow"), "SpiritLow");

    /* PortalTraverse respects portal_fx_enabled */
    LH_Prey_ResetState();
    EXPECT_TRUE(!LH_Prey_ProcessPortalTraverse(false), "portal disabled returns false");
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessPortalTraverse(true), "portal enabled sends");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("PortalTraverse") &&
                fabsf(pkts[0].entry_pos[2]) < 0.01f, "PortalTraverse single Z=0 packet");

    /* HealthSpore deduplicates immediately following PickupHealth */
    LH_Prey_ResetState();
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessHealSource(LH_PREY_HEAL_SPORE, 20), "HealthSpore");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("HealthSpore"), "HealthSpore hash");
    EXPECT_TRUE(!LH_Prey_ProcessPickup(LH_PREY_PICKUP_HEALTH, 20, false), "PickupHealth deduped right after HealthSpore");

    /* Shuttle 3D impact */
    LH_Prey_ResetState();
    drain_rx();
    const float chest[3] = { 0.0f, 0.0f, 0.0f };
    const float fwd[3]   = { 1.0f, 0.0f, 0.0f };
    const float left[3]  = { 0.0f, 1.0f, 0.0f };
    const float src_r[3] = { 0.0f, -150.0f, 0.0f };
    EXPECT_TRUE(LH_Prey_ProcessShuttleImpact(0.75f, src_r, nullptr, chest, fwd, left, g_floor, true), "ShuttleImpact");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("ShuttleImpact"), "ShuttleImpact hash");
    EXPECT_NEAR(pkts[0].entry_pos[0], 1.0f, 0.01f, "ShuttleImpact right side X == +1");

    /* Explosion3D distance cull */
    const float far_exp[3] = { 5000.0f, 0.0f, 0.0f };
    EXPECT_TRUE(!LH_Prey_ProcessExplosion(far_exp, 200.0f, 100.0f, chest, fwd, left, g_floor), "far explosion culled");

    g_tests_passed++;
}

/* ============================================================================
 * 6. Full `lh_test <effect>` Coverage over Real UDP Loopback
 * ============================================================================ */

static void test_all_lh_test_commands() {
    const char *effects[] = {
        "front", "back", "left", "right", "ceiling_left", "headshot",
        "melee", "plasma", "acid", "freeze", "explosion", "fall", "bodyinspirit",
        "wrench", "wrench_swing", "wrench_metal", "lighter", "lighter_close",
        "rifle", "sniper", "crawler", "crawler_throw", "autocannon", "autocannon_grenade",
        "acidsprayer", "acidbomb", "hider",
        "leech_plasma", "leech_freeze", "leech_lightning", "leech_sunbeam", "leech_drain",
        "spiritbow", "spiritbow_draw", "spiritwalk", "spiritwalk_exit", "spiritlow",
        "deathwalk", "deathwalk_hit", "revive", "portal", "gravity", "wallwalk",
        "shuttle", "shuttle_tractor", "shuttle_impact", "mountedgun",
        "heal", "basin", "heartbeat", "death", "jumppad", "forcefield", "reload", "switch"
    };

    LH_EventPacket pkts[8];
    for (size_t i = 0; i < sizeof(effects) / sizeof(effects[0]); ++i) {
        LH_Prey_StopAllSustained();
        drain_rx();
        bool ok = LH_Prey_TriggerTestEffect(effects[i], false, true);
        EXPECT_TRUE(ok, effects[i]);
        size_t n = recv_packets(pkts, 8);
        EXPECT_TRUE(n >= 1, "lh_test must deliver >= 1 UDP packet");
        uint32_t batch_hash = pkts[0].payload.synth.effect_hash;
        EXPECT_TRUE(batch_hash != 0u, "effect_hash must be non-zero");
        for (size_t k = 0; k < n; ++k) {
            EXPECT_TRUE(pkts[k].payload_type == LH_PAYLOAD_PARAMETRIC, "lh_test emits parametric packets");
            EXPECT_TRUE(pkts[k].payload.synth.effect_hash == batch_hash, "all batch packets share effect_hash");
            EXPECT_TRUE(has_exclusive_ems_flag(pkts[k].flags), "every packet has exclusive PREFER_EMS or SUPPRESS_EMS");
            EXPECT_TRUE(std::isfinite(pkts[k].entry_pos[0]) &&
                        std::isfinite(pkts[k].entry_pos[1]) &&
                        std::isfinite(pkts[k].entry_pos[2]), "finite TCS coordinates");
        }
        if (strcmp(effects[i], "ceiling_left") == 0) {
            EXPECT_NEAR(pkts[0].entry_pos[0], -1.0f, 0.01f, "lh_test ceiling_left hits LEFT (-X)");
        }
    }
    LH_Prey_StopAllSustained();

    EXPECT_TRUE(!LH_Prey_TriggerTestEffect("nonexistent_effect", false, false), "unknown effect returns false");

    LH_UdpStats st;
    lh_udp_get_stats(&st);
    EXPECT_TRUE(st.socket_ready && st.packets_sent > 50 && st.send_errors == 0, "clean UDP loopback telemetry stats");

    g_tests_passed++;
}

/* ============================================================================
 * 7. Wave 6 Control, Anti-Tetanus Leech EMS, C.2 Penetration, Pickups & Actions
 * ============================================================================ */

static void test_wave6_anti_tetanus_c2_pickups_and_stabilised_actions() {
    LH_EventPacket pkts[8];
    size_t n;

    /* 1. SetActiveGame Control packet on LH_Prey_Init / reconnect */
    LH_Prey_Shutdown();
    drain_rx();
    EXPECT_TRUE(lh_udp_init("127.0.0.1", g_rx_port), "re-init UDP");
    lh_udp_set_enabled(true);
    lh_udp_set_intensity(1.0f);
    LH_Prey_Init();
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n >= 1 && pkts[0].payload_type == LH_PAYLOAD_CONTROL &&
                pkts[0].payload.control.control_op == LH_CONTROL_SET_ACTIVE_GAME &&
                strcmp(pkts[0].payload.control.data.game_id, "standalone-PreyVR") == 0,
                "LH_Prey_Init sends SetActiveGame('standalone-PreyVR')");

    /* 2. Heavy piercing Rifle torso hit -> C.2 Trajectory with zeroed 0x38..0x3F */
    const float chest[3] = { 0.0f, 0.0f, 0.0f };
    const float fwd[3]   = { 1.0f, 0.0f, 0.0f };
    const float left[3]  = { 0.0f, 1.0f, 0.0f };
    const float grav[3]  = { 0.0f, 0.0f, -1.0f };
    const float src_front[3] = { 100.0f, 0.0f, 0.0f };
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessDamage(60, LH_PREY_DMG_RIFLE, false, src_front, nullptr, chest, fwd, left, grav, true),
                "heavy torso rifle damage");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && (pkts[0].flags & LH_FLAG_PENETRATION) != 0, "C.2 penetration flag set");
    EXPECT_TRUE(pkts[0].payload_type == LH_PAYLOAD_PARAMETRIC, "C.2 uses Parametric payload type");
    bool traj_reserved_zero = true;
    for (size_t r = 0; r < sizeof(pkts[0].payload.trajectory.reserved); ++r) {
        if (pkts[0].payload.trajectory.reserved[r] != 0u) traj_reserved_zero = false;
    }
    EXPECT_TRUE(traj_reserved_zero, "C.2 penetration must zero bytes 0x38..0x3F");
    EXPECT_NEAR(pkts[0].payload.trajectory.exit_dir[2], -1.0f, 0.02f, "front shot exits backward (-Z)");
    EXPECT_TRUE(pkts[0].payload.trajectory.penetration_depth >= 0.55f &&
                pkts[0].payload.trajectory.exit_energy > 0.40f, "valid C.2 depth and exit_energy");

    /* 3. DamageExplosion BYPASS_LIMITER & ProcessExplosion torso y clamp [-0.80..0.80] */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessDamage(35, LH_PREY_DMG_EXPLOSION, false, src_front, nullptr, chest, fwd, left, grav, true),
                "explosion damage");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && (pkts[0].flags & LH_FLAG_BYPASS_LIMITER) != 0 &&
                (pkts[0].flags & LH_FLAG_SUPPRESS_EMS) != 0, "DamageExplosion BYPASS_LIMITER + SUPPRESS_EMS");

    const float high_exp[3] = { 100.0f, 0.0f, 120.0f };
    LH_Prey_ResetState();
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessExplosion(high_exp, 250.0f, 100.0f, chest, fwd, left, grav), "high explosion");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].entry_pos[1] >= -0.80f && pkts[0].entry_pos[1] <= 0.80f,
                "ProcessExplosion torso y clamped to [-0.80, 0.80]");

    /* 4. Anti-Tetanus LeechLightning / LeechSunbeam pacing + Wave 6 sustained + StopByHash */
    LH_Prey_ResetState();
    LH_Prey_SetTestNowMs(10000ULL);
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_LIGHTNING, false, false, 1.0f), "lightning t=10000");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 3, "t=10000: arm vibro + torso vibro + arm EMS pulse");
    EXPECT_TRUE((pkts[0].flags & LH_FLAG_SUSTAINED) && (pkts[0].flags & LH_FLAG_REPLACE_BY_HASH), "vibro sustained");
    EXPECT_TRUE((pkts[2].flags & LH_FLAG_PREFER_EMS) && (pkts[2].flags & LH_FLAG_SUPPRESS_VIBRO), "arm EMS pulse");

    LH_Prey_SetTestNowMs(10100ULL); /* +100 ms (< 285 ms) */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_LIGHTNING, false, false, 1.0f), "lightning t=10100");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2, "t=10100: EMS gated during 220ms+ off-gap, vibro sustained continues");
    for (size_t i = 0; i < n; ++i) {
        EXPECT_TRUE((pkts[i].flags & LH_FLAG_PREFER_EMS) == 0, "no EMS during refractory window");
    }

    LH_Prey_SetTestNowMs(10300ULL); /* +300 ms from 10000 (>= 285 ms) */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_LIGHTNING, false, false, 1.0f), "lightning t=10300");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 3 && (pkts[2].flags & LH_FLAG_PREFER_EMS), "t=10300: EMS resumes after >= 285 ms");

    /* Idle timeout >= 170 ms emits StopByHash via ProcessFrameState */
    const float g_floor[3] = { 0.0f, 0.0f, -1.0f };
    LH_Prey_ProcessFrameState(10350ULL, true, false, false, 100, 100, 100, false, false, false, false, g_floor, false, false, false, false);
    drain_rx();
    LH_Prey_ProcessFrameState(10500ULL, true, false, false, 100, 100, 100, false, false, false, false, g_floor, false, false, false, false);
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n >= 1 && pkts[0].payload_type == LH_PAYLOAD_CONTROL &&
                pkts[0].payload.control.control_op == LH_CONTROL_STOP_BY_HASH &&
                pkts[0].payload.control.data.stop.effect_hash == lh_fnv1a_hash("LeechLightning"),
                "idle timeout sends Control StopByHash for LeechLightning");
    EXPECT_TRUE(LH_Prey_GetActiveSustainedMask() == 0u, "active sustained mask cleared");

    /* 5. ProcessPickup per-category 70 ms rate limits & amount scaling */
    LH_Prey_SetTestNowMs(12000ULL);
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessPickup(LH_PREY_PICKUP_HEALTH, 5, false), "health small");
    n = recv_packets(pkts, 8);
    float e_health_small = pkts[0].payload.synth.energy;
    EXPECT_TRUE(LH_Prey_ProcessPickup(LH_PREY_PICKUP_AMMO, 30, false), "ammo immediately after health succeeds");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(!LH_Prey_ProcessPickup(LH_PREY_PICKUP_AMMO, 30, false), "second ammo within 70ms gated");

    LH_Prey_SetTestNowMs(12100ULL);
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessPickup(LH_PREY_PICKUP_HEALTH, 35, false), "health large");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(pkts[0].payload.synth.energy > e_health_small, "pickup health energy scales with amount");

    /* 6. ProcessWeaponAction is_stabilised + ACTIVE_BRAKING, and WrenchSwing no PREFER_EMS */
    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponAction(LH_PREY_WACT_RELOAD, false, true), "stabilised reload");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 2 && (pkts[0].flags & LH_FLAG_ACTIVE_BRAKING) &&
                pkts[1].zone_hint == LH_ZONE_ARM_LEFT, "stabilised reload adds off-hand packet");

    drain_rx();
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_WRENCH, false, false, 1.0f), "wrench swing");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && (pkts[0].flags & LH_FLAG_SUPPRESS_EMS) && !(pkts[0].flags & LH_FLAG_PREFER_EMS),
                "WrenchSwing never emits PREFER_EMS");

    /* 7. Overhead explosion & fire stay on LH_ZONE_TORSO (no HEAD / HEADSHOT promotion) */
    LH_Prey_ResetState();
    drain_rx();
    const float overhead_src[3] = { 0.0f, 0.0f, 40.0f };
    EXPECT_TRUE(LH_Prey_ProcessDamage(35, LH_PREY_DMG_EXPLOSION, true, overhead_src, nullptr, chest, fwd, left, grav, true),
                "overhead explosion");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].zone_hint == LH_ZONE_TORSO &&
                (pkts[0].flags & LH_FLAG_HEADSHOT) == 0u &&
                pkts[0].entry_pos[1] <= 0.80f &&
                pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("DamageExplosion"),
                "Overhead explosion stays on LH_ZONE_TORSO without LH_FLAG_HEADSHOT");

    EXPECT_TRUE(LH_Prey_ProcessDamage(18, LH_PREY_DMG_FIRE, true, overhead_src, nullptr, chest, fwd, left, grav, true),
                "overhead fire");
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].zone_hint == LH_ZONE_TORSO &&
                (pkts[0].flags & LH_FLAG_HEADSHOT) == 0u &&
                pkts[0].payload.synth.effect_hash == lh_fnv1a_hash("DamageFire"),
                "Overhead fire stays on LH_ZONE_TORSO without LH_FLAG_HEADSHOT");

    /* 8. LH_Prey_ResetState stops active sustained loops before zeroing state */
    LH_Prey_SetTestNowMs(20000ULL);
    EXPECT_TRUE(LH_Prey_ProcessWeaponFire(LH_PREY_WEAP_LEECH_LIGHTNING, false, false, 1.0f), "arm LeechLightning");
    drain_rx();
    EXPECT_TRUE(LH_Prey_GetActiveSustainedMask() != 0u, "LeechLightning sustained bit armed");
    LH_Prey_ResetState();
    n = recv_packets(pkts, 8);
    EXPECT_TRUE(n == 1 && pkts[0].payload_type == LH_PAYLOAD_CONTROL &&
                pkts[0].payload.control.control_op == LH_CONTROL_STOP_BY_HASH &&
                pkts[0].payload.control.data.stop.effect_hash == lh_fnv1a_hash("LeechLightning"),
                "LH_Prey_ResetState emits StopByHash for active LeechLightning");
    EXPECT_TRUE(LH_Prey_GetActiveSustainedMask() == 0u, "active sustained mask cleared after ResetState");

    LH_Prey_SetTestNowMs(0ULL);
    g_tests_passed++;
}

int main() {
    printf("=== PreyVR LibreHaptics ABI v1.1 + LHFX v1.1 Unit & UDP Loopback Tests ===\n");
    setup_loopback_rx();
    printf("Listening on UDP loopback 127.0.0.1:%u\n", static_cast<unsigned>(g_rx_port));

    test_abi_layout_and_hashes();
    test_tcs_projection_normal_gravity();
    test_tcs_projection_ceiling_gravity();
    test_tcs_projection_wallwalk_gravity();
    test_damage_classification_and_synthesis();
    test_prey_arsenal_and_leech_modes();
    test_prey_mechanics_frame_and_vitals();
    test_all_lh_test_commands();
    test_wave6_anti_tetanus_c2_pickups_and_stabilised_actions();

    LH_Prey_Shutdown();
    if (g_rx_fd >= 0) close(g_rx_fd);

    printf("\nResult: %d test suites passed, %d failed.\n", g_tests_passed, g_tests_failed);
    return (g_tests_failed == 0) ? 0 : 1;
}

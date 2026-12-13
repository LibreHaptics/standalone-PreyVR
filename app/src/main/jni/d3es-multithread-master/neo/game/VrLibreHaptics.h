/**
 * LibreHaptics (Loom Engine) Spatial Telemetry & Synthesis Bridge for PreyVR
 * File: VrLibreHaptics.h (ABI v1.1 + LHFX v1.1)
 *
 * Native idTech 4 / Human Head Studios Prey (2006) VR integration for Meta Quest
 * standalone (arm64-v8a):
 *   - Sends strict 64-byte LH_EventPacket frames via non-blocking POSIX UDP
 *     (127.0.0.1:19800) to LibreHaptics Player Lite (:loom_service).
 *   - Gravity-aware 3D Torso Coordinate System (TCS) projection supporting
 *     normal floor gravity, Wall-Walks, Gravity Switches, ceiling walking,
 *     and spherical gravity zones.
 *
 * Defensive modding guarantees:
 *   - Zero background threads (strictly main game thread, monotonic rate-limited)
 *   - Zero heap allocations on hot path (stack-allocated LH_EventPacket batches)
 *   - Non-blocking POSIX UDP socket (O_NONBLOCK / MSG_DONTWAIT) with silent error isolation
 */

#ifndef VR_LIBREHAPTICS_H
#define VR_LIBREHAPTICS_H

#include <stdint.h>
#include <stdbool.h>
#include "lh_udp_client.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Spatial Projection Types (Prey Variable-Gravity World -> LibreHaptics TCS)
 * ============================================================================ */

typedef struct {
    float x;
    float y;
    float z;
} LH_Prey_Vec3;

typedef struct {
    float   x;
    float   y;
    float   z;
    uint8_t zone_hint;
    bool    is_headshot;
} LH_Prey_TcsHitPoint;

typedef enum {
    LH_PREY_DMG_BULLET         = 0,
    LH_PREY_DMG_RIFLE          = 1,
    LH_PREY_DMG_MELEE          = 2,
    LH_PREY_DMG_PLASMA         = 3,
    LH_PREY_DMG_ENERGY         = 4,
    LH_PREY_DMG_LIGHTNING      = 5,
    LH_PREY_DMG_ACID           = 6,
    LH_PREY_DMG_FIRE           = 7,
    LH_PREY_DMG_FREEZE         = 8,
    LH_PREY_DMG_EXPLOSION      = 9,
    LH_PREY_DMG_FALL           = 10,
    LH_PREY_DMG_BODY_IN_SPIRIT = 11
} LH_Prey_DamageKind;

typedef enum {
    LH_PREY_WEAP_UNKNOWN            = 0,
    LH_PREY_WEAP_WRENCH             = 1,
    LH_PREY_WEAP_RIFLE              = 2,
    LH_PREY_WEAP_RIFLE_SNIPER       = 3,
    LH_PREY_WEAP_CRAWLER_THROW      = 4,
    LH_PREY_WEAP_AUTOCANNON         = 5,
    LH_PREY_WEAP_AUTOCANNON_GRENADE = 6,
    LH_PREY_WEAP_ACID_SPRAYER       = 7,
    LH_PREY_WEAP_ACID_BOMB          = 8,
    LH_PREY_WEAP_LEECH_PLASMA       = 9,
    LH_PREY_WEAP_LEECH_FREEZE       = 10,
    LH_PREY_WEAP_LEECH_LIGHTNING    = 11,
    LH_PREY_WEAP_LEECH_SUNBEAM      = 12,
    LH_PREY_WEAP_HIDER              = 13,
    LH_PREY_WEAP_SPIRIT_BOW         = 14
} LH_Prey_WeaponId;

typedef enum {
    LH_PREY_WACT_LIGHTER_OPEN  = 0,
    LH_PREY_WACT_LIGHTER_CLOSE = 1,
    LH_PREY_WACT_CRAWLER_PRIME = 2,
    LH_PREY_WACT_RELOAD        = 3,
    LH_PREY_WACT_SWITCH        = 4
} LH_Prey_WeaponAction;

typedef enum {
    LH_PREY_PICKUP_HEALTH = 0,
    LH_PREY_PICKUP_AMMO   = 1,
    LH_PREY_PICKUP_WEAPON = 2,
    LH_PREY_PICKUP_SPIRIT = 3
} LH_Prey_PickupKind;

typedef enum {
    LH_PREY_HEAL_SPORE = 0,
    LH_PREY_HEAL_BASIN = 1
} LH_Prey_HealSource;

/* ============================================================================
 * Lifecycle & Pure Testable Entry Points (host unit tests + PreyVR hooks)
 * ============================================================================ */

void LH_Prey_Init(void);
void LH_Prey_Shutdown(void);
void LH_Prey_ResetState(void);

/**
 * Projects a Prey world-space delta (sourcePos - playerChestPos) onto the
 * LibreHaptics Torso Coordinate System (TCS: -X Left / +X Right,
 * -Y Waist / +Y Head, -Z Back / +Z Front) using a local orthonormal torso
 * basis (torsoForward, torsoRight, torsoUp) derived from -gravityNormal and
 * viewForward projected onto the plane orthogonal to torsoUp.
 *
 * When gravityNormal == (0, 0, -1), reduces 1:1 to standard idTech 4
 * cylindrical projection. Torso hits stay on the pure unit cylinder (ux, y, uz)
 * with zero Z flattening and zero lateral hit duplication.
 */
LH_Prey_TcsHitPoint LH_Prey_ProjectWorldDelta(
    LH_Prey_Vec3 world_delta,
    LH_Prey_Vec3 view_forward,
    LH_Prey_Vec3 view_left,
    LH_Prey_Vec3 gravity_normal,
    bool has_exact_height,
    bool force_headshot
);

/**
 * Classifies a Prey damageDef name and dictionary flags into LH_Prey_DamageKind.
 */
LH_Prey_DamageKind LH_Prey_ClassifyDamageDef(
    const char *damage_def_name,
    bool dict_burn,
    bool dict_has_radius,
    bool attacker_is_world
);

/**
 * Directional 3D player damage synthesis (LH_BUS_CRITICAL_IMPACT).
 */
bool LH_Prey_ProcessDamage(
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
);

/**
 * Physical body hit while Tommy is Spirit Walking (distinct warning).
 */
bool LH_Prey_ProcessBodyInSpiritDamage(
    int damage_amount,
    const float source_pos[3],
    const float fallback_dir_to_player[3],
    const float body_chest_pos[3],
    const float body_forward[3],
    const float body_left[3],
    const float gravity_normal[3],
    bool has_exact_source_height
);

bool LH_Prey_ProcessPlayerDeath(void);

/* Prey Arsenal */
bool LH_Prey_ProcessWeaponFire(
    LH_Prey_WeaponId weapon,
    bool is_left_hand,
    bool is_stabilised,
    float power_scale
);

bool LH_Prey_ProcessWrenchHit(
    bool is_left_hand,
    bool hit_flesh
);

bool LH_Prey_ProcessLeechDrain(
    bool is_left_hand,
    float progress_norm
);

bool LH_Prey_ProcessSpiritBowDraw(
    bool is_left_hand,
    float draw_norm
);

bool LH_Prey_ProcessWeaponAction(
    LH_Prey_WeaponAction action,
    bool is_left_hand,
    bool is_stabilised
);

/* Prey Mechanics: Spirit Walk, Deathwalk, Portals, Gravity, Vehicles */
bool LH_Prey_ProcessSpiritWalkEnter(void);
bool LH_Prey_ProcessSpiritWalkExit(void);
bool LH_Prey_ProcessSpiritLow(int spirit_pct);

bool LH_Prey_ProcessDeathwalkEnter(void);
bool LH_Prey_ProcessDeathwalkWraithHit(int damage_amount);
bool LH_Prey_ProcessDeathwalkRevive(void);

bool LH_Prey_ProcessPortalTraverse(bool portal_fx_enabled);
bool LH_Prey_ProcessGravityFlip(bool gravity_fx_enabled, float angle_deg);
bool LH_Prey_ProcessWallWalkEngage(bool gravity_fx_enabled);

bool LH_Prey_ProcessShuttleFire(void);
bool LH_Prey_ProcessShuttleTractor(float intensity_norm);
bool LH_Prey_ProcessShuttleImpact(
    float impact_norm,
    const float impact_pos[3],
    const float fallback_dir[3],
    const float player_chest_pos[3],
    const float view_forward[3],
    const float view_left[3],
    const float gravity_normal[3],
    bool has_exact_pos
);
bool LH_Prey_ProcessMountedGunFire(void);

/* Environment, Explosions, Movement & Vitals */
bool LH_Prey_ProcessExplosion(
    const float explosion_pos[3],
    float radius,
    float dmg_power,
    const float player_chest_pos[3],
    const float view_forward[3],
    const float view_left[3],
    const float gravity_normal[3]
);

bool LH_Prey_ProcessScreenShake(float shake_volume, float duration_ms);
bool LH_Prey_ProcessJumpPad(void);
bool LH_Prey_ProcessForcefieldBump(
    const float source_pos[3],
    const float player_chest_pos[3],
    const float view_forward[3],
    const float view_left[3],
    const float gravity_normal[3],
    bool has_source_pos
);
bool LH_Prey_ProcessLanding(float impact_delta);
bool LH_Prey_ProcessFootstep(bool footsteps_enabled, float speed_norm);

bool LH_Prey_ProcessHealSource(LH_Prey_HealSource source, int amount);
bool LH_Prey_ProcessPickup(LH_Prey_PickupKind kind, int amount, bool is_left_hand);

/**
 * Per-frame vitals, gravity flip, wall-walk & low-spirit synthesis tick
 * (main game thread, strictly non-blocking).
 */
void LH_Prey_ProcessFrameState(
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
);

/**
 * Triggers a named test effect (used by `lh_test <effect>` and unit tests).
 */
bool LH_Prey_TriggerTestEffect(
    const char *effect_name,
    bool is_left_handed,
    bool is_stabilised
);

bool LH_Prey_StopAllSustained(void);
uint32_t LH_Prey_GetActiveSustainedMask(void);

#ifdef LH_STANDALONE_TEST
void LH_Prey_SetTestNowMs(uint64_t now_ms);
#endif

#ifdef __cplusplus
} /* extern "C" */
#endif

/* ============================================================================
 * idTech 4 / PreyVR Engine Hooks (compiled into libgame.so)
 * ============================================================================ */
#if defined(__cplusplus) && !defined(LH_STANDALONE_TEST)

class idPlayer;
class hhPlayer;
class hhWeapon;
class hhWeaponFireController;
class hhVehicle;
class idEntity;
class idDict;
class idVec3;
class idCmdArgs;

void LH_Prey_OnFrame( hhPlayer *player );

void LH_Prey_OnPlayerDamage(
    idPlayer *player,
    idEntity *inflictor,
    idEntity *attacker,
    const idVec3 &dir,
    const char *damageDefName,
    const idDict *damageDict,
    int damageAmount,
    bool isHeadshotLocation
);

void LH_Prey_OnSpiritDamage(
    hhPlayer *player,
    idEntity *inflictor,
    idEntity *attacker,
    const idVec3 &dir,
    const char *damageDefName,
    const idDict *damageDict,
    int spiritDamage
);

void LH_Prey_OnSpiritProxyDamage(
    hhPlayer *player,
    idEntity *proxyBody,
    idEntity *inflictor,
    idEntity *attacker,
    const idVec3 &dir,
    const char *damageDefName,
    float damageScale
);

void LH_Prey_OnPlayerDeath( hhPlayer *player, bool enteringDeathwalk );
void LH_Prey_OnSpiritWalkEnter( hhPlayer *player );
void LH_Prey_OnSpiritWalkExit( hhPlayer *player );
void LH_Prey_OnDeathwalkEnter( hhPlayer *player );
void LH_Prey_OnDeathwalkWraithHit( hhPlayer *player, int amount );
void LH_Prey_OnDeathwalkRevive( hhPlayer *player );

void LH_Prey_OnPortalTraverse( hhPlayer *player );
void LH_Prey_OnVehiclePortalTraverse( hhVehicle *vehicle );
void LH_Prey_OnGravitySwitch( idEntity *activator, const idVec3 &newGravity );

void LH_Prey_OnWeaponFire( hhWeapon *weapon, hhWeaponFireController *controller, bool isAltFire );
void LH_Prey_OnWrenchHit( hhPlayer *owner, bool hitFlesh );
void LH_Prey_OnCrawlerPrime( hhWeapon *weapon );
void LH_Prey_OnLeechDrain( hhPlayer *owner, float progressNorm );
void LH_Prey_OnSpiritBowDraw( hhWeapon *weapon, float drawNorm );
void LH_Prey_OnWeaponReload( hhWeapon *weapon );
void LH_Prey_OnWeaponSwitch( hhPlayer *player );
void LH_Prey_OnLighterToggle( hhPlayer *player, bool opened );

void LH_Prey_OnVehicleFire( hhVehicle *vehicle, bool isDockedGun );
void LH_Prey_OnShuttleTractor( hhVehicle *vehicle );
void LH_Prey_OnShuttleImpact(
    hhVehicle *vehicle,
    float impactNorm,
    const idVec3 &impactPos,
    const idVec3 &impactDir,
    bool hasPos
);

void LH_Prey_OnRadiusExplosion(
    const idVec3 &origin,
    float radius,
    float dmgPower,
    bool localPlayerWasDamaged
);

void LH_Prey_OnScreenShake( idPlayer *player, float shakeVolume, float durationMs );
void LH_Prey_OnJumpPad( hhPlayer *player );
void LH_Prey_OnForcefieldBump( idEntity *hitEntity, const idVec3 &fieldOrigin );
void LH_Prey_OnPlayerCrashLand( hhPlayer *player, float delta, bool dealtDamage );
void LH_Prey_OnPlayerFootstep( hhPlayer *player, float horizSpeed );

void LH_Prey_OnHealthSpore( hhPlayer *player, int amount );
void LH_Prey_OnHealthBasin( hhPlayer *player, int amount );
void LH_Prey_OnPlayerPickup( hhPlayer *player, LH_Prey_PickupKind kind, int amount );

/* Console commands registered in game/Prey/sys_preycmds.cpp */
void Cmd_LH_Status_f( const idCmdArgs &args );
void Cmd_LH_Test_f( const idCmdArgs &args );

#endif /* __cplusplus && !LH_STANDALONE_TEST */

#endif /* VR_LIBREHAPTICS_H */

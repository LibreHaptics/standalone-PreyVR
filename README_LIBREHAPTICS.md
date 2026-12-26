# PreyVR + LibreHaptics (Prey 2006 VR for Meta Quest)

Native **LibreHaptics (ABI v1.1 + LHFX v1.1)** integration for [Team-Beef-Studios/PreyVR](https://github.com/Team-Beef-Studios/PreyVR) (Human Head Studios Prey 2006, idTech 4 + OpenXR, `arm64-v8a`), streaming strict 64-byte `LH_EventPacket` frames directly to **LibreHaptics Player Lite** (`org.librehaptics.player.quest`) over non-blocking local UDP (`127.0.0.1:19800`) with `:loom_service` OOM protection (`BIND_AUTO_CREATE | BIND_IMPORTANT`).

The release APK preserves PreyVR Enhanced Edition's bundled demo/mod assets and `vr_support.pk4`, and automatically switches to the full retail campaign when original Prey `.pk4` files are placed in `/sdcard/PreyVR/preybase/`.

---

## Architecture Highlights

- **Zero background threads & zero hot-path heap allocations:** All telemetry is synthesized synchronously on the main game thread (`libgame.so`) with stack-allocated `LH_EventPacket` batches and monotonic rate limiters.
- **Non-blocking POSIX UDP (`O_NONBLOCK` / `MSG_DONTWAIT`):** Missing or restarting LibreHaptics Player Lite never stalls VR frame pacing or throws errors.
- **Variable-Gravity 3D TCS Projection (`LH_Prey_ProjectWorldDelta`):** Unlike standard idTech 4 titles, Prey lets Tommy walk on walls (Wall-Walks), upside-down on ceilings (Gravity Switches), and inside spherical gravity zones. Instead of hardcoding world `+Z` as torso-up, every 3D impact vector `(sourcePos - playerChestPos)` is projected onto Tommy's live orthonormal local torso basis:
  - `torsoUp = -normalize(gravityNormal)` (defaults to `(0, 0, +1)` in normal gravity)
  - `torsoForward = normalize(viewForward - torsoUp * dot(viewForward, torsoUp))` (with automatic `viewLeft` fallback when looking straight along `±torsoUp`)
  - `torsoRight = normalize(cross(torsoForward, torsoUp))`
  - Torso hits remain on the pure normalized unit cylinder `(ux, y, uz)` without Z flattening or lateral packet duplication. When standing upside-down on a ceiling (`gravityNormal == (0, 0, +1)`) or horizontally on a wall (`gravityNormal == (1, 0, 0)`), shots from Tommy's left still land cleanly on `-X`, headshots on `LH_ZONE_HEAD` (`Y = +1.35`), and back hits on `-Z`.
- **Explicit EMS Modality Control (`ABI v1.1`):** Sharp kinetic impacts, melee hits, plasma/energy/lightning hits, weapons recoil, forcefields, and `DamageBodyInSpirit` explicitly set `LH_FLAG_PREFER_EMS`; explosions, acid/fire/freeze burns, falls, Spirit Walk transitions, portals, gravity flips, wall-walks, heartbeat, healing, pickups, and UI cues explicitly set `LH_FLAG_SUPPRESS_EMS`.
- **Full VR Handedness & Two-Handed Stabilisation:** Honors `vr_weaponHand` (`0` = Right, `1` = Left) and two-handed stabilisation (`weaponModifier && weaponTwoHand`), coordinating dominant arm, shoulder, and off-hand packets under a shared `effect_hash`.
- **Backwards Compatibility Preserved:** Upstream `ExternalHapticsService` and controller vibration hooks remain intact.

---

## Installation on Meta Quest

### Option A — 1-Click via LibreHaptics Player Lite (Recommended)
1. Open **LibreHaptics Player Lite** on your Meta Quest and refresh the game catalog (`↻ GitHub`).
2. Select **PreyVR (Prey 2006 VR)** and tap **Install**.
   *(If stock PreyVR from SideQuest is installed with a different signing key, uninstall it first — your retail `.pk4` files and saves in `/sdcard/PreyVR/` are preserved).*

### Option B — Manual Sideload (SideQuest / ADB)
1. Uninstall stock PreyVR if installed from SideQuest (your assets and saves in `/sdcard/PreyVR/` remain untouched).
2. Download `PreyVR-1.2.4.1-arm64.apk` from **GitHub Releases** (or build locally) and install via SideQuest or ADB:
   ```bash
   ./install_to_quest.sh
   ```
   *(Optional: pass `--sync-assets` to push retail `pak000.pk4`–`pak004.pk4` from `~/.local/share/Steam/steamapps/common/Prey/base` or `$PREY_DIR/base` to `/sdcard/PreyVR/preybase/`.)*

### Running on Headset
1. Launch **LibreHaptics Player Lite** and connect your haptic vest/arms (TrueGear / bHaptics / OWO / DIY).
2. Launch **PreyVR** — it automatically binds `:loom_service` (OOM protection) and streams 64-byte `LH_EventPacket` frames to `127.0.0.1:19800`.

---

## Console Variables & Commands (`preyconfig.cfg`)

| Cvar / Command | Default | Description |
|---|---|---|
| `lh_enable` | `"1"` | Enables / disables LibreHaptics UDP telemetry |
| `lh_host` | `"127.0.0.1"` | `UdpEventReceiver` target IP address |
| `lh_port` | `"19800"` | `UdpEventReceiver` target UDP port |
| `lh_intensity` | `"1.0"` | Global intensity multiplier (`0.0 .. 2.0`) |
| `lh_heartbeat` | `"1"` | Dynamic low-HP heartbeat (*lub-dub*, 72–126 BPM) at `(-0.30, 0.65, 0.95)` when HP ≤ 30 |
| `lh_gravity_fx` | `"1"` | Enables `GravityFlip` and `WallWalkEngage` spatial cues |
| `lh_portal_fx` | `"1"` | Enables `PortalTraverse` spatial transition wave |
| `lh_footsteps` | `"0"` | Optional subtle footstep pulses on `LH_ZONE_FEET` (off by default) |
| `lh_debug` | `"0"` | Log LibreHaptics events to game console |
| `lh_status` | *(command)* | Prints socket status, TX/error counters, active hand, 2H stabilisation, HP/Spirit, gravity vector, Spirit Walk / Deathwalk / Shuttle / Wall-Walk state |
| `lh_test <effect>` | *(command)* | Triggers a live test effect: `front`, `back`, `left`, `right`, `ceiling_left`, `headshot`, `melee`, `plasma`, `acid`, `freeze`, `explosion`, `fall`, `bodyinspirit`, `wrench`, `wrench_swing`, `wrench_metal`, `lighter`, `lighter_close`, `rifle`, `sniper`, `crawler`, `crawler_throw`, `autocannon`, `autocannon_grenade`, `acidsprayer`, `acidbomb`, `hider`, `leech_plasma`, `leech_freeze`, `leech_lightning`, `leech_sunbeam`, `leech_drain`, `spiritbow`, `spiritbow_draw`, `spiritwalk`, `spiritwalk_exit`, `spiritlow`, `deathwalk`, `deathwalk_hit`, `revive`, `portal`, `gravity`, `wallwalk`, `shuttle`, `shuttle_tractor`, `shuttle_impact`, `mountedgun`, `heal`, `basin`, `heartbeat`, `death`, `jumppad`, `forcefield`, `reload`, `switch` |

---

## Custom `.lhfx` Overrides & Muting (`effect_hash`)

Every outgoing parametric `LH_EventPacket` stamps a deterministic 32-bit **FNV-1a (lowercase ASCII)** `effect_hash` at byte offset `0x3C`. All packets within a multi-zone batch share the same `effect_hash` so `UdpEventReceiver` deduplicates `.lhfx` overrides cleanly.

| Category | Effect Tags (`metadata.id`, case-insensitive) |
|---|---|
| **Directional 3D Damage** | `DamageBullet`, `DamageRifle`, `DamageMelee`, `DamagePlasma`, `DamageEnergy`, `DamageLightning`, `DamageAcid`, `DamageFire`, `DamageFreeze`, `DamageExplosion`, `DamageFall`, `DamageBodyInSpirit`, `PlayerDeath` |
| **Prey Arsenal & UI** | `WrenchSwing`, `WrenchHitFlesh`, `WrenchHitMetal`, `LighterOpen`, `LighterClose`, `Rifle`, `RifleSniper`, `CrawlerPrime`, `CrawlerThrow`, `AutoCannon`, `AutoCannonGrenade`, `AcidSprayer`, `AcidBomb`, `LeechDrain`, `LeechPlasma`, `LeechFreeze`, `LeechLightning`, `LeechSunbeam`, `HiderWeapon`, `SpiritBowDraw`, `SpiritBowFire`, `WeaponReload`, `WeaponSwitch` |
| **Spirit Walk & Deathwalk** | `SpiritWalkEnter`, `SpiritWalkExit`, `SpiritLow`, `DeathwalkEnter`, `DeathwalkWraithHit`, `DeathwalkRevive` |
| **Portals, Gravity & Vehicles** | `PortalTraverse`, `GravityFlip`, `WallWalkEngage`, `ShuttleFire`, `ShuttleTractor`, `ShuttleImpact`, `MountedGunFire` |
| **Environment & Vitals** | `Explosion3D`, `ScreenShake`, `JumpPad`, `ForcefieldBump`, `Landing`, `Footstep`, `HeartbeatLub`, `HeartbeatDub`, `HealthSpore`, `HealthBasin`, `PickupHealth`, `PickupAmmo`, `PickupWeapon`, `PickupSpirit` |

- **Zero setup required:** Without custom `.lhfx` files installed, LibreHaptics Player Lite renders all built-in parametric synthesis automatically.
- **Inherit live 3D coordinates:** Set `spatial.default_position: null` with `spatial.mode: "tcs_point"` in a `.lhfx` file to inherit gravity-adjusted 3D hit coordinates from PreyVR.
- **Mute any effect:** Provide a matching `.lhfx` asset with `"is_muted": true` or disabled layers.

---

## Building & Tests

```bash
./build_preyvr_lh.sh          # runs C++17 unit + UDP loopback tests & builds signed Release APK
./build_preyvr_lh.sh Debug    # builds Debug variant (without bundling 1.1 GB data/ assets)
```

Release signing:
- Place a gitignored `keystore.properties` (`storeFile`, `storePassword`, `keyAlias`, `keyPassword`) at the repository root, or pass `-Pkey.store=... -Pkey.store.password=... -Pkey.alias=... -Pkey.alias.password=...` after `Release`.
- If omitted, release builds fall back to the local debug signing config so the APK remains installable and passes `apksigner verify`.

Output APK:
- `PreyVR-1.2.4.1-arm64.apk` (staged at repo root for Release builds, gitignored)
- `app/build/outputs/apk/release/app-release.apk`

---

## Disclaimer

This is an unofficial community integration and is not affiliated with, endorsed by, or sponsored by Human Head Studios, 2K Games, Bethesda Softworks, or ZeniMax Media. All trademarks belong to their respective owners.

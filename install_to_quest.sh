#!/usr/bin/env bash
# =============================================================================
# Quest Sideloading Helper for PreyVR + LibreHaptics
#
# Installs the built APK like standard PreyVR (com.lvonasek.preyvr).
# Optionally syncs retail Prey 2006 (base/pak*.pk4) assets to
# /sdcard/PreyVR/preybase/ when invoked with --sync-assets.
# =============================================================================
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VERSION_NAME="1.2.4.1"
APK_STAGED="${ROOT_DIR}/PreyVR-${VERSION_NAME}-arm64.apk"
APK_RELEASE="${ROOT_DIR}/app/build/outputs/apk/release/app-release.apk"
APK_DEBUG="${ROOT_DIR}/app/build/outputs/apk/debug/app-debug.apk"
PREY_DIR="${PREY_DIR:-${HOME}/.local/share/Steam/steamapps/common/Prey}"

SYNC_ASSETS=false
APK_PATH=""

for arg in "$@"; do
    case "$arg" in
        --sync-assets) SYNC_ASSETS=true ;;
        --debug)       APK_PATH="${APK_DEBUG}" ;;
        --release)
            if [[ -f "${APK_STAGED}" ]]; then
                APK_PATH="${APK_STAGED}"
            else
                APK_PATH="${APK_RELEASE}"
            fi
            ;;
        -h|--help)
            echo "Usage: $0 [--release|--debug] [--sync-assets]"
            echo ""
            echo "Environment variables:"
            echo "  PREY_DIR    Path to retail Prey (2006) install (default: ~/.local/share/Steam/steamapps/common/Prey)"
            exit 0
            ;;
        *)
            echo "Unknown option: $arg" >&2
            exit 1
            ;;
    esac
done

if [[ -z "${APK_PATH}" ]]; then
    if [[ -f "${APK_STAGED}" ]]; then
        APK_PATH="${APK_STAGED}"
    elif [[ -f "${APK_RELEASE}" ]]; then
        APK_PATH="${APK_RELEASE}"
    elif [[ -f "${APK_DEBUG}" ]]; then
        APK_PATH="${APK_DEBUG}"
    else
        echo "ERROR: No built APK found. Run ./build_preyvr_lh.sh first." >&2
        exit 1
    fi
fi

echo "Checking connected ADB device..."
if ! adb get-state >/dev/null 2>&1; then
    echo "ERROR: No Meta Quest detected over ADB. Connect USB and accept the RSA prompt." >&2
    exit 1
fi

echo "Installing ${APK_PATH} ..."
if ! adb install -r "${APK_PATH}"; then
    echo ""
    echo "NOTE: If stock PreyVR from SideQuest is installed with a different signing key,"
    echo "uninstall it first (your retail .pk4 files and saves in /sdcard/PreyVR are kept):"
    echo "  adb uninstall com.lvonasek.preyvr && adb install \"${APK_PATH}\""
    exit 1
fi

if [[ "${SYNC_ASSETS}" == "true" ]]; then
    if [[ ! -d "${PREY_DIR}/base" ]]; then
        echo "ERROR: Retail Prey 'base' directory not found at ${PREY_DIR}/base" >&2
        echo "Set PREY_DIR=/path/to/Prey and re-run with --sync-assets." >&2
        exit 1
    fi

    echo "Ensuring /sdcard/PreyVR/preybase exists on Quest..."
    adb shell mkdir -p /sdcard/PreyVR/preybase
    echo "Pushing Prey base/*.pk4 assets (this may take a few minutes)..."
    for f in "${PREY_DIR}"/base/*.pk4; do
        [[ -f "$f" ]] || continue
        echo "  -> $(basename "$f")"
        adb push "$f" /sdcard/PreyVR/preybase/
    done
fi

echo "[OK] Done! Start LibreHaptics Player Lite first, then launch PreyVR on your Quest."

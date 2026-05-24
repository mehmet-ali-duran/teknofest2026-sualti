#!/usr/bin/env bash
# apply_overlays.sh — DAVE kaynak agacina gerekli degisiklikleri uygular.
# Bu script, repoyu dave_ws/src/ icine clone'ladiktan sonra BIR KEZ calistirilir.
#
# Kullanim:
#   cd ~/dave_ws/src/sualti_bringup
#   bash scripts/apply_overlays.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(dirname "$SCRIPT_DIR")"          # sualti_bringup/
OVERLAYS_DIR="$REPO_DIR/overlays"

# dave_ws tespiti: sualti_bringup/../../ = dave_ws/src/ ustundeki ws
WS_SRC="$(dirname "$REPO_DIR")"              # dave_ws/src/
DAVE_WS="$(dirname "$WS_SRC")"              # dave_ws/

DAVE_MODELS="$WS_SRC/dave/models"

echo "======================================"
echo " sualti_bringup overlay uygulayici"
echo "======================================"
echo "Workspace: $DAVE_WS"
echo "Overlays : $OVERLAYS_DIR"
echo ""

# --- BlueROV2 model.sdf ---
TARGET_MODEL="$DAVE_MODELS/dave_robot_models/description/bluerov2/model.sdf"
if [ ! -f "$TARGET_MODEL" ]; then
    echo "[HATA] $TARGET_MODEL bulunamadi."
    echo "       dave kurulumunu kontrol edin: ~/dave_ws/src/dave/"
    exit 1
fi

echo "[1/2] BlueROV2 model.sdf guncelleniyor..."
cp "$TARGET_MODEL" "${TARGET_MODEL}.bak.$(date +%Y%m%d_%H%M%S)"
cp "$OVERLAYS_DIR/bluerov2_model.sdf" "$TARGET_MODEL"
echo "      Yedek: ${TARGET_MODEL}.bak.* olarak kaydedildi"
echo "      Degisiklik: DAVE UnderwaterCamera sensor eklendi"

# --- dave_ocean_waves.world ---
TARGET_WORLD="$DAVE_MODELS/dave_worlds/worlds/dave_ocean_waves.world"
if [ ! -f "$TARGET_WORLD" ]; then
    echo "[HATA] $TARGET_WORLD bulunamadi."
    exit 1
fi

echo "[2/2] dave_ocean_waves.world guncelleniyor..."
cp "$TARGET_WORLD" "${TARGET_WORLD}.bak.$(date +%Y%m%d_%H%M%S)"
cp "$OVERLAYS_DIR/dave_ocean_waves.world" "$TARGET_WORLD"
echo "      Yedek: ${TARGET_WORLD}.bak.* olarak kaydedildi"
echo "      Degisiklik: TEKNOFEST 2026 parkur elemani (model://parkur_elemani) eklendi"

echo ""
echo "======================================"
echo " Overlay uygulama tamamlandi!"
echo " Simdi build adinini calistirin:"
echo ""
echo "   cd $DAVE_WS"
echo "   colcon build --symlink-install"
echo "   source install/setup.bash"
echo "======================================"

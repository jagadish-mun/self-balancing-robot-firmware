#!/usr/bin/env bash
# Fetches the pinned STM32F4 vendor files into third_party/ (CLAUDE.md section 11).
# Only CMSIS device + core headers, the GCC startup/system templates, and LL headers (no HAL).
# Re-running is safe: it overwrites the same files at the same pinned tags.
set -euo pipefail

CMSIS_DEVICE_TAG=v2.6.12   # STMicroelectronics/cmsis_device_f4
LL_TAG=v1.8.6              # STMicroelectronics/stm32f4xx_hal_driver (LL headers only)
CMSIS_CORE_TAG=5.9.0       # ARM-software/CMSIS_5 (CMSIS/Core/Include)

ROOT="$(cd "$(dirname "$0")/.." && pwd)/third_party"
GH=https://raw.githubusercontent.com

fetch() {  # fetch <url> <dest>
  mkdir -p "$(dirname "$2")"
  curl -fsSL --retry 3 "$1" -o "$2"
}

DEV="$GH/STMicroelectronics/cmsis_device_f4/$CMSIS_DEVICE_TAG"
for f in Include/stm32f4xx.h Include/stm32f411xe.h Include/system_stm32f4xx.h \
         Source/Templates/gcc/startup_stm32f411xe.s Source/Templates/system_stm32f4xx.c \
         LICENSE.md; do
  fetch "$DEV/$f" "$ROOT/cmsis_device_f4/$f"
done

CORE="$GH/ARM-software/CMSIS_5/$CMSIS_CORE_TAG/CMSIS/Core/Include"
for f in core_cm4.h cmsis_version.h cmsis_compiler.h cmsis_gcc.h mpu_armv7.h; do
  fetch "$CORE/$f" "$ROOT/cmsis_core/Include/$f"
done
fetch "$GH/ARM-software/CMSIS_5/$CMSIS_CORE_TAG/LICENSE.txt" "$ROOT/cmsis_core/LICENSE.txt"

LL="$GH/STMicroelectronics/stm32f4xx_hal_driver/$LL_TAG"
for m in bus gpio tim dma usart i2c adc iwdg rcc pwr system utils cortex exti; do
  fetch "$LL/Inc/stm32f4xx_ll_$m.h" "$ROOT/stm32f4xx_ll/Inc/stm32f4xx_ll_$m.h"
done
fetch "$LL/LICENSE.md" "$ROOT/stm32f4xx_ll/LICENSE.md"

cat > "$ROOT/VERSIONS.txt" <<EOF
cmsis_device_f4      $CMSIS_DEVICE_TAG
stm32f4xx_hal_driver $LL_TAG (LL headers only)
CMSIS_5 Core         $CMSIS_CORE_TAG
EOF
echo "third_party/ populated:"
cat "$ROOT/VERSIONS.txt"

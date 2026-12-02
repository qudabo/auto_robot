#!/bin/sh
# Builds this project's hex (same file list as Navigation.X). Run: sh build.sh [name]
set -e
HERE="$(cd "$(dirname "$0")" && pwd -W)"
SRC="$HERE"
LIB="$HERE/ECE118_framework/src"
INC="$HERE/ECE118_framework/include"
CC="/c/Program Files/Microchip/xc32/v6.00/bin/xc32-gcc.exe"
B2H="/c/Program Files/Microchip/xc32/v6.00/bin/xc32-bin2hex.exe"
DFP="C:/Program Files/Microchip/MPLABX/v6.35/packs/Microchip/PIC32MX_DFP/1.7.380"
OBJ="$HERE/obj"
NAME="${1:-hopesdream_bumpers_cw_ccw}"
mkdir -p "$OBJ"
rm -f "$OBJ"/*.o
for f in main Robot TapeService EventCheckers TopHSM TestHarness Navigation Shooter AD; do
    "$CC" -g -x c -c -mprocessor=32MX320F128H -O0 -fno-common -I"$SRC" -I"$INC" -legacy-libc \
        -mdfp="$DFP" -o "$OBJ/$f.o" "$SRC/$f.c"
done
for f in ES_CheckEvents ES_Framework ES_KeyboardInput ES_PostList ES_Queue ES_TattleTale ES_Timers BOARD serial pwm IO_Ports LED RC_Servo; do
    "$CC" -g -x c -c -mprocessor=32MX320F128H -O0 -fno-common -I"$SRC" -I"$INC" -legacy-libc \
        -mdfp="$DFP" -o "$OBJ/$f.o" "$LIB/$f.c"
done
"$CC" -mprocessor=32MX320F128H -o "$HERE/$NAME.elf" "$OBJ"/*.o \
    -Wl,--defsym=__MPLAB_BUILD=1,--script="$HERE/ECE118_framework/bootloader320.ld",--defsym=_min_heap_size=10,--no-code-in-dinit,--no-dinit-in-serial-mem,-Map="$HERE/$NAME.map" \
    -mdfp="$DFP"
"$B2H" "$HERE/$NAME.elf"
echo "Built $HERE/$NAME.hex"

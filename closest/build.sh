#!/bin/sh
# Builds this project's hex with XC32, on macOS or on Windows (Git Bash).
# Run: sh build.sh [name]     -> <name>.hex next to this script
# Override any location with the environment: ECE118, XC32_BIN, DFP.
set -e
NAME="${1:-hopesdream_bumpers_cw_ccw}"

case "$(uname -s)" in
    Darwin)
        HERE="$(cd "$(dirname "$0")" && pwd)"
        EXE=""
        : "${XC32_BIN:=/Applications/microchip/xc32/v6.00/bin}"
        : "${DFP:=/Applications/microchip/mplabx/v6.35/packs/Microchip/PIC32MX_DFP/1.7.380}"
        DEFAULT_LIB="$HOME/ECE118"
        ;;
    *)
        HERE="$(cd "$(dirname "$0")" && pwd -W)"    # Windows path: the compiler can't read /c/...
        EXE=".exe"
        : "${XC32_BIN:=/c/Program Files/Microchip/xc32/v6.00/bin}"
        : "${DFP:=C:/Program Files/Microchip/MPLABX/v6.35/packs/Microchip/PIC32MX_DFP/1.7.380}"
        DEFAULT_LIB="C:/ECE118"
        ;;
esac

# Course library: $ECE118, else a copy next to this script, else the usual install location
if [ -z "$ECE118" ]; then
    if [ -d "$HERE/ECE118_framework" ]; then
        ECE118="$HERE/ECE118_framework"
    else
        ECE118="$DEFAULT_LIB"
    fi
fi
CC="$XC32_BIN/xc32-gcc$EXE"
B2H="$XC32_BIN/xc32-bin2hex$EXE"
for p in "$CC" "$ECE118/src/ES_Framework.c" "$ECE118/bootloader320.ld" "$DFP"; do
    [ -e "$p" ] || { echo "Not found: $p (set ECE118, XC32_BIN or DFP)"; exit 1; }
done

SRC="$HERE"
LIB="$ECE118/src"
INC="$ECE118/include"
OBJ="$HERE/obj"
CFLAGS="-g -x c -c -mprocessor=32MX320F128H -O0 -fno-common -legacy-libc"
mkdir -p "$OBJ"
rm -f "$OBJ"/*.o
for f in main Robot TapeService EventCheckers TopHSM TestHarness Navigation Shooter AD; do
    "$CC" $CFLAGS -I"$SRC" -I"$INC" -mdfp="$DFP" -o "$OBJ/$f.o" "$SRC/$f.c"
done
for f in ES_CheckEvents ES_Framework ES_KeyboardInput ES_PostList ES_Queue ES_TattleTale ES_Timers BOARD serial pwm IO_Ports LED RC_Servo; do
    "$CC" $CFLAGS -I"$SRC" -I"$INC" -mdfp="$DFP" -o "$OBJ/$f.o" "$LIB/$f.c"
done
"$CC" -mprocessor=32MX320F128H -o "$HERE/$NAME.elf" "$OBJ"/*.o \
    -Wl,--defsym=__MPLAB_BUILD=1,--script="$ECE118/bootloader320.ld",--defsym=_min_heap_size=10,--no-code-in-dinit,--no-dinit-in-serial-mem,-Map="$HERE/$NAME.map" \
    -mdfp="$DFP"
"$B2H" "$HERE/$NAME.elf"
echo "Built $HERE/$NAME.hex"

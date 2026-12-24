@echo off
setlocal DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1
title Iceland v2 - read-only USB check
set "ADB=adb.exe"
if exist "platform-tools\adb.exe" set "ADB=platform-tools\adb.exe"
if exist ".\adb.exe" set "ADB=.\adb.exe"
"%ADB%" version >nul 2>&1
if errorlevel 1 goto missing
echo Check that only your own tablet is attached via USB.
"%ADB%" -d get-state
if errorlevel 1 goto connection
set "OUT=iceland-v2-%RANDOM%-%RANDOM%.txt"
if exist "%OUT%" goto failed
echo Reading selected hardware fields. No reboot, flash or upload.
rem Stream the embedded Android script as LF text over a single USB session.
"%ADB%" -d shell -T "tr -d '\r' | sed '1,/^:ANDROID_PAYLOAD$/d' | /system/bin/sh -s" <"%~f0" >"%OUT%" 2>&1
if errorlevel 1 goto partial
%SystemRoot%\System32\findstr.exe /L /C:"RESULT=CORE_FIELDS_READ" "%OUT%" >nul
if errorlevel 1 goto partial
echo Core fields captured. Layout and bootloader still need review.
goto show
:partial
echo Diagnostic or partial report. Check the last lines for errors.
:show
if not exist "%OUT%" goto failed
echo Saved %OUT%. Review before sharing privately.
echo Restore the previous Shell permission in KernelSU if you changed it.
start "" "%SystemRoot%\System32\notepad.exe" "%OUT%"
goto done
:missing
echo Extract this CMD next to adb.exe in platform-tools and retry.
goto done
:connection
echo Check USB, allow debugging on the tablet, and disconnect other USB Android devices.
goto done
:failed
echo No new file created. Check folder permissions or try another folder.
:done
pause
exit /b
:ANDROID_PAYLOAD
# The Windows launcher above stops before this line. No device-side staging.
echo "Iceland v2 / Android inventory / not a flash check"
model=$(getprop ro.product.model)
device=$(getprop ro.product.device)
echo "model=$model device=$device"
if [ "$model" != OPD2513 ] || [ "$device" != OP6547L1 ]; then
    echo "RESULT=MODEL_MISMATCH (no su requested)"
    exit 2
fi
for k in ro.product.vendor.device ro.soc.model ro.build.display.id ro.build.version.release ro.build.version.oplusrom ro.boot.slot_suffix ro.boot.flash.locked ro.boot.verifiedbootstate ro.boot.vbmeta.device_state; do
    echo "$k=$(getprop "$k")"
done
uname -r
grep "^MemTotal:" /proc/meminfo
wm size
echo "=== Shell context ==="
caller=$(id -u)
echo "caller_uid=$caller"
read_inventory() {
    if [ "$caller" = 0 ]; then
        /system/bin/sh -c "$1"
    else
        su -c "$1"
    fi
}
# Only a fixed script is passed to su. Keep permission errors in the report.
read_inventory '
uid=$(id -u)
echo "reader_uid=$uid"
if [ "$uid" != 0 ]; then
    echo "Root UID was not granted."
    exit 3
fi
missing=""
echo "=== Bootconfig, selected keys only (not proof of lock state) ==="
if [ -r /proc/bootconfig ]; then
    grep -E "^androidboot[.](flash[.]locked|verifiedbootstate|vbmeta[.]device_state|slot_suffix)[[:space:]]*=" /proc/bootconfig || echo "No selected boot keys available"
else
    echo "bootconfig unavailable"
fi
echo "=== RAM and reservations ==="
ram=$(grep -i -e "System RAM" -e reserved /proc/iomem)
printf "%s\n" "$ram"
if ! printf "%s\n" "$ram" | grep -i "System RAM" | grep -Eq "^[[:space:]]*[0-9a-fA-F]*[1-9a-fA-F][0-9a-fA-F]*-"; then
    missing="$missing iomem_masked_or_missing"
fi
echo "=== DT: raw bytes, big endian ==="
dt=/sys/firmware/devicetree/base
[ -d "$dt" ] || dt=/proc/device-tree
mem=0
res=0
for f in "$dt"/"#address-cells" "$dt"/"#size-cells" "$dt"/memory/reg "$dt"/memory@*/reg "$dt"/reserved-memory/"#address-cells" "$dt"/reserved-memory/"#size-cells" "$dt"/reserved-memory/*/reg "$dt"/reserved-memory/*/size "$dt"/reserved-memory/*/alloc-ranges; do
    [ -f "$f" ] || continue
    bytes=$(od -An -v -tx1 "$f") || { missing="$missing dt_read_error"; continue; }
    [ -n "$bytes" ] || continue
    echo "$f"
    printf "%s\n" "$bytes"
    case "$f" in
        */reserved-memory/*/reg) res=$((res+1));;
        */memory/reg|*/memory@*/reg) mem=$((mem+1));;
    esac
done
echo "memory_nodes=$mem reserved_reg_nodes=$res"
[ "$mem" -gt 0 ] || missing="$missing dt_memory"
[ "$res" -gt 0 ] || missing="$missing dt_reserved"
echo "=== UFS: start512 and size512 count 512-byte units, logical_bytes is bytes ==="
positive() {
    case "$1" in ""|*[!0-9]*) return 1;; esac
    [ "$1" -gt 0 ]
}
disk=0
parts=0
for d in /sys/block/sd?; do
    [ -d "$d" ] || continue
    n=$(cat "$d/size")
    lbs=$(cat "$d/queue/logical_block_size")
    echo "$d size512=$n logical_bytes=$lbs"
    for attr in vendor model rev; do
        value=$(cat "$d/device/$attr")
        echo "$attr=$value"
        if [ "$d" = /sys/block/sda ] && [ -z "$value" ]; then missing="$missing sda_$attr"; fi
    done
    if [ "$d" = /sys/block/sda ] && positive "$n" && positive "$lbs"; then disk=1; fi
    for p in "$d"/sd*[0-9]; do
        [ -d "$p" ] || continue
        start=$(cat "$p/start")
        size=$(cat "$p/size")
        label=$(sed -n "s/^PARTNAME=//p" "$p/uevent")
        echo "$p start512=$start size512=$size PARTNAME=$label"
        if [ "$d" = /sys/block/sda ]; then
            if positive "$start" && positive "$size" && [ -n "$label" ]; then
                parts=$((parts+1))
            else
                missing="$missing partition_field"
            fi
        fi
    done
done
[ "$disk" = 1 ] || missing="$missing sda_geometry"
[ "$parts" -gt 0 ] || missing="$missing sda_partitions"
echo "sda_labeled_entries=$parts"
echo "=== Selected partition links ==="
for name in boot_a boot_b init_boot_a init_boot_b vendor_boot_a vendor_boot_b userdata unixnu; do
    f=/dev/block/by-name/$name
    if [ -L "$f" ]; then echo "$name=$(readlink "$f")"; fi
done
echo "=== Peripheral hints (optional) ==="
for f in /sys/class/kgsl/kgsl-3d0/gpu_model /sys/class/input/input*/name /sys/class/drm/card*-DSI-*/modes /proc/asound/cards; do
    if [ -r "$f" ]; then echo "$f"; cat "$f"; echo; fi
done
grep -Ei "^[^ ]*(wlan|bluetooth|qca|adreno|kgsl|touch|audio|panel)" /proc/modules | cut -d " " -f1
for f in /vendor/firmware*/gen80200* /vendor/firmware_mnt/image/gen80200*; do
    if [ -f "$f" ]; then sha256sum "$f"; fi
done
echo "No GPT integrity check or verification of usable RAM was performed."
if [ -n "$missing" ]; then
    echo "RESULT=PARTIAL missing:$missing"
else
    echo "RESULT=CORE_FIELDS_READ"
fi
' </dev/null
rc=$?
if [ "$rc" -ne 0 ]; then
    echo "RESULT=READER_FAILED rc=$rc (check KernelSU Shell UID 2000; see error above)"
fi
exit "$rc"

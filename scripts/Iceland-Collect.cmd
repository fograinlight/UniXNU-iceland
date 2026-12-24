@echo off
setlocal DisableDelayedExpansion
cd /d "%~dp0"
set "ADB=adb.exe"
if exist "platform-tools\adb.exe" set "ADB=platform-tools\adb.exe"
"%ADB%" version >nul 2>&1
if errorlevel 1 goto missing
echo Checking one USB device...
"%ADB%" -d get-state
if errorlevel 1 goto connection
"%ADB%" -d shell "getprop ro.product.model; getprop ro.product.device"
"%ADB%" -d shell "getprop ro.product.model; getprop ro.product.device; getprop ro.product.vendor.device; getprop ro.product.vendor.model" | findstr /i "OPD2513 OP6547L1 iceland" >nul
if errorlevel 1 goto mismatch
set "OUT=iceland-%RANDOM%-%RANDOM%.txt"
if exist "%OUT%" goto failed
echo Checking KernelSU for Shell. No root is OK.
set "RUN=sh -c"
"%ADB%" -d shell "su -c 'id -u' 2>/dev/null" | findstr /r "^0$" >nul
if not errorlevel 1 set "RUN=su -c"
echo Reader: %RUN%
call :report >"%OUT%" 2>&1
findstr /x "END_CAPTURE" "%OUT%" >nul
if errorlevel 1 goto failed
echo Saved %OUT% - check for missing or restricted fields before sharing.
start "" notepad.exe "%OUT%"
goto done

:report
echo Reader: %RUN%
"%ADB%" -d shell "for k in ro.product.model ro.product.device ro.product.vendor.device ro.soc.model ro.build.display.id ro.build.version.release ro.build.version.oplusrom ro.boot.slot_suffix ro.boot.flash.locked ro.boot.verifiedbootstate; do echo $k=$(getprop $k); done; uname -r; grep MemTotal /proc/meminfo; wm size"
echo === RAM and reservations, raw bytes big endian ===
"%ADB%" -d shell "%RUN% 'grep -i -e System.RAM -e reserved /proc/iomem; cd /sys/firmware/devicetree/base || exit 1; for f in ./#address-cells ./#size-cells memory*/reg reserved-memory/#address-cells reserved-memory/#size-cells reserved-memory/*/reg reserved-memory/*/size; do if test -r $f; then echo $f; od -An -v -tx1 $f; fi; done'"
echo === Disk sizes and starts in 512-byte units, logical_block_size in bytes ===
"%ADB%" -d shell "%RUN% 'for d in /sys/block/sd?; do echo $d; for f in size queue/logical_block_size device/vendor device/model device/rev; do echo $f; cat $d/$f; done; for p in $d/sd*[0-9]; do test -r $p/start || continue; echo $p start512=$(cat $p/start) size512=$(cat $p/size); grep ^PARTNAME= $p/uevent; done; done'"
echo === Peripheral hints only ===
"%ADB%" -d shell "%RUN% 'for f in /sys/class/kgsl/kgsl-3d0/gpu_model /sys/class/input/input*/name /sys/class/drm/card*-DSI-*/modes /proc/asound/cards; do if test -r $f; then echo $f; cat $f; fi; done; grep -i -e wlan -e bluetooth -e qca -e adreno -e kgsl -e touch -e audio -e panel /proc/modules | sed s/[^a-zA-Z0-9_].*//; for f in /vendor/firmware*/gen80200* /vendor/firmware_mnt/image/gen80200*; do if test -f $f; then sha256sum $f; fi; done; echo END_CAPTURE'"
exit /b
:missing
echo Put this CMD beside adb.exe in the extracted platform-tools folder.
goto done
:connection
echo Connect only one tablet by USB. Unlock it and allow USB debugging. Then retry.
goto done
:mismatch
echo Unexpected model or missing properties. Stopped before root. Share the model shown above.
goto done
:failed
echo Capture incomplete. Check USB, KernelSU and folder write access.
:done
pause
exit /b

# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build helper for OnePlus Pad 3 Pro (OPD2513 / SM8850P) Power & Platform Subsystem:
   - IcelandPlatformPower.cpp (PSCI SYSTEM_OFF / SYSTEM_RESET via PE_halt_restart)
   - IcelandCpuFreqProbe.cpp  (SM8850P Oryon V3 ARM SCMI 0x13 CPU frequency scaling)
   - IcelandBatteryProbe.cpp  (SOCCP PMIC GLINK BATTMGR -> IOPMPowerSource)
   - IcelandButtonsProbe.cpp  (SPMI v8 pmk8850 PON + pmh0101 GPIO6 hardware keys)
   - IcelandWcnPower.cpp      (Shared WCN786x RPMh VRM 6-rail sequencer + pmh0104 bt_en)
   - IcelandBacklight.cpp     (Dual KTZ8869 QUP3 SE1/SE2 I2C -> AppleARMBacklight)
"""
from pathlib import Path
import json


def build_power_objects(
    *,
    tree: Path,
    pkg: Path,
    out: Path,
    objcopy: str,
    compile_c,
    compile_cpp,
    make_late,
    require,
    run,
):
    power_dir = pkg / 'power'
    power_out = out / 'power'
    power_out.mkdir(parents=True, exist_ok=True)
    ws_root = pkg.parents[2]
    sheng_pkg = ws_root / 'checkouts/UniXNU-sheng/package'
    inc_flags = ('-I', str(power_dir), '-I', str(sheng_pkg))

    plat_o = power_out / 'IcelandPlatformPower.o'
    cpufreq_o = power_out / 'IcelandCpuFreqProbe.o'
    batt_o = power_out / 'IcelandBatteryProbe.o'
    batt_late = power_out / 'IcelandBatteryProbe.late.o'
    btn_o = power_out / 'IcelandButtonsProbe.o'
    wcn_o = power_out / 'IcelandWcnPower.o'
    bl_o = power_out / 'IcelandBacklight.o'
    bl_late = power_out / 'IcelandBacklight.late.o'
    svooc_o = power_out / 'IcelandSuperVooc.o'
    sleep_o = power_out / 'IcelandSleep.o'
    bootb_o = power_out / 'IcelandBootBSwitch.o'
    syscfg_o = power_out / 'IcelandSysCfg.o'
    syscfg_late = power_out / 'IcelandSysCfg.late.o'
    thermal_o = power_out / 'IcelandThermalLevel.o'
    thermal_late = power_out / 'IcelandThermalLevel.late.o'

    compile_cpp(power_dir / 'IcelandPlatformPower.cpp', plat_o, inc_flags)
    compile_cpp(power_dir / 'IcelandCpuFreqProbe.cpp', cpufreq_o, inc_flags)
    compile_cpp(power_dir / 'IcelandBatteryProbe.cpp', batt_o, inc_flags)
    make_late(objcopy, batt_o, batt_late, 'IcelandBatteryProbe.cpp')
    compile_cpp(power_dir / 'IcelandButtonsProbe.cpp', btn_o, inc_flags)
    compile_cpp(power_dir / 'IcelandWcnPower.cpp', wcn_o, inc_flags)
    compile_cpp(power_dir / 'IcelandBacklight.cpp', bl_o, inc_flags)
    make_late(objcopy, bl_o, bl_late, 'IcelandBacklight.cpp')
    compile_cpp(power_dir / 'IcelandSuperVooc.cpp', svooc_o, inc_flags)
    compile_cpp(power_dir / 'IcelandSleep.cpp', sleep_o, inc_flags)
    compile_cpp(power_dir / 'IcelandSysCfg.cpp', syscfg_o, inc_flags)
    make_late(objcopy, syscfg_o, syscfg_late, 'IcelandSysCfg.cpp')
    compile_cpp(power_dir / 'IcelandThermalLevel.cpp', thermal_o, inc_flags)
    make_late(objcopy, thermal_o, thermal_late, 'IcelandThermalLevel.cpp')

    # IcelandBootBSwitch.c uses BSD devfs/cdevsw APIs -> compile with XNU's bsd/kern_exec.o.json recipe.
    bsd_recipe = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_exec.o.json'
    require(bsd_recipe.is_file(), f'Missing {bsd_recipe}')
    bsd_rec = json.loads(bsd_recipe.read_text().strip().rstrip(','))
    bootb_src = power_dir / 'IcelandBootBSwitch.c'
    cmd, argv, i = [], bsd_rec['arguments'], 0
    while i < len(argv):
        val = argv[i]
        if val == bsd_rec['file']:
            cmd.append(str(bootb_src))
        elif val == '-o':
            cmd += ['-o', str(bootb_o)]
            i += 1
        elif val in ('-MF', '-MT', '-MQ', '-MJ'):
            i += 1
        elif val in ('-MD', '-MMD', '-MP'):
            pass
        elif val == '-Xclang' and argv[i + 1].startswith('-W'):
            i += 1
        elif not val.startswith('-W'):
            cmd.append(val)
        i += 1
    cmd += ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-sign-compare',
            '-Wno-missing-designated-field-initializers', *inc_flags]
    run(cmd, cwd=bsd_rec['directory'])

    objs = [plat_o, cpufreq_o, batt_late, btn_o, wcn_o, bl_late, svooc_o, sleep_o, bootb_o, syscfg_late, thermal_late]
    print(f'SUCCESS IcelandPower (PSCI+SCMI-CpuFreq+SOCCP-Battery+SPMI-Buttons+WCN-Pwr+KTZ8869-BL+SC8547D-SVOOC+Sleep+BootBSwitch+SysCfg+ThermalLPM): {len(objs)} objects')
    return objs

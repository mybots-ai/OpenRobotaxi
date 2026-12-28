# Supported sensors (v0.2.0)

Generated from `data/profile_verification_v010.json` and
`config/supported_lidars.json` / `config/supported_cameras.json`.

G2 in the tables is the profile check. Each Isaac Sim sensor profile is created from the offline cache and
recorded on the car: a lidar in the garage, a camera in front of the tags of the calibration hall. The check
passes when the sensor gives data, complete and at the right times, and the known floor, walls or tags appear
where they really are.

**Rule:** a lidar profile is in the product only when the profile check verifies it in a release. Anything else is removed,
not hidden: the app does not list it, and rig loading, validation, the CLIs and the runtime refuse it with
"<profile> is not supported in this release; see docs/SUPPORTED_SENSORS.md". There is no override (no flag,
environment variable or setting). The profile check still tests every Isaac profile,
so a profile returns when a release verifies it.

Each "not supported" list below also holds one custom profile that is not an Isaac Sim profile
(`generic_pinhole` in the camera list, `generic_rotary` in the lidar list), so the lists count
6 cameras and 66 lidars, one more than 26 − 21 = 5 and 166 − 101 = 65.

## Supported lidars: 101 of 166 Isaac Sim 6.1 RTX lidar profiles

### Output class: chunked (60)

- `LMS5xxExtendedRange_Profile00_25Hz_0p1667deg` (SICK, 25 Hz)
- `LMS5xxExtendedRange_Profile01_25Hz_0p25deg` (SICK, 25 Hz)
- `LMS5xxExtendedRange_Profile02_35Hz_0p25deg` (SICK, 35 Hz)
- `LMS5xxExtendedRange_Profile03_35Hz_0p5deg` (SICK, 35 Hz)
- `LMS5xxExtendedRange_Profile04_50Hz_0p3333deg` (SICK, 50 Hz)
- `LMS5xxExtendedRange_Profile05_50Hz_0p5deg` (SICK, 50 Hz)
- `LMS5xxExtendedRange_Profile06_75Hz_0p5deg` (SICK, 75 Hz)
- `LMS5xxExtendedRange_Profile07_75Hz_1p0deg` (SICK, 75 Hz)
- `LMS5xxExtendedRange_Profile08_100Hz_0p667deg` (SICK, 100 Hz)
- `LMS5xxExtendedRange_Profile09_100Hz_1p0deg` (SICK, 100 Hz)
- `LMS5xxLiteHR_Profile01_25Hz_0p25deg` (SICK, 25 Hz)
- `LMS5xxLiteHR_Profile03_35Hz_0p5deg` (SICK, 35 Hz)
- `LMS5xxLiteHR_Profile05_50Hz_0p5deg` (SICK, 50 Hz)
- `LMS5xxLiteHR_Profile06_75Hz_0p5deg` (SICK, 75 Hz)
- `LMS5xxLiteHR_Profile07_75Hz_1p0deg` (SICK, 75 Hz)
- `LMS5xxLiteSR_Profile01_25Hz_0p25deg` (SICK, 25 Hz)
- `LMS5xxLiteSR_Profile03_35Hz_0p5deg` (SICK, 35 Hz)
- `LMS5xxLiteSR_Profile05_50Hz_0p5deg` (SICK, 50 Hz)
- `LMS5xxLiteSR_Profile06_75Hz_0p5deg` (SICK, 75 Hz)
- `LMS5xxLiteSR_Profile07_75Hz_1p0deg` (SICK, 75 Hz)
- `LMS5xxProHR_Profile00_25Hz_0p1667deg` (SICK, 25 Hz)
- `LMS5xxProHR_Profile01_25Hz_0p25deg` (SICK, 25 Hz)
- `LMS5xxProHR_Profile02_35Hz_0p25deg` (SICK, 35 Hz)
- `LMS5xxProHR_Profile03_35Hz_0p5deg` (SICK, 35 Hz)
- `LMS5xxProHR_Profile04_50Hz_0p3333deg` (SICK, 50 Hz)
- `LMS5xxProHR_Profile05_50Hz_0p5deg` (SICK, 50 Hz)
- `LMS5xxProHR_Profile06_75Hz_0p5deg` (SICK, 75 Hz)
- `LMS5xxProHR_Profile07_75Hz_1p0deg` (SICK, 75 Hz)
- `LMS5xxProHR_Profile08_100Hz_0p667deg` (SICK, 100 Hz)
- `LMS5xxProHR_Profile09_100Hz_1p0deg` (SICK, 100 Hz)
- `LMS5xxProSR_Profile00_25Hz_0p1667deg` (SICK, 25 Hz)
- `LMS5xxProSR_Profile01_25Hz_0p25deg` (SICK, 25 Hz)
- `LMS5xxProSR_Profile02_35Hz_0p25deg` (SICK, 35 Hz)
- `LMS5xxProSR_Profile03_35Hz_0p5deg` (SICK, 35 Hz)
- `LMS5xxProSR_Profile04_50Hz_0p3333deg` (SICK, 50 Hz)
- `LMS5xxProSR_Profile05_50Hz_0p5deg` (SICK, 50 Hz)
- `LMS5xxProSR_Profile06_75Hz_0p5deg` (SICK, 75 Hz)
- `LMS5xxProSR_Profile07_75Hz_1p0deg` (SICK, 75 Hz)
- `LMS5xxProSR_Profile08_100Hz_0p667deg` (SICK, 100 Hz)
- `LMS5xxProSR_Profile09_100Hz_1p0deg` (SICK, 100 Hz)
- `Profile01_12p5Hz_0p04deg` (SICK, 12 Hz)
- `Profile02_12p5Hz_0p06deg` (SICK, 12 Hz)
- `Profile04_12p5Hz_0p1deg` (SICK, 12 Hz)
- `Profile05_12p5Hz_0p12deg` (SICK, 12 Hz)
- `Profile06_9p0m_20p0Hz` (SICK, 20 Hz)
- `Profile11_12p5Hz_0p02deg` (SICK, 12 Hz)
- `Profile31_12p5Hz_0p24deg` (SICK, 12 Hz)
- `Profile32_12p5Hz_0p12deg` (SICK, 12 Hz)
- `Profile33_12p5Hz_0p08deg` (SICK, 12 Hz)
- `Profile35_12p5Hz_0p04deg` (SICK, 12 Hz)
- `Profile61_25Hz_0p08deg` (SICK, 25 Hz)
- `Profile62_25Hz_0p12deg` (SICK, 25 Hz)
- `Profile64_25Hz_0p2deg` (SICK, 25 Hz)
- `Profile65_25Hz_0p24deg` (SICK, 25 Hz)
- `Profile71_25Hz_0p04deg` (SICK, 25 Hz)
- `Profile91_25Hz_0p48deg` (SICK, 25 Hz)
- `Profile92_25Hz_0p24deg` (SICK, 25 Hz)
- `Profile93_25Hz_0p16deg` (SICK, 25 Hz)
- `Profile95_25Hz_0p08deg` (SICK, 25 Hz)
- `multiScan165S_Profile01_20Hz_0p5deg` (SICK, 20 Hz)

### Output class: whole-scan (41)

- `Example_Rotary` (NVIDIA (example), 10 Hz)
- `Example_Rotary_2D` (NVIDIA (example), 10 Hz)
- `Example_Solid_State` (NVIDIA (example), 10 Hz)
- `MLXS` (ZVISION, 10 Hz)
- `OS0_REV6_128ch10hz1024res` (Ouster, 10 Hz)
- `OS0_REV6_128ch10hz2048res` (Ouster, 10 Hz)
- `OS0_REV6_128ch10hz512res` (Ouster, 10 Hz)
- `OS0_REV6_128ch20hz1024res` (Ouster, 20 Hz)
- `OS0_REV6_128ch20hz512res` (Ouster, 20 Hz)
- `OS0_REV7_128ch10hz1024res` (Ouster, 10 Hz)
- `OS0_REV7_128ch10hz2048res` (Ouster, 10 Hz)
- `OS0_REV7_128ch10hz512res` (Ouster, 10 Hz)
- `OS0_REV7_128ch20hz1024res` (Ouster, 20 Hz)
- `OS0_REV7_128ch20hz512res` (Ouster, 20 Hz)
- `OS1_REV6_128ch10hz1024res` (Ouster, 10 Hz)
- `OS1_REV6_128ch10hz2048res` (Ouster, 10 Hz)
- `OS1_REV6_128ch10hz512res` (Ouster, 10 Hz)
- `OS1_REV6_128ch20hz1024res` (Ouster, 20 Hz)
- `OS1_REV6_128ch20hz512res` (Ouster, 20 Hz)
- `OS1_REV6_32ch10hz1024res` (Ouster, 10 Hz)
- `OS1_REV6_32ch10hz2048res` (Ouster, 10 Hz)
- `OS1_REV6_32ch10hz512res` (Ouster, 10 Hz)
- `OS1_REV6_32ch20hz1024res` (Ouster, 20 Hz)
- `OS1_REV6_32ch20hz512res` (Ouster, 20 Hz)
- `OS1_REV7_128ch10hz1024res` (Ouster, 10 Hz)
- `OS1_REV7_128ch10hz2048res` (Ouster, 10 Hz)
- `OS1_REV7_128ch10hz512res` (Ouster, 10 Hz)
- `OS1_REV7_128ch20hz1024res` (Ouster, 20 Hz)
- `OS1_REV7_128ch20hz512res` (Ouster, 20 Hz)
- `OS2_REV6_128ch10hz1024res` (Ouster, 10 Hz)
- `OS2_REV6_128ch10hz2048res` (Ouster, 10 Hz)
- `OS2_REV6_128ch10hz512res` (Ouster, 10 Hz)
- `OS2_REV6_128ch20hz1024res` (Ouster, 20 Hz)
- `OS2_REV6_128ch20hz512res` (Ouster, 20 Hz)
- `OS2_REV7_128ch10hz1024res` (Ouster, 10 Hz)
- `OS2_REV7_128ch10hz2048res` (Ouster, 10 Hz)
- `OS2_REV7_128ch10hz512res` (Ouster, 10 Hz)
- `OS2_REV7_128ch20hz1024res` (Ouster, 20 Hz)
- `OS2_REV7_128ch20hz512res` (Ouster, 20 Hz)
- `RPLIDAR_S2E` (SLAMTEC, 10 Hz)
- `XT32_SD10` (HESAI, 10 Hz)

## Supported cameras: 21 of 26 Isaac RTX profiles

- `Inspector83x` (SICK)
- `InspectorP61x` (SICK)
- `SG8S-AR0820C-5300-G2A-H120YA` (Sensing)
- `SG8S-AR0820C-5300-G2A-H30YA` (Sensing)
- `Visionary-T_Mini` (SICK)
- `ZED_X` (Stereolabs)
- `hawk_v1.1_nominal` (Leopard Imaging)
- `oak4_d` (Luxonis)
- `oak4_d_wide` (Luxonis)
- `oak_d_pro_poe` (Luxonis)
- `oak_d_pro_w_poe` (Luxonis)
- `oak_d_tof` (Luxonis)
- `orbbec_femtomega_v1.0` (Orbbec)
- `orbbec_gemini2_v1.0` (Orbbec)
- `orbbec_gemini_335` (Orbbec)
- `orbbec_gemini_335L` (Orbbec)
- `owl` (Leopard Imaging)
- `rsd455` (RealSense)
- `rsd457` (RealSense)
- `rsd555` (RealSense)
- `safeVisionary2` (SICK)

### Cameras not supported in this release: 6

| Profile | Vendor | Why |
|---|---|---|
| `Camera_SG2_OX03CC_5200_GMSL2_H60YA` | Sensing | not verified: removed from the product - orthographic fisheye: the NVIDIA USD authors only the removed cameraProjectionType fisheyeOrthographic (omni.replicator.core CHANGELOG.md:683) and no NVIDIA lens schema in Isaac 6.1 matches an orthographic projection (Isaac 6.1 RTX renders it as a pinhole) |
| `SG2-AR0233C-5200-G2A-H100F1A` | Sensing | not verified: removed from the product - orthographic fisheye: the NVIDIA USD authors only the removed cameraProjectionType fisheyeOrthographic (omni.replicator.core CHANGELOG.md:683) and no NVIDIA lens schema in Isaac 6.1 matches an orthographic projection (Isaac 6.1 RTX renders it as a pinhole) |
| `SG3S-ISX031C-GMSL2F-H190XA` | Sensing | not verified: converted to NVIDIA OmniLensDistortionOpenCvFisheyeAPI k1..k4 = 0; the earlier pass of the profile check judged the old pinhole rendering |
| `SG5-IMX490C-5300-GMSL2-H110SA` | Sensing | not verified: removed from the product - orthographic fisheye: the NVIDIA USD authors only the removed cameraProjectionType fisheyeOrthographic (omni.replicator.core CHANGELOG.md:683) and no NVIDIA lens schema in Isaac 6.1 matches an orthographic projection (Isaac 6.1 RTX renders it as a pinhole) |
| `SG8S-AR0820C-5300-G2A-H60SA` | Sensing | not verified: lens check on the OR68 failed: opencvFisheye (as recorded) max 4.524 px > 4.0 px (median 1.228 px, 499 obs, 26 frames; 2026-12-16) |
| `generic_pinhole` | custom (not NVIDIA) | not verified: removed from the product - not an NVIDIA camera profile; shipped rigs use the closest verified NVIDIA profile instead |

Design placeholders (the vehicle's nominal sensor catalogue) are coverage-only and never simulated.

## Not supported in this release: 66 lidar profiles

| Profile | Vendor | Why | G2 result |
|---|---|---|---|
| `LMS4111R_Profile01_3p0m_0p0833deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 600 / bad gaps 0; frame: walls within tolerance on no axis only |
| `LMS4121R_Profile01_3p0m_0p0833deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS4124R_Profile01_5p5m_0p0833deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 600 / bad gaps 0; frame: walls within tolerance on no axis only |
| `LMS5xxExtendedRange_Profile10_50Hz_0p1667deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxExtendedRange_Profile11_75Hz_0p25deg` | SICK | scan timing failed (G2) | garage_exit_lane: scan intervals [81081081, 135135135, 216216216, 216216217] != period 27027027; skips 0 / bad gaps 20; 21 of 21 scans incomplete (RTX frame gap) |
| `LMS5xxExtendedRange_Profile12_100Hz_0p1667deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxExtendedRange_Profile13_100Hz_0p3333deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxExtendedRange_Profile14_100Hz_0p5deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxExtendedRange_Profile15_25Hz_0p083deg` | SICK | RTX defect | not verified: RTX over-delivers (~29,000 points/scan for 2,289 beams) |
| `LMS5xxExtendedRange_Profile16_25Hz_0p042deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProHR_Profile10_50Hz_0p1667deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProHR_Profile11_75Hz_0p25deg` | SICK | scan timing failed (G2) | garage_exit_lane: scan intervals [81081081, 135135135, 216216216, 216216217] != period 27027027; skips 0 / bad gaps 20; 21 of 21 scans incomplete (RTX frame gap) |
| `LMS5xxProHR_Profile12_100Hz_0p1667deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProHR_Profile13_100Hz_0p3333deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProHR_Profile14_100Hz_0p5deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProHR_Profile15_25Hz_0p083deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProHR_Profile16_25Hz_0p042deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProSR_Profile10_50Hz_0p1667deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProSR_Profile11_75Hz_0p25deg` | SICK | scan timing failed (G2) | garage_exit_lane: scan intervals [81081081, 135135135, 216216216, 216216217] != period 27027027; skips 0 / bad gaps 20; 21 of 21 scans incomplete (RTX frame gap) |
| `LMS5xxProSR_Profile12_100Hz_0p1667deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProSR_Profile13_100Hz_0p3333deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProSR_Profile14_100Hz_0p5deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProSR_Profile15_25Hz_0p083deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `LMS5xxProSR_Profile16_25Hz_0p042deg` | SICK | no data | garage_exit_lane: no recorded scans |
| `ML30S` | ZVISION | no data | garage_exit_lane: no recorded scans |
| `Profile01_12p5Hz_0p25deg` | SICK | RTX defect | not verified: RTX delivers partial scans (MRS1000) |
| `Profile01_4p0m_33p3Hz` | SICK | scan timing failed (G2) | garage_exit_lane: scan intervals [30303030, 30303031, 90909091] != period 30303030; skips 0 / bad gaps 18; frame: walls within tolerance on ['y'] axis only |
| `Profile02_4p0m_25p0Hz` | SICK | no data | garage_exit_lane: no recorded scans |
| `Profile02_6p25Hz_0p125deg` | SICK | RTX defect | not verified: RTX delivers partial scans (MRS1000) |
| `Profile03_3p125Hz_0p0625deg` | SICK | RTX defect | not verified: RTX delivers partial scans (MRS1000) |
| `Profile03_5p5m_33p3Hz` | SICK | scan timing failed (G2) | garage_exit_lane: scan intervals [30303030, 30303031, 90909091] != period 30303030; skips 0 / bad gaps 18 |
| `Profile04_5p5m_25p0Hz` | SICK | no data | garage_exit_lane: no recorded scans |
| `Profile05_9p0m_25p0Hz` | SICK | no data | garage_exit_lane: no recorded scans |
| `Simple_Example_Solid_State` | NVIDIA (example) | frame not verified (G2) | garage_exit_lane: frame: nothing in view to verify the frame |
| `VLS_128` | Ouster | frame not verified (G2) | garage_exit_lane: frame: nothing in view to verify the frame |
| `multiScan136_Profile01_20Hz_0p125deg` | SICK | frame not verified (G2) | garage_exit_lane: frame: nothing in view to verify the frame |
| `multiScan165_Profile01_20Hz_0p5deg` | SICK | frame not verified (G2) | garage_exit_lane: frame: nothing in view to verify the frame |
| `multiScan166_Profile01_20Hz_0p125deg` | SICK | frame not verified (G2) | garage_exit_lane: frame: nothing in view to verify the frame |
| `nanoScan3` | SICK | scan timing failed (G2); also hang-prone: the suspected trigger of two hangs of the app's RTX preview | garage_exit_lane: scan intervals [30303030, 30303031, 90909091] != period 30303030; skips 0 / bad gaps 18 |
| `picoScan120_Profile03_20Hz_0p1deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Core_Profile02_15Hz_0p33deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0 |
| `picoScan150Core_Profile05_25Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Core_Profile11_15Hz_1p0deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0; frame: walls within tolerance on ['y'] axis only |
| `picoScan150Prime_Profile01_15Hz_0p5deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0 |
| `picoScan150Prime_Profile02_15Hz_0p33deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0 |
| `picoScan150Prime_Profile03_20Hz_0p1deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Prime_Profile04_20Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Prime_Profile05_25Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Prime_Profile06_30Hz_0p1deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Prime_Profile07_40Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Prime_Profile08_50Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Prime_Profile09_15Hz_0p05deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0 |
| `picoScan150Prime_Profile10_40Hz_0p125deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Prime_Profile11_15Hz_1p0deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0; frame: walls within tolerance on ['y'] axis only |
| `picoScan150Pro_Profile01_15Hz_0p5deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0 |
| `picoScan150Pro_Profile02_15Hz_0p33deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0 |
| `picoScan150Pro_Profile03_20Hz_0p1deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Pro_Profile04_20Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Pro_Profile05_25Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Pro_Profile06_30Hz_0p1deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Pro_Profile07_40Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Pro_Profile08_50Hz_0p25deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Pro_Profile09_15Hz_0p05deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0 |
| `picoScan150Pro_Profile10_40Hz_0p125deg` | SICK | preview hang (RTX) | not verified: preview hang (RTX) - picoScan120_Profile03 hung the app's RTX capture |
| `picoScan150Pro_Profile11_15Hz_1p0deg` | SICK | scan timing failed (G2) | garage_exit_lane: skips 15 / bad gaps 0; frame: walls within tolerance on ['y'] axis only |
| `generic_rotary` | custom | no data: cannot be created (Isaac 6.1 has no 'generic_rotary' lidar config) | custom lidar, never verifiable in Isaac 6.1 |

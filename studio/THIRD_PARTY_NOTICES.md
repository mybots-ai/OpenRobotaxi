# Third-party notices

Not included in this product, installed separately by the user under their own licences:
- **NVIDIA Isaac Sim 6.1** (and its Kit, RTX sensors, sensor profiles and fonts): NVIDIA licence. No NVIDIA file is
  distributed with this product.
- **ROS 2 Jazzy** (only for the optional ROS 2 adapter's checks): its own licences.

NVIDIA and Isaac Sim are referenced for compatibility identification. OpenRobotaxi is an independent MyBots project;
NVIDIA endorsement or certification is not claimed.

Python packages used by the product or its ROS 2 adapter (installed by the user with pip; not distributed here).
The ROS 2 adapter's versions are pinned in adapters/ros2/requirements.lock; each licence was read from the
package's own files in a local environment made from that list (2026-12-24).

| Package | Version (pinned) | Licence (from the package's own files, checked 2026-12-24) | Used by |
|---|---|---|---|
| numpy | 2.5.5 | BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0 (License-Expression; licence files in numpy-2.5.5.dist-info/licenses) | runtime, app, ROS 2 adapter |
| lanelet2 | 1.2.3 | BSD (package classifier; no licence file shipped). The package bundles Boost 1.81 libraries (filesystem, python, serialization), and its binary files contain code of GeographicLib, pugixml and Eigen; no licence file for these is shipped either (read from the installed package, 2026-12-28) | runtime (routes from the campus map) |
| pillow | 13.0.0 | MIT-CMU (licence file) | ROS 2 adapter (images) |
| opencv-python-headless | 4.14.0.94 | Apache 2.0 (cv2/LICENSE.txt; bundled third-party licences in cv2/LICENSE-3RD-PARTY.txt) | ROS 2 adapter (images) |
| mcap | 1.6.0 | MIT (package classifier "OSI Approved :: MIT License"; the package ships no licence file) | ROS 2 adapter (MCAP files) |
| mcap-ros2-support | 0.6.0 | MIT (package classifier; no licence file shipped) | ROS 2 adapter (MCAP files) |
| zstandard | 0.25.0 | BSD-3-Clause (licence file) | ROS 2 adapter (compression) |
| lz4 | 4.4.5 | BSD-3-Clause (licence file: 3-clause BSD text, Copyright (c) 2012-2013 Steeve Morin) | ROS 2 adapter (compression) |
| PyYAML | 6.0.1 (system) | MIT (package metadata) | runtime |
| pytest, pluggy, iniconfig | 9.2.0, 1.7.0, 2.3.1 | MIT (licence files) | ROS 2 adapter tests only |
| packaging | 26.4 | Apache-2.0 OR BSD-2-Clause (licence files) | ROS 2 adapter tests only |
| Pygments | 2.21.0 | BSD-2-Clause (licence file) | ROS 2 adapter tests only |

## Campus textures made by others

The campus (in the package's campus folder) uses five assets made by others. All five are under **CC0 1.0**
(Creative Commons Zero, a public domain dedication): no credit is required; they are listed here so that their source is
known. The campus adjusted their brightness and roughness. The campus's own list is its ASSETS_CREDITS.md.
Everything else in the campus is the campus's own: its geometry (no 3D models made by others), and its decals and wear
masks, which its own tools made.

| Asset | Source page | Licence | Files in the package (campus folder) |
|---|---|---|---|
| Asphalt025C (ambientCG) | https://ambientcg.com/view?id=Asphalt025C | CC0 1.0 | textures/scanned/Asphalt025C_Color.jpg, textures/scanned/Asphalt025C_NormalGL.jpg, textures/scanned/Asphalt025C_Roughness.jpg |
| Concrete034 (ambientCG) | https://ambientcg.com/view?id=Concrete034 | CC0 1.0 | textures/scanned/Concrete034_Color.jpg, textures/scanned/Concrete034_NormalGL.jpg, textures/scanned/Concrete034_Roughness.jpg |
| Grass004 (ambientCG) | https://ambientcg.com/view?id=Grass004 | CC0 1.0 | textures/scanned/Grass004_Color.jpg, textures/scanned/Grass004_NormalGL.jpg, textures/scanned/Grass004_Roughness.jpg |
| CorrugatedSteel007A (ambientCG) | https://ambientcg.com/view?id=CorrugatedSteel007A | CC0 1.0 | textures/scanned/CorrugatedSteel007A_Color.jpg, textures/scanned/CorrugatedSteel007A_NormalGL.jpg, textures/scanned/CorrugatedSteel007A_Roughness.jpg |
| kloofendal_48d_partly_cloudy_puresky, a sky picture (HDRI) (Poly Haven) | https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky | CC0 1.0 | textures/hdri/kloofendal_48d_partly_cloudy_puresky_2k_nosun.hdr (a copy with the sun disc toned down) |

The calibration targets use marker patterns from the AprilTag 36h11 and ArUco 5x5 families, as provided by OpenCV.

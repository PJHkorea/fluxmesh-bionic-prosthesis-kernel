# FluxMesh Offline 3D Topology Compiler & 48-Ch Hand Layout

This directory contains the offline geometry compiler (`generate_topo_rom.py`), anatomical 5-finger sensor layout (`bionic_hand_5finger_48ch.csv`), and C kernel verification harness (`verify_48ch.c`).

## 1. 48-Channel Anatomical Sensor Map (`bionic_hand_5finger_48ch.csv`)

* **Coordinate Units:** Millimeters (`mm`), right-handed Cartesian frame (`+Z` distal toward fingertips, `+Y` palmar/grip direction).
* **Surface Normals (`nx, ny, nz`):** Outward unit vectors normal to the local sensor pad surface.

| Node Index | Anatomical Region | Layout (Rows × Cols) | Height Range (`pz`) | Notes |
| :--- | :--- | :---: | :---: | :--- |
| **`00` – `07`** | **Thumb** (8 ch) | 4 × 2 | `25.0 – 45.5 mm` | Rotated ~135° for palmar opposition (`06–07`: fingertip dome) |
| **`08` – `17`** | **Index** (10 ch) | 5 × 2 | `55.0 – 83.5 mm` | `16–17`: fingertip dome (`nz = +0.4226`) |
| **`18` – `27`** | **Middle** (10 ch) | 5 × 2 | `60.0 – 88.5 mm` | Longest digit (`26–27`: fingertip dome) |
| **`28` – `37`** | **Ring** (10 ch) | 5 × 2 | `55.0 – 83.5 mm` | `36–37`: fingertip dome |
| **`38` – `47`** | **Little / Pinky** (10 ch) | 5 × 2 | `45.0 – 70.0 mm` | `46–47`: fingertip dome |

## 2. Inter-Digit Isolation (`--cutoff 12.0`)

To prevent tactile fault-rerouting vectors from jumping across empty space between adjacent fingers during grasping, `--cutoff` restricts 6-nearest-neighbor (6-NN) graph edges by Euclidean distance:

* **Max intra-finger neighbor distance:** `~9.0 mm` (connected)
* **Min inter-finger gap (Ring–Little):** `17.12 mm` (isolated)
* **Recommended cutoff:** `--cutoff 12.0` (`mm`)

## 3. Quick Start: Compile ROM & Verify Orthogonality

```bash
# 1. Generate static C ROM header from the 48-channel anatomical CSV
python3 generate_topo_rom.py \
  --csv bionic_hand_5finger_48ch.csv \
  --cutoff 12.0 \
  --prefix bionic_hand_rom \
  --out bionic_hand_rom.h

# 2. Compile and run the 48-channel C kernel orthogonality check
gcc -O3 -std=c11 -Wall -Wextra -I. -I../descending verify_48ch.c -lm -o verify_48ch
./verify_48ch
# Expected: [48-CH HAND PASS] Nodes=48 | MaxTangentOrthoErr=2.78e-17

# 3. Run built-in spherical-cap self-test
python3 generate_topo_rom.py --self-test
```

# BVSIPCam
![BVSIPCam point cloud output](python/screenshot_000001.png)

A Windows-native Azure Kinect recording and decoder toolchain.

## Overview

This repository contains:
- `BVSIPCam` — recorder/viewer application
- `Decoder` — playback/decoder application
- `BUILD.md` — full build instructions

## Quick usage

### Record data
After building `BVSIPCam`:

```powershell
cd <repo-root>\x64\Release
BVSIPCam.exe
```

The recorder uses `resources/MultiDeviceSyncConfig.json` to configure devices and writes output to `Records/<timestamp>/`.

For each camera it creates:
- `<deviceSN>.mkv`
- `<deviceSN>.json`

### Decode recorded data
After building `Decoder`:

```powershell
cd <repo-root>\x64\Release
Decoder.exe
```

`Decoder.exe` expects recorded files under `Records/` by default.

## Calibration and post-processing with Python

The `python/` directory contains tools for camera calibration and multi-camera alignment.

1. Prepare a recording folder with one subfolder per camera, each containing:
   - `track.json`
   - `color/` image files
   - `depth/` image files
   - `<camera>.csv` timestamp mapping files
2. Run the calibration script:

```powershell
cd <repo-root>\python
python computeGraph.py --folder <recording-folder> --timeOffset 0 --maxTimeDifference 4000
```

This generates:
- `correspondences.json`
- `graph.xml`
- `jointBaseTransformations.json`

The output `jointBaseTransformations.json` contains estimated extrinsic transforms between cameras for use in downstream calibration and point cloud alignment.

## Build instructions

See [BUILD.md](BUILD.md) for the full build and dependency guide.

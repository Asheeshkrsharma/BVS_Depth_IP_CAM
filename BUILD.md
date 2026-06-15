# BVSIPCam Build Guide

## Overview

This repository contains two Windows-native Visual Studio projects:
- `BVSIPCam` — recorder/viewer application using Azure Kinect, Open3D, and custom depth compression
- `Decoder` — playback/decoder application for recorded `.mkv` files and custom depth tracks

Both projects are configured for Visual Studio 2022 and target `x64`.

---

## Prerequisites

- Windows 10/11
- Visual Studio 2022 with:
  - Desktop development with C++ workload
  - MSVC v143 toolset
- NuGet package restore support
- Azure Kinect Sensor SDK v1.4.2
- Azure Kinect Body Tracking SDK v1.1.2
- OpenCV 4.2 (NuGet package is referenced by `packages.config`)
- `packages.config` packages listed in this repo

Optional / required for `BVSIPCam` build:
- Open3D development files
- `rerun_cpp_sdk` development files

---

## Important repository files

- `BVSIPCam.sln` — solution containing both projects
- `BVSIPCam.vcxproj` — main recorder/viewer project
- `Decoder.vcxproj` — decoder/playback project
- `packages.config` — NuGet dependencies for native packages
- `resources/` — runtime DLLs and config files copied by `copyOrbbecK4a.ps1`
- `python/` — analysis and calibration scripts (not required for native build)

---

## Preparing dependencies

### 1. Restore NuGet packages

Open `BVSIPCam.sln` in Visual Studio and allow package restore.

Or restore from the command line:

```powershell
nuget restore BVSIPCam.sln
```

### 2. Open3D

The `BVSIPCam` project expects Open3D headers and libraries under `libs\open3d-devel`.

You can either:
- build Open3D from source and install it under `libs\open3d-devel`, or
- download a prebuilt Open3D Windows package and unzip it to `libs\open3d-devel`

If you build from source, a common command sequence is:

```powershell
git clone --recursive https://github.com/intel-isl/Open3D
mkdir build
cd build
cmake -G "Visual Studio 17 2022" -A x64 -DBUILD_PYTHON_MODULE=OFF -DBUILD_WEBRTC=OFF -DCMAKE_INSTALL_PREFIX=..\..\open3d_install ..
cmake --build . --config Release --target ALL_BUILD
cmake --build . --config Release --target INSTALL
```

Then move or link the installed Open3D tree to `libs\open3d-devel`.

### 3. `rerun_cpp_sdk`

The `BVSIPCam` project also references `libs\rerun_cpp_sdk` paths.

Make sure the SDK source or build output is available at:
- `libs\rerun_cpp_sdk\src`
- `libs\rerun_cpp_sdk\lib`

If these files are not present, building `BVSIPCam` will fail in `Debug` or `Release`.

### 4. Azure Kinect and runtime files

Install the Azure Kinect Sensor SDK and Body Tracking SDK before building.

The project also includes runtime DLLs in `resources/`:
- `OrbbecSDK.dll`
- `k4a.dll`
- `k4arecord.dll`
- `k4aviewer.exe`
- other helper binaries

The post-build script `copyOrbbecK4a.ps1` copies `resources/` into generated build output folders.

---

## Build steps

### Option A: Visual Studio

1. Open `BVSIPCam.sln` in Visual Studio 2022.
2. Select `x64` platform.
3. Choose `Debug` or `Release` configuration.
4. Build the solution.

### Option B: Command line

```powershell
cd <repo-root>
msbuild BVSIPCam.sln /p:Configuration=Release /p:Platform=x64
```

If you only need the decoder project, you may build `Decoder.vcxproj` directly:

```powershell
msbuild Decoder.vcxproj /p:Configuration=Release /p:Platform=x64
```

---

## Expected output

After a successful build, binaries are generated in:
- `x64\Debug\` or
- `x64\Release\`

The `BVSIPCam` build will also copy `resources/` into those folders via `copyOrbbecK4a.ps1`.

---

## Running the executables

- `BVSIPCam.exe` — recorder/viewer application
- `Decoder.exe` — playback/decoder application

`Decoder.exe` expects recorded files under `Records/` by default.

---

## Recording data with `BVSIPCam`

1. Ensure the Azure Kinect devices are connected and visible on the host machine.
2. Verify `resources/MultiDeviceSyncConfig.json` contains the correct device serial numbers (`sn`) and sync configuration for each camera.
3. Run `BVSIPCam.exe` from the repository root or from the built output folder.
4. The recorder will create a new output folder under `Records/` using a timestamp:
   - `Records/<timestamp>/`
5. For each configured device, the app writes:
   - `<deviceSN>.mkv` — recording container with custom `COLOR` and `DEPTH_COMP` tracks
   - `<deviceSN>.json` — device calibration JSON
6. If the recorder starts successfully, it will print device initialization and frame capture status to the console.

Notes:
- `BVSIPCam.exe` currently runs without command-line options.
- The root folder is defined in code as `./Records`.
- If a camera serial is not found in `MultiDeviceSyncConfig.json`, the device will not be used.

---

## Notes and troubleshooting

- This repository is Windows-only. It uses `windows.h`, Win32 semaphores, and PowerShell build steps.
- If `BVSIPCam` fails due to missing `rerun_cpp_sdk`, add the missing SDK in `libs\rerun_cpp_sdk` or update the project include/library paths.
- If `Open3D.lib` cannot be found, verify `libs\open3d-devel` contains `include/` and `lib/` directories.
- If NuGet packages do not restore automatically, install `nuget.exe` and run `nuget restore BVSIPCam.sln`.

# Orbbec Astra for TouchDesigner

OpenNI2-based callbacks for streaming **depth, color, IR, and a live pointcloud** from an Orbbec Astra (or Astra Pro) into TouchDesigner Script TOPs — concurrently, from a single shared device handle, with no per-stream restart.

The pointcloud output is a single `(H, W, 4)` float32 RGBA texture: `RGB = XYZ` in meters, `Alpha = normalized depth`. Wire RGB into a Geometry COMP's instance translate channels and Alpha into instance color and you have a textured pointcloud with zero CHOPs in the chain.

## Why this exists

Most Astra-in-TD examples spin up a fresh device per stream and stop/start streams when you switch sources. That breaks instantly the moment you want, say, depth and IR running at the same time. This script:

- Keeps **one** `openni2.Device` handle.
- Lazily starts each stream on first request and leaves it running.
- Lets multiple Script TOPs read different streams from the same device with no restart cost.
- Builds the pointcloud projection on the CPU side as one float32 RGBA, ready to wire straight into Geometry COMP instancing — no CHOP roundtrip.
- Does temporal hole-fill, 3×3 nearest-depth gap close, and optional EMA smoothing in pure NumPy (no OpenCV dependency).
- Reuses scratch buffers across frames so per-frame allocation is ~0.

## Hardware tested

- **Orbbec Astra** — depth + color + IR all available.
- **Orbbec Astra Pro** — depth + IR via OpenNI2; the Pro's color sensor is a separate UVC device, so the script auto-disables `color` and you should pull color from a **Video Device In TOP** instead.

## Install

### 1. Clone

```bash
git clone https://github.com/nicholaspjm/orbbec-astra-touchdesigner.git
cd orbbec-astra-touchdesigner
```

### 2. Python environment

TouchDesigner ships its own Python interpreter. Create the venv with **the same Python** so `primesense` imports cleanly inside TD:

```powershell
& "C:\Program Files\Derivative\TouchDesigner\bin\python.exe" -m venv venv
.\venv\Scripts\python -m pip install -r requirements.txt
```

The script prepends `venv/Lib/site-packages` to `sys.path` automatically, so you don't need to set `PYTHONPATH` in TD.

### 3. OpenNI2 redistributables

The OpenNI2 binaries are not committed here — see [`Redist/README.md`](Redist/README.md) for the download and expected layout. Once populated, the `Redist/` folder should contain `OpenNI2.dll` and a `OpenNI2/Drivers/` subfolder.

## TouchDesigner setup

> **Critical:** use **one** Callbacks DAT shared by **all** Script TOPs. Two Callbacks DATs copied from the same source = two `openni2.Device` handles fighting over the camera = nothing works.

1. Drop a **Text DAT** named `astra_callbacks`. Either paste in `astra_callbacks.py`, or set the DAT's `file` parameter to point at the file on disk with `Sync to File` on.
2. Add a **Script TOP**. Set its **Callbacks DAT** to the DAT from step 1. After the first cook, an **Astra** custom page appears.
3. Pick a value for the `Stream` parameter (Depth / Pointcloud / IR / Color).
4. Duplicate the Script TOP for every additional stream you want. They all reference the same DAT.

See [`docs/wiring.md`](docs/wiring.md) for the full step-by-step including pointcloud → Geometry COMP wiring.

## Pointcloud wiring (short version)

The pointcloud Script TOP outputs `(H, W, 4) float32`:

| Channel | Meaning           | Wires to                                          |
| ------- | ----------------- | ------------------------------------------------- |
| R       | X (m)             | Geometry COMP → Instance Translate X              |
| G       | Y (m)             | Geometry COMP → Instance Translate Y              |
| B       | Z (m)             | Geometry COMP → Instance Translate Z              |
| A       | Normalized depth  | Geometry COMP → Instance Color R/G/B (all = `a`)  |

## Tunables

Edited at the top of `astra_callbacks.py`:

| Constant                       | Default | Notes                                                       |
| ------------------------------ | ------- | ----------------------------------------------------------- |
| `DEFAULT_FX`, `DEFAULT_FY`     | 585, 495 | Astra factory intrinsics for 640×480 depth.                |
| `DEFAULT_CX_FRAC`, `_CY_FRAC`  | 0.5     | Principal point as a fraction of frame size.                |
| `DEFAULT_PC_AUTO_RANGE`        | `True`  | Alpha auto-stretches to in-frame depth range.               |
| `DEFAULT_PC_NEAR` / `_FAR`     | 0.5/1.5 | Fixed alpha range used when auto-range is off (meters).     |

Per-frame depth pipeline knobs (passed positionally in `_read_pointcloud`):

| Arg              | Default | Notes                                                  |
| ---------------- | ------- | ------------------------------------------------------ |
| `fill_holes`     | `True`  | Persist last valid sample per pixel for N frames.      |
| `persist_frames` | `2`     | How long to hold a stale sample. Higher = more ghost.  |
| `close_gaps`     | `True`  | 3×3 nearest-depth fill, closer wins (crisp edges).     |
| `ema`            | `0.0`   | Temporal blur factor 0–0.9. 0 = full detail per frame. |

## Troubleshooting

**No device found.** Check `Redist/OpenNI2.dll` exists. Run TouchDesigner as admin once if you've never plugged the camera in on this machine. In Windows Device Manager the Astra should appear under **Orbbec**.

**Color stream missing on Astra Pro.** Expected. The Pro's color sensor is a separate UVC device, not exposed through OpenNI2. Use a **Video Device In TOP** to capture it; it'll list as something like "Orbbec Camera" or "USB 2.0 Camera".

**Pointcloud Y is mirrored.** Toggle the Script TOP's `Flip Vertical` parameter. Astra's depth Y-axis is camera-down by convention.

**Driver init fails on first cook.** TouchDesigner caches DLLs aggressively. Save the project, fully quit TD, relaunch. Don't just press Esc-Reload.

**Two devices, only one connects.** OpenNI2's `open_any()` grabs the first device it sees. To target a specific one, replace with `openni2.Device.open(uri)` and pass a URI string from `openni2.Device.enumerate_uris()`.

## License

MIT — see [LICENSE](LICENSE).

OpenNI2 itself is licensed separately by Orbbec / PrimeSense; see the redistributable's terms.

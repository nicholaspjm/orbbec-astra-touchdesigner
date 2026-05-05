# TouchDesigner network wiring

A walkthrough for setting up depth + pointcloud from one shared Callbacks DAT.

## Minimum network

```
[Text DAT: astra_callbacks]
        │
        ├── Callbacks DAT of Script TOP "depth_in"     (Stream = depth)
        ├── Callbacks DAT of Script TOP "pc_in"        (Stream = pointcloud)
        └── Callbacks DAT of Script TOP "ir_in"        (Stream = ir)
```

All Script TOPs reference the **same** Text DAT. Module state (the device handle, running streams, scratch buffers) lives in that one DAT and is shared across every Script TOP.

## Step 1 — Drop the callbacks DAT

1. Add a **Text DAT**, name it `astra_callbacks`.
2. Right-click → **Edit Contents** and paste the contents of `astra_callbacks.py`. Or, easier: set the DAT's `file` parameter to point at the file on disk and toggle `Sync to File`.

## Step 2 — Add a Script TOP

1. Add a **Script TOP**.
2. In its parameters, set **Callbacks DAT** to `astra_callbacks`.
3. Cook it once. The script's `onSetupParameters` adds an **Astra** custom page with `Active`, `Stream`, `Mirror Horizontal`, `Flip Vertical` and a **Pointcloud** page with focal/principal-point parameters.
4. Pick a value for `Stream` — Depth, Pointcloud, IR, or Color (Color hidden on Astra Pro).

## Step 3 — Pointcloud → Geometry COMP

The pointcloud Script TOP outputs `(H, W, 4) float32`:

| Channel | Meaning           | Wires to                                           |
| ------- | ----------------- | -------------------------------------------------- |
| R       | X (m)             | Geometry COMP → Instance Translate X               |
| G       | Y (m)             | Geometry COMP → Instance Translate Y               |
| B       | Z (m)             | Geometry COMP → Instance Translate Z               |
| A       | Normalized depth  | Geometry COMP → Instance Color R/G/B (all = `a`)   |

Setup:

1. Drop a **Geometry COMP**, set **Instancing → Instancing Active = On**.
2. **Instance TOP** = your `pc_in` Script TOP.
3. Channel mapping under **Instance**:
   - **Translate X** = `r`
   - **Translate Y** = `g`
   - **Translate Z** = `b`
4. Under **Color**, **Instance Color** R/G/B all = `a`. (Or pipe Alpha through a colormap LUT for fake-color depth.)
5. The Geometry's child SOP can be a small **Sphere SOP** (radius ~0.005) — each instance becomes one point.

## Pose tweaks

- **Mirror Horizontal** — flips depth/color at the driver level (no GPU work).
- **Flip Vertical** — flips Y in the output array. For pointcloud this flips Y in meters as a free in-place negation.

## Multiple Script TOPs, same DAT

Repeat Step 2 for each additional stream you want. They will all hit the same module state in the shared DAT, and each stream's first `onCook` lazily starts that stream — they keep running in parallel after that, no restart cost when switching the displayed Script TOP.

## Performance notes

The script reuses two large scratch buffers across frames (`pc_out` ~4.8 MB, `depth_f` ~1.2 MB at 640×480) and computes the alpha channel in-place. Per-frame allocation is ~0; expect 60 fps cooking with no GPU contention from the script side.

If you cook the pointcloud Script TOP on every frame even when not visible, that's still doing the OpenNI2 read + numpy work. Park unneeded Script TOPs behind a `Cook Type = Selective` or wrap them in a Switch TOP that skips them.

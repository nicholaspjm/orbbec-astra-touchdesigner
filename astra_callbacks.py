# Astra streams for TouchDesigner.
#
# IMPORTANT - use ONE Callbacks DAT shared by ALL Script TOPs.
# The module-level state here holds the device and running streams.
# If you have two separate Callbacks DATs copied from this file, you'll
# get TWO device handles fighting over the camera. Use one DAT, multiple
# Script TOPs pointing at it, each with its own Stream parameter.

import os
import sys
import numpy as np

REPO_DIR = project.folder
VENV_SITE = os.path.join(REPO_DIR, 'venv', 'Lib', 'site-packages')
REDIST = os.path.join(REPO_DIR, 'Redist')

if VENV_SITE not in sys.path:
    sys.path.insert(0, VENV_SITE)

from primesense import openni2

state = {
    'initialized': False,
    'device': None,
    'streams': {},         # 'depth'/'color'/'ir' -> OpenNI2 stream (concurrent)
    'available': set(),
    'error': None,
    'mirror_state': {},    # per-stream last-set mirror, to skip redundant calls
    'pc_cache': None,      # cached pointcloud (u - cx)/fx and (v - cy)/fy grids
    'prev_depth': None,    # last persisted depth (uint16) for hole fill
    'depth_age': None,     # frames since last valid sample per pixel (uint8)
    'ema_depth': None,     # previous frame after temporal smoothing (uint16)
    'pc_range_ema': None,  # EMA-smoothed (near, far) bounds for auto-stretch
    'pc_out': None,        # cached (H,W,4) float32 output buffer
    'depth_f': None,       # cached (H,W) float32 depth-in-meters scratch
}

SENSOR_IR = 1
SENSOR_COLOR = 2
SENSOR_DEPTH = 3

BAD_COLOR_PIDS = ('pid_0403',)  # Astra Pro

DEFAULT_FX = 585.0
DEFAULT_FY = 495.0
DEFAULT_CX_FRAC = 0.5
DEFAULT_CY_FRAC = 0.5

# Depth-to-color stretch range for the alpha channel of the pointcloud TOP.
# By default the script AUTO-stretches the alpha to whatever depth range is
# in frame (same behaviour TD uses for its depth TOP preview). This always
# gives maximum visible gradient on the subject, no tuning needed.
DEFAULT_PC_AUTO_RANGE = True

# If you turn auto-range OFF, alpha is stretched across this fixed range:
#   arm's length person: 0.5 .. 1.5
#   face close-up:       0.4 .. 0.7
#   whole room:          0.5 .. 4.0
DEFAULT_PC_NEAR = 0.5  # meters - nearest depth of interest -> alpha 1.0 (white)
DEFAULT_PC_FAR  = 1.5  # meters - farthest depth of interest -> alpha 0.0 (black)

# 8 neighbor offsets, materialized once (used by 3x3 hole fill)
_NBR8 = ((-1, -1), (-1, 0), (-1, 1),
         ( 0, -1),          ( 0, 1),
         ( 1, -1), ( 1, 0), ( 1, 1))


def _init_device():
    if state['initialized'] or state['error']:
        return
    try:
        openni2.initialize(dll_directories=REDIST)
        state['device'] = openni2.Device.open_any()
        d = state['device']
        info = d.get_device_info()
        name = info.name.decode(errors='replace')
        uri = info.uri.decode(errors='replace').lower()
        is_bad_color = any(pid in uri for pid in BAD_COLOR_PIDS)

        state['available'] = set()
        if d.has_sensor(SENSOR_DEPTH):
            state['available'].add('depth')
            state['available'].add('pointcloud')
        if d.has_sensor(SENSOR_IR):
            state['available'].add('ir')
        if d.has_sensor(SENSOR_COLOR) and not is_bad_color:
            state['available'].add('color')

        state['initialized'] = True
        print('[astra] device:', name, '  available:', state['available'])
        if is_bad_color:
            print('[astra] Astra Pro detected; color disabled via OpenNI2.')
    except Exception as e:
        state['error'] = str(e)
        print('[astra] init failed:', e)


def _get_stream(name):
    """Get or lazily create a stream. Streams are kept running concurrently -
    we do NOT stop others, so multiple Script TOPs can read different streams
    from the same device with no restart overhead."""
    physical = 'depth' if name == 'pointcloud' else name
    s = state['streams'].get(physical)
    if s is not None:
        return s

    d = state['device']
    if physical == 'depth':
        s = d.create_depth_stream()
    elif physical == 'color':
        s = d.create_color_stream()
    elif physical == 'ir':
        s = d.create_ir_stream()
    else:
        return None
    s.start()
    state['streams'][physical] = s
    print('[astra] started', physical, 'stream (concurrent mode)')
    return s


def _set_mirror(stream_name, stream, mirror):
    """Only hit the driver when mirror state actually changes."""
    if state['mirror_state'].get(stream_name) == mirror:
        return
    try:
        stream.set_mirroring_enabled(bool(mirror))
        state['mirror_state'][stream_name] = mirror
    except Exception:
        pass


def _pc_factors(w, h, fx, fy, cx, cy):
    """Cache (u-cx)/fx and (v-cy)/fy grids so we build them once, not every frame."""
    key = (w, h, fx, fy, cx, cy)
    cache = state['pc_cache']
    if cache is not None and cache[0] == key:
        return cache[1], cache[2]
    u = np.arange(w, dtype=np.float32)
    v = np.arange(h, dtype=np.float32)
    u_factor = ((u - cx) / fx).reshape(1, w)   # 1 x W
    v_factor = ((v - cy) / fy).reshape(h, 1)   # H x 1
    state['pc_cache'] = (key, u_factor, v_factor)
    return u_factor, v_factor


def _fill_nearest_3x3(arr):
    """
    Pure-numpy hole fill: for each zero pixel, take the MIN valid depth
    in its 3x3 neighborhood (closer wins). Pixels with no valid neighbor
    stay at 0. Using min-of-valid instead of dilate(max) keeps edges
    crisp and avoids bleeding background depth into the foreground.
    """
    BIG = np.uint16(65535)
    h, w = arr.shape
    padded = np.full((h + 2, w + 2), BIG, dtype=arr.dtype)
    inner = padded[1:-1, 1:-1]
    np.copyto(inner, arr)
    inner[inner == 0] = BIG                 # zeros become BIG so min ignores them
    out = inner.copy()
    for dy, dx in _NBR8:
        np.minimum(out, padded[1 + dy:1 + dy + h, 1 + dx:1 + dx + w], out=out)
    out[out == BIG] = 0                     # in-place: no valid neighbor -> 0
    return out


def _fill_and_smooth_depth(depth, fill_holes, persist_frames, close_gaps, ema):
    """
    depth: (H,W) uint16 mm, 0 == invalid.
    Pure-numpy hole fill + temporal smoothing (no cv2 dependency).

      1) temporal persistence - keep each pixel's last valid reading for
         up to persist_frames frames. Excellent for hair strands that
         flicker in/out between frames.
      2) 3x3 grey-dilate fill - plug 1-px gaps the persistence missed.
      3) temporal EMA - blend valid pixels with previous frame to reduce
         noise jitter without lagging motion too much.
    Returns uint16 depth.
    """
    if fill_holes:
        buf = state['prev_depth']
        age = state['depth_age']
        if buf is None or buf.shape != depth.shape:
            buf = np.zeros_like(depth)
            age = np.zeros(depth.shape, dtype=np.uint8)

        valid = depth > 0
        # Saturated +1 in pure uint8: clamp at 254 first, then increment.
        incremented = np.minimum(age, np.uint8(254))
        incremented += np.uint8(1)
        next_age = np.where(valid, np.uint8(0), incremented)
        # Use persisted depth only while still fresh enough.
        use_buf = (~valid) & (next_age <= persist_frames) & (buf > 0)
        depth = np.where(valid, depth,
                         np.where(use_buf, buf, np.uint16(0)))

        state['prev_depth'] = depth
        state['depth_age'] = next_age

        # Plug remaining tiny gaps with nearest-valid-depth (closer wins).
        if close_gaps:
            filled = _fill_nearest_3x3(depth)
            hole = (depth == 0) & (filled > 0)
            if hole.any():
                depth = np.where(hole, filled, depth)

    if ema > 0.0:
        prev = state['ema_depth']
        if prev is not None and prev.shape == depth.shape:
            blend = (depth > 0) & (prev > 0)
            if blend.any():
                # ema*prev + (1-ema)*depth == (prev-depth)*ema + depth
                prev_f = prev.astype(np.float32)
                depth_f = depth.astype(np.float32)
                prev_f -= depth_f
                prev_f *= np.float32(ema)
                prev_f += depth_f
                mixed = prev_f.astype(np.uint16)
                depth = np.where(blend, mixed, depth)
        state['ema_depth'] = depth

    return depth


_ir_diag_count = 0


def _read_color(f):
    return np.frombuffer(f.get_buffer_as_uint8(), dtype=np.uint8
        ).reshape(f.height, f.width, 3)


def _read_ir(f):
    global _ir_diag_count
    a = np.frombuffer(f.get_buffer_as_uint16(), dtype=np.uint16
        ).reshape(f.height, f.width, 1)
    if _ir_diag_count < 3:
        flat = a.reshape(-1)
        print('[ir diag] %dx%d dataSize=%d  u16 min/max/mean=%d/%d/%.1f' % (
            f.width, f.height, f.dataSize,
            int(flat.min()), int(flat.max()), float(flat.mean())))
        _ir_diag_count += 1
    m = int(a.max())
    if m > 0:
        a = (a.astype(np.uint32) * 65535 // m).astype(np.uint16)
    return a


def _read_depth(f):
    return np.frombuffer(f.get_buffer_as_uint16(), dtype=np.uint16
        ).reshape(f.height, f.width, 1)


def _auto_depth_range(depth_meters, valid_mask, ema_alpha=0.85):
    """
    Robust auto-range for the alpha channel: 2nd / 98th percentile of valid
    depth (ignores outliers), EMA-smoothed across frames so the bounds
    don't flicker. Returns (near, far) meters.
    """
    if not valid_mask.any():
        prev = state['pc_range_ema']
        return prev if prev is not None else (0.5, 1.5)

    flat = depth_meters[valid_mask]
    if flat.size > 5000:
        flat = flat[::flat.size // 5000]              # subsample for speed
    lo, hi = np.percentile(flat, [2.0, 98.0])         # one call, not two
    near = float(lo)
    far  = float(hi)

    prev = state['pc_range_ema']
    if prev is not None:
        near = ema_alpha * prev[0] + (1.0 - ema_alpha) * near
        far  = ema_alpha * prev[1] + (1.0 - ema_alpha) * far

    if (far - near) < 0.05:                            # min 5cm range
        mid = 0.5 * (near + far)
        near, far = mid - 0.025, mid + 0.025

    state['pc_range_ema'] = (near, far)
    return near, far


def _read_pointcloud(f, fx, fy, cx, cy,
                     fill_holes, persist_frames, close_gaps, ema,
                     pc_auto_range, pc_near, pc_far):
    """Depth frame -> (H,W,4) float32 RGBA where:
        R, G, B = X, Y, Z meters  -> wire to Geometry COMP instance translate
        A       = normalized depth, stretched across [pc_near..pc_far],
                  1.0 = nearest, 0.0 = farthest or invalid
                  -> wire to instance color (R, G, B all reference 'a')

    Pure-numpy cleanup on the raw uint16 depth before projection:
      fill_holes / persist_frames -> recover hair & shadow gaps
      close_gaps                  -> plug 1-px holes with 3x3 dilate
      ema                         -> temporal noise softening (0..0.9)
    """
    depth = np.frombuffer(f.get_buffer_as_uint16(), dtype=np.uint16
        ).reshape(f.height, f.width).copy()

    depth = _fill_and_smooth_depth(depth, fill_holes, persist_frames, close_gaps, ema)

    valid = depth > 0
    h, w = depth.shape

    # Cached float32 mm->m scratch, avoids a per-frame H*W*4 alloc
    depth_f = state['depth_f']
    if depth_f is None or depth_f.shape != depth.shape:
        depth_f = np.empty(depth.shape, dtype=np.float32)
        state['depth_f'] = depth_f
    np.multiply(depth, np.float32(0.001), out=depth_f)

    sx = w / 640.0
    sy = h / 480.0
    u_factor, v_factor = _pc_factors(w, h, fx * sx, fy * sy, cx, cy)

    # Cached (H,W,4) output, reused across frames - TD copies on copyNumpyArray
    out = state['pc_out']
    if out is None or out.shape != (h, w, 4):
        out = np.empty((h, w, 4), dtype=np.float32)
        state['pc_out'] = out

    np.multiply(u_factor, depth_f, out=out[..., 0])
    np.multiply(v_factor, depth_f, out=out[..., 1])
    out[..., 2] = depth_f

    # Alpha = depth stretched to [0,1]. Auto-range matches whatever depth
    # range is in frame so the gradient is always maximally visible (same
    # behaviour as TD's depth TOP preview). Fixed range used if disabled.
    if pc_auto_range:
        near, far = _auto_depth_range(depth_f, valid)
    else:
        near, far = pc_near, pc_far
    inv_range = np.float32(1.0 / max(far - near, 1e-6))

    # Compose alpha in-place: (far - depth) * inv_range, clipped, zeroed where invalid
    alpha = out[..., 3]
    np.subtract(np.float32(far), depth_f, out=alpha)
    alpha *= inv_range
    np.clip(alpha, 0.0, 1.0, out=alpha)
    alpha *= valid                          # bool broadcasts to 0/1 float
    return out


def _empty():
    return np.zeros((2, 2, 1), dtype=np.uint16)


def onCook(scriptOp):
    _init_device()

    if state['error'] or not state['initialized']:
        scriptOp.copyNumpyArray(_empty()); return
    if not hasattr(scriptOp.par, 'Active'):
        scriptOp.copyNumpyArray(_empty()); return
    if not scriptOp.par.Active.eval():
        scriptOp.copyNumpyArray(_empty()); return

    kind = scriptOp.par.Stream.eval().lower()
    mirror = bool(scriptOp.par.Mirror.eval())
    flip_v = bool(scriptOp.par.Flipvertical.eval())

    if kind not in state['available']:
        scriptOp.copyNumpyArray(_empty()); return

    stream = _get_stream(kind)
    if stream is None:
        scriptOp.copyNumpyArray(_empty()); return

    physical = 'depth' if kind == 'pointcloud' else kind
    _set_mirror(physical, stream, mirror)

    f = stream.read_frame()

    if kind == 'pointcloud':
        fx = scriptOp.par.Fx.eval()
        fy = scriptOp.par.Fy.eval()
        cx = scriptOp.par.Cxfrac.eval() * f.width
        cy = scriptOp.par.Cyfrac.eval() * f.height
        # Detail-preserving defaults:
        #   fill_holes=True       -> recover hair/edge dropouts
        #   persist=2             -> brief hold (less ghosting/trails on motion)
        #   close_gaps=True       -> 3x3 nearest-depth fill (crisp edges)
        #   ema=0.0               -> NO temporal blur, full detail per frame
        #   pc_auto_range         -> auto-stretch alpha to in-frame depth
        #   pc_near, pc_far (m)   -> fixed alpha range if auto is off
        arr = _read_pointcloud(f, fx, fy, cx, cy,
                               True, 2, True, 0.0,
                               DEFAULT_PC_AUTO_RANGE,
                               DEFAULT_PC_NEAR, DEFAULT_PC_FAR)
        if flip_v:
            np.negative(arr[..., 1], out=arr[..., 1])  # flip Y in place
        scriptOp.copyNumpyArray(arr)
        return

    if kind == 'color':
        arr = _read_color(f)
    elif kind == 'ir':
        arr = _read_ir(f)
    else:
        arr = _read_depth(f)

    if flip_v:
        arr = arr[::-1]  # strided view; let TD copy internally, no np.copy cost
    scriptOp.copyNumpyArray(arr)


def onSetupParameters(scriptOp):
    _init_device()

    page = scriptOp.appendCustomPage('Astra')
    page.appendToggle('Active', label='Active')
    page.appendMenu('Stream', label='Stream')
    page.appendToggle('Mirror', label='Mirror Horizontal')
    page.appendToggle('Flipvertical', label='Flip Vertical')

    pc = scriptOp.appendCustomPage('Pointcloud')
    pc.appendFloat('Fx', label='Focal X (fx)')
    pc.appendFloat('Fy', label='Focal Y (fy)')
    pc.appendFloat('Cxfrac', label='Principal X (frac)')
    pc.appendFloat('Cyfrac', label='Principal Y (frac)')

    order = [('depth', 'Depth'),
             ('pointcloud', 'Pointcloud'),
             ('ir', 'Infrared'),
             ('color', 'Color')]
    keys = [k for k, lbl in order if k in state['available']]
    labels = [lbl for k, lbl in order if k in state['available']]
    if not keys:
        keys, labels = ['depth'], ['Depth']
    scriptOp.par.Stream.menuNames = keys
    scriptOp.par.Stream.menuLabels = labels

    scriptOp.par.Active = True
    scriptOp.par.Stream = keys[0]
    scriptOp.par.Mirror = False
    scriptOp.par.Flipvertical = True

    scriptOp.par.Fx = DEFAULT_FX
    scriptOp.par.Fy = DEFAULT_FY
    scriptOp.par.Cxfrac = DEFAULT_CX_FRAC
    scriptOp.par.Cyfrac = DEFAULT_CY_FRAC


def onPulse(par):
    pass

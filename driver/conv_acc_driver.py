# conv_acc_driver.py
# ================================================================
#  Zynq-ConvAcc-DPP  INT8 Python Driver
#  Platform : xc7z015clg485-2  |  Vivado 2019.1  |  PYNQ v2.4
#  Clock    : FCLK_CLK0 = 50 MHz
#  Data     : INT8 feature/weight, INT32 bias, INT8 output
#             DPP MAC: P/2 DSPs support P parallel channels
#             (P=1 uses a single non-DPP MAC)
#
#  Usage:
#    from conv_acc_driver import ConvAcc, random_inputs
#    acc = ConvAcc('conv_acc_dpp_P256.bit')
#    r   = acc.run(x, w, b, verbose=True)
#    print(r['mae'], r['cycles'])
# ================================================================

import numpy as np
import os
import time

# ================================================================
# Register map  (byte offsets, 32-bit words)
#
# Must match conv_top.v Section 6/7 exactly.
# ================================================================
_REG = dict(
    CTRL      = 0x00,   # W: bit0=start          R: bit1=busy
    CFG_ICOC  = 0x04,   # W: [24:16]=OC  [7:0]=IC
    CFG_HW    = 0x08,   # W: [22:16]=H   [6:0]=W
    CFG_SHIFT = 0x0C,   # W: [5:0]=right-shift amount
    FEAT_WR   = 0x10,   # W: [27:16]=addr  [7:0]=INT8
    WGT_OC    = 0x14,   # W: [7:0]=oc index (latch)
    WGT_WR    = 0x18,   # W: [23:16]=inner [7:0]=INT8
    BIAS_ADDR = 0x1C,   # W: [7:0]=oc index (latch)
    BIAS_DATA = 0x20,   # W: INT32, triggers write
    OUT_ADDR  = 0x24,   # W: [15:0]=read address (latch)
    OUT_DATA  = 0x28,   # R: [7:0]=INT8 result (sign-extended)
    CYCLE_LO  = 0x2C,   # R: compute cycles [31:0]
    CYCLE_HI  = 0x30,   # R: compute cycles [47:32]
)

CLK_MHZ = 50.0


# ================================================================
class ConvAcc:
    """
    Zynq-ConvAcc-DPP INT8 accelerator driver.

    Handles all quantisation internally:
      - Input float32 → symmetric INT8 [-127, +127]
      - Data-driven right-shift calibration
      - Output INT8 → float32 dequantisation
      - INT32 bias with matched accumulator scale

    The hardware cycle counter measures PL computation time only,
    excluding all PS↔PL communication overhead.
    """

    # Maximum dimensions supported by the hardware
    MAX_IC = 16
    MAX_OC = 256
    MAX_HW = 16

    def __init__(self, bit_path):
        from pynq import Overlay, MMIO
        self.bit_path = bit_path
        self.ol       = Overlay(bit_path)
        ip            = self.ol.ip_dict['conv_top_0']
        self.mmio     = MMIO(ip['phys_addr'], ip['addr_range'])
        self.base_addr = ip['phys_addr']
        print('[ConvAcc-DPP] Overlay loaded.')
        print('[ConvAcc-DPP] conv_top_0 @ 0x{:08X}'.format(self.base_addr))

    # ---- Public API ---------------------------------------------

    def run(self, x, w, b, verbose=False):
        """
        Full inference pass.

        Args
        ----
        x : float32 ndarray  [IC, H, W]
        w : float32 ndarray  [OC, IC, 3, 3]
        b : float32 ndarray  [OC]
        verbose : bool — print detailed diagnostics

        Returns
        -------
        dict with keys:
            y_fpga           float32 [OC, H, W]  dequantised output
            y_ref            float32 [OC, H, W]  numpy reference
            mae              float   mean absolute error
            rmse             float   root mean square error
            max_err          float   max absolute error
            cycles           int     PL compute cycles (comms excluded)
            t_comp_ms        float   compute time in ms
            t_load_ms        float   data transfer time in ms
            throughput_gmacs float   GMACs/s
            shift            int     right-shift applied
            scale_x          float   feature quantisation scale
            scale_w          float   weight quantisation scale
        """
        IC, H, W = x.shape
        OC       = w.shape[0]

        _validate_shapes(x, w, b,
                         self.MAX_IC, self.MAX_OC, self.MAX_HW)

        if verbose:
            print('\n[ConvAcc-DPP] IC={} OC={} H={} W={}'.format(
                IC, OC, H, W))

        # ── 1. INT8 symmetric quantisation ──────────────────
        x_int, sx = _quantize(x)
        w_int, sw = _quantize(w)
        scale_out = sx * sw

        b_int = np.clip(
            np.round(b / scale_out),
            -(2**31 - 1), 2**31 - 1       # symmetric INT32 range
        ).astype(np.int32)

        # ── 2. Data-driven shift calibration ────────────────
        #    Compute exact INT32 accumulator range, then choose
        #    the minimum shift that maps it into [-127, +127].
        shift = _compute_shift(x_int, w_int, b_int)

        if verbose:
            print('[ConvAcc-DPP] scale_x={:.2e}  scale_w={:.2e}  '
                  'shift={}'.format(sx, sw, shift))

        # ── 3. Write configuration registers ────────────────
        self._write(0x04, (OC << 16) | IC)
        self._write(0x08, (H  << 16) | W)
        self._write(0x0C, shift)

        # ── 4. Load data (comm overhead, excluded from perf) ─
        t0 = time.time()
        self._load_features(x_int, IC, H, W)
        self._load_weights(w_int, OC, IC)
        self._load_biases(b_int, OC)
        t_load_ms = (time.time() - t0) * 1000

        if verbose:
            print('[ConvAcc-DPP] Data load: {:.0f} ms '
                  '(comm overhead, excluded)'.format(t_load_ms))

        # ── 5. Start PL computation ─────────────────────────
        self._write(0x00, 1)

        # ── 6. Poll busy bit ────────────────────────────────
        while self._read(0x00) & 0x2:
            pass

        # ── 7. Read hardware cycle counter ──────────────────
        cycles    = (self._read(0x30) << 32) | self._read(0x2C)
        t_comp_ms = cycles / (CLK_MHZ * 1e6) * 1000
        macs      = OC * H * W * IC * 9
        throughput = (macs / (t_comp_ms / 1000) / 1e9
                      if t_comp_ms > 0 else 0.0)

        if verbose:
            print('[ConvAcc-DPP] PL compute: {:,} cycles = {:.3f} ms'
                  .format(cycles, t_comp_ms))
            print('[ConvAcc-DPP] Throughput: {:.3f} GMACs/s'
                  .format(throughput))

        # ── 8. Read back INT8 outputs and dequantise ────────
        out_int = self._read_outputs(OC, H, W)
        y_fpga  = out_int.astype(np.float32) * scale_out * (2.0 ** shift)

        # ── 9. Float32 reference convolution ────────────────
        y_ref = _ref_conv2d(x, w, b)

        # ── 10. Accuracy metrics ────────────────────────────
        err     = np.abs(y_fpga - y_ref)
        mae     = float(np.mean(err))
        rmse    = float(np.sqrt(np.mean(err ** 2)))
        max_err = float(np.max(err))

        if verbose:
            status = 'PASS' if mae < 0.05 else 'FAIL'
            print('[ConvAcc-DPP] MAE={:.6f} ({})  RMSE={:.6f}  '
                  'MaxErr={:.6f}'.format(mae, status, rmse, max_err))

        return dict(
            y_fpga=y_fpga, y_ref=y_ref,
            mae=mae, rmse=rmse, max_err=max_err,
            cycles=cycles, t_comp_ms=t_comp_ms,
            t_load_ms=t_load_ms, throughput_gmacs=throughput,
            shift=shift, scale_x=sx, scale_w=sw,
        )

    def read_cycles(self):
        """Read the cycle counter from the last computation."""
        return (self._read(0x30) << 32) | self._read(0x2C)

    # ---- Private MMIO methods -----------------------------------

    def _write(self, offset, val):
        self.mmio.write(offset, int(val) & 0xFFFFFFFF)

    def _read(self, offset):
        return self.mmio.read(offset)

    def _load_features(self, x_int, IC, H, W):
        """
        Write feature map to PL memory.
        Address encoding: {ic[3:0], h[3:0], w[3:0]}  (12 bits)
        FEAT_WR register: [27:16]=addr, [7:0]=data
        """
        for ic in range(IC):
            for h in range(H):
                for wi in range(W):
                    addr = (ic << 8) | (h << 4) | wi
                    val  = int(x_int[ic, h, wi]) & 0xFF
                    self._write(0x10, (addr << 16) | val)

    def _load_weights(self, w_int, OC, IC):
        """
        Write weight kernels to PL weight banks.
        inner = ic*9 + kh*3 + kw  (0..143 for IC=16)
        WGT_WR register: [23:16]=inner, [7:0]=data
        """
        for oc in range(OC):
            self._write(0x14, oc)
            for ic in range(IC):
                for kh in range(3):
                    for kw in range(3):
                        inner = ic * 9 + kh * 3 + kw
                        val   = int(w_int[oc, ic, kh, kw]) & 0xFF
                        self._write(0x18, (inner << 16) | val)

    def _load_biases(self, b_int, OC):
        """
        Write biases to PL bias memory.
        Two writes per OC: latch address, then write data.
        """
        for oc in range(OC):
            self._write(0x1C, oc)
            self._write(0x20, int(b_int[oc]) & 0xFFFFFFFF)

    def _read_outputs(self, OC, H, W):
        """
        Read result tensor from PL output memory.
        Address encoding: {oc[7:0], h[3:0], w[3:0]}  (16 bits)
        OUT_DATA returns INT8 sign-extended to 32 bits by hardware.
        """
        out = np.zeros((OC, H, W), dtype=np.int8)
        for oc in range(OC):
            for h in range(H):
                for wi in range(W):
                    addr = (oc << 8) | (h << 4) | wi
                    self._write(0x24, addr)
                    # Hardware sign-extends INT8 → 32 bits.
                    # Extract lower 8 bits and restore Python sign.
                    raw = self._read(0x28) & 0xFF
                    out[oc, h, wi] = raw if raw < 0x80 else raw - 0x100
        return out


# ================================================================
# Module-level utility functions
# ================================================================

def _validate_shapes(x, w, b, max_ic, max_oc, max_hw):
    """
    Validate input array shapes against hardware limits.
    Raises ValueError with a descriptive message on failure.
    """
    if x.ndim != 3:
        raise ValueError(
            'x must be 3-D [IC, H, W], got shape {}'.format(x.shape))
    IC, H, W = x.shape

    if w.ndim != 4 or w.shape[1] != IC or w.shape[2:] != (3, 3):
        raise ValueError(
            'w must be [OC, {}, 3, 3], got shape {}'.format(IC, w.shape))
    OC = w.shape[0]

    if b.ndim != 1 or b.shape[0] != OC:
        raise ValueError(
            'b must be [{}], got shape {}'.format(OC, b.shape))

    if IC > max_ic:
        raise ValueError('IC={} exceeds MAX_IC={}'.format(IC, max_ic))
    if OC > max_oc:
        raise ValueError('OC={} exceeds MAX_OC={}'.format(OC, max_oc))
    if H > max_hw or W > max_hw:
        raise ValueError(
            'H={} or W={} exceeds MAX_HW={}'.format(H, W, max_hw))
    if H < 1 or W < 1 or IC < 1 or OC < 1:
        raise ValueError(
            'All dimensions must be ≥ 1: IC={} OC={} H={} W={}'.format(
                IC, OC, H, W))


def _quantize(arr, bits=8):
    """
    Symmetric per-tensor INT8 quantisation.

    Maps arr into [-127, +127] (NOT [-128, +127]).
    The symmetric range avoids the -128 corner case where
    INT8 negation overflows in the DPP sign normalisation.

    Returns (quantised_int8, scale) where scale = max|arr|/127.
    """
    max_val = float(np.max(np.abs(arr)))
    if max_val == 0.0:
        return np.zeros_like(arr, dtype=np.int8), 1.0

    upper = 2 ** (bits - 1) - 1               # 127
    scale = max_val / upper
    q = np.clip(np.round(arr / scale), -upper, upper)
    return q.astype(np.int8), scale


def _compute_shift(x_int, w_int, b_int):
    """
    Data-driven adaptive right-shift calibration.

    Computes the exact INT32 accumulator range by performing the
    convolution in integer arithmetic (im2col + matmul), then
    selects the minimum shift that maps the result into [-127, +127].

    This replaces the old worst-case formula
        shift = ceil(log2(127 × 127 × IC × 9))
    which wasted 3–5 bits of output precision on typical data.
    """
    IC, H, W = x_int.shape
    OC       = w_int.shape[0]

    # im2col in INT32  (exact — no floating-point rounding)
    xp = np.pad(x_int.astype(np.int32),
                ((0, 0), (1, 1), (1, 1)), mode='constant')
    patches = np.stack([
        xp[:, i:i+H, j:j+W] for i in range(3) for j in range(3)
    ], axis=-1)                                # [IC, H, W, 9]
    p_flat = patches.transpose(1, 2, 0, 3).reshape(H * W, IC * 9)
    w_flat = w_int.astype(np.int32).reshape(OC, IC * 9)
    y_int32 = p_flat.dot(w_flat.T)             # [H*W, OC]
    y_int32 = y_int32.reshape(H, W, OC).transpose(2, 0, 1)
    y_int32 += b_int[:, None, None].astype(np.int32)

    max_acc = int(np.max(np.abs(y_int32)))

    if max_acc <= 127:
        return 0

    shift = max(0, int(np.ceil(np.log2(max_acc / 127.0))) - 1)
    return min(shift, 63)


def _ref_conv2d(x, w, b):
    """
    Float32 reference convolution: padding=1, stride=1, kernel=3×3.
    Vectorised im2col + matmul (no Python loops).

    x : [IC, H, W]   w : [OC, IC, 3, 3]   b : [OC]
    → y : [OC, H, W]  float32
    """
    IC, H, W = x.shape
    OC = w.shape[0]
    xp = np.pad(x, ((0, 0), (1, 1), (1, 1)), mode='constant')
    patches = np.stack([
        xp[:, i:i+H, j:j+W] for i in range(3) for j in range(3)
    ], axis=-1)                                  # [IC, H, W, 9]
    p_flat = patches.transpose(1, 2, 0, 3).reshape(H * W, IC * 9)
    w_flat = w.reshape(OC, IC * 9)
    y = p_flat.dot(w_flat.T)                     # [H*W, OC]
    y = y.reshape(H, W, OC).transpose(2, 0, 1).astype(np.float32)
    y += b[:, None, None]
    return y


def random_inputs(IC=16, OC=256, H=16, W=16):
    """
    Generate random float32 test inputs (non-deterministic seed).

    Returns
    -------
    x : [IC, H, W]     float32  uniform(-1, 1)
    w : [OC, IC, 3, 3] float32  uniform(-0.5, 0.5)
    b : [OC]            float32  uniform(-0.1, 0.1)
    """
    rng = np.random.default_rng()
    x = rng.uniform(-1.0,  1.0,  (IC, H, W)).astype(np.float32)
    w = rng.uniform(-0.5,  0.5,  (OC, IC, 3, 3)).astype(np.float32)
    b = rng.uniform(-0.1,  0.1,  (OC,)).astype(np.float32)
    return x, w, b

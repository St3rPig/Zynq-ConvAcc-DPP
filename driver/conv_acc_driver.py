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

import time
from typing import Dict, Tuple

import numpy as np

CLK_MHZ: float = 50.0


class ConvAccError(RuntimeError):
    """Raised when the accelerator fails or times out."""


class ConvAcc:
    """
    Zynq-ConvAcc-DPP INT8 accelerator driver.

    Handles all quantisation internally:
      - Input float32 → symmetric INT8 [-127, +127]
      - Data-driven right-shift calibration
      - Output INT8 → float32 dequantisation
      - INT32 bias with matched accumulator scale

    PYNQ is imported lazily in __init__ so this module can be
    imported on any machine for offline analysis.

    The hardware cycle counter measures PL computation time only,
    excluding all PS<->PL communication overhead.
    """

    MAX_IC: int = 16
    MAX_OC: int = 256
    MAX_HW: int = 16

    # Register map (byte offsets) — must match conv_top.v exactly
    _CTRL       = 0x00   # W: bit0=start          R: bit1=busy
    _CFG_ICOC   = 0x04   # W: [24:16]=OC  [7:0]=IC
    _CFG_HW     = 0x08   # W: [22:16]=H   [6:0]=W
    _CFG_SHIFT  = 0x0C   # W: [5:0]=right-shift amount
    _FEAT_WR    = 0x10   # W: [27:16]=addr  [7:0]=INT8
    _WGT_OC     = 0x14   # W: [7:0]=oc index (latch)
    _WGT_WR     = 0x18   # W: [23:16]=inner [7:0]=INT8
    _BIAS_ADDR  = 0x1C   # W: [7:0]=oc index (latch)
    _BIAS_DATA  = 0x20   # W: INT32, triggers write
    _OUT_ADDR   = 0x24   # W: [15:0]=read address (latch)
    _OUT_DATA   = 0x28   # R: [7:0]=INT8 result (sign-extended)
    _CYCLE_LO   = 0x2C   # R: compute cycles [31:0]
    _CYCLE_HI   = 0x30   # R: compute cycles [47:32]

    def __init__(self, bit_path: str) -> None:
        try:
            from pynq import Overlay, MMIO
        except ImportError as exc:
            raise ImportError(
                'PYNQ library not found.  '
                'ConvAcc requires a PYNQ board with pynq installed.'
            ) from exc

        self.bit_path = bit_path
        ol = Overlay(bit_path)
        ip = ol.ip_dict['conv_top_0']
        self.mmio = MMIO(ip['phys_addr'], ip['addr_range'])
        self.base_addr: int = ip['phys_addr']
        print('[ConvAcc-DPP] Overlay loaded: {}'.format(bit_path))
        print('[ConvAcc-DPP] conv_top_0 @ 0x{:08X}'.format(self.base_addr))

    def __repr__(self) -> str:
        return 'ConvAcc({!r})'.format(self.bit_path)

    # ── Public API ───────────────────────────────────────────────

    def run(
        self,
        x: np.ndarray,
        w: np.ndarray,
        b: np.ndarray,
        verbose: bool = False,
        timeout_s: float = 10.0,
    ) -> Dict:
        """
        Run one full inference pass.

        Args:
            x:         Feature map, float32 [IC, H, W].
            w:         Weight tensor, float32 [OC, IC, 3, 3].
            b:         Bias vector, float32 [OC].
            verbose:   Print per-run diagnostics to stdout.
            timeout_s: Seconds to wait for PL completion before
                       raising ConvAccError.

        Returns:
            dict with keys:
                y_fpga, y_ref        float32 [OC, H, W]
                mae, rmse, max_err   float
                cycles               int     (PL cycles, comms excluded)
                t_comp_ms            float
                t_load_ms            float
                throughput_gmacs     float
                shift                int
                scale_x, scale_w     float
        """
        IC, H, W = x.shape
        OC = w.shape[0]

        _validate_shapes(x, w, b, self.MAX_IC, self.MAX_OC, self.MAX_HW)

        if verbose:
            print('\n[ConvAcc-DPP] IC={} OC={} H={} W={}'.format(IC, OC, H, W))

        x_int, sx = _quantize(x)
        w_int, sw = _quantize(w)
        scale_out = sx * sw

        b_int = np.clip(
            np.round(b / scale_out),
            -(2**31 - 1), 2**31 - 1,
        ).astype(np.int32)

        shift = _compute_shift(x_int, w_int, b_int)

        if verbose:
            print('[ConvAcc-DPP] scale_x={:.2e}  scale_w={:.2e}  shift={}'.format(
                sx, sw, shift))

        # Configure hardware
        self._write(self._CFG_ICOC,  (OC << 16) | IC)
        self._write(self._CFG_HW,    (H  << 16) | W)
        self._write(self._CFG_SHIFT, shift)

        # Load data (PS<->PL communication, excluded from perf counter)
        t0 = time.monotonic()
        self._load_features(x_int, IC, H, W)
        self._load_weights(w_int, OC, IC)
        self._load_biases(b_int, OC)
        t_load_ms = (time.monotonic() - t0) * 1000.0

        if verbose:
            print('[ConvAcc-DPP] Data load: {:.0f} ms (PS<->PL overhead, excluded)'.format(
                t_load_ms))

        # Start and wait
        self._write(self._CTRL, 1)
        self._wait_done(timeout_s)

        # Read hardware cycle counter
        cycles = (self._read(self._CYCLE_HI) << 32) | self._read(self._CYCLE_LO)
        t_comp_ms = cycles / (CLK_MHZ * 1e6) * 1000.0
        macs = OC * H * W * IC * 9
        throughput = macs / (t_comp_ms / 1000.0) / 1e9 if t_comp_ms > 0 else 0.0

        if verbose:
            print('[ConvAcc-DPP] PL compute: {:,} cycles = {:.3f} ms'.format(
                cycles, t_comp_ms))
            print('[ConvAcc-DPP] Throughput: {:.3f} GMACs/s'.format(throughput))

        # Read back and dequantise
        out_int = self._read_outputs(OC, H, W)
        y_fpga  = out_int.astype(np.float32) * scale_out * (2.0 ** shift)
        y_ref   = _ref_conv2d(x, w, b)

        err     = np.abs(y_fpga - y_ref)
        mae     = float(np.mean(err))
        rmse    = float(np.sqrt(np.mean(err ** 2)))
        max_err = float(np.max(err))

        if verbose:
            status = 'PASS' if mae < 0.05 else 'FAIL'
            print('[ConvAcc-DPP] MAE={:.6f} ({})  RMSE={:.6f}  MaxErr={:.6f}'.format(
                mae, status, rmse, max_err))

        return dict(
            y_fpga=y_fpga, y_ref=y_ref,
            mae=mae, rmse=rmse, max_err=max_err,
            cycles=cycles, t_comp_ms=t_comp_ms,
            t_load_ms=t_load_ms, throughput_gmacs=throughput,
            shift=shift, scale_x=sx, scale_w=sw,
        )

    def read_cycles(self) -> int:
        """Read the hardware cycle counter from the last computation."""
        return (self._read(self._CYCLE_HI) << 32) | self._read(self._CYCLE_LO)

    # ── Private MMIO helpers ─────────────────────────────────────

    def _write(self, offset: int, val: int) -> None:
        self.mmio.write(offset, int(val) & 0xFFFFFFFF)

    def _read(self, offset: int) -> int:
        return self.mmio.read(offset)

    def _wait_done(self, timeout_s: float) -> None:
        deadline = time.monotonic() + timeout_s
        while self._read(self._CTRL) & 0x2:
            if time.monotonic() > deadline:
                raise ConvAccError(
                    'Accelerator did not complete within {:.1f}s. '
                    'Verify bitstream, configuration registers, and clock.'.format(
                        timeout_s)
                )

    def _load_features(
        self, x_int: np.ndarray, IC: int, H: int, W: int
    ) -> None:
        """Write feature map to PL BRAM.  Address: {ic[3:0], h[3:0], w[3:0]}."""
        ic_r, h_r, w_r = _meshgrid_ravel(IC, H, W)
        addrs = (ic_r << 8) | (h_r << 4) | w_r
        vals  = x_int.ravel().view(np.uint8).astype(np.uint32)
        for word in (addrs << 16) | vals:
            self.mmio.write(self._FEAT_WR, int(word))

    def _load_weights(
        self, w_int: np.ndarray, OC: int, IC: int
    ) -> None:
        """Write weights to PL weight banks.  inner = ic*9 + kh*3 + kw."""
        inner  = np.arange(IC * 9, dtype=np.uint32)
        w_flat = w_int.reshape(OC, IC * 9).view(np.uint8).astype(np.uint32)
        for oc in range(OC):
            self.mmio.write(self._WGT_OC, oc)
            for word in (inner << 16) | w_flat[oc]:
                self.mmio.write(self._WGT_WR, int(word))

    def _load_biases(self, b_int: np.ndarray, OC: int) -> None:
        """Write INT32 biases to PL distributed memory."""
        for oc in range(OC):
            self.mmio.write(self._BIAS_ADDR, oc)
            self.mmio.write(self._BIAS_DATA, int(b_int[oc]) & 0xFFFFFFFF)

    def _read_outputs(self, OC: int, H: int, W: int) -> np.ndarray:
        """Read INT8 results from PL output BRAM.  Address: {oc[7:0], h[3:0], w[3:0]}."""
        oc_r, h_r, w_r = _meshgrid_ravel(OC, H, W)
        addrs = (oc_r << 8) | (h_r << 4) | w_r
        out   = np.empty(OC * H * W, dtype=np.int8)
        for i, addr in enumerate(addrs):
            self.mmio.write(self._OUT_ADDR, int(addr))
            raw    = self.mmio.read(self._OUT_DATA) & 0xFF
            out[i] = raw if raw < 0x80 else raw - 0x100
        return out.reshape(OC, H, W)


# ================================================================
# Module-level utilities
# ================================================================

def _meshgrid_ravel(
    d0: int, d1: int, d2: int
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return ravelled index arrays for a d0×d1×d2 grid (uint32, C order)."""
    a, b, c = np.meshgrid(
        np.arange(d0), np.arange(d1), np.arange(d2), indexing='ij'
    )
    return (a.ravel().astype(np.uint32),
            b.ravel().astype(np.uint32),
            c.ravel().astype(np.uint32))


def _validate_shapes(
    x: np.ndarray,
    w: np.ndarray,
    b: np.ndarray,
    max_ic: int,
    max_oc: int,
    max_hw: int,
) -> None:
    if x.ndim != 3:
        raise ValueError('x must be 3-D [IC, H, W], got shape {}'.format(x.shape))
    IC, H, W = x.shape

    if w.ndim != 4 or w.shape[1] != IC or w.shape[2:] != (3, 3):
        raise ValueError(
            'w must be [OC, {}, 3, 3], got shape {}'.format(IC, w.shape))
    OC = w.shape[0]

    if b.ndim != 1 or b.shape[0] != OC:
        raise ValueError('b must be [{}], got shape {}'.format(OC, b.shape))

    if IC > max_ic:
        raise ValueError('IC={} exceeds hardware limit MAX_IC={}'.format(IC, max_ic))
    if OC > max_oc:
        raise ValueError('OC={} exceeds hardware limit MAX_OC={}'.format(OC, max_oc))
    if H > max_hw or W > max_hw:
        raise ValueError(
            'Spatial size {}x{} exceeds hardware limit MAX_HW={}'.format(
                H, W, max_hw))
    if min(IC, OC, H, W) < 1:
        raise ValueError(
            'All dimensions must be >= 1, got IC={} OC={} H={} W={}'.format(
                IC, OC, H, W))


def _quantize(arr: np.ndarray, bits: int = 8) -> Tuple[np.ndarray, float]:
    """
    Symmetric per-tensor INT8 quantisation.

    Maps arr into [-127, +127] (not [-128, +127]).
    The symmetric range avoids the -128 corner case where INT8
    negation overflows in the DPP sign normalisation step.

    Returns (quantised_int8, scale) where scale = max|arr| / 127.
    """
    max_val = float(np.max(np.abs(arr)))
    if max_val == 0.0:
        return np.zeros_like(arr, dtype=np.int8), 1.0

    upper = (1 << (bits - 1)) - 1     # 127 for INT8
    scale = max_val / upper
    q = np.clip(np.round(arr / scale), -upper, upper)
    return q.astype(np.int8), scale


def _compute_shift(
    x_int: np.ndarray,
    w_int: np.ndarray,
    b_int: np.ndarray,
) -> int:
    """
    Data-driven right-shift calibration.

    Runs the full INT32 convolution in software to find the exact
    accumulator range, then chooses the minimum shift that maps the
    result into [-127, +127].  One bit is traded off to allow <1%
    saturation in exchange for reduced truncation error.
    """
    IC, H, W = x_int.shape
    OC = w_int.shape[0]

    xp = np.pad(x_int.astype(np.int32), ((0, 0), (1, 1), (1, 1)), mode='constant')
    patches = np.stack(
        [xp[:, i:i+H, j:j+W] for i in range(3) for j in range(3)],
        axis=-1,
    )                                              # [IC, H, W, 9]
    p_flat  = patches.transpose(1, 2, 0, 3).reshape(H * W, IC * 9)
    w_flat  = w_int.astype(np.int32).reshape(OC, IC * 9)
    y_int32 = p_flat.dot(w_flat.T).reshape(H, W, OC).transpose(2, 0, 1)
    y_int32 += b_int[:, None, None]

    max_acc = int(np.max(np.abs(y_int32)))
    if max_acc <= 127:
        return 0

    import math
    shift = max(0, math.ceil(math.log2(max_acc / 127.0)) - 1)
    return min(shift, 63)


def _ref_conv2d(
    x: np.ndarray,
    w: np.ndarray,
    b: np.ndarray,
) -> np.ndarray:
    """
    Float32 reference convolution: padding=1, stride=1, kernel=3x3.
    Vectorised im2col + matmul, no Python loops.

    x : [IC, H, W]   w : [OC, IC, 3, 3]   b : [OC]
    -> y : [OC, H, W]  float32
    """
    IC, H, W = x.shape
    OC = w.shape[0]
    xp = np.pad(x, ((0, 0), (1, 1), (1, 1)), mode='constant')
    patches = np.stack(
        [xp[:, i:i+H, j:j+W] for i in range(3) for j in range(3)],
        axis=-1,
    )                                              # [IC, H, W, 9]
    p_flat = patches.transpose(1, 2, 0, 3).reshape(H * W, IC * 9)
    w_flat = w.reshape(OC, IC * 9)
    y = p_flat.dot(w_flat.T).reshape(H, W, OC).transpose(2, 0, 1).astype(np.float32)
    y += b[:, None, None]
    return y


def theory_cycles(P: int, OC: int, H: int, W: int, IC: int) -> int:
    """
    Theoretical cycle count for one inference pass.

    Per output pixel:
      S_ADDR  (1)       : BRAM address prime, reset accumulators
      S_PIPE  (1)       : pipeline warmup
      S_MAC  (IC*9 - 1) : steady-state accumulate
      S_DRAIN (1)       : flush pipeline stage 1
      S_DRAIN2(1)       : flush pipeline stage 2
      S_WBACK (P)       : serial writeback (bias + shift + clamp)
    Total per pixel = IC*9 + P + 2
    """
    return (OC // P) * H * W * (IC * 9 + P + 2)


def random_inputs(
    IC: int = 16,
    OC: int = 256,
    H: int = 16,
    W: int = 16,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Generate random float32 test inputs (non-deterministic seed).

    Returns:
        x : [IC, H, W]       float32  uniform(-1, 1)
        w : [OC, IC, 3, 3]   float32  uniform(-0.5, 0.5)
        b : [OC]              float32  uniform(-0.1, 0.1)
    """
    rng = np.random.default_rng()
    x = rng.uniform(-1.0,  1.0,  (IC, H, W)).astype(np.float32)
    w = rng.uniform(-0.5,  0.5,  (OC, IC, 3, 3)).astype(np.float32)
    b = rng.uniform(-0.1,  0.1,  (OC,)).astype(np.float32)
    return x, w, b

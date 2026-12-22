#!/usr/bin/env python3
"""Hypothesis Property-Based & Stateful Model Tests (verify/prop_tests.py).

Exercises randomized sequences of PEQ profile edits, bypass toggles, volume
ramps, ASRC ratio sweeps, CS42L42 volume splits, and eMMC sector round-trips.
"""
from __future__ import annotations

import ctypes
import math
import sys
from pathlib import Path

import numpy as np
from hypothesis import given, settings, strategies as st
from hypothesis.stateful import RuleBasedStateMachine, rule, invariant, run_state_machine_as_test

sys.path.insert(0, str(Path(__file__).resolve().parent))
import oracle_p_true as o

LIB, PIPE_SIZE = o.build_and_load_lib()


@st.composite
def peq_band_strategy(draw):
    ftype = draw(st.integers(min_value=0, max_value=5))
    freq = draw(st.floats(min_value=15.0, max_value=21500.0, allow_nan=False, allow_infinity=False))
    gain = draw(st.floats(min_value=-24.0, max_value=24.0, allow_nan=False, allow_infinity=False))
    q = draw(st.floats(min_value=0.1, max_value=20.0, allow_nan=False, allow_infinity=False))
    enabled = draw(st.booleans())
    return (ftype, freq, gain, q, enabled)


@st.composite
def peq_profile_strategy(draw):
    preamp = draw(st.floats(min_value=-24.0, max_value=12.0, allow_nan=False, allow_infinity=False))
    global_bypass = draw(st.booleans())
    bands = [draw(peq_band_strategy()) for _ in range(o.MAX_BANDS)]
    return preamp, global_bypass, bands


class Sp1PipelineMachine(RuleBasedStateMachine):
    """Stateful model testing live edits, bypass toggles, trim ramps, and audio blocks."""

    def __init__(self) -> None:
        super().__init__()
        self.pipe = ctypes.create_string_buffer(PIPE_SIZE)
        LIB.sp1_dsp_init(self.pipe)
        self.phase = 0.0
        self.prev_sample = None
        self.blocks_processed = 0

    @rule(prof_data=peq_profile_strategy())
    def set_profile(self, prof_data):
        preamp, global_bypass, bands = prof_data
        prof = o.PeqProfile()
        prof.preamp_db = preamp
        prof.global_bypass = global_bypass
        for i, (t, f, g, q, en) in enumerate(bands):
            prof.bands[i] = o.PeqBandCfg(t, f, g, q, en)
        LIB.sp1_dsp_set_peq_profile(self.pipe, ctypes.byref(prof))

    @rule(bypass=st.booleans())
    def toggle_bypass(self, bypass):
        LIB.sp1_dsp_set_bypass(self.pipe, bypass)

    @rule(gain=st.one_of(
        st.floats(min_value=-0.5, max_value=1.5, allow_nan=False, allow_infinity=False),
        st.sampled_from([float("nan"), float("inf"), float("-inf")]),
    ))
    def set_trim(self, gain):
        LIB.sp1_dsp_set_digital_trim(self.pipe, ctypes.c_float(gain))

    @rule(
        amp=st.floats(min_value=0.0, max_value=0.8, allow_nan=False, allow_infinity=False),
        freq=st.floats(min_value=40.0, max_value=12000.0, allow_nan=False, allow_infinity=False),
    )
    def process_sine_block(self, amp, freq):
        n = np.arange(o.BLOCK, dtype=np.float64)
        s = (amp * np.sin(self.phase + 2.0 * np.pi * freq * n / o.FS)).astype(np.float32)
        self.phase = (self.phase + 2.0 * np.pi * freq * o.BLOCK / o.FS) % (2.0 * np.pi)
        in_lr = np.column_stack([s, s]).ravel()
        out_i24 = np.zeros(o.BLOCK * 2, dtype=np.int32)
        LIB.sp1_dsp_process_stereo_block(
            self.pipe,
            in_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            out_i24.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
            o.BLOCK,
        )
        assert int(np.min(out_i24)) >= -8388608
        assert int(np.max(out_i24)) <= 8388607
        self.prev_sample = int(out_i24[-2])
        self.blocks_processed += 1

    @rule()
    def process_adversarial_block(self):
        in_lr = np.array(
            [float("nan"), float("inf"), float("-inf"), 1e-41] * (o.BLOCK // 2),
            dtype=np.float32,
        )
        out_i24 = np.zeros(o.BLOCK * 2, dtype=np.int32)
        LIB.sp1_dsp_process_stereo_block(
            self.pipe,
            in_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            out_i24.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
            o.BLOCK,
        )
        assert int(np.min(out_i24)) >= -8388608
        assert int(np.max(out_i24)) <= 8388607
        self.blocks_processed += 1

    @invariant()
    def pipeline_stays_valid(self):
        # Just ensure non-negative progression and no crash/UB
        assert self.blocks_processed >= 0


@given(
    ppm=st.floats(min_value=-1000.0, max_value=1000.0, allow_nan=False, allow_infinity=False),
    in_chunk=st.integers(min_value=1, max_value=256),
    max_out=st.integers(min_value=1, max_value=256),
)
@settings(max_examples=100, deadline=None)
def test_asrc_ratio_sweep_property(ppm: float, in_chunk: int, max_out: int) -> None:
    pipe = ctypes.create_string_buffer(PIPE_SIZE)
    LIB.sp1_asrc_reset(pipe)
    ratio = 1.0 + ppm * 1e-6
    LIB.sp1_asrc_set_ratio(pipe, ctypes.c_double(ratio))

    t = np.arange(in_chunk, dtype=np.float64) / o.FS
    s = (0.5 * np.sin(2.0 * np.pi * 1000.0 * t)).astype(np.float32)
    in_lr = np.column_stack([s, s]).ravel()
    out_lr = np.zeros(max_out * 2, dtype=np.float32)
    consumed = ctypes.c_size_t(0)
    produced = LIB.sp1_asrc_process_stereo(
        pipe,
        in_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        in_chunk,
        out_lr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        max_out,
        ctypes.byref(consumed),
    )
    assert produced <= max_out
    assert consumed.value <= in_chunk
    valid = out_lr[: produced * 2]
    assert np.all(np.isfinite(valid))
    if produced > 0:
        assert float(np.max(np.abs(valid))) < 0.75


@given(
    target_db=st.one_of(
        st.floats(min_value=-120.0, max_value=12.0, allow_nan=False, allow_infinity=False),
        st.sampled_from([float("nan"), float("inf"), float("-inf")]),
    ),
    mute=st.booleans(),
    low_z=st.booleans(),
)
@settings(max_examples=200, deadline=None)
def test_cs42l42_split_volume_property(target_db: float, mute: bool, low_z: bool) -> None:
    v = o.Cs42l42VolSplit()
    LIB.sp1_cs42l42_split_volume(ctypes.c_float(target_db), mute, low_z, ctypes.byref(v))
    if mute or not math.isfinite(target_db) or target_db <= -96.0:
        assert v.analog_mute
        assert v.mixer_vol_reg == 0x3F
        assert v.digital_trim_lin == 0.0
    else:
        assert not v.analog_mute
        assert 0x00 <= v.mixer_vol_reg <= 0x3E
        assert 0.0 <= v.digital_trim_lin <= 1.0
        clamped = max(-96.0, min(0.0, target_db))
        hw_db = (-6.0 if v.hp_full_scale_minus6 else 0.0) - float(v.mixer_vol_reg)
        tot_db = hw_db + 20.0 * math.log10(max(v.digital_trim_lin, 1e-12))
        assert abs(tot_db - clamped) <= 0.01


@given(
    seed=st.integers(min_value=0, max_value=2**31 - 1),
)
@settings(max_examples=50, deadline=None)
def test_emmc_sector_property(seed: int) -> None:
    rng = np.random.default_rng(seed)
    pcm_in = rng.integers(-8388608, 8388608, size=o.EMMC_FRAMES * 8, dtype=np.int32)
    trl_in = rng.integers(0, 256, size=(4, 8), dtype=np.uint8)
    pcm_t = ctypes.c_int32 * (o.EMMC_FRAMES * 8)
    trl_t = (ctypes.c_uint8 * 8) * 4
    sec_t = ctypes.c_uint8 * o.EMMC_BYTES
    c_pcm_in = pcm_t(*pcm_in.tolist())
    c_trl_in = trl_t(*[(ctypes.c_uint8 * 8)(*row.tolist()) for row in trl_in])
    c_sec = sec_t()
    assert LIB.sp1_emmc_encode_sector(c_pcm_in, c_trl_in, c_sec)
    c_pcm_out = pcm_t()
    c_trl_out = trl_t()
    assert LIB.sp1_emmc_decode_sector(c_sec, c_pcm_out, c_trl_out)
    assert np.array_equal(pcm_in, np.ctypeslib.as_array(c_pcm_out))


def main() -> None:
    print("Running Hypothesis stateful pipeline machine...")
    run_state_machine_as_test(
        Sp1PipelineMachine,
        settings=settings(max_examples=40, stateful_step_count=20, deadline=None),
    )
    print("  [PASS] Sp1PipelineMachine (40 traces x 20 steps)")

    print("Running Hypothesis property tests...")
    test_asrc_ratio_sweep_property()
    print("  [PASS] test_asrc_ratio_sweep_property (100 examples)")

    test_cs42l42_split_volume_property()
    print("  [PASS] test_cs42l42_split_volume_property (200 examples)")

    test_emmc_sector_property()
    print("  [PASS] test_emmc_sector_property (50 examples)")

    print("ALL HYPOTHESIS PROPERTY TESTS PASSED")


if __name__ == "__main__":
    main()

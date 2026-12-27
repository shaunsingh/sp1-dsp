#!/usr/bin/env node
import assert from 'node:assert/strict';
import { run } from './walkplay.mjs';
const EXPECTED_B0 = [
  { preamp: -4, type: 'LSQ', freq: 99, gain: -7.33984375 },
  { preamp: -4, type: 'LSQ', freq: 123, gain: -1.96484375 },
  { preamp: -6, type: 'PK', freq: 20, gain: 5.32421875 },
  { preamp: -4, type: 'LSQ', freq: 40, gain: 1.25 },
];

async function presets(walkplayUsbHID, deviceDetails) {
  for (const [slotIdx, exp] of EXPECTED_B0.entries()) {
    if (slotIdx > 0) {
      await walkplayUsbHID.enablePEQ(deviceDetails, true, slotIdx + 1);
    }
    const pulled = await walkplayUsbHID.pullFromDevice(deviceDetails, slotIdx + 1);
    assert.equal(pulled.filters.length, 10, `slot ${slotIdx}: expected 10 bands`);
    assert.equal(pulled.globalGain, exp.preamp, `slot ${slotIdx}: preamp mismatch`);

    const b0 = pulled.filters[0];
    if (exp.disabled) {
      assert.equal(b0.disabled, true, `slot ${slotIdx}: B0 must be disabled`);
      assert.equal(pulled.filters.every((f) => f.disabled), true, `slot ${slotIdx}: all 10 bands must be disabled`);
    } else {
      assert.equal(b0.disabled, false, `slot ${slotIdx}: B0 must be enabled`);
      assert.equal(b0.type, exp.type, `slot ${slotIdx}: B0 type mismatch`);
      assert.equal(b0.freq, exp.freq, `slot ${slotIdx}: B0 freq mismatch`);
      assert.ok(Math.abs(b0.gain - exp.gain) <= 0.02, `slot ${slotIdx}: B0 gain ${b0.gain} vs ${exp.gain}`);
    }
    console.log(`[PASS] Slot ${slotIdx} readback: preamp=${pulled.globalGain}dB B0=${b0.disabled ? 'FLAT' : `${b0.type} ${b0.freq}Hz ${b0.gain}dB`}`);
  }
}

await run(presets, 'ALL 4 DYSON ZONE PRESET SLOTS JS<->C READBACK: PASS');

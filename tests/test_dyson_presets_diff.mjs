#!/usr/bin/env node
/**
 * Differential readback test for ALL 4 factory Dyson Zone preset slots
 * (specs/dyson_zone_presets.h) through real jeromeof/devicePEQ walkplayHidHandler.js.
 */
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { EventEmitter } from 'node:events';
import readline from 'node:readline';

import { walkplayUsbHID } from '/home/factory-user/repos/devicePEQ/devicePEQ/walkplayHidHandler.js';

const HARNESS = process.argv[2] || '/tmp/wp_harness_real';

const EXPECTED_PREAMPS = [-2, -3, -4, 0];
const EXPECTED_B0 = [
  { type: 'LSQ', freq: 84,  gain: 6.11 },
  { type: 'LSQ', freq: 86,  gain: 3.52 },
  { type: 'LSQ', freq: 135, gain: -2.54 },
  { disabled: true },
];

class BridgeHIDDevice extends EventEmitter {
  constructor(proc) {
    super();
    this.proc = proc;
    this.pending = [];
    this.rl = readline.createInterface({ input: proc.stdout });
    this.rl.on('line', (line) => {
      const resolve = this.pending.shift();
      if (resolve) resolve(line.trim());
    });
  }
  addEventListener(ev, fn) { this.on(ev, fn); }
  removeEventListener(ev, fn) { this.off(ev, fn); }
  async sendReport(reportId, data) {
    const wire = new Uint8Array(64);
    wire[0] = reportId;
    wire.set(new Uint8Array(data).slice(0, 63), 1);
    const replyHex = await new Promise((resolve) => {
      this.pending.push(resolve);
      this.proc.stdin.write(Buffer.from(wire).toString('hex') + '\n');
    });
    if (replyHex && replyHex !== 'NONE') {
      const rw = Buffer.from(replyHex, 'hex');
      const payload = new Uint8Array(rw.subarray(1));
      setImmediate(() => {
        this.emit('inputreport', {
          reportId: rw[0],
          data: new DataView(payload.buffer, payload.byteOffset, payload.byteLength),
        });
      });
    }
  }
}

async function main() {
  const proc = spawn(HARNESS, [], { stdio: ['pipe', 'pipe', 'inherit'] });
  const rawDevice = new BridgeHIDDevice(proc);
  const deviceDetails = {
    rawDevice,
    modelConfig: { schemeNo: 16, maxFilters: 10, defaultIndex: 101, deviceHandlesPregain: false },
  };

  for (let slotIdx = 0; slotIdx < 4; slotIdx++) {
    if (slotIdx > 0) {
      await walkplayUsbHID.enablePEQ(deviceDetails, true, slotIdx + 1);
    }
    const pulled = await walkplayUsbHID.pullFromDevice(deviceDetails, slotIdx + 1);
    assert.equal(pulled.filters.length, 10, `slot ${slotIdx}: expected 10 bands`);
    assert.equal(pulled.globalGain, EXPECTED_PREAMPS[slotIdx], `slot ${slotIdx}: preamp mismatch`);

    const b0 = pulled.filters[0];
    const exp = EXPECTED_B0[slotIdx];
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

  proc.kill();
  console.log('ALL 4 DYSON ZONE PRESET SLOTS JS<->C READBACK: PASS');
}

main().catch((e) => {
  console.error(e);
  process.exit(1);
});

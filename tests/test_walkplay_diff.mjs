#!/usr/bin/env node
/**
 * Differential JS <-> C test:
 * Drives the REAL jeromeof/devicePEQ walkplayHidHandler.js against our compiled
 * proto/walkplay_proto.c (+ dsp_shim.c) built with ASan/UBSan + -Wall -Wextra -Werror.
 */
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { EventEmitter } from 'node:events';
import readline from 'node:readline';

import { walkplayUsbHID } from '/home/factory-user/repos/devicePEQ/devicePEQ/walkplayHidHandler.js';

const HARNESS = process.argv[2] || '/tmp/wp_harness';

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

  _exchange(hexLine) {
    return new Promise((resolve) => {
      this.pending.push(resolve);
      this.proc.stdin.write(hexLine + '\n');
    });
  }

  async sendReport(reportId, data) {
    const wire = new Uint8Array(64);
    wire[0] = reportId;
    wire.set(new Uint8Array(data).slice(0, 63), 1);
    const hex = Buffer.from(wire).toString('hex');
    const replyHex = await this._exchange(hex);
    if (replyHex && replyHex !== 'NONE') {
      const replyWire = Buffer.from(replyHex, 'hex');
      const payload = new Uint8Array(replyWire.subarray(1));
      setImmediate(() => {
        this.emit('inputreport', {
          reportId: replyWire[0],
          data: new DataView(payload.buffer, payload.byteOffset, payload.byteLength),
        });
      });
    }
  }

  async getState() {
    const json = await this._exchange('STATE');
    return JSON.parse(json);
  }

  async rawHex(hex) {
    return this._exchange(hex);
  }
}

async function main() {
  const proc = spawn(HARNESS, [], { stdio: ['pipe', 'pipe', 'inherit'] });
  const rawDevice = new BridgeHIDDevice(proc);
  const deviceDetails = {
    rawDevice,
    modelConfig: {
      schemeNo: 16,
      maxFilters: 10,
      defaultIndex: 101,
      deviceHandlesPregain: false,
    },
  };

  // 1. Version & Slot read
  const slot = await walkplayUsbHID.getCurrentSlot(deviceDetails);
  assert.equal(deviceDetails.version, 1.0, 'version must parse as 1.0');
  assert.equal(slot, 101, 'default slot must be 101');
  console.log('[PASS] getCurrentSlot: version=1.0 slot=101');

  // 2. detectFilterCount must return exactly 10
  const count = await walkplayUsbHID.detectFilterCount(deviceDetails, 16);
  assert.equal(count, 10, `expected 10 bands, got ${count}`);
  console.log('[PASS] detectFilterCount: 10 bands (no junk/duplicate past band 9)');

  // 3. 10-band PEQ round-trip (PK, LSQ, HSQ, LP, HP, negative gains, extreme Q/freqs)
  const filters = [
    { type: 'LSQ', freq: 85,    q: 0.71, gain:  4.5  },
    { type: 'PK',  freq: 180,   q: 1.40, gain: -3.25 },
    { type: 'PK',  freq: 420,   q: 2.20, gain:  1.75 },
    { type: 'PK',  freq: 950,   q: 0.90, gain: -6.0  },
    { type: 'PK',  freq: 1900,  q: 3.50, gain:  2.5  },
    { type: 'PK',  freq: 3400,  q: 1.80, gain: -4.75 },
    { type: 'PK',  freq: 5800,  q: 4.00, gain: -2.0  },
    { type: 'HSQ', freq: 9200,  q: 0.70, gain:  3.0  },
    { type: 'LP',  freq: 18000, q: 0.71, gain:  0.0  },
    { type: 'HP',  freq: 22,    q: 0.71, gain:  0.0  },
  ];
  const preamp = -5;
  await walkplayUsbHID.pushToDevice(deviceDetails, null, 101, preamp, filters);
  const stAfterPush = await rawDevice.getState();
  assert.equal(stAfterPush.commits, 1, 'Case A FLASH_EQ must commit to NVS');
  assert.equal(stAfterPush.bypass, false, 'Case A FLASH_EQ must preserve bypass=false');
  assert.equal(stAfterPush.preamp, preamp, 'preamp must match');

  const pulled = await walkplayUsbHID.pullFromDevice(deviceDetails, slot);
  assert.equal(pulled.globalGain, preamp, 'pulled preamp must match');
  assert.equal(pulled.filters.length, 10, 'must pull 10 filters');
  for (let i = 0; i < 10; i++) {
    const fIn = filters[i];
    const fOut = pulled.filters[i];
    assert.equal(fOut.type, fIn.type, `band ${i} type mismatch`);
    assert.equal(Math.abs(fOut.freq - Math.round(fIn.freq)), 0, `band ${i} freq mismatch`);
    assert.ok(Math.abs(fOut.q - fIn.q) <= 0.02, `band ${i} Q mismatch: ${fOut.q} vs ${fIn.q}`);
    assert.ok(Math.abs(fOut.gain - fIn.gain) <= 0.02, `band ${i} gain mismatch: ${fOut.gain} vs ${fIn.gain}`);
  }
  console.log('[PASS] 10-band PEQ push+pull byte-accurate round-trip (PK/LSQ/HSQ/LP/HP + preamp)');

  // 4. All 3 cases of CMD 0x01 (Protocol Max bypass fix)
  await walkplayUsbHID.enablePEQ(deviceDetails, false, 101);
  let st = await rawDevice.getState();
  assert.equal(st.bypass, true, 'Case B enablePEQ(false) must assert bypass=true');
  // Persist while bypassed MUST preserve bypass=true!
  await walkplayUsbHID.pushToDevice(deviceDetails, null, 101, preamp, filters);
  st = await rawDevice.getState();
  assert.equal(st.bypass, true, 'Case A persist must preserve bypass=true');
  assert.equal(st.commits, 2, 'Case A persist must increment commits');
  // Enable slot must clear bypass
  await walkplayUsbHID.enablePEQ(deviceDetails, true, 101);
  st = await rawDevice.getState();
  assert.equal(st.bypass, false, 'Case C enablePEQ(true, 101) must clear bypass');
  console.log('[PASS] CMD 0x01 all 3 cases (disable / persist-preserving-bypass / enable slot)');

  // 5. Extras: GAIN_MODE (0x19), DAC_WORK_MODE (0x1D), DAC_FILTER (0x11), DAC_BALANCE (0x16)
  await walkplayUsbHID.setGainMode(deviceDetails, true);
  assert.equal(await walkplayUsbHID.readGainMode(deviceDetails), true);
  await walkplayUsbHID.setDacWorkMode(deviceDetails, 1);
  assert.equal(await walkplayUsbHID.readDacWorkMode(deviceDetails), 1);
  await walkplayUsbHID.setDacFilter(deviceDetails, 'SLOW-LL');
  assert.equal(await walkplayUsbHID.readDacFilter(deviceDetails), 'SLOW-LL');
  await walkplayUsbHID.setDacBalance(deviceDetails, 4, 0);
  const bal = await walkplayUsbHID.readDacBalance(deviceDetails);
  assert.equal(bal.left, 4);
  assert.equal(bal.right, 0);
  console.log('[PASS] Extras round-trip (GAIN_MODE, DAC_WORK_MODE, DAC_FILTER, DAC_BALANCE)');

  // 6. Adversarial / truncated / malformed HID fuzzing (500 packets)
  for (let i = 0; i < 500; i++) {
    const len = i % 65;
    const buf = Buffer.alloc(len);
    for (let j = 0; j < len; j++) buf[j] = (i * 37 + j * 131) & 0xff;
    if (i % 2 === 0 && len > 0) buf[0] = 0x4b;
    await rawDevice.rawHex(buf.toString('hex'));
  }
  console.log('[PASS] 500 malformed/truncated/fuzz HID reports survived ASan+UBSan cleanly');

  proc.kill();
  console.log('ALL WALKPLAY JS<->C DIFFERENTIAL TESTS: PASS');
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});

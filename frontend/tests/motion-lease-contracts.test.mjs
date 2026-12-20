// Deadman lease client contract: latched motion sends a lease and renews it.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const require = createRequire(import.meta.url);
const ts = require('typescript');
const here = path.dirname(fileURLToPath(import.meta.url));
const srcRoot = path.resolve(here, '../src');
require.extensions['.ts'] = (module, filename) => {
  const source = fs.readFileSync(filename, 'utf8');
  const output = ts.transpileModule(source, {
    compilerOptions: {
      module: ts.ModuleKind.CommonJS,
      target: ts.ScriptTarget.ES2022,
      esModuleInterop: true,
    },
    fileName: filename,
  }).outputText;
  module._compile(output, filename);
};

const wait = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

test('latched motion uses a renewable lease and stops heartbeating on stop', async () => {
  const calls = [];
  const originalFetch = globalThis.fetch;
  globalThis.fetch = async (url, opts = {}) => {
    calls.push({ url, body: opts.body ? JSON.parse(opts.body) : null });
    return { ok: true, status: 200, json: async () => ({ ok: true, success: true }) };
  };
  try {
    const api = require(path.join(srcRoot, 'api.ts'));
    assert.ok(api.MOTION_COMMANDS.has('f') && api.MOTION_COMMANDS.has('y') && !api.MOTION_COMMANDS.has('s'));
    await api.sendMovementCommand('f');
    assert.deepEqual(calls[0], { url: '/api/command', body: { command: 'f', lease_ms: 1500 } });
    await wait(360);
    const heartbeats = calls.filter((c) => c.url === '/api/robot/command/heartbeat');
    assert.ok(heartbeats.length >= 1, 'motion heartbeat expected');
    assert.deepEqual(heartbeats[0].body, { command: 'f', lease_ms: 1500 });

    await api.sendMovementCommand('no');
    assert.deepEqual(calls[calls.length - 1].body, { command: 'no' });
    assert.ok(calls[calls.length - 1].url === '/api/command');

    await api.sendMovementCommand('s');
    const count = calls.length;
    await wait(380);
    assert.equal(calls.length, count, 'stop must clear heartbeat');
  } finally {
    globalThis.fetch = originalFetch;
  }
});

test('continuous motion and e-stop/stop paths clear the lease heartbeat', () => {
  const apiSrc = fs.readFileSync(path.join(srcRoot, 'api.ts'), 'utf8');
  const controls = fs.readFileSync(path.join(srcRoot, 'components/twin-controls.ts'), 'utf8');
  assert.match(apiSrc, /\/robot\/command\/heartbeat/);
  assert.match(apiSrc, /MOTION_LEASE_MS = 1500/);
  assert.match(apiSrc, /pagehide/);
  assert.match(apiSrc, /sendBeacon\(`\$\{BASE\}\/robot\/stop`\)/);
  assert.match(controls, /motion-lease-lost/);
});

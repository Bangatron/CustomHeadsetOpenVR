import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { defaultConfig, root } from './support.mjs';

const profiles = await import('./.build/profiles.mjs');
const read = (...parts) => fs.readFileSync(path.join(root, ...parts), 'utf8');
const levels = {
  light: [2.5, 60, 3.0, 6],
  medium: [1.5, 50, 2.0, 5],
  strong: [0.8, 30, 1.0, 3],
};
const legacyController = level => ({
  enable: true,
  filterPosition: true,
  filterRotation: true,
  positionMinCutoffHz: levels[level][0],
  positionBeta: levels[level][1],
  rotationMinCutoffHz: levels[level][2],
  rotationBeta: levels[level][3],
});
const legacy = (left = 'medium', right = 'medium', extra = {}) => ({
  enable: true,
  leftController: legacyController(left),
  rightController: legacyController(right),
  ...extra,
});

test('GUI and native settings schemas share the same defaults and fields', () => {
  assert.deepEqual(defaultConfig(), { enable: false, sensitivity: 0 });
  const definitions = read('src', 'app', 'services', 'JsonFileDefines.ts');
  const guiStart = definitions.indexOf('export type PoseSmoothingConfig');
  const guiType = definitions.slice(guiStart, definitions.indexOf('};', guiStart));
  assert.deepEqual([...guiType.matchAll(/^\s*(\w+):/gm)].map(match => match[1]), ['enable', 'sensitivity']);
  const native = read('..', 'CustomHeadsetOpenVR', 'src', 'Config', 'Config.h');
  const start = native.indexOf('struct PoseSmoothingConfig {');
  const nativeType = native.slice(start, native.indexOf('};', start));
  assert.deepEqual([...nativeType.matchAll(/^\s*(?:bool|double)\s+(\w+)\s*=/gm)].map(match => match[1]), ['enable', 'sensitivity']);
});

test('legacy anchor values map to the shared sensitivity slider', () => {
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy('light', 'light')), { enable: true, sensitivity: 0 });
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy()), { enable: true, sensitivity: 50 });
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy('strong', 'strong')), { enable: true, sensitivity: 100 });
});

test('migration uses the native inclusive 1e-9 default-anchor tolerance', () => {
  for (const intensity of [1 - 0.5e-9, 1 + 0.5e-9]) {
    assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy('medium', 'medium', { intensity })), { enable: true, sensitivity: 50 });
  }
  for (const intensity of [1 - 2e-9, 1 + 2e-9]) {
    assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy('medium', 'medium', { intensity })), { enable: true, sensitivity: 0 });
  }
});

test('mismatched and unknown legacy values migrate conservatively', () => {
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy('medium', 'strong')), { enable: true, sensitivity: 50 });
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy('light', 'strong')), { enable: true, sensitivity: 0 });
  const unknown = legacy();
  unknown.rightController.positionBeta = 47;
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(unknown), { enable: true, sensitivity: 0 });
});

test('migration requires reliable global and both-controller settings', () => {
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(legacy('medium', 'medium', { enable: false })), { enable: false, sensitivity: 0 });
  const disabledController = legacy();
  disabledController.rightController.enable = false;
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(disabledController), { enable: false, sensitivity: 0 });
  const missingController = { enable: true, leftController: legacyController('medium') };
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(missingController), { enable: false, sensitivity: 0 });
});

test('new schema takes precedence and clamps invalid sensitivity', () => {
  assert.deepEqual(profiles.normalizePoseSmoothingSettings({ ...legacy('strong', 'strong'), enable: false, sensitivity: 73 }), { enable: false, sensitivity: 73 });
  assert.deepEqual(profiles.normalizePoseSmoothingSettings({ enable: true, sensitivity: 'invalid' }), { enable: true, sensitivity: 0 });
  assert.deepEqual(profiles.normalizePoseSmoothingSettings({ enable: true, sensitivity: 120 }), { enable: true, sensitivity: 100 });
  assert.deepEqual(profiles.normalizePoseSmoothingSettings({ enable: true, sensitivity: -2 }), { enable: true, sensitivity: 0 });
});

test('default-pruned current settings retain enable when sensitivity is omitted', () => {
  assert.deepEqual(profiles.normalizePoseSmoothingSettings({ enable: true }), { enable: true, sensitivity: 0 });
  assert.deepEqual(profiles.normalizePoseSmoothingSettings({ enable: false }), { enable: false, sensitivity: 0 });
});

test('missing smoothing settings use defaults', () => {
  assert.deepEqual(profiles.normalizePoseSmoothingSettings(undefined), { enable: false, sensitivity: 0 });
});

test('mode-only incomplete legacy settings disable smoothing', () => {
  assert.deepEqual(
    profiles.normalizePoseSmoothingSettings({ enable: true, mode: 'adaptive' }),
    { enable: false, sensitivity: 0 },
  );
});

test('page provides one controller toggle and one sensitivity slider', () => {
  const html = read('src', 'app', 'pages', 'smoothing', 'smoothing.component.html');
  assert.equal((html.match(/<mat-slide-toggle\b/g) ?? []).length, 1);
  assert.equal((html.match(/<mat-slider\b/g) ?? []).length, 1);
  assert.equal((html.match(/<mat-select\b/g) ?? []).length, 0);
});
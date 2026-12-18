import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { defaultConfig, root } from './support.mjs';

const P = await import('./.build/profiles.mjs');
const read = (...parts) => fs.readFileSync(path.join(root, ...parts), 'utf8');
const levels = {
  light: [2.5, 60, 3.0, 6],
  medium: [1.5, 50, 2.0, 5],
  strong: [0.8, 30, 1.0, 3],
};
const legacyController = (level, extra = {}) => ({
  enable: true,
  filterPosition: true,
  filterRotation: true,
  positionMinCutoffHz: levels[level][0],
  positionBeta: levels[level][1],
  rotationMinCutoffHz: levels[level][2],
  rotationBeta: levels[level][3],
  outlierStrength: 0.9,
  rotationOutlierStrength: 0.8,
  ...extra,
});
const legacy = (left = 'medium', right = 'medium', extra = {}) => ({
  enable: true,
  hmd: { enable: true, outlierStrength: 1, filterPosition: true },
  leftController: legacyController(left),
  rightController: legacyController(right),
  ...extra,
});

test('new defaults and GUI/native schemas contain exactly the shared values', () => {
  assert.deepEqual(defaultConfig(), { enable: false, sensitivity: 0 });
  const defs = read('src', 'app', 'services', 'JsonFileDefines.ts');
  const guiType = defs.slice(defs.indexOf('export type PoseSmoothingConfig'), defs.indexOf('export type StationaryDimmingConfig'));
  assert.deepEqual([...guiType.matchAll(/^\s*(\w+):/gm)].map(m => m[1]), ['enable', 'sensitivity']);
  const cpp = read('..', 'CustomHeadsetOpenVR', 'src', 'Config', 'Config.h');
  const cppStruct = cpp.slice(cpp.indexOf('struct PoseSmoothingConfig {'), cpp.indexOf('};', cpp.indexOf('struct PoseSmoothingConfig {')));
  assert.deepEqual([...cppStruct.matchAll(/^\s*(?:bool|double)\s+(\w+)\s*=/gm)].map(m => m[1]), ['enable', 'sensitivity']);
});

test('recognized V4 anchors map to the shared slider', () => {
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('light', 'light')), { enable: true, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium')), { enable: true, sensitivity: 50 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('strong', 'strong')), { enable: true, sensitivity: 100 });
});

test('legacy intensity migration matches the native 1e-9 default-anchor tolerance', () => {
  for (const intensity of [1 - 0.5e-9, 1 + 0.5e-9]) {
    assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium', { intensity })), { enable: true, sensitivity: 50 });
  }
  for (const intensity of [1 - 2e-9, 1 + 2e-9]) {
    assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium', { intensity })), { enable: true, sensitivity: 0 });
  }
});

test('mismatched and unknown legacy sensitivity migrate conservatively', () => {
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'strong')), { enable: true, sensitivity: 50 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('light', 'strong')), { enable: true, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium', {
    rightController: legacyController('medium', { positionBeta: 47 }),
  })), { enable: true, sensitivity: 0 });
});

test('legacy toggle requires reliable global and both controller filter states', () => {
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium', { enable: false })), { enable: false, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium', {
    rightController: legacyController('medium', { enable: false }),
  })), { enable: false, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium', {
    rightController: { enable: true, filterPosition: true },
  })), { enable: false, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings({ enable: true, leftController: legacyController('medium') }), { enable: false, sensitivity: 0 });
});

test('correction-only values cannot enable smoothing; HMD values are ignored', () => {
  const correctionOnly = legacy('medium', 'medium');
  correctionOnly.leftController.filterPosition = false;
  correctionOnly.leftController.filterRotation = false;
  correctionOnly.rightController.filterPosition = false;
  correctionOnly.rightController.filterRotation = false;
  correctionOnly.leftController.positionBeta = 5000;
  correctionOnly.hmd.filterPosition = true;
  assert.deepEqual(P.normalizePoseSmoothingSettings(correctionOnly), { enable: false, sensitivity: 0 });
});

test('legacy intensity and fixed mode cannot overstate sensitivity migration', () => {
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'medium', { intensity: 0 })), { enable: false, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'strong', { intensity: 0.5 })), { enable: true, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings(legacy('medium', 'strong', { mode: 'fixed' })), { enable: true, sensitivity: 0 });
});

test('new-schema values take precedence and normalize obsolete fields away', () => {
  assert.deepEqual(P.normalizePoseSmoothingSettings({ ...legacy('strong', 'strong'), enable: false, sensitivity: 73, advanced: true }),
    { enable: false, sensitivity: 73 });
  assert.deepEqual(P.normalizePoseSmoothingSettings({ ...legacy(), enable: true, sensitivity: 'invalid' }),
    { enable: true, sensitivity: 0 });
  assert.deepEqual(P.normalizePoseSmoothingSettings({ enable: true, sensitivity: 120 }), { enable: true, sensitivity: 100 });
  assert.deepEqual(P.normalizePoseSmoothingSettings({ enable: true, sensitivity: -2 }), { enable: true, sensitivity: 0 });
});

test('the page exposes exactly one toggle and one slider with no legacy controls', () => {
  const html = read('src', 'app', 'pages', 'smoothing', 'smoothing.component.html');
  assert.equal((html.match(/<mat-slide-toggle\b/g) ?? []).length, 1);
  assert.equal((html.match(/<mat-slider\b/g) ?? []).length, 1);
  assert.equal((html.match(/<mat-select\b/g) ?? []).length, 0);
  assert.doesNotMatch(html, /advanced|diagnostics|spike rejection|prediction|Headset<\/span>/i);
});

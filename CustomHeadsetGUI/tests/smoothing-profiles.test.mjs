// Tests for the logic and structure of the Smoothing page. Run with:  npm run test:smoothing
// They also keep the GUI profiles in sync with the driver defaults in Config.h (parsed from the header).
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(here, '..');
const P = await import(path.join(here, '.build', 'pages', 'smoothing', 'smoothing-profiles.js'));
const read = (...p) => fs.readFileSync(path.join(root, ...p), 'utf8');

// ---- driver defaults parsed from Config.h so GUI and driver cannot drift apart silently
function driverDefaults() {
  const h = fs.readFileSync(path.resolve(root, '..', 'CustomHeadsetOpenVR', 'src', 'Config', 'Config.h'), 'utf8');
  const struct = h.slice(h.indexOf('struct PoseSmoothingDeviceConfig{'), h.indexOf('struct PoseDiagnosticsConfig{'));
  const dev = {};
  for (const m of struct.matchAll(/^\s*(?:bool|double)\s+(\w+)\s*=\s*([^;]+);/gm)) {
    dev[m[1]] = m[2] === 'true' ? true : m[2] === 'false' ? false : parseFloat(m[2]);
  }
  const ctor = h.slice(h.indexOf('PoseSmoothingConfig(){'), h.indexOf('};', h.indexOf('PoseSmoothingConfig(){')));
  const ctrl = { ...dev };
  for (const m of ctor.matchAll(/c->(\w+)\s*=\s*([^;]+);/g)) {
    ctrl[m[1]] = m[2] === 'true' ? true : m[2] === 'false' ? false : parseFloat(m[2]);
  }
  return { hmd: dev, controller: ctrl };
}

function defaultConfig() {
  const d = driverDefaults();
  return { enable: false, preset: 'dreamair', intensity: 1, mode: 'adaptive', commonModeDetection: true, linkControllers: true,
    hmd: { ...d.hmd }, leftController: { ...d.controller }, rightController: { ...d.controller },
    diagnostics: { enable: true, maxEvents: 40, preMs: 400, postMs: 300 } };
}

test('threshold readout matches the driver formulas', () => {
  assert.ok(Math.abs(P.positionThresholdCm(0.4) - 11.94) < 0.01);
  assert.ok(Math.abs(P.positionThresholdCm(0.8) - 4.75) < 0.01);
  assert.ok(Math.abs(P.positionThresholdCm(1.0) - 3.0) < 1e-9);
  assert.ok(Math.abs(P.rotationThresholdDeg(0.7) - 7.98) < 0.01);
});

test('the driver defaults ARE the recommended "Dream Air" profile', () => {
  const ps = defaultConfig();
  assert.equal(P.detectProfile(ps), 'dreamair');
  assert.equal(P.detectHeadsetSensitivity(ps.hmd), 'normal');
  assert.equal(P.detectControllerLevel(ps.leftController), 'medium');
  assert.equal(ps.hmd.filterPosition, false, 'headset must not smooth position by default');
  assert.equal(ps.hmd.filterRotation, false, 'headset must not smooth rotation by default');
  assert.equal(ps.leftController.maxPredictionMs, 0, 'prediction must be off by default');
});

test('every profile round-trips and keeps prediction off', () => {
  for (const id of ['dreamair', 'responsive', 'steady']) {
    const ps = defaultConfig();
    P.applyProfile(ps, id);
    assert.equal(P.detectProfile(ps), id);
    assert.equal(ps.leftController.maxPredictionMs, 0);
    assert.equal(ps.hmd.filterPosition, false);
    assert.equal(ps.hmd.filterRotation, false);
  }
});

test('headset sensitivity levels and customisation detection', () => {
  const ps = defaultConfig();
  for (const level of ['low', 'normal', 'high']) {
    P.applyHeadsetSensitivity(ps.hmd, level);
    assert.equal(P.detectHeadsetSensitivity(ps.hmd), level);
  }
  P.applyHeadsetSensitivity(ps.hmd, 'normal');
  ps.hmd.filterPosition = true;
  assert.equal(P.detectHeadsetSensitivity(ps.hmd), 'custom', 'turning continuous smoothing on is a customisation');
  P.applyHeadsetSensitivity(ps.hmd, 'normal');
  assert.equal(P.detectHeadsetSensitivity(ps.hmd), 'normal', 'and applying a level restores the spike-rejection-only headset');
  ps.hmd.enable = false;
  assert.equal(P.detectHeadsetSensitivity(ps.hmd), 'off');
  // a 10 cm jump must be above the "normal" threshold and the old 0.4 default must not be
  assert.ok(P.positionThresholdCm(P.HeadsetSensitivities.normal.outlierStrength) < 8);
  assert.ok(P.positionThresholdCm(0.4) > 10);
});

test('controller levels, off, and glitch rejection are independent', () => {
  const ps = defaultConfig();
  for (const level of ['light', 'medium', 'strong']) {
    P.applyControllerLevel(ps.leftController, level, true);
    assert.equal(P.detectControllerLevel(ps.leftController), level);
    P.applyControllerLevel(ps.leftController, level, false);
    assert.equal(P.detectControllerLevel(ps.leftController), level, 'glitch rejection does not change the steadiness level');
    assert.equal(P.glitchRejectionEnabled(ps.leftController), false);
  }
  P.applyControllerLevel(ps.leftController, 'off', true);
  assert.equal(P.detectControllerLevel(ps.leftController), 'off');
  const x = defaultConfig();
  x.leftController.positionMinCutoffHz = 1.7;
  assert.equal(P.detectControllerLevel(x.leftController), 'custom');
  assert.equal(P.detectProfile(x), 'custom');
});

test('settings of the first version (old presets) are shown as Custom', () => {
  assert.equal(P.normalizePresetName('balanced'), 'custom');
  assert.equal(P.normalizePresetName('light'), 'custom');
  assert.equal(P.normalizePresetName('dreamair'), 'dreamair');
  const ps = defaultConfig();
  Object.assign(ps.hmd, { filterPosition: true, filterRotation: true, positionMinCutoffHz: 4, rotationMinCutoffHz: 30, outlierStrength: 0.4 });
  assert.equal(P.detectProfile(ps), 'custom', 'the headset settings used during the first test session are not a profile');
});

// ---- structure of the page
const html = read('src', 'app', 'pages', 'smoothing', 'smoothing.component.html');
const ts = read('src', 'app', 'pages', 'smoothing', 'smoothing.component.ts');

test('Advanced settings are collapsed on every page load', () => {
  const m = html.match(/<mat-expansion-panel[^>]*class="advanced"[^>]*>/);
  assert.ok(m, 'advanced panel exists');
  assert.match(m[0], /\[expanded\]="false"/, 'explicitly collapsed');
  assert.ok(!/\bexpanded\b[^>]*\)/.test(m[0]) && !/\(expandedChange\)|\(opened\)/.test(m[0]), 'its state is never persisted or restored');
  assert.equal((html.match(/<mat-expansion-panel[\s>]/g) ?? []).length, 1, 'a single advanced panel');
  assert.ok(!/localStorage|sessionStorage/.test(ts), 'no stored UI state');
});

test('the default (basic) view contains no low-level filter controls', () => {
  const basic = html.slice(0, html.indexOf('<mat-expansion-panel'));
  assert.ok(!/mat-slider|type="number"|matSliderThumb/.test(basic), 'no sliders or numeric inputs outside Advanced');
  assert.ok(!/cutoff|beta|derivative/i.test(basic.replace(/<!--.*?-->/gs, '')), 'no filter jargon outside Advanced');
  const advanced = html.slice(html.indexOf('<mat-expansion-panel'));
  assert.ok(/mat-slider/.test(advanced));
  // the basic view stays small: a handful of controls
  const controls = (basic.match(/<mat-select|<mat-slide-toggle/g) ?? []).length;
  assert.ok(controls <= 6, `basic view has ${controls} controls`);
});

test('every existing driver parameter is still reachable in the Advanced panel', () => {
  const defs = read('src', 'app', 'services', 'JsonFileDefines.ts');
  const body = defs.slice(defs.indexOf('export type PoseSmoothingDeviceConfig'), defs.indexOf('export type PoseSmoothingPreset'));
  const keys = [...body.matchAll(/^\s*(\w+):/gm)].map(m => m[1]);
  assert.ok(keys.length >= 15, 'parsed ' + keys.length + ' keys');
  const advanced = html.slice(html.indexOf('<mat-expansion-panel'));
  for (const k of keys) {
    const inFields = new RegExp(`key: '${k}'`).test(ts);
    const inToggle = new RegExp(`'${k}'`).test(advanced);
    assert.ok(inFields || inToggle, `parameter ${k} is not reachable in the advanced settings`);
  }
  for (const k of ['intensity', 'mode', 'commonModeDetection', 'linkControllers']) {
    assert.ok(advanced.includes('ps.' + k), `global setting ${k}`);
  }
  for (const k of ['enable', 'maxEvents', 'preMs', 'postMs']) {
    assert.ok(new RegExp(`'${k}'`).test(advanced), `diagnostics setting ${k}`);
  }
});

test('every field of the driver config is known to the GUI type (no silent drift)', () => {
  const h = fs.readFileSync(path.resolve(root, '..', 'CustomHeadsetOpenVR', 'src', 'Config', 'Config.h'), 'utf8');
  const struct = h.slice(h.indexOf('struct PoseSmoothingDeviceConfig{'), h.indexOf('struct PoseDiagnosticsConfig{'));
  const cppKeys = [...struct.matchAll(/^\s*(?:bool|double)\s+(\w+)\s*=/gm)].map(m => m[1]);
  const defs = read('src', 'app', 'services', 'JsonFileDefines.ts');
  const body = defs.slice(defs.indexOf('export type PoseSmoothingDeviceConfig'), defs.indexOf('export type PoseSmoothingPreset'));
  for (const k of cppKeys) assert.ok(new RegExp(`\\b${k}:`).test(body), `driver setting ${k} missing in the GUI type`);
});

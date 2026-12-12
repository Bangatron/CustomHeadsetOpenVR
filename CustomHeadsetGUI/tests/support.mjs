// Shared helpers for the GUI tests: the driver defaults parsed from Config.h, and a factory for the real component with fake services.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
export const root = path.resolve(here, '..');

export function driverDefaults() {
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

export function defaultConfig() {
  const d = driverDefaults();
  return { enable: false, preset: 'dreamair', intensity: 1, mode: 'adaptive', commonModeDetection: true, linkControllers: true,
    hmd: { ...d.hmd }, leftController: { ...d.controller }, rightController: { ...d.controller },
    diagnostics: { enable: true, maxEvents: 40, preMs: 400, postMs: 300 } };
}

export const clone = o => JSON.parse(JSON.stringify(o));

/** Instantiates the REAL SmoothingComponent in an injection context with fake services. `ps` is mutated in place, like the real service does. */
export async function loadComponentFactory() {
  await import('@angular/localize/init');
  const { Injector, runInInjectionContext } = await import('@angular/core');
  const bundle = await import(pathToFileURL(path.join(here, '.build', 'component.mjs')).href);
  return function makeComponent(ps, defaults = defaultConfig()) {
    const saved = [];
    const settings = { poseSmoothing: ps };
    const dss = { values: () => settings, save: v => saved.push(clone(v.poseSmoothing)) };
    const dis = { values: () => ({ defaultSettings: { poseSmoothing: defaults } }) };
    const injector = Injector.create({ providers: [
      { provide: bundle.DriverSettingService, useValue: dss },
      { provide: bundle.DriverInfoService, useValue: dis },
    ] });
    const comp = runInInjectionContext(injector, () => new bundle.SmoothingComponent());
    return { comp, ps, saved, settings };
  };
}

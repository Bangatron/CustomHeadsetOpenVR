// Shared helpers for the GUI tests: the driver defaults parsed from Config.h, and a factory for the real component with fake services.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
export const root = path.resolve(here, '..');

export function driverDefaults() {
  const h = fs.readFileSync(path.resolve(root, '..', 'CustomHeadsetOpenVR', 'src', 'Config', 'Config.h'), 'utf8');
  const start = h.indexOf('struct PoseSmoothingConfig {');
  const struct = h.slice(start, h.indexOf('};', start));
  const defaults = {};
  for (const m of struct.matchAll(/^\s*(bool|double)\s+(\w+)\s*=\s*([^;]+);/gm)) {
    defaults[m[2]] = m[3] === 'true' ? true : m[3] === 'false' ? false : Number(m[3]);
  }
  return defaults;
}

export function defaultConfig() {
  return driverDefaults();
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

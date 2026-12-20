import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
export const root = path.resolve(here, '..');

export function driverDefaults() {
  const header = fs.readFileSync(path.resolve(root, '..', 'CustomHeadsetOpenVR', 'src', 'Config', 'Config.h'), 'utf8');
  const start = header.indexOf('struct PoseSmoothingConfig {');
  const struct = header.slice(start, header.indexOf('};', start));
  const defaults = {};
  for (const match of struct.matchAll(/^\s*(bool|double)\s+(\w+)\s*=\s*([^;]+);/gm)) {
    defaults[match[2]] = match[3] === 'true' ? true : match[3] === 'false' ? false : Number(match[3]);
  }
  return defaults;
}

export function defaultConfig() { return driverDefaults(); }
export const clone = value => JSON.parse(JSON.stringify(value));

export async function loadComponentFactory() {
  await import('@angular/localize/init');
  const { Injector, runInInjectionContext } = await import('@angular/core');
  const bundle = await import(pathToFileURL(path.join(here, '.build', 'component.mjs')).href);
  return function makeComponent(poseSmoothing, defaults = defaultConfig()) {
    const saved = [];
    const settings = { poseSmoothing };
    const driverSettings = { values: () => settings, save: value => saved.push(clone(value.poseSmoothing)) };
    const driverInfo = { values: () => ({ defaultSettings: { poseSmoothing: defaults } }) };
    const injector = Injector.create({ providers: [
      { provide: bundle.DriverSettingService, useValue: driverSettings },
      { provide: bundle.DriverInfoService, useValue: driverInfo },
    ] });
    const component = runInInjectionContext(injector, () => new bundle.SmoothingComponent());
    return { component, poseSmoothing, saved, settings };
  };
}
import test from 'node:test';
import assert from 'node:assert/strict';

const { prepareSettingsSave } = await import('./.build/settings-save.mjs');

const merge = (target, source) => {
  for (const [key, value] of Object.entries(source)) {
    target[key] = value && typeof value === 'object' && !Array.isArray(value)
      ? merge({ ...(target[key] ?? {}) }, value)
      : value;
  }
  return target;
};

const categories = [
  'meganeX8K', 'dreamAir', 'dreamAirSE', 'crystalSuper50PPD', 'crystalSuper57PPD',
  'crystalSuperUltrawide', 'crystalSuperMicroOLED', 'crystalLight', 'crystalOG',
  'pimax5KSuper', 'pimax5KPlus', 'pimax8KX', 'pimax8KPlus', 'pimaxArtisan',
  'generalHeadset', 'customShader', 'poseSmoothing', 'forceTracking',
  'forceTrackingHeadsetOnly', 'takeCompositorScreenshots', 'watchDistortionProfiles',
];

function makeSettings() {
  const settings = Object.fromEntries(categories.map(category => [category, { marker: 0 }]));
  settings.dreamAir = { enable: true, marker: 0 };
  settings.forceTracking = false;
  settings.forceTrackingHeadsetOnly = false;
  settings.takeCompositorScreenshots = false;
  settings.watchDistortionProfiles = false;
  return settings;
}

test('default-pruned persistence does not prune the complete GUI state for any settings category', () => {
  for (const dreamAirDefault of [false, true]) {
    const defaults = makeSettings();
    defaults.dreamAir.enable = dreamAirDefault;
    const enabled = makeSettings();
    enabled.dreamAir.enable = true;

    for (const category of categories) {
      const updated = structuredClone(enabled);
      if (typeof updated[category] === 'object') updated[category].marker += 1;
      else updated[category] = true;

      const snapshot = prepareSettingsSave(updated, defaults, value => value, false);
      assert.equal(snapshot.stateValue.dreamAir.enable, true, `GUI state lost Dream Air while updating ${category} (default ${dreamAirDefault})`);
      const effectiveNativeConfig = merge(structuredClone(defaults), snapshot.persistedValue);
      assert.equal(effectiveNativeConfig.dreamAir.enable, true, `persisted config lost Dream Air while updating ${category} (default ${dreamAirDefault})`);
    }
  }
});

test('native-facing settings persistence writes a complete snapshot for reloads', () => {
  const defaults = makeSettings();
  const updated = makeSettings();
  updated.dreamAir.enable = true;
  updated.poseSmoothing = { enable: true, sensitivity: 50 };

  const snapshot = prepareSettingsSave(updated, defaults, value => value, true);
  const persisted = JSON.parse(JSON.stringify(snapshot.persistedValue));
  assert.deepEqual(persisted, updated);
  assert.equal(persisted.dreamAir.enable, true);
  for (const category of categories) {
    assert.ok(Object.hasOwn(persisted, category), `native settings snapshot omitted ${category}`);
  }
});
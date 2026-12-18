import test from 'node:test';
import assert from 'node:assert/strict';
import { defaultConfig, loadComponentFactory } from './support.mjs';

const makeComponent = await loadComponentFactory();

test('shared toggle updates and saves the smoothing setting once', () => {
  const { component, poseSmoothing, saved } = makeComponent(defaultConfig());
  component.setEnabled(true);
  assert.equal(poseSmoothing.enable, true);
  assert.deepEqual(saved, [{ enable: true, sensitivity: 0 }]);
});

test('slider values are clamped and each change persists the normalized setting', () => {
  const { component, poseSmoothing, saved } = makeComponent(defaultConfig());
  component.setSensitivity(125);
  component.setSensitivity(-5);
  component.setSensitivity(Number.NaN);
  assert.equal(poseSmoothing.sensitivity, 0);
  assert.deepEqual(saved, [
    { enable: false, sensitivity: 100 },
    { enable: false, sensitivity: 0 },
    { enable: false, sensitivity: 0 },
  ]);
});

test('page setters are safe when driver settings are unavailable', () => {
  const { component, saved } = makeComponent(undefined);
  assert.doesNotThrow(() => component.setEnabled(true));
  assert.doesNotThrow(() => component.setSensitivity(50));
  assert.deepEqual(saved, []);
});
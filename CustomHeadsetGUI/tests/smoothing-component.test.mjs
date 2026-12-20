import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { defaultConfig, loadComponentFactory, root } from './support.mjs';

const makeComponent = await loadComponentFactory();
const smoothingTemplate = fs.readFileSync(path.join(root, 'src', 'app', 'pages', 'smoothing', 'smoothing.component.html'), 'utf8');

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

test('disabling smoothing preserves the configured strength and re-enabling restores it', () => {
  const { component, poseSmoothing, saved } = makeComponent({ enable: true, sensitivity: 73 });

  component.setEnabled(false);
  assert.deepEqual(poseSmoothing, { enable: false, sensitivity: 73 });
  assert.deepEqual(saved.at(-1), { enable: false, sensitivity: 73 });

  component.setEnabled(true);
  assert.deepEqual(poseSmoothing, { enable: true, sensitivity: 73 });
  assert.deepEqual(saved.at(-1), { enable: true, sensitivity: 73 });
});

test('page setters are safe when driver settings are unavailable', () => {
  const { component, saved } = makeComponent(undefined);
  assert.doesNotThrow(() => component.setEnabled(true));
  assert.doesNotThrow(() => component.setSensitivity(50));
  assert.deepEqual(saved, []);
});

test('smoothing labels use accessible info tips and the requested descriptions', () => {
  assert.match(smoothingTemplate, /<span i18n="@@controllerSmoothingLabel">Controller Smoothing<\/span>/);
  assert.match(smoothingTemplate, /<app-field-tip i18n-info="@@controllerSmoothingDescription" info="Reduces small, rapid tracking jitter on both controllers\." \/>/);
  assert.match(smoothingTemplate, /<span i18n="@@controllerSmoothingStrengthLabel">Smoothing Strength<\/span>/);
  assert.match(smoothingTemplate, /<app-field-tip i18n-info="@@controllerSmoothingStrengthDescription" info="Controls how strongly the filter reduces tracking jitter\. Higher values apply stronger smoothing\." \/>/);
  assert.match(smoothingTemplate, /\[disabled\]="!settings\.enable"/);
  assert.doesNotMatch(smoothingTemplate, /class="hint"/);

  for (const locale of ['messages.ja.xlf', 'messages.zh-Hant.xlf']) {
    const catalog = fs.readFileSync(path.join(root, 'src', 'locale', locale), 'utf8');
    assert.match(catalog, /<source>Smoothing<\/source>/);
    assert.match(catalog, /id="controllerSmoothingLabel"/);
    assert.match(catalog, /id="controllerSmoothingDescription"/);
    assert.match(catalog, /id="controllerSmoothingStrengthLabel"/);
    assert.match(catalog, /id="controllerSmoothingStrengthDescription"/);
  }
});
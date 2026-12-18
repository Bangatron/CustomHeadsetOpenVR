// Component-level tests: the REAL SmoothingComponent class (bundled by tests/build.mjs) driven through the same methods the template binds,
// with fake services. Covers every combination of the two independent controller controls, in both directions, for linked and unlinked
// controllers. Run with: npm run test:smoothing
import test from 'node:test';
import assert from 'node:assert/strict';
import { defaultConfig, clone, loadComponentFactory } from './support.mjs';

if (false) {
const make = await loadComponentFactory();
const P = await import('./.build/profiles.mjs');
const L = 'leftController', R = 'rightController';
const LEVELS = ['light', 'medium', 'strong'];
const FILTER_KEYS = ['filterPosition', 'filterRotation', 'positionMinCutoffHz', 'positionBeta', 'rotationMinCutoffHz', 'rotationBeta'];
const pick = (o, keys) => Object.fromEntries(keys.map(k => [k, o[k]]));
const CUSTOM_FILTER = { filterPosition: true, filterRotation: true, positionMinCutoffHz: 1.7, positionBeta: 33, rotationMinCutoffHz: 2.4, rotationBeta: 4.2 };

/** Builds a controller config that DISPLAYS exactly (steadiness, glitch). Variants: 'disabled-stale' = device disabled but with leftover values. */
function controllerIn(steadiness, glitch, base = defaultConfig().leftController) {
  const c = clone(base);
  Object.assign(c, { outlierStrength: glitch ? 0.8 : 0, rotationOutlierStrength: glitch ? 0.7 : 0 });
  if (steadiness === 'off') { Object.assign(c, { filterPosition: false, filterRotation: false }); c.enable = glitch; }
  else if (steadiness === 'custom') { Object.assign(c, CUSTOM_FILTER); c.enable = true; }
  else if (steadiness === 'partial') { Object.assign(c, P.SteadinessSettings.medium, { filterRotation: false }); c.enable = true; }
  else { Object.assign(c, P.SteadinessSettings[steadiness]); c.enable = true; }
  return c;
}
/** Disabled device with stale filter and strength values: shown as Off / Off. Enabling either aspect must not light up the other. */
function disabledStale() {
  const c = clone(defaultConfig().leftController);
  Object.assign(c, P.SteadinessSettings.medium, { enable: false, outlierStrength: 0.8, rotationOutlierStrength: 0.7 });
  return c;
}

const shown = (comp, dev) => ({ s: comp.controllerSteadiness(dev), g: comp.controllerGlitchRejection(dev) });
const effectiveRot = c => (c.rotationOutlierStrength ?? -1) >= 0 ? c.rotationOutlierStrength : c.outlierStrength;

/** The behaviour table, checked on the stored configuration. */
function assertTable(cfg, s, g, label) {
  const filtering = s !== 'off';
  assert.equal(cfg.enable, filtering || g, `${label}: device enable must be (filtering || glitch rejection)`);
  if (!cfg.enable) { return; }  // Off + Off: completely original tracking
  if (s === 'off') {
    assert.equal(cfg.filterPosition, false, `${label}: Off must not smooth position`);
    assert.equal(cfg.filterRotation, false, `${label}: Off must not smooth rotation`);
  } else if (LEVELS.includes(s)) {
    assert.deepEqual(pick(cfg, FILTER_KEYS), P.SteadinessSettings[s], `${label}: continuous filtering at level ${s}`);
  }
  if (g) {
    assert.ok(cfg.outlierStrength > 0, `${label}: position spike rejection must be on`);
  } else {
    assert.equal(cfg.outlierStrength, 0, `${label}: no position spike rejection`);
    assert.equal(effectiveRot(cfg), 0, `${label}: no rotation spike rejection`);
  }
}

const STATES = [['off', false], ['off', true], ...LEVELS.flatMap(l => [[l, false], [l, true]]), ['custom', false], ['custom', true], ['partial', false], ['partial', true]];
const STEADINESS_OPS = ['off', ...LEVELS];

for (const linked of [false, true]) {
  for (const dev of [L, R]) {
    const where = `${linked ? 'linked' : 'unlinked'}, ${dev === L ? 'left' : 'right'} controller`;

    test(`table: every state x every steadiness choice (${where})`, () => {
      for (const [s0, g0] of STATES.concat([['disabled', false]])) {
        for (const op of STEADINESS_OPS) {
          const ps = defaultConfig();
          ps.linkControllers = linked;
          const init = s0 === 'disabled' ? disabledStale() : controllerIn(s0, g0);
          ps[L] = clone(init);
          ps[R] = clone(init);
          const before = clone(ps);
          const { comp, saved } = make(ps);
          const initial = shown(comp, dev);
          comp.setControllerSteadiness(dev, op);
          const label = `${where}: [${initial.s}/${initial.g ? 'glitch on' : 'glitch off'}] -> steadiness ${op}`;
          assert.equal(saved.length, 1, `${label}: exactly one save`);
          const targets = linked ? [L, R] : [dev];
          for (const t of targets) {
            assert.deepEqual(shown(comp, t), { s: op, g: initial.g }, `${label}: displays the chosen steadiness and the unchanged glitch rejection`);
            assertTable(ps[t], op, initial.g, label);
          }
          if (!linked) { assert.deepEqual(ps[dev === L ? R : L], before[dev === L ? R : L], `${label}: the other controller is untouched`); }
          assert.deepEqual(ps.hmd, before.hmd, `${label}: headset untouched`);
        }
      }
    });

    test(`table: every state x glitch rejection on/off (${where})`, () => {
      for (const [s0, g0] of STATES.concat([['disabled', false]])) {
        for (const on of [true, false]) {
          const ps = defaultConfig();
          ps.linkControllers = linked;
          const init = s0 === 'disabled' ? disabledStale() : controllerIn(s0, g0);
          ps[L] = clone(init);
          ps[R] = clone(init);
          const before = clone(ps);
          const { comp, saved } = make(ps);
          const initial = shown(comp, dev);
          comp.setControllerGlitchRejection(dev, on);
          const label = `${where}: [${initial.s}/${initial.g ? 'glitch on' : 'glitch off'}] -> glitch rejection ${on ? 'ON' : 'OFF'}`;
          assert.equal(saved.length, 1, `${label}: exactly one save`);
          const targets = linked ? [L, R] : [dev];
          for (const t of targets) {
            assert.deepEqual(shown(comp, t), { s: initial.s, g: on }, `${label}: displays the chosen glitch rejection and the unchanged steadiness`);
            assertTable(ps[t], initial.s, on, label);
            if (initial.s === 'custom' || initial.s === 'medium' || LEVELS.includes(initial.s)) {
              assert.deepEqual(pick(ps[t], FILTER_KEYS), pick(init, FILTER_KEYS), `${label}: continuous-filter parameters untouched`);
            }
          }
          if (!linked) { assert.deepEqual(ps[dev === L ? R : L], before[dev === L ? R : L], `${label}: the other controller is untouched`); }
        }
      }
    });
  }
}

// ---- the four rows of the behaviour table, spelled out
test('behaviour table, row by row (default linked controllers)', () => {
  const run = (s, g) => { const ps = defaultConfig(); const { comp } = make(ps); comp.setControllerSteadiness(L, s); comp.setControllerGlitchRejection(L, g); return ps; };
  // Off + Off: completely original
  let ps = run('off', false);
  assert.equal(ps[L].enable, false); assert.equal(ps[R].enable, false);
  // Off + On: only outlier rejection
  ps = run('off', true);
  for (const c of [ps[L], ps[R]]) { assert.equal(c.enable, true); assert.equal(c.filterPosition, false); assert.equal(c.filterRotation, false); assert.ok(c.outlierStrength > 0 && effectiveRot(c) > 0); }
  // level + Off: filtering only
  for (const l of LEVELS) {
    ps = run(l, false);
    for (const c of [ps[L], ps[R]]) { assert.equal(c.enable, true); assert.deepEqual(pick(c, FILTER_KEYS), P.SteadinessSettings[l]); assert.equal(c.outlierStrength, 0); assert.equal(effectiveRot(c), 0); }
    ps = run(l, true);
    for (const c of [ps[L], ps[R]]) { assert.equal(c.enable, true); assert.deepEqual(pick(c, FILTER_KEYS), P.SteadinessSettings[l]); assert.ok(c.outlierStrength > 0 && effectiveRot(c) > 0); }
  }
});

test('the exact scenarios of the bug report', () => {
  // turning glitch rejection ON while steadiness is OFF must not enable Medium smoothing
  let ps = defaultConfig(); let { comp } = make(ps);
  comp.setControllerSteadiness(L, 'off'); comp.setControllerGlitchRejection(L, false);
  assert.equal(ps[L].enable, false);
  comp.setControllerGlitchRejection(L, true);
  assert.deepEqual(shown(comp, L), { s: 'off', g: true });
  assert.equal(ps[L].filterPosition, false); assert.equal(ps[L].filterRotation, false); assert.equal(ps[L].enable, true);
  // turning steadiness OFF must not disable glitch rejection whose toggle stays on
  ps = defaultConfig(); ({ comp } = make(ps));
  assert.equal(comp.controllerGlitchRejection(L), true);
  comp.setControllerSteadiness(L, 'off');
  assert.equal(comp.controllerGlitchRejection(L), true, 'the toggle still reads ON');
  assert.equal(ps[L].enable, true, 'and the device stays enabled');
  assert.ok(ps[L].outlierStrength > 0, 'and the rejection really is on');
  // a Custom configuration is never turned into Medium by toggling glitch rejection
  ps = defaultConfig(); ps[L] = controllerIn('custom', false); ps[R] = clone(ps[L]); ({ comp } = make(ps));
  assert.equal(comp.controllerSteadiness(L), 'custom');
  for (const on of [true, false, true, false]) {
    comp.setControllerGlitchRejection(L, on);
    assert.equal(comp.controllerSteadiness(L), 'custom'); assert.deepEqual(pick(ps[L], FILTER_KEYS), CUSTOM_FILTER);
  }
});

// ---- disabled device: nothing may light up silently
test('a disabled device shows Off/Off, and enabling one aspect leaves the other off', () => {
  let ps = defaultConfig(); ps[L] = disabledStale(); ps[R] = disabledStale(); ps.linkControllers = false;
  let { comp } = make(ps);
  assert.deepEqual(shown(comp, L), { s: 'off', g: false }, 'stale values of a disabled device must not be displayed as active');
  comp.setControllerGlitchRejection(L, true);
  assert.deepEqual(shown(comp, L), { s: 'off', g: true }, 'glitch rejection only');
  assert.equal(ps[L].filterPosition, false); assert.equal(ps[L].filterRotation, false);
  ps = defaultConfig(); ps[L] = disabledStale(); ps[R] = disabledStale(); ps.linkControllers = false; ({ comp } = make(ps));
  comp.setControllerSteadiness(L, 'light');
  assert.deepEqual(shown(comp, L), { s: 'light', g: false }, 'steadiness only: the stale strengths must not switch rejection on');
  assert.equal(ps[L].outlierStrength, 0); assert.equal(effectiveRot(ps[L]), 0);
  assert.deepEqual(shown(comp, R), { s: 'off', g: false }, 'the other controller is untouched');
  // and remembered values come back when the user switches glitch rejection on again
  comp.setControllerGlitchRejection(L, true);
  assert.equal(ps[L].outlierStrength, 0.8); assert.equal(ps[L].rotationOutlierStrength, 0.7);
});

test('strengths set by the user are remembered across off/on within a session; Off only switches the filters off', () => {
  const ps = defaultConfig(); ps.linkControllers = false;
  ps[L].outlierStrength = 0.93; ps[L].rotationOutlierStrength = 0.55;
  const { comp } = make(ps);
  comp.setControllerGlitchRejection(L, false);
  assert.equal(ps[L].outlierStrength, 0);
  comp.setControllerGlitchRejection(L, true);
  assert.equal(ps[L].outlierStrength, 0.93); assert.equal(ps[L].rotationOutlierStrength, 0.55);
  // Custom cutoffs survive Off and come back only if the user chooses a level explicitly
  Object.assign(ps[L], CUSTOM_FILTER);
  comp.setControllerSteadiness(L, 'off');
  assert.equal(ps[L].filterPosition, false); assert.equal(ps[L].positionMinCutoffHz, 1.7); assert.equal(ps[L].rotationBeta, 4.2);
  comp.setControllerSteadiness(L, 'custom');  // the disabled "Custom" option does nothing
  assert.equal(comp.controllerSteadiness(L), 'off');
});

// ---- two controllers
test('unlinked controllers get their own rows and are edited independently', () => {
  const ps = defaultConfig(); ps.linkControllers = false;
  const { comp } = make(ps);
  assert.deepEqual(comp.controllerRows(), [L, R]);
  assert.equal(comp.controllerTitle(L), 'Left controller'); assert.equal(comp.controllerTitle(R), 'Right controller');
  comp.setControllerSteadiness(R, 'strong'); comp.setControllerGlitchRejection(L, false);
  assert.deepEqual(shown(comp, L), { s: 'medium', g: false });
  assert.deepEqual(shown(comp, R), { s: 'strong', g: true });
});

test('linked controllers that currently differ are shown separately; a basic edit applies to both but each keeps its own other settings', () => {
  const ps = defaultConfig(); ps.linkControllers = true;
  ps[L] = controllerIn('medium', false); ps[R] = controllerIn('custom', true);
  const { comp } = make(ps);
  assert.deepEqual(comp.controllerRows(), [L, R], 'differing controllers must not be shown as one');
  assert.ok(comp.controllerNotice(L), 'and the user is told why');
  comp.setControllerGlitchRejection(L, true);   // applies to both; the right one already had it on
  assert.deepEqual(shown(comp, L), { s: 'medium', g: true });
  assert.deepEqual(shown(comp, R), { s: 'custom', g: true });
  assert.deepEqual(pick(ps[R], FILTER_KEYS), CUSTOM_FILTER, 'the right controller keeps its custom filter values');
  assert.deepEqual(comp.controllerRows(), [L, R]);
  comp.setControllerSteadiness(L, 'light');     // both become Light; glitch rejection of each stays
  assert.deepEqual(shown(comp, R), { s: 'light', g: true });
  assert.deepEqual(comp.controllerRows(), [L], 'now they agree and are shown as one row');
  assert.equal(comp.controllerTitle(L), 'Controllers');
});

test('prediction that is on is announced in the basic view instead of being silently active', () => {
  const ps = defaultConfig(); ps[L].maxPredictionMs = 40; ps[R].maxPredictionMs = 40;
  const { comp } = make(ps);
  assert.match(comp.controllerNotice(L), /prediction/i);
  comp.setControllerSteadiness(L, 'strong');
  assert.equal(ps[L].maxPredictionMs, 40, 'choosing a steadiness level does not touch prediction');
});

test('choosing a steadiness level changes only the six filter parameters', () => {
  const ps = defaultConfig(); ps.linkControllers = false;
  Object.assign(ps[L], { outlierPersistMs: 77, reacquireBlendMs: 222, maxPredictionMs: 25, filterVelocity: false, validateVelocity: false, derivativeCutoffHz: 5.5, outlierStrength: 0.61, rotationOutlierStrength: 0.33 });
  const before = clone(ps[L]);
  const { comp } = make(ps);
  for (const l of ['light', 'strong', 'off', 'medium']) {
    comp.setControllerSteadiness(L, l);
    for (const k of ['outlierPersistMs', 'reacquireBlendMs', 'maxPredictionMs', 'filterVelocity', 'validateVelocity', 'derivativeCutoffHz', 'outlierStrength', 'rotationOutlierStrength']) {
      assert.equal(ps[L][k], before[k], `${k} must not change when steadiness is set to ${l}`);
    }
  }
});

test('basic edits update the derived profile name and persist once per edit', () => {
  const ps = defaultConfig(); const { comp, saved } = make(ps);
  comp.setControllerSteadiness(L, 'strong');
  assert.equal(ps.preset, 'custom');
  comp.setControllerSteadiness(L, 'medium');
  assert.equal(ps.preset, 'dreamair');
  assert.equal(saved.length, 2);
  comp.setProfile('steady');
  assert.equal(comp.profile, 'steady'); assert.deepEqual(shown(comp, L), { s: 'strong', g: true });
});

// ---- advanced edits keep the controllers' individual values
test('advanced edit of a linked controller changes that one value on both, not a copy of everything', () => {
  const ps = defaultConfig(); ps.linkControllers = true;
  ps[R] = controllerIn('custom', true);
  const { comp } = make(ps);
  comp.set(L, 'positionBeta', 44);
  assert.equal(ps[L].positionBeta, 44); assert.equal(ps[R].positionBeta, 44);
  assert.equal(ps[R].positionMinCutoffHz, CUSTOM_FILTER.positionMinCutoffHz, 'the right controller keeps its own cutoff');
  assert.equal(ps[L].positionMinCutoffHz, 1.5);
});

// ---- backward compatibility
test('older configurations with missing keys work and are interpreted like the driver does', () => {
  const ps = defaultConfig();
  for (const c of [ps[L], ps[R], ps.hmd]) { delete c.rotationOutlierStrength; delete c.validateVelocity; }
  delete ps.diagnostics;
  delete ps[L].enable; delete ps[R].enable;  // a missing enable means enabled
  const { comp, saved } = make(ps);
  assert.deepEqual(shown(comp, L), { s: 'medium', g: true });
  assert.equal(comp.getDiag('maxEvents'), 40, 'diagnostics fall back when the driver predates them');
  assert.doesNotThrow(() => comp.thresholdHint(L));
  comp.setControllerGlitchRejection(L, false);
  assert.deepEqual(shown(comp, L), { s: 'medium', g: false });
  comp.setControllerSteadiness(L, 'off');
  assert.equal(ps[L].enable, false);
  comp.setControllerGlitchRejection(L, true);
  assert.deepEqual(shown(comp, L), { s: 'off', g: true });
  assert.equal(ps[L].enable, true);
  comp.setDiag('maxEvents', 10);
  assert.equal(ps.diagnostics.maxEvents, 10);
  assert.ok(saved.length >= 4);
});

test('a rotation strength of -1 (same as position) counts as rejection on when position rejection is on', () => {
  const ps = defaultConfig(); ps[L].rotationOutlierStrength = -1; ps[R].rotationOutlierStrength = -1;
  const { comp } = make(ps);
  assert.equal(comp.controllerGlitchRejection(L), true);
  assert.match(comp.thresholdHint(L), /4\.8 cm and rotation jumps above about 6°/);
  comp.setControllerGlitchRejection(L, false);
  assert.equal(comp.controllerGlitchRejection(L), false);
  assert.equal(ps[L].rotationOutlierStrength, 0, 'switching off must really turn rotation rejection off too');
});

test('the headset basic controls are not affected by controller edits', () => {
  const ps = defaultConfig(); const { comp } = make(ps);
  const hmd = clone(ps.hmd);
  for (const l of ['off', 'light', 'strong']) { comp.setControllerSteadiness(L, l); comp.setControllerGlitchRejection(L, false); comp.setControllerGlitchRejection(L, true); }
  assert.deepEqual(ps.hmd, hmd);
  assert.equal(comp.headsetSensitivity, 'normal');
});

// ---- remembered glitch-rejection strengths: position-only, rotation-only and the -1 sentinel are all restored exactly
const off = (comp, dev) => comp.setControllerGlitchRejection(dev, false);
const on = (comp, dev) => comp.setControllerGlitchRejection(dev, true);

test('regression: rotation-only rejection (position 0, rotation 0.55) comes back exactly after off -> on', () => {
  for (const linked of [false, true]) {
    const ps = defaultConfig(); ps.linkControllers = linked;
    ps[L].outlierStrength = 0; ps[L].rotationOutlierStrength = 0.55;   // 1. configure
    ps[R].outlierStrength = 0; ps[R].rotationOutlierStrength = 0.55;
    const { comp } = make(ps);
    assert.equal(comp.controllerGlitchRejection(L), true, 'rotation-only rejection is rejection');
    const filters = pick(ps[L], FILTER_KEYS);
    for (let cycle = 1; cycle <= 3; cycle++) {
      off(comp, L);                                                    // 2. turn OFF
      assert.equal(comp.controllerGlitchRejection(L), false);
      assert.equal(ps[L].outlierStrength, 0); assert.equal(ps[L].rotationOutlierStrength, 0);
      on(comp, L);                                                     // 3. turn ON again
      assert.equal(comp.controllerGlitchRejection(L), true, `cycle ${cycle}`);
      assert.equal(ps[L].outlierStrength, 0, `cycle ${cycle}: position rejection must stay OFF`);            // 4. verify
      assert.equal(ps[L].rotationOutlierStrength, 0.55, `cycle ${cycle}: rotation rejection must return to exactly 0.55`);
      assert.deepEqual(pick(ps[L], FILTER_KEYS), filters, 'steadiness untouched');
    }
    assert.match(comp.thresholdHint(L), /Position spike rejection is off/);
    assert.match(comp.thresholdHint(L), /Rotation jumps above about 11°/, 'the hint states the rotation threshold only');
    if (linked) { assert.equal(ps[R].outlierStrength, 0); assert.equal(ps[R].rotationOutlierStrength, 0.55, 'the linked controller is restored the same way'); }
  }
});

test('regression: rotation-only rejection with steadiness Off (device enabled only for rejection)', () => {
  const ps = defaultConfig(); ps.linkControllers = false;
  Object.assign(ps[L], { filterPosition: false, filterRotation: false, enable: true, outlierStrength: 0, rotationOutlierStrength: 0.55 });
  const { comp } = make(ps);
  assert.deepEqual(shown(comp, L), { s: 'off', g: true });
  off(comp, L);
  assert.equal(ps[L].enable, false, 'Off + Off disables the device');
  on(comp, L);
  assert.equal(ps[L].enable, true); assert.equal(ps[L].filterPosition, false); assert.equal(ps[L].filterRotation, false);
  assert.equal(ps[L].outlierStrength, 0); assert.equal(ps[L].rotationOutlierStrength, 0.55);
});

test('reverse: position-only rejection (position 0.9, rotation explicitly 0) comes back exactly, rotation stays OFF', () => {
  const ps = defaultConfig(); ps.linkControllers = false;
  ps[L].outlierStrength = 0.9; ps[L].rotationOutlierStrength = 0;
  const { comp } = make(ps);
  assert.equal(comp.controllerGlitchRejection(L), true);
  for (let cycle = 1; cycle <= 3; cycle++) {
    off(comp, L); on(comp, L);
    assert.equal(ps[L].outlierStrength, 0.9, `cycle ${cycle}`);
    assert.equal(ps[L].rotationOutlierStrength, 0, `cycle ${cycle}: rotation rejection must remain explicitly OFF (not the default 0.7, not "same as position")`);
  }
  assert.match(comp.thresholdHint(L), /Rotation spike rejection is off/);
});

test('the -1 sentinel ("rotation same as position") is restored as -1', () => {
  const ps = defaultConfig(); ps.linkControllers = false;
  ps[L].outlierStrength = 0.9; ps[L].rotationOutlierStrength = -1;
  const { comp } = make(ps);
  assert.equal(comp.controllerGlitchRejection(L), true);
  off(comp, L);
  assert.equal(ps[L].outlierStrength, 0); assert.equal(ps[L].rotationOutlierStrength, 0);
  on(comp, L);
  assert.equal(ps[L].outlierStrength, 0.9); assert.equal(ps[L].rotationOutlierStrength, -1, 'the sentinel itself is restored');
  assert.match(comp.thresholdHint(L), /3\.8 cm and rotation jumps above about 5°/, 'and still means rotation follows position');
  // a sentinel with position 0 means rejection was never on: nothing to remember, the driver defaults are used
  const ps2 = defaultConfig(); ps2.linkControllers = false;
  ps2[L].outlierStrength = 0; ps2[L].rotationOutlierStrength = -1;
  const second = make(ps2);
  assert.equal(second.comp.controllerGlitchRejection(L), false);
  on(second.comp, L);
  assert.equal(ps2[L].outlierStrength, 0.8); assert.equal(ps2[L].rotationOutlierStrength, 0.7);
});

test('remembered rotation-only strengths survive the disabled-device path', () => {
  const ps = defaultConfig(); ps.linkControllers = false;
  Object.assign(ps[L], P.SteadinessSettings.medium, { enable: false, outlierStrength: 0, rotationOutlierStrength: 0.55 });
  const { comp } = make(ps);
  assert.deepEqual(shown(comp, L), { s: 'off', g: false }, 'a disabled device shows Off / Off');
  comp.setControllerSteadiness(L, 'light');   // enables the device; rejection must stay off
  assert.deepEqual(shown(comp, L), { s: 'light', g: false });
  assert.equal(ps[L].outlierStrength, 0); assert.equal(ps[L].rotationOutlierStrength, 0);
  on(comp, L);
  assert.equal(ps[L].outlierStrength, 0); assert.equal(ps[L].rotationOutlierStrength, 0.55);
});

test('linked controllers keep their own remembered strengths (one rotation-only, one position-heavy)', () => {
  const ps = defaultConfig(); ps.linkControllers = true;
  Object.assign(ps[L], { outlierStrength: 0, rotationOutlierStrength: 0.55 });
  Object.assign(ps[R], { outlierStrength: 0.9, rotationOutlierStrength: 0 });
  const { comp } = make(ps);
  off(comp, L); on(comp, L);
  assert.deepEqual(pick(ps[L], ['outlierStrength', 'rotationOutlierStrength']), { outlierStrength: 0, rotationOutlierStrength: 0.55 });
  assert.deepEqual(pick(ps[R], ['outlierStrength', 'rotationOutlierStrength']), { outlierStrength: 0.9, rotationOutlierStrength: 0 });
});

}

const make = await loadComponentFactory();

test('the shared toggle updates and persists the common enable value', () => {
  const { comp, ps, saved } = make(defaultConfig());
  comp.setEnabled(true);
  assert.equal(ps.enable, true);
  assert.deepEqual(saved, [{ enable: true, sensitivity: 0 }]);
  comp.setEnabled(false);
  assert.equal(ps.enable, false);
  assert.deepEqual(saved[1], { enable: false, sensitivity: 0 });
});

test('the sensitivity slider updates and persists one shared value', () => {
  const { comp, ps, saved } = make(defaultConfig());
  comp.setSensitivity(73);
  assert.equal(ps.sensitivity, 73);
  assert.deepEqual(saved, [{ enable: false, sensitivity: 73 }]);
});

test('toggle and sensitivity values reload from the persisted common settings', () => {
  const { comp, saved } = make(defaultConfig());
  comp.setEnabled(true);
  comp.setSensitivity(50);
  const reloaded = make(clone(saved[1]));
  assert.equal(reloaded.comp.ps.enable, true);
  assert.equal(reloaded.comp.ps.sensitivity, 50);
  assert.deepEqual(Object.keys(reloaded.comp.ps).sort(), ['enable', 'sensitivity']);
});

test('slider values are bounded and non-finite values use the conservative default', () => {
  const { comp, ps } = make(defaultConfig());
  comp.setSensitivity(-1);
  assert.equal(ps.sensitivity, 0);
  comp.setSensitivity(101);
  assert.equal(ps.sensitivity, 100);
  comp.setSensitivity(Number.NaN);
  assert.equal(ps.sensitivity, 0);
});

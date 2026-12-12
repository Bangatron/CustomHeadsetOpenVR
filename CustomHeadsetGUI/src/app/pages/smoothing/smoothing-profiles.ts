// Profile / level logic of the Smoothing page. Plain TypeScript without Angular imports so that it can be unit tested with Node
// (see CustomHeadsetGUI/tests). The numbers mirror the driver defaults in Config.h and the synthetic evaluation in
// Tests/PoseStabilizerTests.cpp (section 14).
//
// CONTROLLER MODEL. The basic view has two independent controls per controller:
//   * steadiness (continuous filtering): Off / Light / Medium / Strong. Writes ONLY filterPosition, filterRotation, the cutoffs and betas.
//   * glitch rejection (spike rejection): On / Off. Writes ONLY outlierStrength and rotationOutlierStrength.
// The device-level `enable` flag is derived: it is on if either aspect is active and off only when both are off (= completely
// original tracking). Neither control ever changes the other aspect, advanced parameters (prediction, blend, confirmation time,
// velocity settings) or, when it is switched, the cutoffs of a Custom configuration.
import type { PoseSmoothingConfig, PoseSmoothingDeviceConfig, PoseSmoothingPreset } from '../../services/JsonFileDefines';

export type HeadsetSensitivity = 'low' | 'normal' | 'high';
export type SteadinessLevel = 'light' | 'medium' | 'strong';
export type Steadiness = 'off' | SteadinessLevel;
/** Kept for compatibility with the first revision of the module. */
export type ControllerLevel = Steadiness;
export type ProfileId = 'dreamair' | 'responsive' | 'steady';
export type GlitchStrengths = Pick<PoseSmoothingDeviceConfig, 'outlierStrength' | 'rotationOutlierStrength'>;

/** Position jump size (cm) above which the driver does not accept a sample immediately. Same formula as PositionOutlierFloor() in the driver. */
export function positionThresholdCm(strength: number): number {
  return 30 * Math.pow(0.1, Math.min(1, Math.max(0, strength)));
}
/** Rotation jump size (degrees), same as RotationOutlierFloor() in the driver. */
export function rotationThresholdDeg(strength: number): number {
  return 40 * Math.pow(0.1, Math.min(1, Math.max(0, strength)));
}

// ---------------------------------------------------------------------------------------------------------------------------
// Tolerant accessors. A driver that predates a key leaves it undefined: treat it as the driver would (its default).
// ---------------------------------------------------------------------------------------------------------------------------

/** Device-level switch. A missing value counts as enabled (the driver default). */
export function isDeviceEnabled(cfg: PoseSmoothingDeviceConfig): boolean {
  return cfg.enable !== false;
}

/** Rotation strength in force: a negative or missing rotationOutlierStrength means "same as position". */
export function effectiveRotationStrength(cfg: PoseSmoothingDeviceConfig): number {
  const r = cfg.rotationOutlierStrength;
  return r !== undefined && r !== null && r >= 0 ? r : (cfg.outlierStrength ?? 0);
}

/** Spike rejection is configured (strength above 0), whether or not the device is currently enabled. */
export function glitchRejectionConfigured(cfg: PoseSmoothingDeviceConfig): boolean {
  return (cfg.outlierStrength ?? 0) > 0 || effectiveRotationStrength(cfg) > 0;
}

/** Spike rejection is actually in effect: configured AND the device is enabled. */
export function glitchRejectionActive(cfg: PoseSmoothingDeviceConfig): boolean {
  return isDeviceEnabled(cfg) && glitchRejectionConfigured(cfg);
}
/** Kept for compatibility with the first revision of the module. */
export const glitchRejectionEnabled = glitchRejectionActive;

/** Continuous filtering is configured (either channel), whether or not the device is currently enabled. */
export function continuousFilteringConfigured(cfg: PoseSmoothingDeviceConfig): boolean {
  return !!(cfg.filterPosition || cfg.filterRotation);
}

// ---------------------------------------------------------------------------------------------------------------------------
// Headset: no continuous smoothing, only spike rejection.
// ---------------------------------------------------------------------------------------------------------------------------

export const HeadsetBase: Partial<PoseSmoothingDeviceConfig> = {
  enable: true,
  filterPosition: false,
  filterRotation: false,
  outlierPersistMs: 100,
  maxPredictionMs: 0,
  filterVelocity: true,
  validateVelocity: true,
};

export const HeadsetSensitivities: Record<HeadsetSensitivity, GlitchStrengths> = {
  low: { outlierStrength: 0.65, rotationOutlierStrength: 0.6 },      // rejects position jumps above about 6.7 cm / 10 deg
  normal: { outlierStrength: 0.8, rotationOutlierStrength: 0.7 },    // 4.8 cm / 8 deg (default)
  high: { outlierStrength: 0.9, rotationOutlierStrength: 0.8 },      // 3.8 cm / 6.3 deg
};

const OPTIONAL_DEFAULTS: Partial<Record<keyof PoseSmoothingDeviceConfig, number | boolean>> = {
  enable: true, validateVelocity: true, filterVelocity: true, rotationOutlierStrength: -1,
};

function valueOf(cfg: PoseSmoothingDeviceConfig, key: keyof PoseSmoothingDeviceConfig): unknown {
  const v = cfg[key];
  return v === undefined || v === null ? OPTIONAL_DEFAULTS[key] : v;
}

function matches(cfg: PoseSmoothingDeviceConfig, expected: Partial<PoseSmoothingDeviceConfig>, keys: (keyof PoseSmoothingDeviceConfig)[]): boolean {
  return keys.every(k => expected[k] === undefined || valueOf(cfg, k) === expected[k]);
}

const GLITCH_KEYS: (keyof PoseSmoothingDeviceConfig)[] = ['outlierStrength', 'rotationOutlierStrength'];

export function applyHeadsetSensitivity(cfg: PoseSmoothingDeviceConfig, level: HeadsetSensitivity): void {
  Object.assign(cfg, HeadsetBase, HeadsetSensitivities[level]);
}

/** The sensitivity level the headset settings correspond to, 'custom' if they match none, 'off' when headset processing is disabled. */
export function detectHeadsetSensitivity(cfg: PoseSmoothingDeviceConfig): HeadsetSensitivity | 'off' | 'custom' {
  if (!isDeviceEnabled(cfg)) { return 'off'; }
  const baseKeys = Object.keys(HeadsetBase) as (keyof PoseSmoothingDeviceConfig)[];
  if (!matches(cfg, HeadsetBase, baseKeys)) { return 'custom'; }
  for (const level of ['low', 'normal', 'high'] as HeadsetSensitivity[]) {
    if (matches(cfg, HeadsetSensitivities[level], GLITCH_KEYS)) { return level; }
  }
  return 'custom';
}

// ---------------------------------------------------------------------------------------------------------------------------
// Controllers: steadiness (continuous filtering) and glitch rejection are independent.
// ---------------------------------------------------------------------------------------------------------------------------

/** The continuous-filter parameters of a steadiness level. Nothing else. */
export const SteadinessSettings: Record<SteadinessLevel, Pick<PoseSmoothingDeviceConfig,
  'filterPosition' | 'filterRotation' | 'positionMinCutoffHz' | 'positionBeta' | 'rotationMinCutoffHz' | 'rotationBeta'>> = {
  light: { filterPosition: true, filterRotation: true, positionMinCutoffHz: 2.5, positionBeta: 60, rotationMinCutoffHz: 3.0, rotationBeta: 6 },
  medium: { filterPosition: true, filterRotation: true, positionMinCutoffHz: 1.5, positionBeta: 50, rotationMinCutoffHz: 2.0, rotationBeta: 5 },
  strong: { filterPosition: true, filterRotation: true, positionMinCutoffHz: 0.8, positionBeta: 30, rotationMinCutoffHz: 1.0, rotationBeta: 3 },
};
/** Kept for compatibility with the first revision of the module (it also contained glitch strengths, which no longer belong to a level). */
export const ControllerLevels = SteadinessSettings;

/** Strengths used when glitch rejection is switched on and nothing better is known (the driver defaults). */
export const GlitchRejectionDefaults: GlitchStrengths = { outlierStrength: 0.8, rotationOutlierStrength: 0.7 };

const STEADINESS_KEYS: (keyof PoseSmoothingDeviceConfig)[] = ['filterPosition', 'filterRotation', 'positionMinCutoffHz', 'positionBeta', 'rotationMinCutoffHz', 'rotationBeta'];

/**
 * The controller's continuous-filtering state:
 *  'disabled' the whole stabilizer is off for this device (device-level enable is false),
 *  'off'      the device is enabled but neither position nor rotation is smoothed (glitch rejection only, or nothing),
 *  light | medium | strong   exactly that level,
 *  'custom'   smoothing is on but the values (or only one channel) do not match a level.
 */
export function detectControllerLevel(cfg: PoseSmoothingDeviceConfig): 'disabled' | Steadiness | 'custom' {
  if (!isDeviceEnabled(cfg)) { return 'disabled'; }
  if (!continuousFilteringConfigured(cfg)) { return 'off'; }
  for (const level of ['light', 'medium', 'strong'] as SteadinessLevel[]) {
    if (matches(cfg, SteadinessSettings[level], STEADINESS_KEYS)) { return level; }
  }
  return 'custom';
}

export interface ControllerBasicState {
  /** What the steadiness control shows. A disabled device shows Off. */
  steadiness: Steadiness | 'custom';
  /** What the glitch-rejection control shows: in effect only if the device is enabled. */
  glitchRejection: boolean;
  deviceEnabled: boolean;
}

export function controllerBasicState(cfg: PoseSmoothingDeviceConfig): ControllerBasicState {
  const level = detectControllerLevel(cfg);
  return { steadiness: level === 'disabled' ? 'off' : level, glitchRejection: glitchRejectionActive(cfg), deviceEnabled: isDeviceEnabled(cfg) };
}

/** Last non-zero strengths of a device, so that switching glitch rejection off and on again restores the user's values. */
export type GlitchMemory = Partial<GlitchStrengths>;

function remember(cfg: PoseSmoothingDeviceConfig, memory?: GlitchMemory): void {
  if (!memory || !glitchRejectionConfigured(cfg)) { return; }
  memory.outlierStrength = cfg.outlierStrength;
  memory.rotationOutlierStrength = cfg.rotationOutlierStrength ?? -1;
}

function zeroStrengths(cfg: PoseSmoothingDeviceConfig): void {
  cfg.outlierStrength = 0;
  cfg.rotationOutlierStrength = 0;
}

/**
 * A remembered set of strengths is usable if it describes rejection that was ON: position OR rotation. A rotation-only configuration
 * (position strength 0, rotation above 0) is just as valid as a position-only one. A negative or missing rotation value is the "same as
 * position" sentinel, so it only counts as rotation rejection when the position strength is above 0.
 */
function memoryHasRejection(memory?: GlitchMemory): memory is GlitchMemory {
  if (!memory) { return false; }
  const pos = memory.outlierStrength ?? 0;
  const rot = memory.rotationOutlierStrength ?? -1;
  return pos > 0 || (rot >= 0 ? rot : pos) > 0;
}

function restoreStrengths(cfg: PoseSmoothingDeviceConfig, fallback: GlitchStrengths, memory?: GlitchMemory): void {
  if (memoryHasRejection(memory)) {
    // restore exactly what was remembered, including a position strength of 0 and the -1 sentinel
    cfg.outlierStrength = memory.outlierStrength ?? 0;
    cfg.rotationOutlierStrength = memory.rotationOutlierStrength ?? -1;
    return;
  }
  cfg.outlierStrength = fallback.outlierStrength;
  cfg.rotationOutlierStrength = fallback.rotationOutlierStrength;
}

/**
 * Sets the steadiness of one controller. Glitch rejection and every parameter that is not part of a level are left alone, and a
 * Custom configuration is only changed if a level is explicitly chosen (choosing Off only switches the two filters off, it keeps the
 * cutoffs).
 */
export function setControllerSteadiness(cfg: PoseSmoothingDeviceConfig, level: Steadiness, memory?: GlitchMemory): void {
  const wasDisabled = !isDeviceEnabled(cfg);
  if (level === 'off') {
    if (wasDisabled) { return; }  // already Off: nothing to change
    cfg.filterPosition = false;
    cfg.filterRotation = false;
    cfg.enable = glitchRejectionConfigured(cfg);  // both aspects off = completely original tracking
    return;
  }
  if (wasDisabled && glitchRejectionConfigured(cfg)) {
    // A disabled device displays glitch rejection as Off. Enabling the device must not switch it on silently.
    remember(cfg, memory);
    zeroStrengths(cfg);
  }
  Object.assign(cfg, SteadinessSettings[level]);
  cfg.enable = true;
}

/**
 * Sets glitch rejection of one controller. Steadiness and every other parameter are left alone. `fallback` are the strengths used
 * when there is nothing remembered (normally the driver defaults).
 */
export function setControllerGlitchRejection(cfg: PoseSmoothingDeviceConfig, on: boolean, fallback: GlitchStrengths = GlitchRejectionDefaults, memory?: GlitchMemory): void {
  const wasDisabled = !isDeviceEnabled(cfg);
  if (on) {
    if (wasDisabled) {
      // A disabled device displays steadiness as Off. Enabling it for glitch rejection must not switch smoothing on silently.
      cfg.filterPosition = false;
      cfg.filterRotation = false;
    }
    if (!glitchRejectionConfigured(cfg)) {
      restoreStrengths(cfg, fallback, memory);
    }
    cfg.enable = true;
    return;
  }
  if (wasDisabled) { return; }  // already Off
  remember(cfg, memory);
  zeroStrengths(cfg);
  cfg.enable = continuousFilteringConfigured(cfg);  // if nothing is left, the device is completely original again
}

// ---------------------------------------------------------------------------------------------------------------------------
// Profiles: an explicit choice that sets a whole recommended combination.
// ---------------------------------------------------------------------------------------------------------------------------

interface ControllerProfile {
  steadiness: SteadinessLevel;
  glitch: GlitchStrengths;
  reacquireBlendMs: number;
}

export const Profiles: Record<ProfileId, { headset: HeadsetSensitivity, controllers: ControllerProfile }> = {
  dreamair: { headset: 'normal', controllers: { steadiness: 'medium', glitch: { outlierStrength: 0.8, rotationOutlierStrength: 0.7 }, reacquireBlendMs: 100 } },
  responsive: { headset: 'normal', controllers: { steadiness: 'light', glitch: { outlierStrength: 0.7, rotationOutlierStrength: 0.6 }, reacquireBlendMs: 100 } },
  steady: { headset: 'normal', controllers: { steadiness: 'strong', glitch: { outlierStrength: 0.9, rotationOutlierStrength: 0.8 }, reacquireBlendMs: 150 } },
};

const CONTROLLER_PROFILE_FIXED: Partial<PoseSmoothingDeviceConfig> = { enable: true, outlierPersistMs: 50, maxPredictionMs: 0, filterVelocity: true, validateVelocity: true };

function applyControllerProfile(cfg: PoseSmoothingDeviceConfig, p: ControllerProfile): void {
  Object.assign(cfg, SteadinessSettings[p.steadiness], p.glitch, { reacquireBlendMs: p.reacquireBlendMs }, CONTROLLER_PROFILE_FIXED);
}

function controllerMatchesProfile(cfg: PoseSmoothingDeviceConfig, p: ControllerProfile): boolean {
  return detectControllerLevel(cfg) === p.steadiness
    && matches(cfg, p.glitch, GLITCH_KEYS)
    && matches(cfg, { ...CONTROLLER_PROFILE_FIXED, reacquireBlendMs: p.reacquireBlendMs }, ['enable', 'outlierPersistMs', 'maxPredictionMs', 'filterVelocity', 'validateVelocity', 'reacquireBlendMs']);
}

export function applyProfile(ps: PoseSmoothingConfig, id: ProfileId): void {
  const p = Profiles[id];
  applyHeadsetSensitivity(ps.hmd, p.headset);
  applyControllerProfile(ps.leftController, p.controllers);
  applyControllerProfile(ps.rightController, p.controllers);
  ps.preset = id;
}

/** Which profile the current settings correspond to; 'custom' when any detail differs. */
export function detectProfile(ps: PoseSmoothingConfig): ProfileId | 'custom' {
  const hmd = detectHeadsetSensitivity(ps.hmd);
  if (hmd === 'off' || hmd === 'custom') { return 'custom'; }
  for (const id of Object.keys(Profiles) as ProfileId[]) {
    const p = Profiles[id];
    if (p.headset === hmd && controllerMatchesProfile(ps.leftController, p.controllers) && controllerMatchesProfile(ps.rightController, p.controllers)) { return id; }
  }
  return 'custom';
}

/** Legacy preset names (first version of the Smoothing tab) are shown as Custom; the profile is always derived from the values. */
export function normalizePresetName(name: PoseSmoothingPreset | string): ProfileId | 'custom' {
  return name === 'dreamair' || name === 'responsive' || name === 'steady' ? name : 'custom';
}

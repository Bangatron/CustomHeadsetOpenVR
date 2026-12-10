// Profile / level logic of the Smoothing page. Plain TypeScript without Angular imports so that it can be unit tested with Node
// (see CustomHeadsetGUI/tests/smoothing-profiles.test.mjs). The numbers mirror the driver defaults in Config.h and the synthetic
// evaluation in Tests/PoseStabilizerTests.cpp (section 14).
import type { PoseSmoothingConfig, PoseSmoothingDeviceConfig, PoseSmoothingPreset } from '../../services/JsonFileDefines';

export type HeadsetSensitivity = 'low' | 'normal' | 'high';
export type ControllerLevel = 'off' | 'light' | 'medium' | 'strong';
export type ProfileId = 'dreamair' | 'responsive' | 'steady';

/** Position jump size (cm) above which the driver does not accept a sample immediately. Same formula as PositionOutlierFloor() in the driver. */
export function positionThresholdCm(strength: number): number {
  return 30 * Math.pow(0.1, Math.min(1, Math.max(0, strength)));
}
/** Rotation jump size (degrees), same as RotationOutlierFloor() in the driver. */
export function rotationThresholdDeg(strength: number): number {
  return 40 * Math.pow(0.1, Math.min(1, Math.max(0, strength)));
}

/** Headset: no continuous smoothing, only spike rejection. */
export const HeadsetBase: Partial<PoseSmoothingDeviceConfig> = {
  enable: true,
  filterPosition: false,
  filterRotation: false,
  outlierPersistMs: 100,
  maxPredictionMs: 0,
  filterVelocity: true,
  validateVelocity: true,
};

export const HeadsetSensitivities: Record<HeadsetSensitivity, Pick<PoseSmoothingDeviceConfig, 'outlierStrength' | 'rotationOutlierStrength'>> = {
  low: { outlierStrength: 0.65, rotationOutlierStrength: 0.6 },      // rejects position jumps above about 6.7 cm / 10 deg
  normal: { outlierStrength: 0.8, rotationOutlierStrength: 0.7 },    // 4.8 cm / 8 deg (default)
  high: { outlierStrength: 0.9, rotationOutlierStrength: 0.8 },      // 3.8 cm / 6.3 deg
};

/** Controller steadiness levels. Prediction through tracking loss is OFF in every level. */
export const ControllerLevels: Record<Exclude<ControllerLevel, 'off'>, Partial<PoseSmoothingDeviceConfig>> = {
  light: {
    filterPosition: true, filterRotation: true,
    positionMinCutoffHz: 2.5, positionBeta: 60, rotationMinCutoffHz: 3.0, rotationBeta: 6,
    outlierStrength: 0.7, rotationOutlierStrength: 0.6, outlierPersistMs: 50, maxPredictionMs: 0, reacquireBlendMs: 100,
  },
  medium: {
    filterPosition: true, filterRotation: true,
    positionMinCutoffHz: 1.5, positionBeta: 50, rotationMinCutoffHz: 2.0, rotationBeta: 5,
    outlierStrength: 0.8, rotationOutlierStrength: 0.7, outlierPersistMs: 50, maxPredictionMs: 0, reacquireBlendMs: 100,
  },
  strong: {
    filterPosition: true, filterRotation: true,
    positionMinCutoffHz: 0.8, positionBeta: 30, rotationMinCutoffHz: 1.0, rotationBeta: 3,
    outlierStrength: 0.9, rotationOutlierStrength: 0.8, outlierPersistMs: 50, maxPredictionMs: 0, reacquireBlendMs: 150,
  },
};

export const Profiles: Record<ProfileId, { headset: HeadsetSensitivity, controllers: Exclude<ControllerLevel, 'off'> }> = {
  dreamair: { headset: 'normal', controllers: 'medium' },
  responsive: { headset: 'normal', controllers: 'light' },
  steady: { headset: 'normal', controllers: 'strong' },
};

const FILTER_KEYS: (keyof PoseSmoothingDeviceConfig)[] = ['filterPosition', 'filterRotation', 'positionMinCutoffHz', 'positionBeta', 'rotationMinCutoffHz', 'rotationBeta'];
const GLITCH_KEYS: (keyof PoseSmoothingDeviceConfig)[] = ['outlierStrength', 'rotationOutlierStrength'];

function matches(cfg: PoseSmoothingDeviceConfig, expected: Partial<PoseSmoothingDeviceConfig>, keys: (keyof PoseSmoothingDeviceConfig)[]): boolean {
  return keys.every(k => expected[k] === undefined || cfg[k] === expected[k]);
}

export function applyHeadsetSensitivity(cfg: PoseSmoothingDeviceConfig, level: HeadsetSensitivity): void {
  Object.assign(cfg, HeadsetBase, HeadsetSensitivities[level]);
}

/** The sensitivity level the headset settings correspond to, 'custom' if they match none, 'off' when headset processing is disabled. */
export function detectHeadsetSensitivity(cfg: PoseSmoothingDeviceConfig): HeadsetSensitivity | 'off' | 'custom' {
  if (!cfg.enable) { return 'off'; }
  const baseKeys = Object.keys(HeadsetBase) as (keyof PoseSmoothingDeviceConfig)[];
  if (!matches(cfg, HeadsetBase, baseKeys)) { return 'custom'; }
  for (const level of ['low', 'normal', 'high'] as HeadsetSensitivity[]) {
    if (matches(cfg, HeadsetSensitivities[level], GLITCH_KEYS)) { return level; }
  }
  return 'custom';
}

export function applyControllerLevel(cfg: PoseSmoothingDeviceConfig, level: ControllerLevel, glitchRejection: boolean): void {
  if (level === 'off') {
    cfg.enable = false;
    return;
  }
  cfg.enable = true;
  Object.assign(cfg, ControllerLevels[level], { validateVelocity: true, filterVelocity: true });
  if (!glitchRejection) {
    cfg.outlierStrength = 0;
    cfg.rotationOutlierStrength = 0;
  }
}

/** The steadiness level of a controller (glitch rejection settings are ignored here, see glitchRejectionEnabled). */
export function detectControllerLevel(cfg: PoseSmoothingDeviceConfig): ControllerLevel | 'custom' {
  if (!cfg.enable) { return 'off'; }
  for (const level of ['light', 'medium', 'strong'] as const) {
    if (matches(cfg, ControllerLevels[level], FILTER_KEYS) && cfg.maxPredictionMs === 0 && cfg.validateVelocity) { return level; }
  }
  return 'custom';
}

export function glitchRejectionEnabled(cfg: PoseSmoothingDeviceConfig): boolean {
  return cfg.outlierStrength > 0 || cfg.rotationOutlierStrength > 0;
}

export function applyProfile(ps: PoseSmoothingConfig, id: ProfileId): void {
  const p = Profiles[id];
  applyHeadsetSensitivity(ps.hmd, p.headset);
  applyControllerLevel(ps.leftController, p.controllers, true);
  applyControllerLevel(ps.rightController, p.controllers, true);
  ps.preset = id;
}

/** Which profile the current settings correspond to; 'custom' when any detail differs. */
export function detectProfile(ps: PoseSmoothingConfig): ProfileId | 'custom' {
  const hmd = detectHeadsetSensitivity(ps.hmd);
  const left = detectControllerLevel(ps.leftController);
  const right = detectControllerLevel(ps.rightController);
  if (hmd === 'off' || hmd === 'custom' || left === 'off' || left === 'custom' || right === 'off' || right === 'custom') { return 'custom'; }
  if (!glitchRejectionEnabled(ps.leftController) || !glitchRejectionEnabled(ps.rightController)) { return 'custom'; }
  for (const id of Object.keys(Profiles) as ProfileId[]) {
    const p = Profiles[id];
    if (p.headset === hmd && p.controllers === left && p.controllers === right) { return id; }
  }
  return 'custom';
}

/** Legacy preset names (first version of the Smoothing tab) are shown as Custom; the profile is always derived from the values. */
export function normalizePresetName(name: PoseSmoothingPreset | string): ProfileId | 'custom' {
  return name === 'dreamair' || name === 'responsive' || name === 'steady' ? name : 'custom';
}

import { Component, inject } from '@angular/core';
import { CommonModule } from '@angular/common';
import { FormsModule } from '@angular/forms';
import { MatSelectModule } from '@angular/material/select';
import { MatSliderModule } from '@angular/material/slider';
import { MatInputModule } from '@angular/material/input';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { MatSlideToggleModule } from '@angular/material/slide-toggle';
import { MatExpansionModule } from '@angular/material/expansion';
import { DriverSettingService } from '../../services/driver-setting.service';
import { DriverInfoService } from '../../services/driver-info.service';
import { PoseDiagnosticsConfig, PoseSmoothingConfig, PoseSmoothingDeviceConfig, Settings } from '../../services/JsonFileDefines';
import { FieldTipComponent } from '../../utilities/field-tip/field-tip.component';
import { ResetButtonComponent } from '../../utilities/reset-button/reset-button.component';
import { deepCopy } from '../../helpers';
import { SystemReadyComponent } from '../../utilities/system-ready/system-ready.component';
import {
  GlitchMemory, GlitchRejectionDefaults, GlitchStrengths, HeadsetSensitivity, ProfileId, Steadiness, applyHeadsetSensitivity, applyProfile,
  controllerBasicState, detectHeadsetSensitivity, detectProfile, effectiveRotationStrength, positionThresholdCm, rotationThresholdDeg,
  setControllerGlitchRejection, setControllerSteadiness
} from './smoothing-profiles';

export type DeviceKey = 'hmd' | 'leftController' | 'rightController';

type NumericKey = {
  [K in keyof PoseSmoothingDeviceConfig]: PoseSmoothingDeviceConfig[K] extends number ? K : never
}[keyof PoseSmoothingDeviceConfig];

export type FieldDef = {
  key: NumericKey,
  label: string,
  tip: string,
  unit: string,
  min: number,
  max: number,
  step: number,
  controllerOnly?: boolean,
  strength?: 'position' | 'rotation',
};

@Component({
  selector: 'app-smoothing',
  imports: [CommonModule, FormsModule, MatSelectModule, MatSliderModule, MatInputModule, MatButtonModule, MatIconModule, MatSlideToggleModule, MatExpansionModule,
    FieldTipComponent, ResetButtonComponent, SystemReadyComponent],
  templateUrl: './smoothing.component.html',
  styleUrl: './smoothing.component.scss'
})
export class SmoothingComponent {
  private dss = inject(DriverSettingService);
  private dis = inject(DriverInfoService);
  // Plain getters over the services' signals (no copies of references): the values are always the current ones.
  get root(): Settings | undefined { return this.dss.values(); }
  get ps(): PoseSmoothingConfig | undefined { return this.root?.poseSmoothing; }
  get defaults(): PoseSmoothingConfig | undefined { return this.dis.values()?.defaultSettings?.poseSmoothing; }

  /** Last non-zero spike-rejection strengths per controller, so switching glitch rejection off and on restores the user's values (this session). */
  private glitchMemory: Partial<Record<DeviceKey, GlitchMemory>> = {};

  // ------------------------------------------------------------------ basic view

  get profile(): ProfileId | 'custom' {
    return this.ps ? detectProfile(this.ps) : 'custom';
  }

  setProfile(id: ProfileId | 'custom') {
    if (!this.ps || id === 'custom') { return; }
    applyProfile(this.ps, id);
    this.ps.enable = true;
    this.save();
  }

  get headsetEnabled(): boolean {
    return !!this.ps?.hmd.enable;
  }

  setHeadsetEnabled(on: boolean) {
    if (!this.ps) { return; }
    this.ps.hmd.enable = on;
    this.afterBasicEdit();
  }

  get headsetSensitivity(): HeadsetSensitivity | 'custom' {
    if (!this.ps) { return 'normal'; }
    const d = detectHeadsetSensitivity(this.ps.hmd);
    return d === 'off' ? 'normal' : d;
  }

  setHeadsetSensitivity(level: HeadsetSensitivity | 'custom') {
    if (!this.ps || level === 'custom') { return; }
    applyHeadsetSensitivity(this.ps.hmd, level);
    this.afterBasicEdit();
  }

  // ---- controllers: steadiness and glitch rejection are independent controls (see smoothing-profiles.ts)

  private get controllerKeys(): DeviceKey[] { return ['leftController', 'rightController']; }

  /** Are the settings of both controllers shown as one? Only if they are linked AND currently show the same basic state. */
  get controllersShownTogether(): boolean {
    const ps = this.ps;
    if (!ps || !ps.linkControllers) { return false; }
    const l = controllerBasicState(ps.leftController), r = controllerBasicState(ps.rightController);
    return l.steadiness === r.steadiness && l.glitchRejection === r.glitchRejection;
  }

  /** The controllers that get their own row in the basic view. */
  controllerRows(): DeviceKey[] {
    return this.controllersShownTogether ? ['leftController'] : this.controllerKeys;
  }

  controllerTitle(dev: DeviceKey): string {
    if (this.controllersShownTogether) { return $localize`Controllers`; }
    return dev === 'leftController' ? $localize`Left controller` : $localize`Right controller`;
  }

  /** Linked controllers receive every basic edit individually (each keeps its own custom values); otherwise only the edited one. */
  private editTargets(dev: DeviceKey): DeviceKey[] {
    return this.ps?.linkControllers && dev !== 'hmd' ? this.controllerKeys : [dev];
  }

  controllerSteadiness(dev: DeviceKey): Steadiness | 'custom' {
    return this.ps ? controllerBasicState(this.ps[dev]).steadiness : 'medium';
  }

  controllerGlitchRejection(dev: DeviceKey): boolean {
    return !!this.ps && controllerBasicState(this.ps[dev]).glitchRejection;
  }

  setControllerSteadiness(dev: DeviceKey, level: Steadiness | 'custom') {
    if (!this.ps || level === 'custom') { return; }
    for (const t of this.editTargets(dev)) {
      setControllerSteadiness(this.ps[t], level, this.memoryFor(t));
    }
    this.afterBasicEdit();
  }

  setControllerGlitchRejection(dev: DeviceKey, on: boolean) {
    if (!this.ps) { return; }
    for (const t of this.editTargets(dev)) {
      setControllerGlitchRejection(this.ps[t], on, this.glitchFallback(t), this.memoryFor(t));
    }
    this.afterBasicEdit();
  }

  private memoryFor(dev: DeviceKey): GlitchMemory {
    return this.glitchMemory[dev] ??= {};
  }

  /** The strengths used when glitch rejection is switched on and nothing was remembered: the driver defaults, else the built-in ones. */
  private glitchFallback(dev: DeviceKey): GlitchStrengths {
    const d = this.defaults?.[dev];
    const pos = d && (d.outlierStrength ?? 0) > 0 ? d.outlierStrength : GlitchRejectionDefaults.outlierStrength;
    const rot = d && effectiveRotationStrength(d) > 0 ? effectiveRotationStrength(d) : GlitchRejectionDefaults.rotationOutlierStrength;
    return { outlierStrength: pos, rotationOutlierStrength: rot };
  }

  /** Things that are active but cannot be seen in the basic view. */
  controllerNotice(dev: DeviceKey): string | undefined {
    const c = this.ps?.[dev];
    if (c && c.enable !== false && (c.maxPredictionMs ?? 0) > 0) {
      return $localize`Tracking-loss prediction is on for this controller (set in Advanced settings).`;
    }
    return this.controllersShownTogether || !this.ps?.linkControllers ? undefined
      : $localize`The two controllers currently differ, so they are shown separately. A change made here is applied to both, each keeping its own other settings.`;
  }

  /** "Rejects position jumps above about 4.8 cm and rotation jumps above about 8°" for the given device. */
  thresholdHint(dev: DeviceKey): string {
    const c = this.ps?.[dev];
    if (!c || c.enable === false || (c.outlierStrength ?? 0) <= 0 && effectiveRotationStrength(c) <= 0) { return $localize`Spike rejection is off.`; }
    const rotStrength = effectiveRotationStrength(c);
    if ((c.outlierStrength ?? 0) <= 0) {
      const deg = rotationThresholdDeg(rotStrength).toFixed(0);
      return $localize`Rotation jumps above about ${deg}:deg:° are not accepted immediately. Position spike rejection is off.`;
    }
    const cm = positionThresholdCm(c.outlierStrength).toFixed(1);
    if (rotStrength <= 0) { return $localize`Position jumps above about ${cm}:cm: cm are not accepted immediately. Rotation spike rejection is off.`; }
    const deg = rotationThresholdDeg(rotStrength).toFixed(0);
    return $localize`Position jumps above about ${cm}:cm: cm and rotation jumps above about ${deg}:deg:° are not accepted immediately.`;
  }

  private afterBasicEdit() {
    if (!this.ps) { return; }
    this.ps.preset = detectProfile(this.ps);
    this.save();
  }

  // ------------------------------------------------------------------ advanced view

  readonly mainFields: FieldDef[] = [
    {
      key: 'positionMinCutoffHz', label: $localize`Position smoothing (minimum cutoff)`, unit: 'Hz', min: 0.1, max: 20, step: 0.1,
      tip: $localize`How strongly position jitter is removed while the device is still or moving slowly. LOWER = steadier but more perceived delay when moving slowly. HIGHER = more responsive but more visible jitter. Only used while "Smooth position" is on.`
    },
    {
      key: 'positionBeta', label: $localize`Position speed response (beta)`, unit: '', min: 0, max: 300, step: 1,
      tip: $localize`How quickly the smoothing relaxes once the device moves. HIGHER = fast movements stay crisp with almost no delay, but small jitter can return while moving. LOWER = smoother movement but more lag on fast moves.`
    },
    {
      key: 'rotationMinCutoffHz', label: $localize`Rotation smoothing (minimum cutoff)`, unit: 'Hz', min: 0.1, max: 30, step: 0.1,
      tip: $localize`Same as position smoothing, but for rotation. Lower values remove angular shake (important for aiming) but add rotational delay. Only used while "Smooth rotation" is on.`
    },
    {
      key: 'rotationBeta', label: $localize`Rotation speed response (beta)`, unit: '', min: 0, max: 50, step: 0.5,
      tip: $localize`How quickly rotation smoothing relaxes when the device turns. Higher keeps fast turns responsive.`
    },
    {
      key: 'outlierStrength', label: $localize`Position spike rejection strength`, unit: '', min: 0, max: 1, step: 0.05, strength: 'position',
      tip: $localize`Rejects position spikes, where the device jumps away for a moment and comes back. HIGHER = stricter. A jump larger than 30 cm × 0.1^strength (0.8 = 4.8 cm, 0.7 = 6 cm, 0.4 = 12 cm) is held back until it proves to be real. 0 turns it off. This works even when smoothing is off.`
    },
    {
      key: 'rotationOutlierStrength', label: $localize`Rotation spike rejection strength (−1 = same as position)`, unit: '', min: -1, max: 1, step: 0.05, strength: 'rotation',
      tip: $localize`Same for rotation: a jump larger than 40° × 0.1^strength (0.7 = 8°) is held back until it proves to be real. −1 uses the position setting, 0 turns it off.`
    },
    {
      key: 'maxPredictionMs', label: $localize`Tracking-loss prediction`, unit: 'ms', min: 0, max: 150, step: 5, controllerOnly: true,
      tip: $localize`When a controller briefly loses tracking, keep moving it along its last known motion for at most this long. 0 = off (recommended until it has been verified that the Dream Air reports tracking loss). After this time the controller is reported to SteamVR as not fully tracked.`
    },
    {
      key: 'reacquireBlendMs', label: $localize`Reacquisition blend`, unit: 'ms', min: 0, max: 500, step: 10, controllerOnly: true,
      tip: $localize`How long it takes to glide back to the real position after tracking returns or a genuine relocation. Larger jumps are never glided, they are adopted in one step. The headset never glides.`
    },
  ];

  readonly expertFields: FieldDef[] = [
    {
      key: 'derivativeCutoffHz', label: $localize`Speed estimator cutoff`, unit: 'Hz', min: 0.5, max: 20, step: 0.5,
      tip: $localize`Smoothing applied to the speed estimate that drives the adaptive filter. Lower = calmer adaptation but slower reaction to the start of a movement.`
    },
    {
      key: 'outlierPersistMs', label: $localize`Spike confirmation time`, unit: 'ms', min: 10, max: 400, step: 5,
      tip: $localize`A jump must stay in its new place at least this long before it is accepted as a real move. Longer rejects longer glitches but delays genuine relocations. Rejected spikes are logged with their duration in the diagnostics.`
    },
  ];

  getSections(): { key: DeviceKey, title: string, isController: boolean }[] {
    const linked = this.ps?.linkControllers ?? false;
    const list: { key: DeviceKey, title: string, isController: boolean }[] = [
      { key: 'hmd', title: $localize`Headset`, isController: false },
      { key: 'leftController', title: linked ? $localize`Controllers (left + right)` : $localize`Left controller`, isController: true },
    ];
    if (!linked) {
      list.push({ key: 'rightController', title: $localize`Right controller`, isController: true });
    }
    return list;
  }

  fieldsFor(isController: boolean, expert: boolean): FieldDef[] {
    const src = expert ? this.expertFields : this.mainFields;
    return src.filter(f => isController || !f.controllerOnly);
  }

  get(dev: DeviceKey, key: keyof PoseSmoothingDeviceConfig): any {
    return this.ps ? this.ps[dev][key] : undefined;
  }

  isDefault(dev: DeviceKey, key: keyof PoseSmoothingDeviceConfig): boolean {
    return !this.defaults || this.ps?.[dev][key] === this.defaults[dev][key];
  }

  set(dev: DeviceKey, key: keyof PoseSmoothingDeviceConfig, value: any) {
    if (!this.ps) { return; }
    const v = typeof value === 'string' ? parseFloat(value) : value;
    if (typeof v === 'number' && isNaN(v)) { return; }
    for (const t of this.editTargets(dev)) {
      (this.ps[t] as any)[key] = v;  // only this one value, on each linked controller
    }
    this.afterAdvancedEdit();
  }

  resetField(dev: DeviceKey, key: keyof PoseSmoothingDeviceConfig) {
    if (!this.ps || !this.defaults) { return; }
    for (const t of this.editTargets(dev)) {
      (this.ps[t] as any)[key] = this.defaults[t][key];
    }
    this.afterAdvancedEdit();
  }

  private afterAdvancedEdit() {
    if (!this.ps) { return; }
    this.ps.preset = detectProfile(this.ps);
    this.save();
  }

  onGlobalChange() { this.save(); }

  /** Turning "link" on is an explicit request to use the left controller's settings for both, so it copies them to the right controller. */
  onLinkChange() {
    if (this.ps?.linkControllers) {
      this.ps.rightController = deepCopy(this.ps.leftController);
      this.ps.preset = detectProfile(this.ps);
    }
    this.save();
  }

  // The diagnostics block may be missing when the driver is older than this GUI.
  private static readonly DiagFallback: PoseDiagnosticsConfig = { enable: true, maxEvents: 40, preMs: 400, postMs: 300 };

  getDiag(key: keyof PoseDiagnosticsConfig): any {
    return this.ps?.diagnostics?.[key] ?? SmoothingComponent.DiagFallback[key];
  }

  setDiag(key: keyof PoseDiagnosticsConfig, value: any) {
    if (!this.ps) { return; }
    const v = typeof value === 'string' ? parseFloat(value) : value;
    if (typeof v === 'number' && isNaN(v)) { return; }
    (this.ps.diagnostics ??= { ...SmoothingComponent.DiagFallback } as PoseDiagnosticsConfig)[key] = v as never;
    this.save();
  }

  isDiagDefault(key: keyof PoseDiagnosticsConfig): boolean {
    return !this.defaults?.diagnostics || this.getDiag(key) === this.defaults.diagnostics[key];
  }

  resetDiag(key: keyof PoseDiagnosticsConfig) {
    if (this.ps && this.defaults?.diagnostics) {
      (this.ps.diagnostics ??= { ...SmoothingComponent.DiagFallback } as PoseDiagnosticsConfig)[key] = this.defaults.diagnostics[key] as never;
      this.save();
    }
  }

  resetAll() {
    if (!this.ps || !this.defaults) { return; }
    const enable = this.ps.enable;  // keep the master switch where the user left it
    const reset = deepCopy(this.defaults) as PoseSmoothingConfig;
    reset.enable = enable;
    Object.assign(this.ps, reset);
    this.glitchMemory = {};
    this.save();
  }

  save() {
    if (this.root) {
      this.dss.save(this.root);
    }
  }
}

import { Component, effect, inject } from '@angular/core';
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
  ControllerLevel, HeadsetSensitivity, ProfileId, applyControllerLevel, applyHeadsetSensitivity, applyProfile, detectControllerLevel, detectHeadsetSensitivity,
  detectProfile, glitchRejectionEnabled, positionThresholdCm, rotationThresholdDeg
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
  root?: Settings;
  ps?: PoseSmoothingConfig;
  defaults?: PoseSmoothingConfig;

  constructor() {
    effect(() => {
      this.root = this.dss.values();
      this.ps = this.root?.poseSmoothing;
      this.defaults = this.dis.values()?.defaultSettings?.poseSmoothing;
    });
  }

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

  get controllerLevel(): ControllerLevel | 'custom' {
    return this.ps ? detectControllerLevel(this.ps.leftController) : 'medium';
  }

  setControllerLevel(level: ControllerLevel | 'custom') {
    if (!this.ps || level === 'custom') { return; }
    const keep = glitchRejectionEnabled(this.ps.leftController) || level === 'off';
    applyControllerLevel(this.ps.leftController, level, keep);
    applyControllerLevel(this.ps.rightController, level, keep);
    this.afterBasicEdit();
  }

  get controllerGlitchRejection(): boolean {
    return !!this.ps && glitchRejectionEnabled(this.ps.leftController);
  }

  setControllerGlitchRejection(on: boolean) {
    if (!this.ps) { return; }
    const level = detectControllerLevel(this.ps.leftController);
    const target: ControllerLevel = level === 'off' || level === 'custom' ? 'medium' : level;
    for (const c of [this.ps.leftController, this.ps.rightController]) {
      if (level === 'custom') {
        c.outlierStrength = on ? (this.defaults?.leftController.outlierStrength ?? 0.8) : 0;
        c.rotationOutlierStrength = on ? (this.defaults?.leftController.rotationOutlierStrength ?? 0.7) : 0;
      } else {
        applyControllerLevel(c, target, on);
      }
    }
    this.afterBasicEdit();
  }

  /** "Rejects position jumps above about 4.8 cm and rotation jumps above about 8°" for the given device. */
  thresholdHint(dev: DeviceKey): string {
    const c = this.ps?.[dev];
    if (!c || c.outlierStrength <= 0) { return $localize`Position spike rejection is off.`; }
    const cm = positionThresholdCm(c.outlierStrength).toFixed(1);
    const rotStrength = c.rotationOutlierStrength >= 0 ? c.rotationOutlierStrength : c.outlierStrength;
    if (rotStrength <= 0) { return $localize`Position jumps above about ${cm}:cm: cm are not accepted immediately. Rotation spike rejection is off.`; }
    const deg = rotationThresholdDeg(rotStrength).toFixed(0);
    return $localize`Position jumps above about ${cm}:cm: cm and rotation jumps above about ${deg}:deg:° are not accepted immediately.`;
  }

  private afterBasicEdit() {
    if (!this.ps) { return; }
    this.ps.preset = detectProfile(this.ps);
    if (this.ps.linkControllers) {
      this.ps.rightController = deepCopy(this.ps.leftController);
    }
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
    (this.ps[dev] as any)[key] = v;
    this.afterAdvancedEdit(dev);
  }

  resetField(dev: DeviceKey, key: keyof PoseSmoothingDeviceConfig) {
    if (!this.ps || !this.defaults) { return; }
    (this.ps[dev] as any)[key] = this.defaults[dev][key];
    this.afterAdvancedEdit(dev);
  }

  private afterAdvancedEdit(dev: DeviceKey) {
    if (!this.ps) { return; }
    if (this.ps.linkControllers && dev === 'leftController') {
      this.ps.rightController = deepCopy(this.ps.leftController);
    }
    this.ps.preset = detectProfile(this.ps);
    this.save();
  }

  onGlobalChange() { this.save(); }

  onLinkChange() {
    if (this.ps?.linkControllers) {
      this.ps.rightController = deepCopy(this.ps.leftController);
    }
    this.save();
  }

  getDiag(key: keyof PoseDiagnosticsConfig): any {
    return this.ps ? this.ps.diagnostics[key] : undefined;
  }

  setDiag(key: keyof PoseDiagnosticsConfig, value: any) {
    if (!this.ps) { return; }
    const v = typeof value === 'string' ? parseFloat(value) : value;
    if (typeof v === 'number' && isNaN(v)) { return; }
    (this.ps.diagnostics as any)[key] = v;
    this.save();
  }

  isDiagDefault(key: keyof PoseDiagnosticsConfig): boolean {
    return !this.defaults || this.ps?.diagnostics[key] === this.defaults.diagnostics[key];
  }

  resetDiag(key: keyof PoseDiagnosticsConfig) {
    if (this.ps && this.defaults) {
      (this.ps.diagnostics as any)[key] = this.defaults.diagnostics[key];
      this.save();
    }
  }

  resetAll() {
    if (!this.ps || !this.defaults) { return; }
    const enable = this.ps.enable;  // keep the master switch where the user left it
    const reset = deepCopy(this.defaults) as PoseSmoothingConfig;
    reset.enable = enable;
    Object.assign(this.ps, reset);
    this.save();
  }

  save() {
    if (this.root) {
      this.dss.save(this.root);
    }
  }
}

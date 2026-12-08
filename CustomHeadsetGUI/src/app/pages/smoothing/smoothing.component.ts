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
import { PoseSmoothingConfig, PoseSmoothingDeviceConfig, PoseSmoothingPreset, Settings } from '../../services/JsonFileDefines';
import { FieldTipComponent } from '../../utilities/field-tip/field-tip.component';
import { ResetButtonComponent } from '../../utilities/reset-button/reset-button.component';
import { deepCopy } from '../../helpers';
import { SystemReadyComponent } from '../../utilities/system-ready/system-ready.component';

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
  advanced?: boolean,
  controllerOnly?: boolean,
};

type PresetValues = { hmd: Partial<PoseSmoothingDeviceConfig>, controller: Partial<PoseSmoothingDeviceConfig> };

/**
 * Preset values. "light" equals the driver defaults. These numbers are the ones evaluated in Tests/PoseStabilizerTests.cpp
 * (see Docs/PoseSmoothing.md for the measured jitter/latency of each preset).
 */
export const SmoothingPresets: Record<Exclude<PoseSmoothingPreset, 'off' | 'custom'>, PresetValues> = {
  light: {
    hmd: { positionMinCutoffHz: 4.0, positionBeta: 100, rotationMinCutoffHz: 6.0, rotationBeta: 8, outlierStrength: 0.4, outlierPersistMs: 50, reacquireBlendMs: 100 },
    controller: { positionMinCutoffHz: 2.5, positionBeta: 60, rotationMinCutoffHz: 3.0, rotationBeta: 6, outlierStrength: 0.5, outlierPersistMs: 50, maxPredictionMs: 0, reacquireBlendMs: 100 },
  },
  balanced: {
    hmd: { positionMinCutoffHz: 3.0, positionBeta: 100, rotationMinCutoffHz: 4.0, rotationBeta: 6, outlierStrength: 0.5, outlierPersistMs: 40, reacquireBlendMs: 100 },
    controller: { positionMinCutoffHz: 1.2, positionBeta: 40, rotationMinCutoffHz: 1.5, rotationBeta: 4, outlierStrength: 0.6, outlierPersistMs: 50, maxPredictionMs: 40, reacquireBlendMs: 100 },
  },
  strong: {
    hmd: { positionMinCutoffHz: 2.0, positionBeta: 80, rotationMinCutoffHz: 2.5, rotationBeta: 5, outlierStrength: 0.6, outlierPersistMs: 40, reacquireBlendMs: 150 },
    controller: { positionMinCutoffHz: 0.8, positionBeta: 30, rotationMinCutoffHz: 1.0, rotationBeta: 3, outlierStrength: 0.7, outlierPersistMs: 60, maxPredictionMs: 60, reacquireBlendMs: 150 },
  },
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

  readonly presetLabels = {
    off: $localize`Off`,
    light: $localize`Light`,
    balanced: $localize`Balanced`,
    strong: $localize`Strong`,
    custom: $localize`Custom`,
  };

  readonly mainFields: FieldDef[] = [
    {
      key: 'positionMinCutoffHz', label: $localize`Position smoothing (minimum cutoff)`, unit: 'Hz', min: 0.1, max: 20, step: 0.1,
      tip: $localize`How strongly position jitter is removed while the device is still or moving slowly. LOWER = steadier but more perceived delay when moving slowly. HIGHER = more responsive but more visible jitter.`
    },
    {
      key: 'positionBeta', label: $localize`Position speed response (beta)`, unit: '', min: 0, max: 300, step: 1,
      tip: $localize`How quickly the smoothing relaxes once the device moves. HIGHER = fast movements stay crisp with almost no delay, but small jitter can return while moving. LOWER = smoother movement but more lag on fast moves.`
    },
    {
      key: 'rotationMinCutoffHz', label: $localize`Rotation smoothing (minimum cutoff)`, unit: 'Hz', min: 0.1, max: 30, step: 0.1,
      tip: $localize`Same as position smoothing, but for rotation. Lower values remove angular shake (important for aiming) but add rotational delay. Keep this high for the headset.`
    },
    {
      key: 'rotationBeta', label: $localize`Rotation speed response (beta)`, unit: '', min: 0, max: 50, step: 0.5,
      tip: $localize`How quickly rotation smoothing relaxes when the device turns. Higher keeps fast turns responsive.`
    },
    {
      key: 'outlierStrength', label: $localize`Outlier rejection strength`, unit: '', min: 0, max: 1, step: 0.05,
      tip: $localize`Rejects tracking spikes, where the device jumps away for a moment and comes back. HIGHER = stricter (small spikes are caught, but a genuine very sudden move is held back for a few milliseconds). 0 turns outlier rejection off.`
    },
    {
      key: 'maxPredictionMs', label: $localize`Tracking-loss prediction`, unit: 'ms', min: 0, max: 150, step: 5, controllerOnly: true,
      tip: $localize`When a controller briefly loses tracking (for example while aiming down sights), keep moving it along its last known motion for at most this long. 0 = off. After this time the controller is reported to SteamVR as not fully tracked.`
    },
    {
      key: 'reacquireBlendMs', label: $localize`Reacquisition blend`, unit: 'ms', min: 0, max: 500, step: 10,
      tip: $localize`How long it takes to glide back to the real position after tracking returns or a genuine relocation. Longer = less visible jump, but the virtual device lags the real one for longer.`
    },
  ];

  readonly advancedFields: FieldDef[] = [
    {
      key: 'derivativeCutoffHz', label: $localize`Speed estimator cutoff`, unit: 'Hz', min: 0.5, max: 20, step: 0.5, advanced: true,
      tip: $localize`Smoothing applied to the speed estimate that drives the adaptive filter. Lower = calmer adaptation but slower reaction to the start of a movement.`
    },
    {
      key: 'outlierPersistMs', label: $localize`Outlier confirmation time`, unit: 'ms', min: 10, max: 300, step: 5, advanced: true,
      tip: $localize`An apparent jump must stay in its new place at least this long before it is accepted as a real move. Shorter accepts real relocations faster but lets longer glitches through.`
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

  fieldsFor(isController: boolean, advanced: boolean): FieldDef[] {
    const src = advanced ? this.advancedFields : this.mainFields;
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
    this.afterEdit(dev);
  }

  resetField(dev: DeviceKey, key: keyof PoseSmoothingDeviceConfig) {
    if (!this.ps || !this.defaults) { return; }
    (this.ps[dev] as any)[key] = this.defaults[dev][key];
    this.afterEdit(dev);
  }

  private afterEdit(dev: DeviceKey) {
    if (!this.ps) { return; }
    if (this.ps.linkControllers && dev === 'leftController') {
      this.ps.rightController = deepCopy(this.ps.leftController);
    }
    this.ps.preset = 'custom';
    this.save();
  }

  /** Global switches that don't change the numeric tuning. */
  onGlobalChange() {
    this.save();
  }

  onLinkChange() {
    if (this.ps?.linkControllers) {
      this.ps.rightController = deepCopy(this.ps.leftController);
    }
    this.save();
  }

  onIntensityChange() {
    this.save();
  }

  applyPreset(preset: PoseSmoothingPreset) {
    if (!this.ps) { return; }
    if (preset === 'off') {
      this.ps.enable = false;
      this.ps.preset = 'off';
      this.save();
      return;
    }
    if (preset === 'custom') {
      this.ps.preset = 'custom';
      this.save();
      return;
    }
    const values = SmoothingPresets[preset];
    Object.assign(this.ps.hmd, values.hmd);
    Object.assign(this.ps.leftController, values.controller);
    Object.assign(this.ps.rightController, values.controller);
    this.ps.preset = preset;
    this.ps.enable = true;
    this.save();
  }

  resetAll() {
    if (!this.ps || !this.defaults) { return; }
    // keep the master switch where the user left it, restore everything else
    const enable = this.ps.enable;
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

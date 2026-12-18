import { deepCopy } from '../helpers';

export type SettingsSaveSnapshot<T> = {
  stateValue: T;
  persistedValue: unknown;
};

export function prepareSettingsSave<T>(
  values: T,
  defaults: Partial<T> | undefined,
  normalize: (value: unknown) => unknown,
  includeDefaults: boolean
): SettingsSaveSnapshot<T> {
  const normalized = normalize(values) as T;
  const serialized = includeDefaults ? normalized : deepCopy(normalized, defaults ?? {});
  const persistedValue = normalize(serialized);
  return {
    stateValue: Object.assign({}, normalized as T),
    persistedValue
  };
}
import { build } from 'esbuild';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(here, '..');
const out = path.join(here, '.build');
fs.rmSync(out, { recursive: true, force: true });
fs.mkdirSync(out, { recursive: true });

const STUBBED = [/^@angular\/(material|forms|common)(\/|$)/, /^@tauri-apps\//, /(^|\/)(driver-setting|driver-info)\.service$/, /(^|\/)(field-tip|reset-button|system-ready)\.component$/];
const sources = [
  path.join(root, 'src/app/pages/smoothing/smoothing.component.ts'),
  path.join(root, 'src/app/helpers.ts'),
  path.join(out, 'component-entry.ts'),
];

const stubPlugin = {
  name: 'stubs',
  setup(b) {
    b.onResolve({ filter: /.*/ }, args => {
      if (args.kind === 'entry-point' || !STUBBED.some(r => r.test(args.path))) { return null; }
      const key = /^[./]/.test(args.path) ? args.path.split('/').pop() : args.path;
      return { path: key, namespace: 'stub' };
    });
    b.onLoad({ filter: /.*/, namespace: 'stub' }, args => {
      const names = new Set();
      for (const file of sources) {
        const source = fs.readFileSync(file, 'utf8');
        for (const match of source.matchAll(/import\s*\{([^}]+)\}\s*from\s*['"]([^'"]+)['"]/g)) {
          const key = /^[./]/.test(match[2]) ? match[2].split('/').pop() : match[2];
          if (key === args.path) match[1].split(',').map(name => name.trim().split(/\s+as\s+/)[0]).filter(Boolean).forEach(name => names.add(name));
        }
      }
      return { contents: [...names].map(name => `export const ${name} = class ${name} {};`).join('\n') || 'export {};', loader: 'js' };
    });
  },
};

const common = { bundle: true, format: 'esm', platform: 'node', target: 'es2022', tsconfig: path.join(root, 'tsconfig.json'), logLevel: 'warning' };
await build({ ...common, entryPoints: [path.join(root, 'src/app/pages/smoothing/smoothing-profiles.ts')], outfile: path.join(out, 'profiles.mjs') });
await build({ ...common, entryPoints: [path.join(root, 'src/app/services/settings-save.ts')], outfile: path.join(out, 'settings-save.mjs') });

const entry = path.join(out, 'component-entry.ts');
const relativeImport = target => path.relative(path.dirname(entry), target).replace(/\\/g, '/');
fs.writeFileSync(entry, `
export { SmoothingComponent } from '${path.join(root, 'src/app/pages/smoothing/smoothing.component').replace(/\\/g, '/')}';
import { DriverSettingService } from '${relativeImport(path.join(root, 'src/app/services/driver-setting.service'))}';
import { DriverInfoService } from '${relativeImport(path.join(root, 'src/app/services/driver-info.service'))}';
export { DriverSettingService, DriverInfoService };
`);
await build({ ...common, entryPoints: [entry], outfile: path.join(out, 'component.mjs'), plugins: [stubPlugin], external: ['@angular/core', '@angular/localize/init'] });
console.log('test bundles built in', out);
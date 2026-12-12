// Builds the code under test for Node:
//   .build/profiles.mjs   the plain logic module (smoothing-profiles.ts)
//   .build/component.mjs  the REAL SmoothingComponent class, bundled with esbuild. Only things that cannot run outside a browser/Tauri
//                         are replaced by stubs: Angular Material / forms / common, the Tauri plugins, the two services (their tokens are
//                         re-exported so a test can provide fakes) and the three small UI sub-components used by the template.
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

// every source file that may import a stubbed module (names are collected from all of them)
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
      // one stub per module, however it was imported (relative or absolute path)
      const key = /^[./]/.test(args.path) ? args.path.split('/').pop() : args.path;
      return { path: key, namespace: 'stub', pluginData: { importers: [args.importer], spec: args.path } };
    });
    b.onLoad({ filter: /.*/, namespace: 'stub' }, args => {
      // export every name the importer takes from this module as an empty class
      const names = new Set();
      for (const f of sources) {
        const src = fs.readFileSync(f, 'utf8');
        for (const m of src.matchAll(/import\s*\{([^}]+)\}\s*from\s*['"]([^'"]+)['"]/g)) {
          const key = /^[./]/.test(m[2]) ? m[2].split('/').pop() : m[2];
          if (key === args.path) { m[1].split(',').map(s => s.trim().split(/\s+as\s+/)[0]).filter(Boolean).forEach(n => names.add(n)); }
        }
      }
      return { contents: [...names].map(n => `export const ${n} = class ${n} {};`).join('\n') || 'export {};', loader: 'js' };
    });
  },
};

const common = { bundle: true, format: 'esm', platform: 'node', target: 'es2022', tsconfig: path.join(root, 'tsconfig.json'), logLevel: 'warning' };

await build({ ...common, entryPoints: [path.join(root, 'src/app/pages/smoothing/smoothing-profiles.ts')], outfile: path.join(out, 'profiles.mjs') });

const entry = path.join(out, 'component-entry.ts');

const relativeImport = target =>
  path.relative(path.dirname(entry), target).replace(/\\/g, '/');

fs.writeFileSync(entry, `
export { SmoothingComponent } from '${path.join(root, 'src/app/pages/smoothing/smoothing.component').replace(/\\/g, '/')}';

import { DriverSettingService } from '${relativeImport(path.join(root, 'src/app/services/driver-setting.service'))}';
import { DriverInfoService } from '${relativeImport(path.join(root, 'src/app/services/driver-info.service'))}';

export { DriverSettingService, DriverInfoService };
`);
await build({ ...common, entryPoints: [entry], outfile: path.join(out, 'component.mjs'), plugins: [stubPlugin], external: ['@angular/core', '@angular/localize/init'] });
console.log('test bundles built in', out);

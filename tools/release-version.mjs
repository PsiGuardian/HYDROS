import {readFileSync,writeFileSync} from 'node:fs';
const pkg=JSON.parse(readFileSync(new URL('../package.json',import.meta.url),'utf8'));
if(!/^\d+\.\d+\.\d+$/.test(pkg.version))throw Error('invalid release version');
const url=new URL('../release.js',import.meta.url);
const expected='// Generated from package.json by tools/release-version.mjs; do not edit.\nexport const RELEASE_VERSION='+JSON.stringify(pkg.version)+';\n';
if(process.argv.includes('--check')){if(readFileSync(url,'utf8')!==expected)throw Error('release version drift');}else writeFileSync(url,expected);

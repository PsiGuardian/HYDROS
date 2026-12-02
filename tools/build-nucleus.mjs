import {spawnSync} from 'node:child_process';
import {mkdirSync,readFileSync,writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {fileURLToPath} from 'node:url';
const root=fileURLToPath(new URL('../',import.meta.url));
const dir=new URL('../.nucleus-build/',import.meta.url);mkdirSync(dir,{recursive:true});
const compiler=process.env.CLANG||'clang',manifest={compiler,flags:['--target=wasm32','-O3','-ffp-contract=off','-fno-builtin','-nostdlib','-Wl,--no-entry','-Wl,--export=__heap_base','-Wl,--strip-all'],outputs:[]};
for(const [name,extra] of [['scalar',[]],['simd',['-DSIMD','-msimd128']],['shared',['-DSIMD','-msimd128','-matomics','-mbulk-memory','-Wl,--import-memory','-Wl,--shared-memory','-Wl,--max-memory=67108864','-Wl,--export=__stack_pointer']]]){
 const output='.nucleus-build/'+name+'.wasm',r=spawnSync(compiler,[...manifest.flags,...extra,'-o',output,'native/nucleus.c'],{cwd:root,stdio:'inherit'});
 if(r.status!==0)throw Error('nucleus build failed: '+name);
 const bytes=readFileSync(new URL(name+'.wasm',dir));new WebAssembly.Module(bytes);
 manifest.outputs.push({name,extraFlags:extra,bytes:bytes.length,sha256:createHash('sha256').update(bytes).digest('hex')});
}
writeFileSync(new URL('manifest.json',dir),JSON.stringify(manifest,null,2)+'\n');console.log(JSON.stringify(manifest));

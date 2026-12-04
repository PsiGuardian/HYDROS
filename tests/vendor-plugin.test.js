import test from 'node:test';
import assert from 'node:assert/strict';
import {mkdtemp,mkdir,copyFile,writeFile,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join,dirname} from 'node:path';
import {pathToFileURL,fileURLToPath} from 'node:url';
import {manifest} from '../plugin.js';
const root=fileURLToPath(new URL('../',import.meta.url));
test('vendor ABI: isolated profile loads only declared dependencies',async()=>{
 const dir=await mkdtemp(join(tmpdir(),'arkhe-plugin-'));
 try{
  await writeFile(join(dir,'package.json'),JSON.stringify({type:'module'}));
  for(const file of manifest.vendorFiles){const dest=join(dir,file);await mkdir(dirname(dest),{recursive:true});await copyFile(join(root,file),dest);}
  const plugin=await import(pathToFileURL(join(dir,'plugin.js')).href);
  assert.equal(plugin.manifest.abi,1);assert.equal(plugin.manifest.framework,"HYDROS");
  assert.ok(Object.isFrozen(plugin.manifest.capabilities));assert.ok(plugin.listModules().length>=1);
  assert.equal(new Set(plugin.listCapabilities().map(c=>c.id)).size,plugin.listCapabilities().length);
  for(const row of plugin.listCapabilities()){
    assert.ok(plugin.manifest.vendorFiles.includes(row.module));
    assert.ok(row.dependencies.every(p=>plugin.manifest.vendorFiles.includes(p)));
    const fn=await plugin.loadCapability(row.id);assert.equal(typeof fn,'function');assert.equal(fn,await plugin.loadCapability(row.id));
  }
  await assert.rejects(plugin.loadCapability('constructor'),RangeError);
  const dot=await plugin.loadCapability('numeric-kernel.scalarDot3');assert.equal(dot([1,2,3],[4,5,6]),32);
 }finally{await rm(dir,{recursive:true,force:true});}
});

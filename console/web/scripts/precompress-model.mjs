import { randomUUID } from 'node:crypto';
import { createReadStream, createWriteStream } from 'node:fs';
import { readFile, rename, rm, stat } from 'node:fs/promises';
import { pipeline } from 'node:stream/promises';
import { createGzip } from 'node:zlib';

// 构建时只压缩当前模型，避免设备在请求期间压缩或为旧模型生成副本。
async function precompressModel() {
  const directory = new URL('../build/assets/imu-viewer-resources/', import.meta.url);
  const { model } = JSON.parse(await readFile(new URL('attitude-model.json', directory), 'utf8'));
  if (typeof model !== 'string' || !/^[\w.-]+\.glb$/.test(model)) {
    throw new Error('模型配置必须引用同目录的 GLB 文件');
  }
  const source = new URL(model, directory);
  const compressed = new URL(model + '.gz', directory);
  const temporary = new URL('.' + model + '.' + randomUUID() + '.tmp', directory);
  try {
    await pipeline(createReadStream(source), createGzip({ level: 4 }), createWriteStream(temporary, { flags: 'wx' }));
    await rename(temporary, compressed);
  } finally {
    await rm(temporary, { force: true });
  }
  console.log('模型预压缩', model, (await stat(source)).size, '→', (await stat(compressed)).size, '字节');
}

await precompressModel();

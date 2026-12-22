import { openModelCache, readCachedModel, writeCachedModel } from './model-cache.js';

// 3D model configuration.
export const modelConfigUrl = '/assets/imu-viewer-resources/attitude-model.json?v=2e7500eca3321c0b';

const modelDirectory = '/assets/imu-viewer-resources/';

// 传输结束前最多显示 99%，总大小未知时保留不带百分比的提示。
function downloadPercent(loaded, total) {
  if (!Number.isSafeInteger(total) || total <= 0 || loaded > total) return null;
  return Math.min(99, Math.floor(100 * loaded / total));
}

// 必须在解压前统计流量，才能与压缩文件的 Content-Length 使用同一单位。
function trackCompressedDownload(response, onProgress) {
  const encoding = response.headers.get('Content-Encoding');
  const total = !encoding || encoding === 'identity' ? Number(response.headers.get('Content-Length')) : 0;
  let loaded = 0;
  onProgress('download', downloadPercent(loaded, total));
  const meter = new TransformStream({
    transform(chunk, controller) {
      loaded += chunk.byteLength;
      onProgress('download', downloadPercent(loaded, total));
      controller.enqueue(chunk);
    },
    flush() {
      onProgress('parse');
    },
  });
  return response.body.pipeThrough(meter);
}

// 本地与网络共用解压和解析路径，保留 GLTFLoader 的资源路径处理。
async function parseCompressedModel(loader, compressed) {
  const stream = compressed.pipeThrough(new DecompressionStream('gzip'));
  const data = await new Response(stream).arrayBuffer();
  return loader.parseAsync(data, modelDirectory);
}

// 缓存复用只适用于带内容哈希的 URL，解压或解析失败时从网络恢复。
async function loadCompressedModel(loader, url, onProgress) {
  const cache = /-[0-9a-f]{12,64}\.glb\.gz$/i.test(url) ? await openModelCache() : null;
  try {
    const cached = cache && await readCachedModel(cache, url);
    if (cached) {
      onProgress('cache');
      try {
        return await parseCompressedModel(loader, cached.stream());
      } catch (error) {
        console.warn('本地模型缓存读取失败，重新下载模型', error);
      }
    }
    onProgress('download');
    const response = await fetch(url);
    if (!response.ok || !response.body) return null;
    const compressed = trackCompressedDownload(response, onProgress);
    if (!cache) return await parseCompressedModel(loader, compressed);

    // 一次下载供解析和缓存共用，解析成功后才保存压缩文件。
    const [forParser, forCache] = compressed.tee();
    const blob = new Response(forCache).blob().catch(() => null);
    const model = await parseCompressedModel(loader, forParser);
    const payload = await blob;
    if (payload?.size) await writeCachedModel(cache, url, payload);
    return model;
  } finally {
    cache?.close();
  }
}

// 压缩模型不可用时，沿用原始 GLB 的兼容加载路径。
export async function loadModelAsset(loader, model, onProgress = () => {}) {
  const url = modelDirectory + model;
  if (typeof DecompressionStream === 'function' && /\.glb$/i.test(model)) {
    try {
      const compressed = await loadCompressedModel(loader, url + '.gz', onProgress);
      if (compressed) return compressed;
    } catch (error) {
      console.warn('压缩模型读取失败，尝试原始模型', error);
    }
  }
  onProgress('download');
  return loader.loadAsync(url, ({ loaded, total, lengthComputable }) => {
    if (lengthComputable && total > 0 && loaded === total) onProgress('parse');
    else onProgress('download', lengthComputable ? downloadPercent(loaded, total) : null);
  });
}
export const wingModelConfigUrl = modelConfigUrl;

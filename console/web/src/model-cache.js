const storeName = 'models';
const modelKey = 'active';

// 存储受限或升级被其他标签页阻塞时，直接使用网络加载。
export async function openModelCache() {
  try {
    return await new Promise((resolve, reject) => {
      const request = globalThis.indexedDB.open('wonderduck-studio-model-cache', 1);
      let blocked = false;
      request.onupgradeneeded = () => request.result.createObjectStore(storeName);
      request.onsuccess = () => {
        const db = request.result;
        db.onversionchange = () => db.close();
        if (blocked) db.close();
        else resolve(db);
      };
      request.onerror = () => reject(request.error);
      request.onblocked = () => { blocked = true; reject(new Error('模型缓存暂不可用')); };
    });
  } catch {
    return null;
  }
}

// 等待事务成功提交，配额不足或其他存储错误也不影响加载模型。
async function access(db, mode, execute) {
  try {
    return await new Promise((resolve, reject) => {
      const transaction = db.transaction(storeName, mode);
      transaction.onabort = () => reject(transaction.error);
      const request = execute(transaction.objectStore(storeName));
      transaction.oncomplete = () => resolve(request.result);
    });
  } catch {
    return undefined;
  }
}

// 使用带内容哈希的 URL 核对版本，避免新配置读取旧模型。
export async function readCachedModel(db, url) {
  const record = await access(db, 'readonly', store => store.get(modelKey));
  return record?.url === url && record.blob instanceof Blob && record.blob.size > 0 ? record.blob : null;
}

// 只保留最近成功解析的一个版本，换模时以单次事务替换旧记录。
export async function writeCachedModel(db, url, blob) {
  await access(db, 'readwrite', store => store.put({ url, blob }, modelKey));
}

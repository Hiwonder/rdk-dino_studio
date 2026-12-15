// Renders structured hardware & runtime fault diagnostics in a clean top floating banner.
// Keeps the original sidebar connection indicator untouched; clicking it toggles the banner when faults exist.
export function createDiagnosticsPanel($) {
  let dismissedSignature = '';
  let lastSignature = '';

  const deviceConnection = $('device-connection');
  const banner = $('diagnostic-banner');
  const closeBtn = $('diagnostic-banner-close');
  const heading = $('diagnostic-banner-heading');
  const list = $('diagnostic-banner-list');

  if (closeBtn) {
    closeBtn.addEventListener('click', () => {
      dismissedSignature = lastSignature;
      if (banner) banner.hidden = true;
    });
  }
  if (deviceConnection) {
    deviceConnection.addEventListener('click', () => {
      if (!banner || !lastSignature) return;
      if (banner.hidden) {
        dismissedSignature = '';
        banner.hidden = false;
      } else {
        dismissedSignature = lastSignature;
        banner.hidden = true;
      }
    });
  }

  function render(diagnostics, connectionError = '') {
    const items = [];
    if (connectionError) {
      items.push({
        level: 'error',
        module: 'connection',
        title: '与设备控制台连接中断',
        detail: connectionError,
        hint: '请检查电脑与设备之间的 Wi-Fi/网络连接，或确认设备是否已通电启动',
      });
    } else if (Array.isArray(diagnostics?.items) && diagnostics.items.length) {
      items.push(...diagnostics.items);
    }

    if (!items.length) {
      lastSignature = '';
      dismissedSignature = '';
      if (banner) banner.hidden = true;
      return;
    }

    const signature = items.map(i => `${i.level}|${i.module}|${i.title}|${i.detail}`).join('\n');
    const hasError = items.some(i => i.level === 'error');

    if (signature !== lastSignature) {
      lastSignature = signature;
      if (banner && heading && list) {
        banner.classList.toggle('warn', !hasError);
        heading.textContent = hasError
          ? `设备异常诊断（${items.length} 项）`
          : `设备状态提示（${items.length} 项）`;
        list.replaceChildren(...items.map(item => {
          const li = document.createElement('li');
          li.className = `diag-item${item.level === 'warn' ? ' warn' : ''}`;
          const t = document.createElement('div');
          t.className = 'diag-item-title';
          t.textContent = item.title || '异常';
          li.appendChild(t);
          if (item.detail) {
            const d = document.createElement('div');
            d.className = 'diag-item-detail';
            d.textContent = item.detail;
            li.appendChild(d);
          }
          if (item.hint) {
            const h = document.createElement('div');
            h.className = 'diag-item-hint';
            h.textContent = `排查建议：${item.hint}`;
            li.appendChild(h);
          }
          return li;
        }));
      }
    }

    if (banner) banner.hidden = (dismissedSignature === signature);
  }

  return { render };
}

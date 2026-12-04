'use strict';
(() => {
  const qs = selector => document.querySelector(selector);
  const image = qs('#yolo-robot-frame');
  const colors = ['#78c83c', '#f0b35e', '#6bb8f4'];
  let socket = null;
  let previousFrame = 0;

  function message(text, error = false) {
    const item = qs('#yolo-source-status');
    item.textContent = text;
    item.style.color = error ? '#efa0a7' : '';
  }

  function renderClasses(names) {
    const classes = qs('#yolo-classes');
    classes.replaceChildren();
    for (const [index, name] of (names || []).entries()) {
      const chip = document.createElement('span');
      chip.className = 'yolo-class';
      chip.textContent = `${index} · ${name}`;
      classes.append(chip);
    }
    const qrChip = document.createElement('span');
    qrChip.className = 'yolo-class';
    qrChip.textContent = 'QR · текст и рамка';
    classes.append(qrChip);
  }

  function showStatus(status) {
    qs('#yolo-model-path').value = status.model_path || qs('#yolo-model-path').value;
    qs('#yolo-objects-model-path').value = status.objects_model_path || qs('#yolo-objects-model-path').value;
    qs('#yolo-preview-state').textContent = status.ready ? 'YOLO работает на Orin' :
      (status.running ? 'YOLO запущен на Orin' : 'Ожидаем Orin');
    qs('#yolo-config-info').textContent = status.error ||
      (status.running ? `Люди: ${status.model_path} · Объекты: ${status.objects_model_path || 'отключены'}` :
        'Модели и ROS-пакет vision должны быть установлены на Orin.');
    qs('#yolo-config-info').style.color = status.error ? '#efa0a7' : '';
    renderClasses(status.names);
    if (status.running && !socket) startStream();
  }

  function closeStream() {
    if (socket) socket.close();
    socket = null;
    image.hidden = true;
    image.removeAttribute('src');
    qs('#yolo-empty').hidden = false;
    qs('#yolo-start').disabled = false;
    qs('#yolo-stop').disabled = true;
    previousFrame = 0;
  }

  function startStream() {
    closeStream();
    const scheme = location.protocol === 'https:' ? 'wss:' : 'ws:';
    const ws = new WebSocket(`${scheme}//${location.host}/ws/yolo/preview`);
    socket = ws;
    qs('#yolo-start').disabled = true;
    qs('#yolo-stop').disabled = false;
    message('Ожидаем сжатое видео с Orin и D435…');
    ws.onmessage = event => {
      if (socket !== ws) return;
      const result = JSON.parse(event.data);
      if (result.names) renderClasses(result.names);
      image.src = `data:image/jpeg;base64,${result.jpeg}`;
      image.hidden = false;
      qs('#yolo-empty').hidden = true;
      const now = performance.now();
      const fps = previousFrame ? Math.round(1000 / Math.max(1, now - previousFrame)) : 0;
      previousFrame = now;
      const count = Array.isArray(result.detections) ? result.detections.length + (result.qr ? 1 : 0) : '—';
      qs('#yolo-metrics').textContent = `${fps} FPS · ${result.inference_ms || '—'} мс · ${count} объектов`;
      const list = qs('#yolo-detections');
      list.replaceChildren();
      for (const detection of (result.detections || [])) {
        const chip = document.createElement('span');
        chip.className = 'yolo-detection';
        const swatch = document.createElement('span');
        swatch.className = 'yolo-swatch';
        swatch.style.background = colors[detection.class_id % colors.length];
        chip.append(swatch, `${detection.label} ${Math.round(detection.confidence * 100)}%`);
        list.append(chip);
      }
      if (result.qr) {
        const chip = document.createElement('span');
        chip.className = 'yolo-detection';
        const swatch = document.createElement('span');
        swatch.className = 'yolo-swatch';
        swatch.style.background = '#00c853';
        chip.append(swatch, `QR · ${result.qr.text}`);
        list.append(chip);
      }
      if (!list.childElementCount) list.textContent = count === '—' ? 'Обнаружения в этом потоке не передаются.' : 'Объектов нет.';
      message(result.error || (result.ready ? 'YOLO · Orin · D435' : 'Видео есть, модель на Orin не готова'), Boolean(result.error));
      qs('#yolo-preview-state').textContent = result.ready ? 'YOLO работает на Orin' : 'Модель не готова';
    };
    ws.onerror = () => message('Ошибка видеоканала с Orin', true);
    ws.onclose = () => {
      if (socket === ws) {
        socket = null;
        qs('#yolo-start').disabled = false;
        qs('#yolo-stop').disabled = true;
        message('Поток с Orin прерван', true);
      }
    };
  }

  async function launch() {
    const button = qs('#yolo-load-model');
    button.disabled = true;
    message('Запускаем YOLO на Orin…');
    try {
      const response = await fetch('/api/yolo/preview', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({model_path: qs('#yolo-model-path').value.trim(),
          objects_model_path: qs('#yolo-objects-model-path').value.trim()}),
      });
      if (!response.ok) throw new Error(await response.text());
      const result = await response.json();
      qs('#yolo-config-info').textContent = `Люди: ${result.model_path} · Объекты: ${result.objects_model_path || 'отключены'}`;
      startStream();
    } catch (error) { message(error.message, true); }
    finally { button.disabled = false; }
  }

  async function stop() {
    closeStream();
    try {
      const response = await fetch('/api/yolo/preview/stop', {method: 'POST'});
      if (!response.ok) throw new Error(await response.text());
      message('YOLO на Orin остановлен');
      qs('#yolo-preview-state').textContent = 'Остановлен';
    } catch (error) { message(error.message, true); }
  }

  qs('#yolo-load-model').addEventListener('click', launch);
  qs('#yolo-start').addEventListener('click', startStream);
  qs('#yolo-stop').addEventListener('click', stop);
  fetch('/api/yolo/preview').then(response => response.json()).then(showStatus)
    .catch(error => message(error.message, true));
})();

'use strict';
(() => {
  const qs = selector => document.querySelector(selector);
  const stage = qs('#yolo-stage');
  const video = qs('#yolo-video');
  const robotImage = qs('#yolo-robot-frame');
  const overlay = qs('#yolo-overlay');
  const ctx = overlay.getContext('2d');
  const capture = document.createElement('canvas');
  const captureCtx = capture.getContext('2d');
  const colors = ['#78c83c','#f0b35e','#6bb8f4','#e88aaa','#ac90e8','#e0d16a'];
  let socket = null, stream = null, fileUrl = null, timer = null, inFlight = false;
  let currentSource = null, lastResult = null, previousResultAt = 0;
  const color = id => colors[id % colors.length];
  const setStatus = (message, error = false) => {
    qs('#yolo-source-status').textContent = message;
    qs('#yolo-source-status').style.color = error ? '#efa0a7' : '';
  };
  const modelStatus = (message, error = false) => {
    qs('#yolo-config-info').textContent = message;
    qs('#yolo-config-info').style.color = error ? '#efa0a7' : '';
  };
  function showConfig(config) {
    qs('#yolo-preview-state').textContent = config.ready ? `Готова · ${config.names.length} кл.` : 'Модель не загружена';
    if (config.model_path) qs('#yolo-model-path').value = config.model_path;
    if (config.dataset_path) qs('#yolo-dataset-path').value = config.dataset_path;
    modelStatus(config.ready ? `Модель: ${config.model_path}` : (config.error || 'Укажите локальные пути к весам и конфигурации датасета.'), Boolean(config.error));
    const list = qs('#yolo-classes');
    list.replaceChildren();
    for (const [index, name] of config.names.entries()) {
      const chip = document.createElement('span');
      chip.className = 'yolo-class';
      chip.textContent = `${index} · ${name}`;
      list.append(chip);
    }
  }
  async function loadModel() {
    const button = qs('#yolo-load-model');
    button.disabled = true;
    modelStatus('Загружаем модель…');
    try {
      const response = await fetch('/api/yolo/preview', {method:'POST', headers:{'Content-Type':'application/json'},
        body:JSON.stringify({model_path:qs('#yolo-model-path').value.trim(), dataset_path:qs('#yolo-dataset-path').value.trim() || null})});
      if (!response.ok) throw new Error(await response.text());
      showConfig(await response.json());
    } catch (error) { modelStatus(error.message, true); }
    finally { button.disabled = false; }
  }
  function stop() {
    clearTimeout(timer);
    timer = null;
    inFlight = false;
    currentSource = null;
    if (socket) { socket.close(); socket = null; }
    video.pause();
    video.srcObject = null;
    video.removeAttribute('src');
    video.load();
    if (stream) { stream.getTracks().forEach(track => track.stop()); stream = null; }
    if (fileUrl) { URL.revokeObjectURL(fileUrl); fileUrl = null; }
    video.hidden = true;
    robotImage.hidden = true;
    robotImage.removeAttribute('src');
    qs('#yolo-empty').hidden = false;
    qs('#yolo-start').disabled = false;
    qs('#yolo-stop').disabled = true;
    qs('#yolo-preview-state').dataset.state = '';
    previousResultAt = 0;
    lastResult = null;
    qs('#yolo-metrics').textContent = '— FPS · — мс · 0 объектов';
    qs('#yolo-detections').textContent = 'Обнаружения появятся здесь.';
    resizeOverlay();
    setStatus('Источник не выбран');
  }
  function begin(source) {
    currentSource = source;
    qs('#yolo-empty').hidden = true;
    qs('#yolo-start').disabled = true;
    qs('#yolo-stop').disabled = false;
    qs('#yolo-preview-state').dataset.state = 'live';
    setStatus(source === 'robot' ? 'D435 · ожидаем кадры ROS' : source === 'camera' ? 'Камера компьютера' : 'Локальное видео');
    const scheme = location.protocol === 'https:' ? 'wss:' : 'ws:';
    const confidence = Number(qs('#yolo-confidence').value) / 100;
    const imageSize = Number(qs('#yolo-image-size').value);
    const ws = new WebSocket(`${scheme}//${location.host}/ws/yolo/preview?source=${source === 'robot' ? 'robot' : 'browser'}&confidence=${confidence}&image_size=${imageSize}`);
    socket = ws;
    ws.onopen = () => { if (source !== 'robot') scheduleFrame(0); };
    ws.onmessage = event => {
      const result = JSON.parse(event.data);
      if (result.type === 'error') { setStatus(result.message, true); inFlight = false; return; }
      inFlight = false;
      if (result.jpeg) {
        robotImage.onload = () => { resizeOverlay(); renderResult(result); };
        robotImage.src = `data:image/jpeg;base64,${result.jpeg}`;
        robotImage.hidden = false;
        setStatus('D435 · живой поток');
      } else renderResult(result);
      if (source !== 'robot') scheduleFrame(0);
    };
    ws.onerror = () => setStatus('Ошибка видеоканала YOLO', true);
    ws.onclose = () => { if (socket === ws) { socket = null; qs('#yolo-preview-state').dataset.state = ''; } };
  }
  async function start() {
    stop();
    const source = qs('#yolo-source').value;
    try {
      const status = await (await fetch('/api/yolo/preview')).json();
      if (!status.ready) throw new Error('Сначала загрузите модель YOLO');
      if (source === 'robot') { begin(source); return; }
      if (source === 'file') { qs('#yolo-video-file').click(); return; }
      if (!navigator.mediaDevices?.getUserMedia) throw new Error('Камера браузера требует localhost или HTTPS');
      stream = await navigator.mediaDevices.getUserMedia({video:{width:{ideal:1280},height:{ideal:720}},audio:false});
      video.srcObject = stream;
      video.hidden = false;
      await video.play();
      begin(source);
      resizeOverlay();
    } catch (error) { stop(); setStatus(error.message, true); }
  }
  async function openFile(file) {
    if (!file) return;
    try {
      fileUrl = URL.createObjectURL(file);
      video.src = fileUrl;
      video.hidden = false;
      await video.play();
      begin('file');
      setStatus(file.name);
      resizeOverlay();
    } catch (error) { stop(); setStatus(error.message, true); }
  }
  function scheduleFrame(delay = 60) { clearTimeout(timer); timer = setTimeout(sendFrame, delay); }
  function sendFrame() {
    if (currentSource === 'robot' || !socket || socket.readyState !== WebSocket.OPEN || inFlight) return;
    if (video.paused || video.ended || !video.videoWidth) { if (!video.ended) scheduleFrame(180); return; }
    const scale = Math.min(1, 960 / video.videoWidth);
    capture.width = Math.round(video.videoWidth * scale);
    capture.height = Math.round(video.videoHeight * scale);
    captureCtx.drawImage(video, 0, 0, capture.width, capture.height);
    inFlight = true;
    capture.toBlob(async blob => {
      if (!blob || !socket || socket.readyState !== WebSocket.OPEN) { inFlight = false; return; }
      try { socket.send(await blob.arrayBuffer()); }
      catch (error) { inFlight = false; setStatus(error.message, true); }
    }, 'image/jpeg', .75);
  }
  function resizeOverlay() {
    const ratio = devicePixelRatio || 1;
    overlay.width = Math.round(stage.clientWidth * ratio);
    overlay.height = Math.round(stage.clientHeight * ratio);
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    if (lastResult) drawBoxes(lastResult.detections);
  }
  function drawBoxes(detections) {
    const width = stage.clientWidth, height = stage.clientHeight;
    ctx.clearRect(0, 0, width, height);
    const media = currentSource === 'robot' ? robotImage : video;
    const mediaWidth = currentSource === 'robot' ? media.naturalWidth : media.videoWidth;
    const mediaHeight = currentSource === 'robot' ? media.naturalHeight : media.videoHeight;
    if (!mediaWidth || !mediaHeight) return;
    const shownWidth = Math.min(width, height * mediaWidth / mediaHeight);
    const shownHeight = shownWidth * mediaHeight / mediaWidth;
    const ox = (width - shownWidth) / 2, oy = (height - shownHeight) / 2;
    ctx.font = '600 12px IBM Plex Sans, sans-serif';
    for (const detection of detections) {
      const [x1,y1,x2,y2] = detection.box;
      const x = ox + x1 * shownWidth, y = oy + y1 * shownHeight;
      const boxWidth = (x2-x1)*shownWidth, boxHeight = (y2-y1)*shownHeight;
      const shade = color(detection.class_id);
      ctx.strokeStyle = shade; ctx.lineWidth = 2.5; ctx.strokeRect(x,y,boxWidth,boxHeight);
      const label = `${detection.label} ${Math.round(detection.confidence*100)}%`;
      const labelWidth = Math.min(width-x, ctx.measureText(label).width+14);
      const labelY = y>=24 ? y-24 : y;
      ctx.fillStyle = shade; ctx.fillRect(x,labelY,labelWidth,24);
      ctx.fillStyle = '#171719'; ctx.fillText(label,x+7,labelY+16,Math.max(1,labelWidth-14));
    }
  }
  function renderResult(result) {
    lastResult = result;
    drawBoxes(result.detections);
    const now = performance.now();
    const fps = previousResultAt ? Math.min(99,1000/(now-previousResultAt)).toFixed(1) : '—';
    previousResultAt = now;
    qs('#yolo-metrics').textContent = `${fps} FPS · ${result.inference_ms} мс · ${result.detections.length} объектов`;
    const list = qs('#yolo-detections');
    list.replaceChildren();
    if (!result.detections.length) { list.textContent = 'Объекты не обнаружены.'; return; }
    for (const detection of result.detections) {
      const item = document.createElement('span');
      item.className = 'yolo-detection';
      const swatch = document.createElement('i');
      swatch.className = 'yolo-swatch'; swatch.style.background = color(detection.class_id);
      item.append(swatch, document.createTextNode(`${detection.label} · ${Math.round(detection.confidence*100)}%`));
      list.append(item);
    }
  }
  qs('#yolo-load-model').addEventListener('click', loadModel);
  qs('#yolo-start').addEventListener('click', start);
  qs('#yolo-stop').addEventListener('click', stop);
  qs('#yolo-video-file').addEventListener('change', event => { openFile(event.target.files[0]); event.target.value = ''; });
  qs('#yolo-confidence').addEventListener('input', () => { qs('#yolo-confidence-value').textContent = `${qs('#yolo-confidence').value}%`; });
  for (const selector of ['#yolo-confidence','#yolo-image-size']) qs(selector).addEventListener('change', () => {
    if (!currentSource) return;
    const source = currentSource;
    clearTimeout(timer);
    inFlight = false;
    if (socket) { socket.close(); socket = null; }
    begin(source);
  });
  qs('#yolo-source').addEventListener('change', () => { if (currentSource) stop(); });
  video.addEventListener('ended', stop);
  new ResizeObserver(resizeOverlay).observe(stage);
  new MutationObserver(() => { if (qs('#bench').hidden && currentSource) stop(); }).observe(qs('#bench'), {attributes:true,attributeFilter:['hidden']});
  fetch('/api/yolo/preview').then(response => response.json()).then(showConfig).catch(() => modelStatus('Не удалось получить состояние YOLO', true));
})();

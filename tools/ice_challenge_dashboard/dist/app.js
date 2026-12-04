const SAMPLE = [
  {
    slot: 1, arucoId: 5, letter: "Б", frameUrl: "./assets/armature-5.jpg",
    crops: { aruco: [0.566, 0.39, 0.08, 0.15], letter: [0.354, 0.446, 0.095, 0.17], gauge: [0.359, 0.258, 0.088, 0.155] },
    gauge: { sector: "middle" }, animal: null, detectedAt: null
  },
  {
    slot: 2, arucoId: 6, letter: "В", frameUrl: "./assets/armature-6.jpg",
    crops: { aruco: [0.621, 0.515, 0.093, 0.185], letter: [0.365, 0.35, 0.11, 0.18], gauge: [0.657, 0.234, 0.113, 0.17] },
    gauge: { sector: "middle" }, animal: null, detectedAt: null
  },
  { slot: 3, arucoId: null, letter: null, frameUrl: null, crops: {}, gauge: null, animal: null },
  { slot: 4, arucoId: null, letter: null, frameUrl: null, crops: {}, gauge: null, animal: null }
];

const $ = (selector) => document.querySelector(selector);
const grid = $("#armatures");
const statusMessage = $("#status-message");
const sourceLabel = $("#source-label");
const connectionHint = $("#connection-hint");
const endpointInput = $("#endpoint");
const logList = $("#log-list");
const logs = [];
let liveEndpoint = null;
let timer = null;
let lastData = SAMPLE;

function safeUrl(value) {
  if (typeof value !== "string" || !value.trim()) return null;
  try {
    const url = new URL(value, location.href);
    return ["http:", "https:"].includes(url.protocol) ? url.href : null;
  } catch { return null; }
}

function make(tag, className, text) {
  const el = document.createElement(tag);
  if (className) el.className = className;
  if (text !== undefined) el.textContent = text;
  return el;
}

function normalize(raw) {
  const list = Array.isArray(raw) ? raw : raw?.armatures;
  if (!Array.isArray(list)) throw new Error("API должен вернуть массив armatures");
  return Array.from({ length: 4 }, (_, index) => {
    const item = list.find((entry) => Number(entry?.slot) === index + 1) || {};
    const frameUrl = safeUrl(item.frameUrl || item.imageUrl);
    const gauge = item.gauge && typeof item.gauge === "object" ? item.gauge : null;
    const animal = item.animal && typeof item.animal === "object" ? item.animal : null;
    return {
      slot: index + 1,
      arucoId: item.arucoId ?? null,
      letter: typeof item.letter === "string" ? item.letter.slice(0, 3) : null,
      frameUrl, crops: item.crops || {}, gauge, animal,
      detectedAt: item.detectedAt || null
    };
  });
}

function showStatus(message) {
  statusMessage.hidden = !message;
  statusMessage.textContent = message || "";
}

function displayUrl(value) {
  try {
    const url = new URL(value, location.href);
    return `${url.host}${url.pathname}`;
  } catch { return "неизвестный адрес"; }
}

function recordLog(level, message, key = message) {
  const now = new Date();
  const existing = logs.find((entry) => entry.key === key);
  if (existing) {
    existing.time = now;
    existing.count += 1;
    logs.splice(logs.indexOf(existing), 1);
    logs.unshift(existing);
  } else {
    logs.unshift({ level, message, key, time: now, count: 1 });
    if (level === "error") console.error(message);
    else if (level === "warning") console.warn(message);
    else console.info(message);
  }
  logs.length = Math.min(logs.length, 80);
  logList.replaceChildren(...logs.map((entry) => {
    const row = make("li", `log-entry ${entry.level}`);
    row.append(make("time", "", entry.time.toLocaleTimeString("ru-RU")), make("span", "", entry.message));
    if (entry.count > 1) row.append(make("small", "", `×${entry.count}`));
    return row;
  }));
  $("#log-count").textContent = `${logs.length} ${logs.length === 1 ? "событие" : "событий"}`;
}

function readableTime(dateValue) {
  if (!dateValue) return "Демонстрационные данные";
  const date = new Date(dateValue);
  if (Number.isNaN(date.getTime())) return "—";
  return new Intl.DateTimeFormat("ru-RU", { hour: "2-digit", minute: "2-digit", second: "2-digit" }).format(date);
}

function sectorName(sector) {
  const names = { red: "Красный", green: "Зелёный", middle: "Середина" };
  return names[String(sector || "").toLowerCase()] || "Не определён";
}

function animalName(type) {
  const names = { deer: "Олень", wolf: "Волк", "олень": "Олень", "волк": "Волк" };
  return names[String(type || "").toLowerCase()] || null;
}

function bboxFrom(value) {
  const box = Array.isArray(value) ? value : value?.bbox;
  if (!Array.isArray(box) || box.length !== 4) return null;
  const nums = box.map(Number);
  if (nums.some((n) => !Number.isFinite(n))) return null;
  let [x, y, w, h] = nums;
  if (Math.max(x, y, w, h) > 1) {
    // Pixel coordinates are also accepted when the source dimensions are provided.
    const sourceWidth = Number(value?.sourceWidth);
    const sourceHeight = Number(value?.sourceHeight);
    if (!sourceWidth || !sourceHeight) return null;
    [x, w] = [x / sourceWidth, w / sourceWidth];
    [y, h] = [y / sourceHeight, h / sourceHeight];
  }
  return x >= 0 && y >= 0 && w > 0 && h > 0 && x + w <= 1.01 && y + h <= 1.01 ? [x, y, w, h] : null;
}

function renderCrop(container, frameUrl, cropData, slot, label, expected) {
  const directUrl = safeUrl(cropData?.url || cropData?.imageUrl);
  if (directUrl) {
    const img = make("img");
    img.src = directUrl;
    img.alt = "Распознанный фрагмент";
    img.onerror = () => {
      container.replaceChildren(make("span", "crop-placeholder", "—"));
      recordLog("error", `Арматура ${slot}: не загрузился фрагмент «${label}» (${displayUrl(directUrl)}).`, `crop:${slot}:${label}:${directUrl}`);
    };
    container.append(img);
    return;
  }
  const bbox = bboxFrom(cropData);
  if (!frameUrl || !bbox) {
    container.append(make("span", "crop-placeholder", "—"));
    if (expected) recordLog("warning", `Арматура ${slot}: результат «${label}» есть, но изображение фрагмента не передано.`, `missing:${slot}:${label}`);
    return;
  }
  const img = new Image();
  img.onload = () => {
    const [x, y, w, h] = bbox;
    const canvas = make("canvas");
    canvas.width = Math.max(1, Math.round(img.naturalWidth * w));
    canvas.height = Math.max(1, Math.round(img.naturalHeight * h));
    canvas.setAttribute("role", "img");
    canvas.setAttribute("aria-label", "Фрагмент исходного кадра");
    try {
      canvas.getContext("2d").drawImage(img, img.naturalWidth * x, img.naturalHeight * y, img.naturalWidth * w, img.naturalHeight * h, 0, 0, canvas.width, canvas.height);
      container.replaceChildren(canvas);
    } catch (error) {
      container.replaceChildren(make("span", "crop-placeholder", "—"));
      recordLog("error", `Арматура ${slot}: ошибка вывода фрагмента «${label}» (${error.message}).`, `draw:${slot}:${label}`);
    }
  };
  img.onerror = () => {
    container.replaceChildren(make("span", "crop-placeholder", "—"));
    recordLog("error", `Арматура ${slot}: не загрузился исходный кадр для фрагмента «${label}» (${displayUrl(frameUrl)}).`, `source:${slot}:${label}:${frameUrl}`);
  };
  img.src = frameUrl;
}

function resultTile(label, value, options = {}) {
  const tile = make("div", "result");
  const head = make("div", "result-head");
  head.append(make("span", "", label), make("span", "mini-icon", options.icon || ""));
  const crop = make("div", "crop");
  renderCrop(crop, options.frameUrl, options.crop, options.slot, label, Boolean(value));
  const foot = make("div", "result-foot");
  const display = make("strong", value ? (options.sector ? `sector-value ${options.sector}` : "") : "muted-value", value || "Не найдено");
  foot.append(display);
  if (options.confidence != null && Number.isFinite(Number(options.confidence))) foot.append(make("small", "", `${Math.round(Number(options.confidence) * 100)}%`));
  tile.append(head, crop, foot);
  return tile;
}

function card(item) {
  const card = make("article", "armature-card");
  const top = make("div", "card-top");
  const title = make("div", "card-title");
  title.append(make("span", "card-number", String(item.slot).padStart(2, "0")));
  const name = make("div");
  name.append(make("h3", "", `Арматура ${String(item.slot).padStart(2, "0")}`), make("div", "card-subtitle", item.arucoId != null ? `ArUco ID ${item.arucoId}` : "Метка не считана"));
  title.append(name);
  const state = make("span", `card-state${item.frameUrl ? "" : " waiting"}`, item.frameUrl ? "Кадр получен" : "Ожидание");
  top.append(title, state);
  const scene = make(item.frameUrl ? "button" : "div", `scene${item.frameUrl ? "" : " scene-empty"}`);
  if (item.frameUrl) {
    scene.type = "button";
    scene.setAttribute("aria-label", `Открыть кадр арматуры ${item.slot}`);
    const img = make("img"); img.alt = `Исходный кадр арматуры ${item.slot}`;
    img.onerror = () => {
      scene.disabled = true;
      scene.classList.add("scene-empty");
      scene.replaceChildren(make("span", "empty-flake", "!"), make("span", "", "Не удалось загрузить кадр"));
      state.classList.add("waiting");
      state.textContent = "Ошибка кадра";
      recordLog("error", `Арматура ${item.slot}: не загрузился исходный кадр (${displayUrl(item.frameUrl)}).`, `frame:${item.slot}:${item.frameUrl}`);
    };
    img.src = item.frameUrl;
    scene.append(img);
    const caption = make("span", "scene-label");
    caption.innerHTML = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><rect x="3" y="4" width="18" height="16" rx="2"/><circle cx="8" cy="9" r="1.5"/><path d="m4 18 5-5 3 3 3-4 5 6"/></svg>';
    caption.append(document.createTextNode("Исходный кадр · открыть"));
    scene.append(caption);
    scene.addEventListener("click", () => openPhoto(item));
  } else {
    scene.append(make("span", "empty-flake", "✳"), make("span", "", "Ожидание кадра с камеры"));
  }
  const results = make("div", "results");
  results.append(
    resultTile("ArUco", item.arucoId != null ? `№ ${item.arucoId}` : null, { slot: item.slot, icon: "▣", frameUrl: item.frameUrl, crop: item.crops.aruco }),
    resultTile("Манометр", item.gauge?.sector ? sectorName(item.gauge.sector) : null, { slot: item.slot, icon: "◉", frameUrl: item.frameUrl, crop: item.gauge?.crop || item.crops.gauge, sector: item.gauge?.sector }),
    resultTile("Буква", item.letter, { slot: item.slot, icon: "А", frameUrl: item.frameUrl, crop: item.crops.letter }),
    resultTile("Животное", animalName(item.animal?.type), { slot: item.slot, icon: "♞", frameUrl: item.frameUrl, crop: item.animal?.crop || item.crops.animal, confidence: item.animal?.confidence })
  );
  card.append(top, scene, results);
  return card;
}

function render(data, timestamp) {
  lastData = data;
  grid.replaceChildren(...data.map(card));
  $("#marker-count").textContent = String(data.filter((x) => x.arucoId != null).length).padStart(2, "0");
  $("#gauge-count").textContent = String(data.filter((x) => ["red", "green", "middle"].includes(String(x.gauge?.sector).toLowerCase())).length).padStart(2, "0");
  $("#animal-count").textContent = String(data.filter((x) => animalName(x.animal?.type)).length).padStart(2, "0");
  $("#updated-at").textContent = readableTime(timestamp);
}

function openPhoto(item) {
  const dialog = $("#photo-dialog");
  $("#dialog-image").src = item.frameUrl;
  $("#dialog-caption").textContent = `Арматура ${String(item.slot).padStart(2, "0")} · ${item.arucoId != null ? `ArUco № ${item.arucoId}` : "метка не считана"}`;
  dialog.showModal();
}

async function refresh() {
  if (!liveEndpoint) { render(SAMPLE, null); return; }
  try {
    const response = await fetch(liveEndpoint, { cache: "no-store" });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const payload = await response.json();
    const data = normalize(payload);
    render(data, payload.updatedAt || new Date().toISOString());
    const frameCount = data.filter((item) => item.frameUrl).length;
    recordLog("info", `API ответил: получено ${frameCount} из 4 кадров.`, `api:frames:${frameCount}`);
    sourceLabel.textContent = "В эфире";
    $("#update-mode").textContent = "Обновление каждые 3 сек.";
    connectionHint.textContent = `Подключено: ${liveEndpoint}`;
    showStatus("");
  } catch (error) {
    sourceLabel.textContent = "Нет связи";
    $("#update-mode").textContent = "Повторное подключение каждые 3 сек.";
    connectionHint.textContent = `Не удалось получить данные: ${error.message}`;
    showStatus(`Нет связи с API (${error.message}). Показаны последние полученные данные.`);
    recordLog("error", `Ошибка API ${displayUrl(liveEndpoint)}: ${error.message}.`, `api:error:${liveEndpoint}:${error.message}`);
  }
}

$("#connection-form").addEventListener("submit", (event) => {
  event.preventDefault();
  const endpoint = safeUrl(endpointInput.value.trim());
  if (!endpoint) { showStatus("Введите корректный HTTP-адрес API."); return; }
  liveEndpoint = endpoint;
  localStorage.setItem("iceChallengeEndpoint", endpointInput.value.trim());
  refresh();
  clearInterval(timer);
  timer = setInterval(refresh, 3000);
});
$("#refresh-button").addEventListener("click", refresh);
$("#demo-button").addEventListener("click", () => {
  clearInterval(timer);
  timer = null;
  liveEndpoint = null;
  localStorage.removeItem("iceChallengeEndpoint");
  sourceLabel.textContent = "Демо";
  $("#update-mode").textContent = "Примеры с фотографий";
  connectionHint.textContent = "Сейчас показаны примеры с предоставленных фотографий.";
  showStatus("");
  render(SAMPLE, null);
});
$("#dialog-close").addEventListener("click", () => $("#photo-dialog").close());
$("#dialog-image").addEventListener("error", () => {
  recordLog("error", `Не удалось открыть увеличенный кадр (${displayUrl($("#dialog-image").src)}).`, `dialog:${$("#dialog-image").src}`);
});
$("#photo-dialog").addEventListener("click", (event) => { if (event.target === $("#photo-dialog")) event.target.close(); });

render(SAMPLE, null);
const savedEndpoint = localStorage.getItem("iceChallengeEndpoint") || "/api/results";
const endpoint = safeUrl(savedEndpoint);
if (endpoint) {
  endpointInput.value = savedEndpoint;
  liveEndpoint = endpoint;
  refresh();
  timer = setInterval(refresh, 3000);
}

const missionPhases = {
  idle: "Готов к старту", to_observation: "Едет к обзорной точке",
  aim_animal: "Поворачивается для поиска животного", watch_animal: "Ищет животное",
  to_staging: "Едет к точке подъезда", aim_elements: "Поворачивается к арматуре",
  watch_elements: "Считывает арматуру", aim_clean: "Разворачивается для чистки",
  brush_min: "Включает щётки", approach: "Подъезжает к лунке",
  ramp_up: "Разгоняет щётки", clean: "Чистит", brush_off: "Выключает щётки",
  coast: "Ждёт остановки щёток", retreat: "Отъезжает назад", return: "Возвращается на старт",
  done: "Миссия завершена", abort: "Миссия остановлена",
};
const missionRoute = ["Старт", "Обзор левой пары", "L1", "L2", "Обзор правой пары", "R1", "R2", "Возврат"];
const track = $("#mission-track");
track.replaceChildren(...missionRoute.map((label) => make("li", "", label)));
let startPending = false;
let stopPending = false;

function renderMission(payload) {
  const { mission, estopped } = payload;
  const phase = mission?.phase;
  const station = Number.isInteger(mission?.station) ? mission.station : 0;
  let active = null;
  if (phase === "idle") active = 0;
  else if (phase === "return" || phase === "done") active = 7;
  else if (station >= 1 && station <= 4) {
    if (["to_observation", "aim_animal", "watch_animal"].includes(phase)) active = station <= 2 ? 1 : 4;
    else if (phase === "to_staging") active = station <= 2 ? 2 : 5;
    else active = [2, 3, 5, 6][station - 1];
  }
  [...track.children].forEach((item, index) => {
    const cleaned = Array.isArray(mission?.cleaned) && mission.cleaned.some((slot) => [2, 3, 5, 6][slot - 1] === index);
    item.textContent = missionRoute[index] + (cleaned ? " ✓" : "");
    item.toggleAttribute("aria-current", index === active && !estopped);
    if (item.hasAttribute("aria-current")) item.setAttribute("aria-current", "step");
    item.classList.toggle("done", cleaned);
  });
  const status = $("#mission-state");
  status.classList.toggle("stop", Boolean(estopped));
  status.textContent = estopped
    ? (payload.stopConfirmed ? "Экстренный стоп · автомат подтвердил отмену" : "Экстренный стоп · ожидается подтверждение автомата")
    : (phase === "idle" && !payload.detectorReady ? "Ожидаем кадр и YOLO детектор" :
      (missionPhases[phase] || (payload.ros ? "Нет данных от автомата" : "ROS 2 недоступен")));
  $("#brush-speed").textContent = Number.isFinite(payload.brushSpeed) ? `${payload.brushSpeed.toFixed(1)} / 200` : "Нет данных";
  $("#mission-start").disabled = !payload.canStart || startPending || stopPending;
  $("#mission-stop").disabled = !payload.ros || stopPending;
}

async function refreshMission() {
  try {
    const response = await fetch("/api/mission", {cache: "no-store"});
    if (!response.ok) throw new Error();
    renderMission(await response.json());
  } catch {
    renderMission({});
    $("#mission-state").textContent = "Нет связи с сервером панели";
  }
  setTimeout(refreshMission, 500);
}

async function sendMissionCommand(command) {
  if (command === "start") startPending = true;
  else stopPending = true;
  $("#mission-start").disabled = true;
  if (stopPending) $("#mission-stop").disabled = true;
  try {
    const response = await fetch(`/api/mission/${command}`, {method: "POST", headers: {"X-Ice-Command": "1"}});
    $("#mission-message").textContent = (await response.json()).message;
  } catch {
    $("#mission-message").textContent = "Связь прервалась. Команда не подтверждена.";
  } finally {
    if (command === "start") startPending = false;
    else stopPending = false;
  }
}
$("#mission-start").addEventListener("click", () => sendMissionCommand("start"));
$("#mission-stop").addEventListener("click", () => sendMissionCommand("estop"));
refreshMission();

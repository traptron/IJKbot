"""Optional YOLO inference for the operator's dataset inspection view."""

from __future__ import annotations

from io import BytesIO
from pathlib import Path
from threading import RLock
from time import perf_counter
from typing import Any

from PIL import Image
import yaml


def dataset_names(path: str) -> list[str]:
    source = Path(path).expanduser().resolve()
    if not source.is_file():
        raise ValueError(f'Конфигурация датасета не найдена: {source}')
    with source.open(encoding='utf-8') as file:
        data = yaml.safe_load(file)
    names = data.get('names') if isinstance(data, dict) else None
    if isinstance(names, dict):
        try:
            indexed = {int(key): value for key, value in names.items()}
            names = [indexed[index] for index in range(len(indexed))]
        except (ValueError, KeyError) as exc:
            raise ValueError('Индексы names должны идти подряд от 0') from exc
    if not isinstance(names, list) or not names or any(not isinstance(n, str) or not n.strip() for n in names):
        raise ValueError('В data.yaml нужен непустой список names')
    return [name.strip() for name in names]


class YoloPreview:
    def __init__(self) -> None:
        self._lock = RLock()
        self._model: Any = None
        self.model_path: str | None = None
        self.dataset_path: str | None = None
        self.names: list[str] = []
        self.error: str | None = None

    def status(self) -> dict:
        with self._lock:
            return {'ready': self._model is not None, 'model_path': self.model_path,
                    'dataset_path': self.dataset_path, 'names': list(self.names), 'error': self.error}

    def configure(self, model_path: str, dataset_path: str | None = None) -> dict:
        weights = Path(model_path).expanduser().resolve()
        if not weights.is_file() or weights.suffix.lower() not in ('.pt', '.onnx', '.engine'):
            raise ValueError('Укажите существующий файл весов .pt, .onnx или .engine на компьютере с UI')
        names = dataset_names(dataset_path) if dataset_path else None
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError('Для предпросмотра YOLO установите зависимости из tools/ijk/web/requirements-yolo.txt') from exc
        try:
            model = YOLO(str(weights), task='detect')
            model_names = model.names
        except Exception as exc:
            raise RuntimeError(f'Не удалось загрузить модель YOLO: {exc}') from exc
        if isinstance(model_names, dict):
            model_names = [model_names[index] for index in range(len(model_names))]
        else:
            model_names = list(model_names)
        if names is not None and len(names) != len(model_names):
            raise ValueError(f'Число классов не совпадает: data.yaml — {len(names)}, модель — {len(model_names)}')
        with self._lock:
            self._model = model
            self.model_path = str(weights)
            self.dataset_path = str(Path(dataset_path).expanduser().resolve()) if dataset_path else None
            self.names = names if names is not None else [str(name) for name in model_names]
            self.error = None
        return self.status()

    def predict(self, jpeg: bytes, confidence: float, image_size: int) -> dict:
        if len(jpeg) > 2_000_000 or not jpeg.startswith(b'\xff\xd8'):
            raise ValueError('Ожидается JPEG-кадр размером до 2 МБ')
        try:
            image = Image.open(BytesIO(jpeg)).convert('RGB')
            image.load()
        except (OSError, ValueError) as exc:
            raise ValueError('Повреждённый JPEG-кадр') from exc
        width, height = image.size
        if width > 4096 or height > 4096:
            raise ValueError('Размер кадра превышает 4096 пикселей')
        started = perf_counter()
        with self._lock:
            if self._model is None:
                raise RuntimeError('Сначала загрузите модель YOLO')
            result = self._model.predict(image, conf=confidence, imgsz=image_size, verbose=False)[0]
            names = list(self.names)
        detections = []
        for box in result.boxes:
            class_id = int(box.cls.item())
            x1, y1, x2, y2 = (float(value) for value in box.xyxy[0].tolist())
            detections.append({
                'class_id': class_id,
                'label': names[class_id] if 0 <= class_id < len(names) else str(class_id),
                'confidence': round(float(box.conf.item()), 4),
                'box': [max(0., min(1., coordinate)) for coordinate in
                        (x1 / width, y1 / height, x2 / width, y2 / height)],
            })
        return {'detections': detections, 'width': width, 'height': height,
                'inference_ms': round((perf_counter() - started) * 1000)}

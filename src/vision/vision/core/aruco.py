"""Detect ArUco IDs and draw their outlines without ROS dependencies."""

from dataclasses import dataclass

import cv2
import numpy as np


DEFAULT_DICTIONARY = 'DICT_6X6_250'


@dataclass(frozen=True)
class ArucoMarker:
    marker_id: int
    corners: tuple[tuple[int, int], ...]


class ArucoDetector:
    """Use the OpenCV ArUco API available on the installed OpenCV version."""

    def __init__(self, dictionary_name: str = DEFAULT_DICTIONARY) -> None:
        aruco = getattr(cv2, 'aruco', None)
        if aruco is None:
            raise RuntimeError('OpenCV ArUco is unavailable; install an OpenCV build with ArUco')
        if not dictionary_name.startswith('DICT_') or not hasattr(aruco, dictionary_name):
            raise ValueError(f'Unsupported ArUco dictionary: {dictionary_name}')
        dictionary_id = getattr(aruco, dictionary_name)
        dictionary = (aruco.getPredefinedDictionary(dictionary_id)
                      if hasattr(aruco, 'getPredefinedDictionary')
                      else aruco.Dictionary_get(dictionary_id))
        if hasattr(aruco, 'ArucoDetector'):
            parameters = aruco.DetectorParameters()
            self._detector = aruco.ArucoDetector(dictionary, parameters)
            self._detect = self._detector.detectMarkers
        else:
            parameters = aruco.DetectorParameters_create()
            self._detector = None
            self._detect = lambda image: aruco.detectMarkers(image, dictionary,
                                                              parameters=parameters)

    def detect(self, image: np.ndarray) -> tuple[ArucoMarker, ...]:
        if image is None or image.ndim not in (2, 3) or image.size == 0:
            raise ValueError('Expected a nonempty image')
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        corners, ids, _ = self._detect(gray)
        if ids is None:
            return ()
        markers = []
        for points, marker_id in zip(corners, ids.flatten()):
            rounded = tuple((int(round(x)), int(round(y))) for x, y in
                            np.asarray(points).reshape(4, 2))
            markers.append(ArucoMarker(int(marker_id), rounded))
        return tuple(sorted(markers, key=lambda marker: marker.marker_id))


def annotate(image: np.ndarray, markers: tuple[ArucoMarker, ...]) -> np.ndarray:
    """Return a BGR frame with a green outline and the decimal ID of each marker."""
    result = image.copy()
    if result.ndim == 2:
        result = cv2.cvtColor(result, cv2.COLOR_GRAY2BGR)
    for marker in markers:
        points = np.asarray(marker.corners, dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(result, [points], True, (0, 255, 0), 3)
        x, y = marker.corners[0]
        cv2.putText(result, f'ID {marker.marker_id}', (x, max(25, y - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(result, f'ID {marker.marker_id}', (x, max(25, y - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2, cv2.LINE_AA)
    return result

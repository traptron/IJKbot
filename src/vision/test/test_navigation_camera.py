"""The two visual detections use the coordinates of the same camera frame."""

import numpy as np

from vision.core.victim_yolo import YoloDetection
from vision.navigation_camera import annotate_frame
from vision.qr_decoder import QrDetection


def test_camera_draws_yolo_and_qr_without_changing_input():
    source = np.zeros((120, 320, 3), dtype=np.uint8)
    detection = YoloDetection(0, 'victim', .86, (12., 40., 61., 90.))
    qr = QrDetection('desk', ((100, 40), (140, 40), (140, 80), (100, 80)))
    image = annotate_frame(source, [detection], qr)
    assert image[70, 12].tolist() == [255, 180, 35]
    assert image[65, 100].tolist() == [0, 255, 0]
    assert not source.any()
    assert not annotate_frame(source, [], None).any()

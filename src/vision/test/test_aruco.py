"""Check competition samples and the live node's confirmation contract."""

from pathlib import Path
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from vision.core.aruco import ArucoDetector, annotate


ROOT = Path(__file__).resolve().parents[3]
SAMPLES = ROOT / 'tools' / 'ice_challenge_dashboard' / 'dist' / 'assets'


@pytest.mark.parametrize('marker_id', (5, 6))
def test_detect_competition_sample(marker_id):
    image = cv2.imread(str(SAMPLES / f'armature-{marker_id}.jpg'))
    assert image is not None
    markers = ArucoDetector().detect(image)
    assert marker_id in [marker.marker_id for marker in markers]
    result = annotate(image, markers)
    assert result.shape == image.shape
    assert not np.array_equal(result, image)


def test_invalid_dictionary():
    with pytest.raises(ValueError):
        ArucoDetector('DICT_UNKNOWN')


def test_node_publishes_confirmed_id_and_evidence():
    rclpy = pytest.importorskip('rclpy')
    from sensor_msgs.msg import CompressedImage
    from vision.aruco_reader_node import ArucoReaderNode

    image = cv2.imread(str(SAMPLES / 'armature-5.jpg'))
    ok, encoded = cv2.imencode('.jpg', image)
    assert ok
    message = CompressedImage()
    message.format = 'jpeg'
    message.data = encoded.tobytes()
    rclpy.init()
    node = None
    try:
        node = ArucoReaderNode()
        node._ids_publisher = Mock()
        node._id_publisher = Mock()
        node._image_publisher = Mock()
        node._min_interval = 0
        for index in range(1, 4):
            message.header.stamp.sec = index
            node._image_callback(message)
        assert node._ids_publisher.publish.call_count == 3
        assert node._id_publisher.publish.call_count == 1
        assert node._id_publisher.publish.call_args.args[0].data == 5
        evidence = node._image_publisher.publish.call_args.args[0]
        assert evidence.format == 'jpeg'
        assert len(evidence.data) > 0
        message.header.stamp.sec = 4
        node._image_callback(message)
        assert node._id_publisher.publish.call_count == 1
        blank = np.full_like(image, 255)
        ok, encoded_blank = cv2.imencode('.jpg', blank)
        assert ok
        message.data = encoded_blank.tobytes()
        message.header.stamp.sec = 5
        node._image_callback(message)
        assert list(node._ids_publisher.publish.call_args.args[0].data) == []
        message.data = encoded.tobytes()
        for index in range(6, 9):
            message.header.stamp.sec = index
            node._image_callback(message)
        assert node._id_publisher.publish.call_count == 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

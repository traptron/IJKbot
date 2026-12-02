"""Keep the colored snapshot tied to the saved map geometry and image."""

from pathlib import Path
import sys

from geometry_msgs.msg import Point
import pytest
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from saved_cloud_preview import load_preview, save_preview


def test_saved_map_3d_preview_round_trip(tmp_path):
    image = tmp_path / 'map.pgm'
    image.write_bytes(b'P5\n1 1\n255\n\xfe')
    map_path = tmp_path / 'map.yaml'
    map_path.write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    marker = Marker(type=Marker.CUBE_LIST, points=[Point(x=1., y=2., z=.125)],
                    colors=[ColorRGBA(r=1., g=.5, b=.25, a=1.)])
    marker.header.frame_id = 'map'
    marker.scale.x = marker.scale.y = marker.scale.z = .05
    save_preview(map_path, marker)
    restored = load_preview(map_path)
    assert restored.header.frame_id == 'map'
    assert restored.points == marker.points
    assert restored.colors[0].g == pytest.approx(.5, abs=1/255)

    image.write_bytes(b'P5\n1 1\n255\n\x00')
    with pytest.raises(ValueError, match='другой версии'):
        load_preview(map_path)

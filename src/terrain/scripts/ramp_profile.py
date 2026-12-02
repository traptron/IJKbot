"""Build an isolated Nav2 map and a depth reference for a surveyed ramp."""

import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from surface import RESOLUTION, digest, read_reference


MAX_SPEED = .05


def build_ramp(map_path: Path, profile_path: Path, output: Path) -> tuple[Path, Path]:
    profile = json.loads(profile_path.read_text(encoding='utf-8'))
    toe = np.asarray(profile['toe'], dtype=float)
    top = np.asarray(profile['top'], dtype=float)
    width, rise = float(profile['width_m']), float(profile['rise_m'])
    if (toe.shape != (2,) or top.shape != (2,) or not np.isfinite([toe, top]).all()
            or not .54 <= width <= 1. or not .03 <= rise <= .15):
        raise ValueError('Invalid surveyed ramp dimensions or map coordinates')
    length = np.linalg.norm(top-toe)
    if not .55 <= length <= 1. or rise/length > .23:
        raise ValueError('Ramp length or grade is outside the pilot profile')
    forward = (top-toe)/length
    side = np.array([-forward[1], forward[0]])

    config = yaml.safe_load(map_path.read_text())
    image_path = map_path.parent / config['image']
    if digest(image_path) != profile['image_sha256'] or config['origin'] != profile['map_origin']:
        raise ValueError('Ramp profile belongs to a different map revision')
    resolution = float(config['resolution'])
    if (config['mode'] != 'trinary' or config['negate'] != 0 or config['origin'][2] != 0
            or not 0 < resolution <= .05 or resolution != profile['map_resolution']):
        raise ValueError('Ramp profile requires the surveyed trinary map at 5 cm or finer')
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError('Cannot read the ramp occupancy map')

    # Clear only original cells fully inside the surveyed ramp. The live surface
    # layer supplies independent unknown/obstacle costs in that same corridor.
    map_origin = np.array(config['origin'][:2])
    h, w = image.shape
    y, x = np.meshgrid((np.arange(h)[::-1]+.5)*resolution+map_origin[1],
                       (np.arange(w)+.5)*resolution+map_origin[0], indexing='ij')
    relative = np.stack((x-toe[0], y-toe[1]), axis=-1)
    along, across = relative@forward, relative@side
    pad = resolution*(abs(forward[0])+abs(forward[1]))/2
    inside = (along>=pad) & (along<length-pad) & (abs(across)<width/2-pad)
    occupied = (1-image/255.) > config['occupied_thresh']
    if not (inside & occupied).any():
        raise ValueError('No saved ramp obstacle cells under the surveyed profile')
    image[inside & occupied] = 254
    image_name = 'ramp-map.pgm'
    if not cv2.imwrite(str(output / image_name), image):
        raise OSError('Could not write temporary ramp map')
    corrected = output / 'ramp-map.yaml'
    corrected.write_text(yaml.safe_dump({**config, 'image': image_name}))

    bounds = np.stack((toe-.55*forward, top+.23*forward))
    origin = np.floor((bounds.min(0)-.60)/RESOLUTION)*RESOLUTION
    shape = np.ceil((bounds.max(0)+.60-origin)/RESOLUTION).astype(int)[::-1]
    y, x = np.meshgrid(origin[1]+(np.arange(shape[0])+.5)*RESOLUTION,
                       origin[0]+(np.arange(shape[1])+.5)*RESOLUTION, indexing='ij')
    relative = np.stack((x-toe[0], y-toe[1]), axis=-1)
    along, across = relative@forward, abs(relative@side)
    lane = (along>=0) & (along<length) & (across<width/2)
    keepout = ((along>=length) & (along<length+.23) & (across<width/2+.16)) | (
        (along>=0) & (along<length) & (across>=width/2) & (across<width/2+.16))
    start = toe-.50*forward
    reference = output / 'ramp-reference.json'
    reference.write_text(json.dumps({
        'frame_id': 'map', 'resolution': RESOLUTION, 'origin': origin.tolist(),
        'shape': shape.tolist(), 'ramp': True,
        'heights': [round(float(z), 5) if valid else None
                    for z, valid in zip((along*(rise/length)).flat, lane.flat)],
        'keepout': np.flatnonzero(keepout).tolist(),
        'start_pose': [*start, math.atan2(forward[1], forward[0])],
        'calibration': {
            'residual_m': .012, 'max_pose_error_m': .03, 'braking_decel_m_s2': .10,
            'angular_decel_rad_s2': .4, 'reaction_sec': .8, 'max_speed_m_s': MAX_SPEED,
            'clear_ttl_sec': 8., 'footprint_margin_m': .05,
        },
    }))
    read_reference(reference)
    return corrected, reference

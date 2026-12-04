"""Bridge reference raster, depth classification and swept wheelbase checks."""

import hashlib
import json
import math
from pathlib import Path

import numpy as np

RESOLUTION = .02
OUTSIDE, CLEAR, UNKNOWN, BLOCKED = -1, 0, 50, 100


def read_reference(path: Path) -> dict:
    data = json.loads(path.read_text(encoding='utf-8'))
    shape = tuple(data['shape'])
    if data['frame_id'] != 'map' or data['resolution'] != RESOLUTION:
        raise ValueError('Expected a 2 cm surface grid in the map frame')
    if 'ramp' in data:
        origin = data['origin']
        if (len(shape) != 2 or any(type(n) is not int or not 1 <= n <= 200 for n in shape)
                or len(origin) != 2 or not all(math.isfinite(v) for v in origin)):
            raise ValueError('Invalid ramp surface grid')
    elif shape != (200, 200):
        raise ValueError('Expected a 4 m square map in the arena frame')
    heights = np.asarray([np.nan if z is None else z for z in data['heights']],
                         dtype=np.float32).reshape(shape)
    if np.isinf(heights).any() or not np.isfinite(heights).any():
        raise ValueError('A measured bridge surface is required')
    forbidden = np.asarray(data['keepout'], dtype=int)
    if (forbidden.ndim != 1 or not len(forbidden)
            or not ((0 <= forbidden) & (forbidden < heights.size)).all()
            or np.isfinite(heights.flat[forbidden]).any()):
        raise ValueError('Mark bridge shoulders without overlapping its lane')
    keepout = np.zeros(shape, dtype=bool)
    keepout.flat[forbidden] = True
    data['keepout'] = keepout
    calibration = data['calibration']
    limits = {
        'residual_m': (.005, .03), 'max_pose_error_m': (.005, .06),
        'braking_decel_m_s2': (.05, .5), 'angular_decel_rad_s2': (.05, 2.),
        'reaction_sec': (.6, 2.), 'max_speed_m_s': (.03, .15),
        'clear_ttl_sec': (.5, 10.), 'footprint_margin_m': (.05, .20),
    }
    for key, (lo, hi) in limits.items():
        value = float(calibration[key])
        if not lo <= value <= hi:
            raise ValueError(f'{key} must be between {lo} and {hi}')
        calibration[key] = value
    if 'crossings' in data:
        crossings = data['crossings']
        if (not 1 <= len(crossings) <= 2 or calibration['residual_m'] >= .03
                or type(data.get('filter_lidar_surface', False)) is not bool):
            raise ValueError('Provide one or two crossings and a tolerance below 30 mm')
        barrier = surface_cell_mask(data, 'planner_barrier', heights)
        surface_cell_mask(data, 'static_surface_cells', heights)
        view = data['corner_view']
        if (len(view) != 3 or not all(math.isfinite(value) for value in view)
                or not all(3.2 <= value < 4 for value in view[:2])):
            raise ValueError('Provide a reviewed viewing pose inside the corner cell')
        identifiers = set()
        for crossing in crossings:
            identifier = crossing['id']
            entry, exit_ = (np.asarray(crossing[key], dtype=float) for key in ('entry', 'exit'))
            if (not isinstance(identifier, str) or not identifier or identifier in identifiers
                    or any(p.shape != (2,) or not ((p >= 0) & (p < 4)).all() for p in (entry, exit_))
                    or (entry >= 3.2).all() or not (exit_ >= 3.2).all()):
                raise ValueError('Each crossing needs a unique ID and flat entry and exit in the corner')
            identifiers.add(identifier)
            length = float(np.linalg.norm(exit_-entry))
            xy = np.floor(np.linspace(entry, exit_, math.ceil(length/RESOLUTION)+1)/RESOLUTION).astype(int)
            axis_heights = heights[xy[:, 1], xy[:, 0]]
            gate = barrier[xy[:, 1], xy[:, 0]]
            clearance = .17 + calibration['footprint_margin_m'] + calibration['max_pose_error_m'] + RESOLUTION + .05
            if (not np.isfinite(axis_heights).all() or not gate.any()
                    or np.any(np.abs(axis_heights[[0, -1]]) > calibration['residual_m'])
                    or length * min(np.flatnonzero(gate)[0], len(gate)-1-np.flatnonzero(gate)[-1])
                    / (len(gate)-1) < clearance):
                raise ValueError(f'{identifier}: survey the full axis and leave flat space at each end')
    data['heights'] = heights
    if len(data['start_pose']) != 3 or not all(math.isfinite(p) for p in data['start_pose']):
        raise ValueError('A surveyed start pose is required')
    if 'crossings' in data:
        surveyed = Surface(data)
        closed = np.where(barrier | keepout, BLOCKED, CLEAR)
        if not surveyed.permits(closed, tuple(view), 0., 0.):
            raise ValueError('The corner viewing pose overlaps the bridge span or a keepout')
    return data


def surface_cell_mask(reference, field, heights):
    indices = np.asarray(reference.get(field, []))
    mask = np.zeros(heights.shape, dtype=bool)
    if indices.size:
        if (indices.ndim != 1 or indices.dtype.kind not in 'iu'
                or np.any(indices < 0) or np.any(indices >= heights.size)
                or not np.isfinite(heights.flat[indices]).all()):
            raise ValueError(f'{field} must select confirmed surface cells')
        mask.flat[indices] = True
    return mask


def navigation_map(map_path, reference_path, output):
    """Derive an occupancy map by removing only reviewed, fully covered marks."""
    import cv2
    import yaml

    reference = read_reference(reference_path)
    metadata = yaml.safe_load(map_path.read_text())
    image_path = map_path.parent / metadata['image']
    hasher = hashlib.sha256(map_path.read_bytes() + image_path.read_bytes())
    portable = map_metadata_digest(metadata) == reference.get('occupancy_metadata_sha256')
    portable = portable and digest(image_path) == reference.get('occupancy_image_sha256')
    if hasher.hexdigest() != reference['occupancy_sha256'] and not portable:
        raise ValueError('Bridge reference belongs to a different source map')
    mask = surface_cell_mask(reference, 'static_surface_cells', reference['heights'])
    if not mask.any():
        return map_path
    x0, y0, yaw = map(float, metadata['origin'])
    resolution = float(metadata['resolution'])
    if (metadata.get('mode', 'trinary') != 'trinary' or metadata['negate'] != 0
            or yaw != 0 or not 0 < resolution <= .05):
        raise ValueError('Surface corrections require a trinary, axis-aligned map at 5 cm or finer')
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError('Could not read the approved occupancy image')
    occupied = (1-image/255.) > float(metadata['occupied_thresh'])
    for row, col in zip(*np.nonzero(occupied)):
        x = x0 + col*resolution
        y = y0 + (image.shape[0]-row-1)*resolution
        left, bottom = np.floor(np.array([x, y])/RESOLUTION + 1e-8).astype(int)
        right, top = np.ceil(np.array([x+resolution, y+resolution])/RESOLUTION - 1e-8).astype(int)
        if (0 <= left < right <= mask.shape[1] and 0 <= bottom < top <= mask.shape[0]
                and mask[bottom:top, left:right].all()):
            image[row, col] = 254
    output.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output/'bridge-map.pgm'), image):
        raise OSError('Could not save the derived bridge map')
    path = output/'bridge-map.yaml'
    path.write_text(yaml.safe_dump(dict(metadata, image='bridge-map.pgm')))
    return path


def map_metadata_digest(metadata):
    portable = dict(metadata, image=Path(metadata['image']).name)
    return hashlib.sha256(json.dumps(portable, sort_keys=True).encode()).hexdigest()


def digest(path: Path) -> str:
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def rotation(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    norm = math.hypot(x, y, z, w)
    if not .99 <= norm <= 1.01:
        raise ValueError('Invalid orientation quaternion')
    x, y, z, w = (component / norm for component in (x, y, z, w))
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def yaw_matrix(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def at_reference_start(x: float, y: float, reference: dict) -> bool:
    start_x, start_y, heading = reference['start_pose']
    dx, dy = x - start_x, y - start_y
    if not reference.get('ramp', False):
        return math.hypot(dx, dy) <= .15
    c, s = math.cos(heading), math.sin(heading)
    # The ramp start is 50 cm before its foot. Keep the starting footprint
    # on the floor, with room for modest placement error along the approach.
    return abs(c*dx + s*dy) <= .20 and abs(-s*dx + c*dy) <= .12


def project_depth(data, height, width, step, encoding, bigendian, k) -> np.ndarray:
    if step * height > len(data) or width <= 0 or height <= 0:
        raise ValueError('Invalid depth image dimensions')
    if encoding not in ('16UC1', '32FC1') or min(k[0], k[4]) <= 0:
        raise ValueError('Expected calibrated D435 depth')
    dtype = np.dtype(('>' if bigendian else '<') + ('u2' if encoding == '16UC1' else 'f4'))
    if step < width * dtype.itemsize:
        raise ValueError('Invalid depth row stride')
    raw = np.ndarray((height, width), dtype, buffer=bytes(data), strides=(step, dtype.itemsize))
    # Keep full resolution: small cars and the far wheel track can occupy very few pixels.
    row, col = np.nonzero(np.isfinite(raw) & (raw > 0))
    z = raw[row, col].astype(np.float32)
    if encoding == '16UC1':
        z *= .001
    valid = (z >= .20) & (z <= 2.5)
    row, col, z = row[valid], col[valid], z[valid]
    return np.stack(((col-k[2])*z/k[0], (row-k[5])*z/k[4], z), axis=1)


class Surface:
    def __init__(self, reference: dict):
        self.heights = reference['heights']
        self.calibration = reference['calibration']
        self.origin = np.asarray(reference.get('origin', (0., 0.)))
        self.mask = np.isfinite(self.heights)
        self.keepout = reference['keepout']
        self.last_clear = np.full(self.heights.shape, -np.inf)
        self.hazards = np.zeros(self.heights.shape, dtype=bool)
        self.confirmations = np.zeros(self.heights.shape, dtype=np.uint8)

    def cells(self, points):
        xy = np.floor((points[:, :2] - self.origin) / RESOLUTION).astype(int)
        valid = ((xy >= 0) & (xy < self.heights.shape[::-1])).all(axis=1)
        x, y = np.clip(xy, 0, np.array(self.heights.shape[::-1])-1).T
        return x, y, valid & self.mask[y, x]

    def confirmed_returns(self, points, grid, *, observed_since=-np.inf):
        x, y, in_surface = self.cells(points)
        return (in_surface & (grid[y, x] == CLEAR)
                & (self.last_clear[y, x] >= observed_since)
                & (np.abs(points[:, 2]-self.heights[y, x]) <= self.calibration['residual_m']))

    def reset(self):
        self.invalidate_clear()
        self.hazards.fill(False)

    def invalidate_clear(self):
        self.last_clear.fill(-np.inf)
        self.confirmations.fill(0)

    def observe(self, points: np.ndarray, now: float):
        size = self.heights.size
        points = points[np.isfinite(points).all(axis=1)]
        x, y, inside = self.cells(points)
        x, y = x[inside], y[inside]
        z = points[inside, 2]
        delta = z - self.heights[y, x]
        cell = y * self.heights.shape[1] + x
        tolerance = self.calibration['residual_m']
        outliers = np.bincount(cell[np.abs(delta) > tolerance], minlength=size).reshape(self.heights.shape)
        support = np.bincount(cell[np.abs(delta) <= tolerance], minlength=size).reshape(self.heights.shape)
        # A gap or protrusion overrides support in the same cell.
        hit = outliers >= 2
        self.hazards |= hit
        self.last_clear[outliers > 0] = -np.inf
        match = (support >= 3) & (outliers == 0) & self.mask
        self.confirmations[~match] = 0
        self.confirmations[match] = np.minimum(self.confirmations[match] + 1, 3)
        clear = self.confirmations >= 3
        self.last_clear[clear] = now
        self.hazards[clear] = False

    def grid(self, now: float, fresh: bool) -> np.ndarray:
        grid = np.full(self.heights.shape, OUTSIDE, dtype=np.int8)
        grid[self.mask] = UNKNOWN
        if fresh:
            grid[self.mask & (now - self.last_clear <= self.calibration['clear_ttl_sec'])] = CLEAR
        grid[self.hazards | self.keepout] = BLOCKED
        return grid

    def permits(self, grid, pose, linear, angular) -> bool:
        """Check the footprint swept through delay and braking, including turns."""
        cfg = self.calibration
        margin = cfg['footprint_margin_m'] + cfg['max_pose_error_m']
        rear, front, half_width = .17 + margin, .11 + margin, .125 + margin
        x, y, yaw = pose
        x -= self.origin[0]
        y -= self.origin[1]
        delay = cfg['reaction_sec']
        linear_decel, angular_decel = cfg['braking_decel_m_s2'], cfg['angular_decel_rad_s2']
        duration = delay + max(abs(linear)/linear_decel, abs(angular)/angular_decel)
        max_tip_speed = abs(linear) + math.hypot(rear, half_width)*abs(angular)
        step = min(.04, RESOLUTION / (4 * max(max_tip_speed, .01)))
        radius = math.hypot(rear, half_width) + 2 * RESOLUTION
        reach = radius + abs(linear) * duration
        low_x, low_y = np.floor((np.array([x, y])-reach)/RESOLUTION).astype(int)
        high_x, high_y = np.ceil((np.array([x, y])+reach)/RESOLUTION).astype(int)
        if not np.any(grid[max(0, low_y):max(0, high_y+1),
                           max(0, low_x):max(0, high_x+1)] >= UNKNOWN):
            return True
        count = math.ceil(radius/RESOLUTION)
        offsets = np.arange(-count, count+1)
        for index in range(math.ceil(duration / step) + 1):
            ix = math.floor(x / RESOLUTION) + offsets
            iy = math.floor(y / RESOLUTION) + offsets
            ix, iy = ix[(ix >= 0) & (ix < grid.shape[1])], iy[(iy >= 0) & (iy < grid.shape[0])]
            wy, wx = np.meshgrid((iy + .5) * RESOLUTION - y, (ix + .5) * RESOLUTION - x,
                                 indexing='ij')
            c, s = math.cos(yaw), math.sin(yaw)
            along, across = c*wx + s*wy, -s*wx + c*wy
            pad = RESOLUTION
            hit = ((along >= -rear-pad) & (along <= front+pad) & (np.abs(across) <= half_width+pad))
            if np.any(grid[np.ix_(iy, ix)][hit] >= UNKNOWN):
                return False
            after_delay = max(0, index*step - delay)
            v = math.copysign(max(0, abs(linear) - linear_decel*after_delay), linear)
            w = math.copysign(max(0, abs(angular) - angular_decel*after_delay), angular)
            x += step*v*math.cos(yaw + w*step/2)
            y += step*v*math.sin(yaw + w*step/2)
            yaw += step*w
        return True

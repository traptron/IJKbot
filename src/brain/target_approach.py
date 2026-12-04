"""Geometry shared by YOLO test approaches and mission path validation."""
import math


def path_clear_of_target(poses, target, clearance=.32):
    tx, ty = target[:2]
    for first, last in zip(poses, poses[1:]):
        x, y = first.pose.position.x, first.pose.position.y
        dx, dy = last.pose.position.x-x, last.pose.position.y-y
        square = dx*dx+dy*dy
        fraction = max(0., min(1., ((tx-x)*dx+(ty-y)*dy)/square)) if square else 0.
        if math.hypot(x+fraction*dx-tx, y+fraction*dy-ty) < clearance:
            return False
    return bool(poses) and all(math.hypot(p.pose.position.x-tx, p.pose.position.y-ty) >= clearance for p in poses)


def approach_candidates(target, pose, distance):
    tx, ty = target[:2]
    angle = math.atan2(pose['y']-ty, pose['x']-tx)
    points = []
    for offset in (0, 1, -1, 2, -2, 3, -3, 4):
        direction = angle+offset*math.pi/4
        x, y = tx+distance*math.cos(direction), ty+distance*math.sin(direction)
        points.append(dict(x=x, y=y, yaw=math.atan2(ty-y, tx-x), wait_s=0, label='Фигурка YOLO'))
    return points


def free_footprint(grid, x, y, radius=.28):
    info = grid.info
    if info.resolution <= 0 or len(grid.data) != info.width*info.height:
        return False
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    dx, dy = x-info.origin.position.x, y-info.origin.position.y
    col = math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/info.resolution)
    row = math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/info.resolution)
    cells = math.ceil(radius/info.resolution)
    for iy in range(row-cells, row+cells+1):
        for ix in range(col-cells, col+cells+1):
            if not (0 <= ix < info.width and 0 <= iy < info.height):
                return False
            if not 0 <= grid.data[iy*info.width+ix] < 50:
                return False
    return True

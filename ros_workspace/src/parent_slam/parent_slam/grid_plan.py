from opossum_gcs.grid import grid_route, path_length

FEET = 0.3048


def grid_waypoints(size, height, spacing, side='right'):
    """[(forward, right, up), ...] metres from the takeoff spot on the ground, in flying order:
    first and last straight above the takeoff spot."""
    if size <= 0 or spacing <= 0 or height <= 0:
        raise ValueError('grid: size, spacing and height must be positive')
    if side not in ('right', 'left'):
        raise ValueError("side must be 'right' or 'left'")
    s = 1.0 if side == 'right' else -1.0

    route = [(0.0, 0.0, height)]
    for forward, right, up in grid_route(size, size, spacing, height):    # the child's lanes
        point = (forward, s * right, up)
        if point != route[-1]:
            route.append(point)
    if route[-1] != route[0]:
        route.append(route[0])
    return route


route_length = path_length

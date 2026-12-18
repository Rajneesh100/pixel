from build123d import Align, Box, Cylinder, Part, Plane, Pos, Vector


def box_between(x0, x1, y0, y1, z0, z1) -> Part:
    x0, x1 = sorted((x0, x1))
    y0, y1 = sorted((y0, y1))
    z0, z1 = sorted((z0, z1))
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def peg(at, direction, d: float, length: float) -> Part:
    """Cylinder from `at` outward along `direction`."""
    return Plane(origin=Vector(at), z_dir=Vector(direction)) * Cylinder(
        d / 2, length, align=(Align.CENTER, Align.CENTER, Align.MIN))

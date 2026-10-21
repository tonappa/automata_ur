import math
import random
from pathlib import Path

import matplotlib.pyplot as plt
import yaml

CONFIG_PATH = Path(
    "/home/tonappa/ur/src/automata_robot/"
    "ur_automata_bringup/config/automata_config.yaml"
)

TOTAL_POINTS = 90
EQUATOR_POINTS = 15
CANDIDATES_PER_POINT = 500

with CONFIG_PATH.open() as file:
    scan = yaml.safe_load(file)["scan"]

center = scan["center"]
radius = float(scan["radius"])

if len(center) != 3 or radius <= 0:
    raise ValueError("Center must have three coordinates and radius must be positive.")

if EQUATOR_POINTS < 3 or TOTAL_POINTS < EQUATOR_POINTS + 2:
    raise ValueError("Invalid total or equator point count.")

rng = random.Random(42)


def sphere_point(unit_z, phi):
    horizontal = math.sqrt(max(0.0, 1.0 - unit_z * unit_z))
    return (
        center[0] + radius * horizontal * math.cos(phi),
        center[1] + radius * horizontal * math.sin(phi),
        center[2] + radius * unit_z,
    )


# Insert the mandatory poles and equator points first.
poles = [
    sphere_point(1.0, 0.0),
    sphere_point(-1.0, 0.0),
]

equator = [
    sphere_point(0.0, 2.0 * math.pi * i / EQUATOR_POINTS)
    for i in range(EQUATOR_POINTS)
]

points = poles + equator

while len(points) < TOTAL_POINTS:
    best_point = None
    best_distance = -1.0

    for _ in range(CANDIDATES_PER_POINT):
        # Uniform random candidate on the sphere surface.
        candidate = sphere_point(
            rng.uniform(-1.0, 1.0),
            rng.uniform(0.0, 2.0 * math.pi),
        )

        nearest_distance = min(
            math.dist(candidate, point) for point in points
        )

        if nearest_distance > best_distance:
            best_point = candidate
            best_distance = nearest_distance

    points.append(best_point)

other_points = points[len(poles) + len(equator):]

minimum_distance = min(
    math.dist(points[i], points[j])
    for i in range(len(points))
    for j in range(i)
)

assert len(points) == TOTAL_POINTS
assert all(
    math.isclose(math.dist(point, center), radius, abs_tol=1e-10)
    for point in points
)

print(f"Total points: {len(points)}")
print(f"Poles: {len(poles)}")
print(f"Equator points: {len(equator)}")
print(f"Other points: {len(other_points)}")
print(f"Minimum straight-line distance: {minimum_distance:.4f} m")

fig = plt.figure()
ax = fig.add_subplot(111, projection="3d")


def draw_points(group, color, label):
    if group:
        x, y, z = zip(*group)
        ax.scatter(x, y, z, color=color, label=label)


draw_points(other_points, "blue", "Other points")
draw_points(equator, "orange", "Equator")
draw_points(poles, "red", "Poles")

ax.set_xlim(center[0] - radius, center[0] + radius)
ax.set_ylim(center[1] - radius, center[1] + radius)
ax.set_zlim(center[2] - radius, center[2] + radius)
ax.set_box_aspect((1, 1, 1))
ax.set_xlabel("X [m]")
ax.set_ylabel("Y [m]")
ax.set_zlabel("Z [m]")
ax.set_title(f"{len(points)} points on the sphere")
ax.legend()

plt.show()
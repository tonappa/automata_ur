import math
import random
from pathlib import Path

import matplotlib.pyplot as plt
import yaml

# src/automata_robot/ur_automata_bringup/config/automata_config.yaml, from this file
CONFIG_PATH = (Path(__file__).resolve().parents[2]
               / "ur_automata_bringup" / "config" / "automata_config.yaml")

TOTAL_POINTS = 100
EQUATOR_POINTS = 18
# Equator ring raised by this angle: at 0 deg the line of sight grazes the disk top face.
EQUATOR_ELEVATION_DEG = 1.0
ITERATIONS = 100

with CONFIG_PATH.open() as file:
    scan = yaml.safe_load(file)["scan"]

center = scan["center"]
radius = float(scan["radius"])

if len(center) != 3 or radius <= 0:
    raise ValueError("Center must have three coordinates and radius must be positive.")

if EQUATOR_POINTS < 3 or TOTAL_POINTS < EQUATOR_POINTS + 2:
    raise ValueError("Invalid total or equator point count.")

rng = random.Random(42)


# Funzione per creare un punto sulla sfera unitaria (raggio = 1, centro = 0,0,0)
def random_unit_point(z_min, z_max):
    z = rng.uniform(z_min, z_max)
    phi = rng.uniform(0.0, 2.0 * math.pi)
    r_xy = math.sqrt(max(0.0, 1.0 - z * z))
    x = r_xy * math.cos(phi)
    y = r_xy * math.sin(phi)
    return [x, y, z]


# 1. Creiamo i punti fissi: 2 poli e 15 punti sull'equatore
unit_points = []

# Polo Nord e Polo Sud
unit_points.append([0.0, 0.0, 1.0])
unit_points.append([0.0, 0.0, -1.0])

# 15 punti sull'equatore
elevation = math.radians(EQUATOR_ELEVATION_DEG)
for i in range(EQUATOR_POINTS):
    angle = 2.0 * math.pi * i / EQUATOR_POINTS
    unit_points.append([math.cos(elevation) * math.cos(angle),
                        math.cos(elevation) * math.sin(angle),
                        math.sin(elevation)])

num_fixed = len(unit_points)  # Sono 17 punti fissi

# 2. Aggiungiamo i restanti 73 punti a caso ( metà sopra e metà sotto )
for i in range(TOTAL_POINTS - num_fixed):
    if i % 2 == 0:
        # Punto nell'emisfero Nord (z positivo)
        unit_points.append(random_unit_point(0.1, 0.9))
    else:
        # Punto nell'emisfero Sud (z negativo)
        unit_points.append(random_unit_point(-0.9, -0.1))

# 3. Rilassamento (Relaxed Blue Noise): i punti liberi si spingono tra loro
step_size = 0.05

for step in range(ITERATIONS):
    # Creiamo una copia della lista per salvare le nuove posizioni
    new_points = list(unit_points)

    # Muoviamo SOLO i punti liberi (dal 17 al 89), lasciando fermi poli ed equatore
    for i in range(num_fixed, TOTAL_POINTS):
        p1 = unit_points[i]
        push_x = 0.0
        push_y = 0.0
        push_z = 0.0

        # Calcoliamo la spinta ricevuta da tutti gli altri punti
        for j in range(TOTAL_POINTS):
            if i == j:
                continue

            p2 = unit_points[j]
            dx = p1[0] - p2[0]
            dy = p1[1] - p2[1]
            dz = p1[2] - p2[2]

            dist = math.dist(p1, p2)
            if dist < 0.0001:
                dist = 0.0001

            # Più due punti sono vicini, più si respingono forte
            force = 1.0 / (dist ** 3)
            push_x += dx * force
            push_y += dy * force
            push_z += dz * force

        # Normalizziamo la spinta per fare un piccolo passo controllato
        push_length = math.sqrt(push_x**2 + push_y**2 + push_z**2)
        if push_length > 0:
            nx = p1[0] + (push_x / push_length) * step_size
            ny = p1[1] + (push_y / push_length) * step_size
            nz = p1[2] + (push_z / push_length) * step_size

            # Evitiamo che i punti sopra passino sotto l'equatore (e viceversa)
            if p1[2] > 0 and nz < 0.1:
                nz = 0.1
            elif p1[2] < 0 and nz > -0.1:
                nz = -0.1

            # Rimettiamo il punto esattamente sulla superficie della sfera (raggio = 1)
            length = math.sqrt(nx**2 + ny**2 + nz**2)
            new_points[i] = [nx / length, ny / length, nz / length]

    unit_points = new_points
    # Riduciamo leggermente il passo a ogni giro per far stabilizzare i punti
    step_size = step_size * 0.98

# 4. Trasformiamo i punti nella sfera reale usando centro e raggio del file YAML
points = []
for u in unit_points:
    real_x = center[0] + radius * u[0]
    real_y = center[1] + radius * u[1]
    real_z = center[2] + radius * u[2]
    points.append((real_x, real_y, real_z))

poles = points[:2]
equator = points[2:num_fixed]
other_points = points[num_fixed:]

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

# Unit directions for scan_tsp_node (scan.waypoints_file): center and radius
# are applied by the node, so the file stays valid if they change.
OUTPUT_PATH = CONFIG_PATH.parent / "scan_waypoints_blue_noise.yaml"
with OUTPUT_PATH.open("w") as file:
    file.write("# Unit directions from the scan center, written by relaxed_blue_noise.py\n")
    file.write("points:\n")
    for u in unit_points:
        file.write(f"  - [{u[0]:.9f}, {u[1]:.9f}, {u[2]:.9f}]\n")
print(f"Written {OUTPUT_PATH}")

# 5. Disegno 3D (identico al tuo script)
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
ax.set_title(f"{len(points)} points on the sphere (Relaxed Blue Noise)")
ax.legend()

plt.show()
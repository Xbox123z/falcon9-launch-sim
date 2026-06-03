"""
SpaceX Falcon 9 — 3D Model Generator
Generates: falcon9.obj (OBJ mesh) + falcon9.png (3D render)
Launch: python falcon9_model.py
"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from pathlib import Path

OUT = Path(__file__).parent if '__file__' in dir() else Path.cwd()

# ── Parameters (meters) ─────────────────────────────────────────────
TOTAL_H   = 70.0
DIAMETER  = 3.7
R         = DIAMETER / 2

H_FAIRING = 13.1
H_S2      = 12.6
H_INTER   = 2.3
H_S1      = 42.6

N_ENGINES = 9
ENGINE_R  = 0.45
ENGINE_H  = 2.8
ENGINE_RING_R = 1.4

GRID_H    = 1.2
GRID_W    = 1.8
LEG_LEN   = 8.0
N_LEGS    = 4


# ── Geometry Helpers ────────────────────────────────────────────────
def cylinder_mesh(r, h, z0, n=48):
    theta = np.linspace(0, 2 * np.pi, n, endpoint=False)
    verts = []
    for i in range(n):
        t0, t1 = theta[i], theta[(i + 1) % n]
        x0, y0 = r * np.cos(t0), r * np.sin(t0)
        x1, y1 = r * np.cos(t1), r * np.sin(t1)
        verts.append([
            [x0, y0, z0],
            [x1, y1, z0],
            [x1, y1, z0 + h],
            [x0, y0, z0],
            [x1, y1, z0 + h],
            [x0, y0, z0 + h],
        ])
    return np.array(verts)

def disc_mesh(r, z, n=48):
    theta = np.linspace(0, 2 * np.pi, n, endpoint=False)
    verts = []
    for i in range(n):
        t0, t1 = theta[i], theta[(i + 1) % n]
        x0, y0 = r * np.cos(t0), r * np.sin(t0)
        x1, y1 = r * np.cos(t1), r * np.sin(t1)
        verts.append([[0, 0, z], [x0, y0, z], [x1, y1, z]])
    return np.array(verts)

def cone_mesh(r_bottom, r_top, h, z0, n=48):
    theta = np.linspace(0, 2 * np.pi, n, endpoint=False)
    verts = []
    for i in range(n):
        t0, t1 = theta[i], theta[(i + 1) % n]
        x0b, y0b = r_bottom * np.cos(t0), r_bottom * np.sin(t0)
        x1b, y1b = r_bottom * np.cos(t1), r_bottom * np.sin(t1)
        x0t, y0t = r_top * np.cos(t0), r_top * np.sin(t0)
        x1t, y1t = r_top * np.cos(t1), r_top * np.sin(t1)
        verts.append([
            [x0b, y0b, z0],
            [x1b, y1b, z0],
            [x1t, y1t, z0 + h],
            [x0b, y0b, z0],
            [x1t, y1t, z0 + h],
            [x0t, y0t, z0 + h],
        ])
    return np.array(verts)

def ogive_mesh(r, h, z0, n_theta=48, n_z=16):
    L = h
    rho = (r**2 + L**2) / (2 * r)
    z_vals = np.linspace(0, L, n_z)
    theta = np.linspace(0, 2 * np.pi, n_theta, endpoint=False)
    verts = []
    for iz in range(n_z - 1):
        z_a, z_b = z_vals[iz], z_vals[iz + 1]
        x_a = L - z_a
        x_b = L - z_b
        ra = np.sqrt(max(0, rho**2 - x_a**2)) - (rho - r)
        rb = np.sqrt(max(0, rho**2 - x_b**2)) - (rho - r)
        for it in range(n_theta):
            t0, t1 = theta[it], theta[(it + 1) % n_theta]
            x0a, y0a = ra * np.cos(t0), ra * np.sin(t0)
            x1a, y1a = ra * np.cos(t1), ra * np.sin(t1)
            x0b, y0b = rb * np.cos(t0), rb * np.sin(t0)
            x1b, y1b = rb * np.cos(t1), rb * np.sin(t1)
            verts.append([
                [x0a, y0a, z0 + z_a],
                [x1a, y1a, z0 + z_a],
                [x1b, y1b, z0 + z_b],
                [x0a, y0a, z0 + z_a],
                [x1b, y1b, z0 + z_b],
                [x0b, y0b, z0 + z_b],
            ])
    return np.array(verts)

def engine_bell(r, h, z0, n=24):
    r_mid = r * 1.3
    eb1 = cone_mesh(r, r_mid, h * 0.3, z0, n=n)
    eb2 = cone_mesh(r_mid, r * 1.8, h * 0.7, z0 + h * 0.3, n=n)
    return eb1, eb2

def grid_fin(z, angle, n=12):
    cx, cy = R * np.cos(angle), R * np.sin(angle)
    hw = GRID_W / 2
    out_x, out_y = np.cos(angle), np.sin(angle)
    perp_x, perp_y = -np.sin(angle), np.cos(angle)
    tris = []
    corners = [
        [cx + out_x * 0.1 + perp_x * hw, cy + out_y * 0.1 + perp_y * hw, z],
        [cx + out_x * 0.1 - perp_x * hw, cy + out_y * 0.1 - perp_y * hw, z],
        [cx + out_x * 0.1 - perp_x * hw, cy + out_y * 0.1 - perp_y * hw, z + GRID_H],
        [cx + out_x * 0.1 + perp_x * hw, cy + out_y * 0.1 + perp_y * hw, z],
        [cx + out_x * 0.1 - perp_x * hw, cy + out_y * 0.1 - perp_y * hw, z + GRID_H],
        [cx + out_x * 0.1 + perp_x * hw, cy + out_y * 0.1 + perp_y * hw, z + GRID_H],
    ]
    tris.append(corners)
    for s in range(4):
        sz = z + (s + 0.5) * GRID_H / 4
        corners = [
            [cx + out_x * 0.1 + perp_x * hw, cy + out_y * 0.1 + perp_y * hw, sz - 0.03],
            [cx + out_x * 0.1 - perp_x * hw, cy + out_y * 0.1 - perp_y * hw, sz - 0.03],
            [cx + out_x * 0.1 - perp_x * hw, cy + out_y * 0.1 - perp_y * hw, sz + 0.03],
            [cx + out_x * 0.1 + perp_x * hw, cy + out_y * 0.1 + perp_y * hw, sz - 0.03],
            [cx + out_x * 0.1 - perp_x * hw, cy + out_y * 0.1 - perp_y * hw, sz + 0.03],
            [cx + out_x * 0.1 + perp_x * hw, cy + out_y * 0.1 + perp_y * hw, sz + 0.03],
        ]
        tris.append(corners)
    return np.array(tris)


# ── Build Model ─────────────────────────────────────────────────────
all_tris = []
z = 0.0

# Engines (octaweb: 1 center + 8 ring)
offsets = [(0, 0)]
for k in range(8):
    a_off = k * 2 * np.pi / 8
    offsets.append((ENGINE_RING_R * np.cos(a_off), ENGINE_RING_R * np.sin(a_off)))
for ox, oy in offsets:
    eb1, eb2 = engine_bell(ENGINE_R, ENGINE_H, z)
    eb1[:, :, 0] += ox; eb1[:, :, 1] += oy
    eb2[:, :, 0] += ox; eb2[:, :, 1] += oy
    all_tris.append(eb1)
    all_tris.append(eb2)

z_eng_top = z + ENGINE_H
all_tris.append(disc_mesh(R * 0.9, z_eng_top))

# First Stage
z_s1 = z_eng_top
all_tris.append(cylinder_mesh(R, H_S1, z_s1, n=64))

# Landing Legs
z_leg = z_s1 + 2.0
LEG_THICK = 0.15
for i in range(N_LEGS):
    angle = i * 2 * np.pi / N_LEGS
    cx, cy = R * np.cos(angle), R * np.sin(angle)
    out_x, out_y = np.cos(angle), np.sin(angle)
    perp_x, perp_y = -np.sin(angle), np.cos(angle)
    hw = 0.12
    corners = [
        [cx + out_x * 0.05 + perp_x * hw, cy + out_y * 0.05 + perp_y * hw, z_leg],
        [cx + out_x * 0.05 - perp_x * hw, cy + out_y * 0.05 - perp_y * hw, z_leg],
        [cx + out_x * 0.05 - perp_x * hw, cy + out_y * 0.05 - perp_y * hw, z_leg + LEG_LEN],
        [cx + out_x * 0.05 + perp_x * hw, cy + out_y * 0.05 + perp_y * hw, z_leg],
        [cx + out_x * 0.05 - perp_x * hw, cy + out_y * 0.05 - perp_y * hw, z_leg + LEG_LEN],
        [cx + out_x * 0.05 + perp_x * hw, cy + out_y * 0.05 + perp_y * hw, z_leg + LEG_LEN],
    ]
    all_tris.append(np.array([corners]))
    z_foot = z_leg + LEG_LEN
    corners = [
        [cx + out_x * 0.05 + perp_x * 0.4, cy + out_y * 0.05 + perp_y * 0.4, z_foot - 0.1],
        [cx + out_x * 0.05 - perp_x * 0.4, cy + out_y * 0.05 - perp_y * 0.4, z_foot - 0.1],
        [cx + out_x * 0.15 - perp_x * 0.4, cy + out_y * 0.15 - perp_y * 0.4, z_foot],
        [cx + out_x * 0.05 + perp_x * 0.4, cy + out_y * 0.05 + perp_y * 0.4, z_foot - 0.1],
        [cx + out_x * 0.15 - perp_x * 0.4, cy + out_y * 0.15 - perp_y * 0.4, z_foot],
        [cx + out_x * 0.15 + perp_x * 0.4, cy + out_y * 0.15 + perp_y * 0.4, z_foot],
    ]
    all_tris.append(np.array([corners]))

# Grid Fins
z_grid = z_s1 + H_S1 - 3.0
for i in range(4):
    angle = i * np.pi / 2 + np.pi / 4
    all_tris.append(grid_fin(z_grid, angle))

# Interstage
z_inter = z_s1 + H_S1
all_tris.append(cylinder_mesh(R, H_INTER, z_inter, n=64))

# Second Stage
z_s2 = z_inter + H_INTER
all_tris.append(cylinder_mesh(R, H_S2, z_s2, n=64))

# Payload Fairing (ogive)
z_fairing = z_s2 + H_S2
all_tris.append(ogive_mesh(R, H_FAIRING, z_fairing, n_theta=64, n_z=20))

# Tip cap
z_tip = z_fairing + H_FAIRING
all_tris.append(disc_mesh(0.01, z_tip, n=8))


# ── Flatten into OBJ ────────────────────────────────────────────────
tri_data = np.vstack([arr.reshape(-1, 3) for arr in all_tris])
N_tri = tri_data.shape[0] // 3
# tri_data is (N_tri*3, 3) — every 3 rows = 1 triangle
vertices = tri_data
faces = np.arange(N_tri * 3).reshape(-1, 3)

obj_path = OUT / "falcon9.obj"
with open(obj_path, 'w') as f:
    f.write("# SpaceX Falcon 9 Block 5\n")
    f.write(f"# Vertices: {len(vertices)} | Faces: {N_tri}\n")
    f.write("mtllib falcon9.mtl\n")
    f.write("o Falcon9\n")
    for v in vertices:
        f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
    for face in faces:
        f.write(f"f {face[0]+1} {face[1]+1} {face[2]+1}\n")

with open(OUT / "falcon9.mtl", 'w') as f:
    f.write("newmtl white\nKd 0.95 0.95 0.95\nKs 0.1 0.1 0.1\nNs 10\n")
    f.write("newmtl dark\nKd 0.2 0.2 0.2\nKs 0.1 0.1 0.1\nNs 10\n")
    f.write("newmtl red\nKd 0.8 0.1 0.1\nKs 0.2 0.2 0.2\nNs 15\n")

print(f"OBJ written: {obj_path}")
print(f"  Vertices: {len(vertices):,}")
print(f"  Triangles: {N_tri:,}")

# ── 3D Render ───────────────────────────────────────────────────────
fig = plt.figure(figsize=(10, 18), dpi=120)
ax = fig.add_subplot(111, projection='3d')
ax.set_facecolor('#0a0a14')
fig.patch.set_facecolor('#0a0a14')

# Compute vertex counts per component (each original element has N faces)
comp_vert_counts = [arr.reshape(-1, 3).shape[0] for arr in all_tris]
colors = ['#e0e0e0', '#dddddd', '#f5f5f5', '#222222', '#222222',
          '#f5f5f5', '#f5f5f5', '#f5f5f5', '#f5f5f5', '#f5f5f5']
comp_offset = 0
for comp_idx, vcount in enumerate(comp_vert_counts):
    if vcount == 0:
        continue
    # Reconstruct triangles: every 3 vertices = 1 triangle
    comp_verts = tri_data[comp_offset:comp_offset + vcount]
    comp_tris = comp_verts.reshape(-1, 3, 3)
    color = colors[min(comp_idx, len(colors) - 1)]
    poly = Poly3DCollection(comp_tris, alpha=0.85, edgecolor='none', facecolor=color)
    ax.add_collection3d(poly)
    comp_offset += vcount

ax.set_xlim(-R - 1, R + 1)
ax.set_ylim(-R - 1, R + 1)
ax.set_zlim(0, TOTAL_H + 2)
ax.set_xlabel('X (m)', color='gray')
ax.set_ylabel('Y (m)', color='gray')
ax.set_zlabel('Z (m)', color='gray')
ax.tick_params(colors='gray')
ax.set_title('SpaceX Falcon 9 Block 5', color='white', fontsize=16, pad=20)
ax.view_init(elev=8, azim=45)
ax.set_box_aspect([1, 1, 2.5])
for axis in [ax.xaxis, ax.yaxis, ax.zaxis]:
    axis.pane.fill = False
    axis.pane.set_edgecolor('#1a1a2e')
ax.grid(False)
plt.tight_layout()

png_path = OUT / "falcon9.png"
plt.savefig(png_path, dpi=200, bbox_inches='tight', facecolor='#0a0a14')
plt.close()
print(f"Render saved: {png_path}")

print(f"""
╔══════════════════════════════════════════╗
║     SpaceX Falcon 9 Block 5 — Model     ║
╠══════════════════════════════════════════╣
║  Height:     {TOTAL_H} m                        ║
║  Diameter:   {DIAMETER} m                        ║
║  Stages:     2                             ║
║  Engines:    {N_ENGINES}x Merlin 1D (octaweb)     ║
║  Legs:       4 (folded)                    ║
║  Grid fins:  4                             ║
║  Fairing:    Ogive nose cone              ║
╠══════════════════════════════════════════════╣
║  Output:     falcon9.obj + falcon9.png     ║
╚══════════════════════════════════════════════╝
""")

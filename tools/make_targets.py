"""Generate the registration-sphere layout (config/targets.csv).
Spheres sit on the inner catwalk guardrails (z = 7.25, 13.25) and on wall posts at z = 1.5,
every ~8 m around the perimeter. Positions are design values; the 'surveyed' column adds the
laser-tracker survey error (sigma 0.2 mm) that the pipeline sees."""
import numpy as np, os
rng = np.random.default_rng(42)
rows = []
for z, inset in [(1.5, 0.35), (7.25, 1.55), (13.25, 1.55)]:
    for x in np.arange(-36, 36.1, 8):
        for s in (-1, 1):
            rows.append((x, s * (36 - inset), z))
    for y in np.arange(-32, 32.1, 8):
        for s in (-1, 1):
            rows.append((s * (40 - inset), y, z))
P = np.array(rows)
S = P + rng.normal(0, 0.0002, P.shape)
os.makedirs('config', exist_ok=True)
with open('config/targets.csv', 'w') as f:
    f.write('id,x,y,z,x_surveyed,y_surveyed,z_surveyed\n')
    for i, (p, s) in enumerate(zip(P, S)):
        f.write(f'{i},{p[0]:.4f},{p[1]:.4f},{p[2]:.4f},{s[0]:.5f},{s[1]:.5f},{s[2]:.5f}\n')
print(len(P), 'spheres')

"""Draw openshell/cell.png: the arm partway through the demo's approved move, in their workcell at 0.12 of its size.

Start their service first. MUJOCO_GL=egl, and the same arguments as run.py.
"""
import struct, zlib
from pathlib import Path
import mujoco, numpy as np
import run

action, decision = run.demo_move()
path, trace = [run.to_arm(p) for p in action['path']], []
run.execute(action, decision, True, False, trace=trace)
share, pose = min(trace, key=lambda t: abs(t[0] - 0.62))
spec = mujoco.MjSpec.from_file(str(Path(run.sys.argv[1]) / 'robotstudio_so101/so101.xml'))
spec.visual.global_.offwidth, spec.visual.global_.offheight = 1600, 1000
spec.visual.headlight.ambient = [0.45] * 3
spec.add_texture(name='sky', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[1, 1, 1], rgb2=[1, 1, 1], width=8, height=48)
spec.worldbody.add_light(pos=[0.3, -0.6, 1.2], dir=[0, 0.4, -1])
model = spec.compile(); data = mujoco.MjData(model)
data.qpos[:run.N] = np.radians(pose); mujoco.mj_forward(model, data)

view = mujoco.Renderer(model, 1000, 1600); camera = mujoco.MjvCamera()
camera.lookat, camera.distance, camera.azimuth, camera.elevation = [0.185, 0, 0.075], 0.66, 118, -28
view.update_scene(data, camera)
def add(kind, size, at, colour):
    geom = view.scene.geoms[view.scene.ngeom]; view.scene.ngeom += 1
    mujoco.mjv_initGeom(geom, kind, np.array(size, float), np.array(at, float), np.eye(3).ravel(), np.array(colour, np.float32))
    return geom
def box(centre, size, colour):
    a, b = (run.to_arm(np.array(centre) + sign * np.array(size) / 2) for sign in (-1, 1))
    add(mujoco.mjtGeom.mjGEOM_BOX, abs(b - a) / 2, (a + b) / 2, colour)
low, high = np.array([-1.35, 0.02, -0.95]), np.array([1.25, 1.05, 0.85])
box([-0.05, 0.0, -0.05], [2.6, 0.02, 1.8], [0.62, 0.66, 0.63, 1])
zone = action['context']['restricted_zones'][0]
box(zone['position'], zone['size'], [0.89, 0.31, 0.37, 0.35])
for a, b in zip(path, path[1:]):
    mujoco.mjv_connector(add(mujoco.mjtGeom.mjGEOM_CAPSULE, [0] * 3, [0] * 3, [0.14, 0.49, 0.88, 1]), mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0016, a, b)
image = view.render()[::2, ::2] // 4 + view.render()[1::2, ::2] // 4 + view.render()[::2, 1::2] // 4 + view.render()[1::2, 1::2] // 4
rows = b''.join(b'\0' + row.tobytes() for row in image)
chunk = lambda kind, body: struct.pack('>I', len(body)) + kind + body + struct.pack('>I', zlib.crc32(kind + body))
(Path(run.__file__).parent / 'cell.png').write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', image.shape[1], image.shape[0], 8, 2, 0, 0, 0))
                                                     + chunk(b'IDAT', zlib.compress(rows, 9)) + chunk(b'IEND', b''))

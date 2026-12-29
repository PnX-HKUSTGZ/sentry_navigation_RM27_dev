"""Export the frozen SDF visuals to the replay renderer's triangle stream."""

import sys
from pathlib import Path
import xml.etree.ElementTree as X
import numpy as np
from scipy.spatial.transform import Rotation

mesh = next(Path(".sim").glob("*-v2/patched/src/*/rm_27_stimulation/meshes"))
w = X.parse(mesh.parent / "world/RMUC2027_world/RMUC2027_world.world")
vec = lambda s: np.fromstring(s, sep=" ")
ofs = vec(next(n for n in w.iter("include") if n.findtext("name") == "map_visual").findtext("pose"))[:3]
m = X.parse(mesh / "RM27_battlefield_visual/model.sdf")
with open(sys.argv[1], "wb") as out:
    for o in m.iter("visual"):
        pose = vec(o.findtext("pose"))
        rgb = vec(o.findtext("material/diffuse"))[:3]
        g = o.find("geometry")
        if g.find("mesh") is not None:
            f = mesh / g.findtext("mesh/uri")[8:]
            geo = X.parse(f)
            verts = vec(geo.find(".//{*}float_array[@id='positions-array']").text).reshape(-1, 3)
            t = geo.find(".//{*}triangles")
            ind = np.fromstring(t.find("{*}p").text, dtype=np.int32, sep=" ").reshape(
                -1, 3, len(t.findall("{*}input"))
            )[:, :, 0]
        else:
            verts = (
                np.array([[x, y, z] for z in (-1, 1) for y in (-1, 1) for x in (-1, 1)])
                * vec(g.findtext("box/size"))
                / 2
            )
            ind = np.array(
                [
                    [a, b, c]
                    for i, j, k, l in [
                        (0, 1, 3, 2),
                        (4, 5, 7, 6),
                        (0, 1, 5, 4),
                        (2, 3, 7, 6),
                        (0, 2, 6, 4),
                        (1, 3, 7, 5),
                    ]
                    for a, b, c in [(i, j, k), (k, l, i)]
                ]
            )
        v = Rotation.from_quat(pose[3:]).apply(verts) + pose[:3] + ofs
        np.hstack([v[ind].reshape(-1, 9), np.tile(rgb, (len(ind), 1))]).astype("f").tofile(out)

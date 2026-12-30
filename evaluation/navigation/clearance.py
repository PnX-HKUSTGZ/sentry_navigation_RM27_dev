#!/usr/bin/env python3
"""Post-run, sampled triangle distances from field and vehicle collision meshes."""
import argparse
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import struct
import subprocess
import xml.etree.ElementTree as xml
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull
from report import ROOT, opening_reference, corridor_mask, sha
from hinge import upright_windows

UPRIGHT = 1 << 31

PARTS = ["chassis_body", "chassis_armor", "yaw_body", "yaw_sensors", "roll_body",
         "wheel_1", "wheel_2", "wheel_3", "wheel_4"]


def stl(path):
    dtype = np.dtype([("n", "3<f4"), ("p", "(3,3)<f4"), ("a", "<u2")])
    with path.open("rb") as f:
        f.seek(80)
        count, = struct.unpack("<I", f.read(4))
        if not 0 < count <= 300000 or path.stat().st_size != 84 + count*50:
            raise ValueError("Bad collision mesh "+str(path))
        vertices = np.fromfile(f, dtype, count=count)["p"].reshape(-1, 3).astype(float)
    if not np.isfinite(vertices).all():
        raise ValueError("Invalid vertices")
    return vertices


def box(size):
    corners = np.indices((2,)*3).reshape(3,-1).T - .5
    faces = [[0,2,3,1], [4,5,7,6], [0,1,5,4], [2,6,7,3], [0,4,6,2], [1,3,7,5]]
    return (corners*size)[np.asarray(faces)[:, [0,1,2,0,2,3]].ravel()]


def boundary_boxes(world):
    """The four independent static models live outside map_collision."""
    names = set()
    for model in world.findall(".//world/model"):
        name = model.get("name", "")
        links = model.findall("link")
        if (not name.startswith("boundary_") or name in names or
                model.findtext("static") != "1" or model.find("pose") is not None or
                len(links) != 1 or len(links[0].findall("collision")) != 1):
            raise ValueError("Unexpected world model "+name)
        names.add(name)
        link = links[0]
        shape = link.find("collision")
        pose = np.fromstring(link.findtext("pose",""), sep=" ")
        size = np.fromstring(shape.findtext("geometry/box/size",""), sep=" ")
        if (len(pose) != 6 or len(size) != 3 or not np.isfinite(pose).all() or
                not np.isfinite(size).all() or (size <= 0).any() or np.any(pose[3:]) or
                shape.find("pose") is not None or link.find("pose").attrib):
            raise ValueError("Unexpected boundary placement "+name)
        yield name, box(size)+pose[:3]
    if names != {"boundary_"+side for side in ("front","back","left","right")}:
        raise ValueError("Incomplete boundary models")


def field(sim):
    directory = sim/"meshes/RM27_battlefield_collision"
    world = xml.parse(sim/"world/RMUC2027_world/RMUC2027_world.world")
    yield from boundary_boxes(world)
    offset = next(n.findtext("pose") for n in world.findall(".//include")
                  if n.findtext("name")=="map_collision")
    pose = np.fromstring(offset, sep=" ")
    if len(pose) != 6 or np.any(pose[3:]):
        raise ValueError("Unsupported battlefield placement")
    for entry in xml.parse(directory/"model.sdf").findall(".//collision"):
        if entry.find("pose").get("rotation_format") != "quat_xyzw":
            raise ValueError("Unexpected collision pose")
        p = np.fromstring(entry.findtext("pose"),sep=" ")
        if entry.find("geometry/box") is not None:
            vertices = box(np.fromstring(entry.findtext("geometry/box/size"),sep=" "))
        else:
            mesh = entry.find("geometry/mesh")
            if mesh is None or mesh.find("scale") is not None:
                raise ValueError("Unexpected collision shape")
            vertices = stl(directory/"meshes/collision"/Path(mesh.findtext("uri")).name)
        yield entry.get("name"), Rotation.from_quat(p[3:]).apply(vertices)+p[:3]+pose[:3]


def vehicle(sim):
    # Fixed wheel joints and scale 1 follow the pinned simulation xacro.
    urdf = xml.parse(sim/"urdf/simulation_waking_robot.xacro")
    pivot = np.fromstring(urdf.find(".//joint[@name='gimbal_roll_joint']/origin").get("xyz"),sep=" ")
    ns = {"xacro":"http://www.ros.org/wiki/xacro"}
    wheel = float(urdf.find(".//xacro:property[@name='wheel_center_offset']",ns).get("value"))
    vertices=[]
    for i,name in enumerate(PARTS):
        v = stl(sim/("meshes/rm27_sentry_collision/"+name+".stl"))
        if i>=5:
            x,y,z = [(1,-1,-1),(-1,1,-1),(-1,-1,1),(1,1,1)][i-5]
            v = Rotation.from_euler("xyz",[0,np.pi/2,z*np.pi/4]).apply(v)+wheel*np.array([x,y,0])
        vertices.append(v)
    return pivot,vertices


def perimeter_model(walls, parts):
    """Supporting planes and the planar hull of the fixed chassis and wheels."""
    axes = {}
    for name, mesh in walls.items():
        # The arena contains the origin. Each box has one thin planar axis.
        xy = mesh[:, :2]
        axis = int(np.argmin(np.ptp(xy, axis=0)))
        sign = 1 if xy[:, axis].mean() > 0. else -1
        distance = float((sign*xy[:, axis]).min())
        if distance <= 0. or (axis, sign) in axes:
            raise ValueError("Invalid boundary half-space")
        axes[axis, sign] = (name, distance)
    if len(axes) != 4:
        raise ValueError("Incomplete boundary half-spaces")
    points = np.concatenate([v[:, :2] for name, v in zip(PARTS, parts, strict=True)
                             if name.startswith(("wheel_", "chassis_"))])
    return axes, points[ConvexHull(points).vertices]


def requested_perimeter(model, target):
    """Signed side margin of a requested level pose, not an observed contact."""
    axes, hull = model
    name, x, y = target[:3]
    yaw = target[3] if len(target) > 3 else 0.
    c, s = np.cos(yaw), np.sin(yaw)
    xy = hull @ np.array([[c, s], [-s, c]]) + [x, y]
    gap, wall = min((distance-float((sign*xy[:, axis]).max()), wall)
                    for (axis, sign), (wall, distance) in axes.items())
    return dict(name=name, field=wall, margin_m=gap)


def classify(mesh, openings, floors):
    """Group field objects only for the two passage-specific scores."""
    roof=side=0
    for index,(opening,floor) in enumerate(zip(openings,floors)):
        center,axis,normal,length,width,minus,plus=opening
        delta=mesh[:,:2]-center
        s=delta @ axis
        if s.min()>plus+.2 or s.max() < -minus-.2:
            continue
        u=delta @ normal
        z=mesh[:,2]-floor
        if z.max()<.051 or z.min()>.49:
            continue
        if (z.min()>.175 and s.min()<length*.5+.10 and s.max()>-length*.5-.10
                and u.min()<-.18 and u.max()>.18):
            roof |= 1<<index
        if any(.21 < np.min(u*d) < width*.5+.19 for d in (-1,1)):
            side |= 1<<index
    return roof,side


def build_scene(sim,openings):
    metadata=json.loads((ROOT/".work/map/terrain.json").read_text())
    floors=[g["floor"] for g in metadata["gates"]]
    names=[]
    geometry=bytearray()
    def append(vertices,top=0,rails=0):
        geometry.extend(struct.pack("<III",len(vertices)//3,top,rails))
        geometry.extend(np.ascontiguousarray(vertices,dtype="<f8").tobytes())
    walls = {}
    for name, vertices in field(sim):
        if name.startswith("boundary_"):
            walls[name] = vertices
        names.append(name)
        append(vertices,*classify(vertices,openings,floors))
    pivot,parts=vehicle(sim)
    for v in parts:
        append(v)
    if len(names)!=611:
        raise ValueError("Wrong frozen field model")
    return names,pivot,geometry,perimeter_model(walls,parts)


def on_level(gate, details):
    """Diagnostic only. A sloped road can extend up into the wheel band."""
    return (gate == 0) & (np.linalg.norm(details[:,:2],axis=1)<.8)


def observations(snapshot,openings,windows=()):
    rows=list(csv.DictReader(io.StringIO(snapshot.decode())))
    if not rows or "joint_dt" not in rows[0]:
        raise ValueError("Use a completed evaluation recorded with --cad")
    labels=np.array([r["leg"] for r in rows])
    trace=np.array([[float(r[k]) for k in ("ros_s","x_m","y_m","z_m","yaw")] for r in rows])
    gate=np.zeros(len(rows),dtype=np.uint32)
    for i,opening in enumerate(openings):
        mask=corridor_mask(trace,opening)[0]
        if gate[mask].any():
            raise ValueError("Overlapping scoring bands")
        gate[mask]=1<<i
    for start,end,_ in windows:
        mask=(trace[:,0]>=start) & (trace[:,0]<end)
        if gate[mask].any():
            raise ValueError("Upright motion in a protected passage")
        gate[mask]=UPRIGHT
    valid=np.array([bool(r["joint_dt"]) and abs(float(r["joint_dt"]))<=.015 for r in rows])
    fields=["x_m","y_m","z_m","qx","qy","qz","qw","joint_yaw","joint_roll"]
    details=np.full((len(rows),6),np.nan)
    if np.any(valid):
        # Base tilt is independent of the yaw and roll encoders. Attach
        # attitude, height and speed from the very same simulation tick
        # as the closest CAD observation. Do not use a nearby status row.
        pose=np.array([[float(row[k]) for k in ("qx","qy","qz","qw","speed","joint_yaw","joint_roll")]
                       for row,keep in zip(rows,valid) if keep])
        if not np.isfinite(pose).all():
            raise ValueError("Nonfinite CAD observation")
        tilt=Rotation.from_quat(pose[:,:4]).as_euler("xyz", degrees=True)[:,:2]
        details[valid]=np.column_stack((tilt,trace[valid,3],pose[:,4:]))
    # Test wheels against elevated geometry in ordinary level travel as
    # well. Do not relabel any trace row as a protected crossing or mix
    # these auxiliary distances into the gate or upright-link intervals.
    flags=gate.copy()
    flags[on_level(gate,details)]=UPRIGHT
    states=bytearray()
    for i in np.flatnonzero(valid):
        states.extend(struct.pack("<9dI",*[float(rows[i][k]) for k in fields],flags[i]))
    return labels,trace[:,0],gate,valid,states,details


def distances(kernel, names, pivot, geometry, states, jobs):
    """Run the same sealed per-pose mesh query in parallel, keeping input order."""
    poses = np.frombuffer(states, dtype=f"V{struct.calcsize('<9dI')}")
    if not 0 < len(poses) <= 200000 or jobs < 1:
        raise ValueError("invalid clearance workload")
    # Stride to distribute expensive tunnel poses evenly. Each kernel
    # builds its own BVH, so don't split very short traces unnecessarily.
    n = min(jobs, max(1, len(poses)//512), os.cpu_count() or 1)

    def query(i):
        group = poses[i::n]
        header = struct.pack("<III3d", 0x52323743, len(names), len(group), *pivot)
        out = subprocess.run([kernel], input=header+geometry+group.tobytes(),
                             stdout=subprocess.PIPE, check=True)
        return np.frombuffer(out.stdout, dtype="<f8").reshape(len(group), 3, 3)

    if n == 1:
        return query(0)
    from concurrent.futures import ThreadPoolExecutor
    data = np.empty((len(poses), 3, 3))
    with ThreadPoolExecutor(max_workers=n) as workers:
        for i, group in enumerate(workers.map(query, range(n))):
            data[i::n] = group
    return data


def analyse(folder,scene,openings,kernel,jobs=1):
    run=json.loads((folder/"trial.json").read_text())
    digest=sha(Path(os.environ["RM27_SIM_PREFIX"]).parent/"SHA256SUMS")
    if run.get("sim_digest")!=digest:
        raise ValueError("Select the same simulator version as the trace")
    names,pivot,geometry,perimeter=scene
    snapshot=(folder/"trace.csv").read_bytes()
    status=folder/"status.jsonl"
    windows=list(upright_windows(list(map(json.loads,status.read_text().splitlines()))))
    labels,times,gate,valid,states,details=observations(snapshot,openings,windows)
    data=np.full((len(labels),3,3),np.nan)
    data[valid]=distances(kernel, names, pivot, geometry, states, jobs)
    def nearest(mask,category):
        choose=np.flatnonzero(mask & valid & (data[:,category,1]>=0))
        if not len(choose):
            return None
        i=choose[np.argmin(data[choose,category,0])]
        gap,field_id,part_id=data[i,category]
        roll,pitch,height,speed,joint_yaw,joint_roll=map(float,details[i])
        return dict(m=float(gap),time=float(times[i]),field=names[int(field_id)],part=PARTS[int(part_id)],
                    base_roll_deg=roll,base_pitch_deg=pitch,base_z_m=height,speed_mps=speed,
                    joint_yaw_rad=joint_yaw,joint_roll_rad=joint_roll,
                    touch_samples=int((data[choose,category,0]<=1.e-7).sum()))
    upright=[]
    for start,end,complete in windows:
        mask=(times>=start) & (times<end)
        closest=nearest(mask,2)
        coverage=np.diff(np.r_[start,times[mask & valid],end]).max()
        tilt=np.linalg.norm(details[mask & valid,:2],axis=1)
        level=bool(len(tilt) and tilt.max()<3.)
        verified=bool(complete and level and coverage<=.06 and valid[mask].all() and
                      closest and closest["m"]>1.e-7 and closest["touch_samples"]==0)
        upright.append(dict(start=start,end=end,samples=int(mask.sum()),complete=complete,
                            level=level,largest_gap_s=float(coverage),nearest=closest,
                            peak_tilt_deg=float(tilt.max()) if len(tilt) else None,verified=verified))
    legs=[]
    level_rows=on_level(gate,details)
    for name in dict.fromkeys(labels):
        mask=labels==name
        passages=[]
        for number in np.unique(gate[mask]):
            if number and number!=UPRIGHT:
                hit=mask & (gate==number)
                attitude=np.abs(details[hit & valid,:2])
                roll,pitch=map(float,attitude.max(axis=0)) if len(attitude) else (None,None)
                passages.append(dict(gate=int(number).bit_length()-1, samples=int(hit.sum()),
                              peak_roll_deg=roll,peak_pitch_deg=pitch,
                              missing=int((hit & ~valid).sum()),body=nearest(hit,0),roof=nearest(hit,1),
                              side=nearest(hit,2)))
        legs.append(dict(name=name,samples=int(mask.sum()),missing=int((mask & ~valid).sum()),
                         level_samples=int((mask & level_rows).sum()),level_side=nearest(mask & level_rows,2),
                         body=nearest(mask,0), passages=passages))
    return dict(run=folder.parent.name+"/"+folder.name,sim=run["sim_version"],sim_digest=digest,
                requested_perimeter=[requested_perimeter(perimeter,t) for t in run["route"]],
                field_meshes=len(names),boundaries=[n for n in names if n.startswith("boundary_")],
                trace=hashlib.sha256(snapshot).hexdigest(),closed="sim_exit" in run, scorer=sha(Path(__file__)),
                kernel=sha(kernel),samples=len(valid),missing=int((~valid).sum()),legs=legs,
                status=sha(status),upright=upright)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials",nargs="+",type=Path)
    parser.add_argument("--output",type=Path)
    options=parser.parse_args()
    kernel=ROOT/".work/clearance"
    sim=Path(os.environ["RM27_BASE"]).parents[1]/"pnx-stimulation/rm_27_stimulation"
    openings=opening_reference()
    scene=build_scene(sim,openings)
    results=[analyse(folder,scene,openings,kernel) for folder in options.trials]
    text=json.dumps(results,ensure_ascii=False,indent=2,allow_nan=False)
    print(text)
    if options.output:
        options.output.write_text(text+"\n")


if __name__=="__main__":
    main()

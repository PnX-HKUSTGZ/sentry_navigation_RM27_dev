"""One-time, development-only generation of the RViz visual meshes from the RM27 CAD."""

from pathlib import Path
import sys
import vtk

out = Path(__file__).resolve().parents[1] / "src/sentry_real_rviz/meshes"
for source in sorted(Path(sys.argv[1]).glob("*.stl")):
    mesh = vtk.vtkSTLReader()
    mesh.SetFileName(str(source))
    mesh.Update()
    triangles = mesh.GetOutput().GetNumberOfCells()
    q = vtk.vtkQuadricDecimation()
    q.SetInputConnection(mesh.GetOutputPort())
    q.SetTargetReduction(max(0.0, 1.0 - (15500 if source.stem == "wheels" else 7500) / triangles))
    q.VolumePreservationOn()
    q.Update()
    write = vtk.vtkSTLWriter()
    write.SetFileTypeToBinary()
    write.SetInputConnection(q.GetOutputPort())
    write.SetFileName(str(out / source.name))
    write.Write()
    print(source.name, triangles, q.GetOutput().GetNumberOfCells())

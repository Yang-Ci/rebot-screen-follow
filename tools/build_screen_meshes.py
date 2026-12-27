"""Build lightweight viewer-only STL files from the existing visual URDF (VTK 9)."""
from pathlib import Path
import sys

import vtk


PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
from tools.project_assets import screen_mesh_names
DESCRIPTION = PROJECT / 'assets/robot/description'
OUTPUT = PROJECT / 'web/screen-meshes'


def simplify(source, output):
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(source))
    reader.Update()
    count = reader.GetOutput().GetNumberOfCells()
    # Preserve the silhouette of the long links and the small colored inserts.
    budget = min(1500, max(180, round(count * .04)))
    reducer = vtk.vtkQuadricDecimation()
    reducer.SetInputConnection(reader.GetOutputPort())
    reducer.SetTargetReduction(1 - min(1., budget / count))
    reducer.Update()
    result = reducer.GetOutput()
    if not result.GetNumberOfCells():
        raise RuntimeError(f'Empty mesh: {source}')
    writer = vtk.vtkSTLWriter()
    writer.SetInputData(result)
    writer.SetFileName(str(output))
    writer.SetFileTypeToBinary()
    if not writer.Write():
        raise RuntimeError(f'Failed to write {output}')
    return count, result.GetNumberOfCells()


def main():
    OUTPUT.mkdir(exist_ok=True)
    counts = [simplify(DESCRIPTION / 'meshes_rs' / name, OUTPUT / name) for name in screen_mesh_names(PROJECT)]
    print('Visual triangles:', sum(x for x, _ in counts), '->', sum(y for _, y in counts))


if __name__ == '__main__':
    main()

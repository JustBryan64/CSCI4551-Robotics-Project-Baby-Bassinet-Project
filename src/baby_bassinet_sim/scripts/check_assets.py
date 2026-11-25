"""Check local model references, mesh indices and dynamic inertia without ROS."""

from pathlib import Path
import ast
import math
import xml.etree.ElementTree as ET


def check_assets():
    package = Path(__file__).resolve().parents[1]
    assets = package / 'assets'
    models = sorted(assets.glob('*/model.sdf'))
    assert models, 'No models found'
    references = 0
    for sdf in models:
        model = ET.parse(sdf).getroot().find('model')
        assert model is not None, sdf
        assert model.get('name') == sdf.parent.name, sdf
        config = ET.parse(sdf.with_name('model.config')).getroot()
        assert config.findtext('sdf') == sdf.name, sdf
        for link in model.findall('link'):
            assert link.findall('visual'), sdf
            assert link.findall('collision'), sdf
            if model.findtext('static') == 'false':
                inertial = link.find('inertial')
                assert inertial is not None, sdf
                mass = float(inertial.findtext('mass'))
                assert math.isfinite(mass) and mass > 0, sdf
                diagonal = []
                for axis in ('ixx', 'iyy', 'izz'):
                    value = float(inertial.findtext(f'inertia/{axis}'))
                    assert math.isfinite(value) and value > 0, sdf
                    diagonal.append(value)
                for index, value in enumerate(diagonal):
                    assert value <= sum(diagonal) - value + 1e-10, sdf
                for axis in ('ixy', 'ixz', 'iyz'):
                    assert float(inertial.findtext(f'inertia/{axis}')) == 0, sdf
        for dimension in model.findall('.//box/size'):
            values = [float(number) for number in dimension.text.split()]
            assert len(values) == 3 and all(value > 0 for value in values), sdf
        for uri in model.findall('.//uri') + model.findall('.//albedo_map'):
            assert uri.text.startswith('model://'), uri.text
            path = assets / uri.text.removeprefix('model://')
            assert path.is_file(), path
            references += 1
            if path.suffix == '.obj':
                lines = path.read_text().splitlines()
                for line in lines:
                    if line.startswith('mtllib '):
                        library = path.with_name(line.partition(' ')[2])
                        assert library.is_file(), library
                        for material_line in library.read_text().splitlines():
                            if material_line.startswith('map_Kd '):
                                texture = library.with_name(material_line.partition(' ')[2])
                                assert texture.is_file(), texture
                vertices = [line for line in lines if line.startswith('v ')]
                faces = [line for line in lines if line.startswith('f ')]
                coordinates = [line for line in lines if line.startswith('vt ')]
                normals = [line for line in lines if line.startswith('vn ')]
                assert vertices and faces, path
                for face in faces:
                    corners = face.split()[1:]
                    assert len(corners) == 3, path
                    for corner in corners:
                        indices = corner.split('/')
                        assert 1 <= int(indices[0]) <= len(vertices), path
                        if len(indices) > 1 and indices[1]:
                            assert 1 <= int(indices[1]) <= len(coordinates), path
                        if len(indices) > 2 and indices[2]:
                            assert 1 <= int(indices[2]) <= len(normals), path

    for world_file in sorted((package / 'worlds').glob('bassinet*.sdf')):
        world = ET.parse(world_file).getroot().find('world')
        names = [model.get('name') for model in world.findall('model')]
        for include in world.findall('include'):
            name = include.findtext('name')
            assert name and name not in names, f'Duplicate entity: {name}'
            names.append(name)
            uri = include.findtext('uri')
            assert uri.startswith('model://'), uri
            assert (assets / uri.removeprefix('model://') / 'model.sdf').is_file(), uri
            pose = [float(number) for number in include.findtext('pose').split()]
            assert len(pose) == 6 and all(math.isfinite(number) for number in pose), name
            references += 1

    launch = (package / 'launch/project.launch.py').read_text()
    ast.parse(launch)
    assert "str(project / 'assets')" in launch, 'Missing resource path'
    assert 'DIRECTORY assets ' in (package / 'CMakeLists.txt').read_text(), 'Missing asset install'
    print(f'PASS: {len(models)} models, {references} local references, OBJ faces, '
          'dynamic inertias, unique world entities and launch syntax.')
    print('Gazebo parser, rendering and physics runtime checks still require the Ubuntu VM.')


if __name__ == '__main__':
    check_assets()

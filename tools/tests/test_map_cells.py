"""tools/map_cells.py: the map's static cells (no ROS)."""

import struct

import map_cells
import numpy as np
import yaml

WORLD = """<sdf version="1.9"><world name="aav">
  <include><uri>model://stop_sign</uri><name>stop_sign_0</name>
    <pose>10.5 3.2 0 0 0 1.5708</pose></include>
  <include><uri>model://tree</uri><name>t</name><pose>1 1 0 0 0 0</pose></include>
</world></sdf>"""


def pcd(points, kind='binary'):
    head = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
            f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\n'
            f'DATA {kind}\n')
    if kind == 'ascii':
        return (head + ''.join(' '.join(str(v) for v in p) + '\n' for p in points)).encode()
    return head.encode() + np.asarray(points, dtype='<f4').tobytes()


def test_a_pcd_reads_binary_and_ascii():
    pts = [[1.0, 2.0, 3.0], [-4.5, 0.25, 7.0]]
    assert np.allclose(map_cells.read_pcd(pcd(pts)), pts)
    assert np.allclose(map_cells.read_pcd(pcd(pts, 'ascii')), pts)


def test_only_the_stop_signs_are_included():
    found = map_cells.includes(WORLD, 'stop_sign')
    assert found == [(10.5, 3.2, 0.0, 0.0, 0.0, 1.5708)]


def test_a_signs_body_is_its_post_and_its_plate():
    p = map_cells.sign_points(WORLD)
    # The post from the ground to 2 m, the 0.75 m plate's top at 2.375 m.
    assert p[:, 2].min() < 0.05 and abs(p[:, 2].max() - 2.375) < 1e-3
    # Placed at the include, turned a quarter: the plate spans x (it faced +x, now +y).
    assert abs(p[:, 0].mean() - 10.5) < 0.1 and abs(p[:, 1].mean() - 3.2) < 0.1
    assert p[:, 0].max() - p[:, 0].min() > 0.7
    assert p[:, 1].max() - p[:, 1].min() < 0.1


def test_cells_go_to_their_chunks_once_each():
    pts = np.array([[0.2, 0.3, 0.1], [0.7, 0.9, 0.4], [64.5, 1.5, 2.2], [-0.5, 0.5, -0.5]])
    by = map_cells.cells_by_chunk(pts, (0.0, 0.0), 64.0)
    assert sorted(by) == [(-1, 0), (0, 0), (1, 0)]
    assert by[(0, 0)].tolist() == [[0, 0, 0]]
    assert by[(1, 0)].tolist() == [[0, 1, 2]]
    assert by[(-1, 0)].tolist() == [[63, 0, -1]]


def test_a_file_reads_back():
    cells = np.array([[0, 0, 0], [63, 12, -2], [5, 6, 30]])
    data = map_cells.encode(cells)
    assert data[:4] == b'AAVC' and len(data) == 16 + 12
    assert struct.unpack_from('<fI', data, 8) == (1.0, 3)
    side, back = map_cells.decode(data)
    assert side == 1.0 and back.tolist() == cells.tolist()


def test_build_writes_the_layer_and_the_manifest(tmp_path):
    chunks = tmp_path / 'chunks'
    (chunks / 'ndt').mkdir(parents=True)
    (chunks / 'ndt' / '0_0.pcd').write_bytes(pcd([[3.0, 4.0, 5.0]]))
    (chunks / 'chunks.yaml').write_text(
        '# RavenTiles\nversion: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {ndt: 1}\n')
    (tmp_path / 'campus.sdf').write_text(WORLD)
    n, total = map_cells.build(tmp_path)
    assert n == 1 and total > 3
    manifest = (chunks / 'chunks.yaml').read_text()
    assert manifest.startswith('# RavenTiles\n')
    assert yaml.safe_load(manifest)['layers'] == {'ndt': 1, 'cells': 1}
    _, cells = map_cells.decode((chunks / 'cells' / '0_0.bin').read_bytes())
    assert [3, 4, 5] in cells.tolist()

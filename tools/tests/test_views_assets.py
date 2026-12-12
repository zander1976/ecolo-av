"""tools/views_assets.py: the campus files gzipped once, beside themselves."""

import gzip
import os

import views_assets


def campus(tmp_path):
    """Return a small campus: a world file, a big mesh, a small one, a picture."""
    (tmp_path / 'meshes').mkdir()
    (tmp_path / 'textures').mkdir()
    (tmp_path / 'campus.sdf').write_text('<sdf/>\n' * 10_000)
    (tmp_path / 'meshes' / 'road.obj').write_text('v 0 0 0\n' * 20_000)
    (tmp_path / 'meshes' / 'tiny.obj').write_text('v 0 0 0\n')
    (tmp_path / 'textures' / 'road.png').write_bytes(os.urandom(100_000))
    return tmp_path


def test_big_text_files_are_gzipped_and_pictures_left(tmp_path):
    root = campus(tmp_path)
    assert views_assets.main([str(root)]) == 0
    gz = root / 'meshes' / 'road.obj.gz'
    assert gzip.decompress(gz.read_bytes()) == (root / 'meshes' / 'road.obj').read_bytes()
    assert (root / 'campus.sdf.gz').exists()
    assert not (root / 'meshes' / 'tiny.obj.gz').exists()
    assert not (root / 'textures' / 'road.png.gz').exists()


def test_only_missing_or_old_ones_are_made_again(tmp_path):
    root = campus(tmp_path)
    views_assets.main([str(root)])
    mesh = root / 'meshes' / 'road.obj'
    assert not views_assets.stale(mesh)
    later = mesh.stat().st_mtime + 10
    os.utime(mesh, (later, later))
    assert views_assets.stale(mesh)
    assert [p.name for p in views_assets.candidates(root) if views_assets.stale(p)] == ['road.obj']


def test_a_file_gzip_cannot_shrink_keeps_no_gz(tmp_path):
    root = campus(tmp_path)
    noise = root / 'meshes' / 'noise.obj'
    noise.write_bytes(os.urandom(64 * 1024))
    assert views_assets.pack(noise) == (64 * 1024, 64 * 1024)
    assert not noise.with_name('noise.obj.gz').exists()


def test_every_chunk_file_gets_a_gz_whatever_its_size(tmp_path):
    root = campus(tmp_path)
    (root / 'chunks' / 'scene').mkdir(parents=True)
    (root / 'chunks' / 'chunks.yaml').write_text('size: 64\n')
    small = root / 'chunks' / 'scene' / '0_0.bin'
    small.write_bytes(b'AAVS' + bytes(200))
    assert views_assets.chunk_files(root) == [small]
    views_assets.main([str(root)])
    gz = small.with_name('0_0.bin.gz')
    assert gzip.decompress(gz.read_bytes()) == small.read_bytes()
    assert not views_assets.stale(small)
    # No brotli program given: nothing made, and said by the count.
    assert views_assets.brotli_beside([small], program='') == 0


def test_a_tiny_chunk_gzip_makes_bigger_is_made_once(tmp_path):
    """A 32-byte cells/ chunk: its .gz is kept, so a second run makes nothing."""
    root = campus(tmp_path)
    (root / 'chunks' / 'cells').mkdir(parents=True)
    tiny = root / 'chunks' / 'cells' / '-1_23.bin'
    tiny.write_bytes(os.urandom(32))
    views_assets.main([str(root)])
    gz = tiny.with_name('-1_23.bin.gz')
    assert gz.stat().st_size > tiny.stat().st_size
    assert gzip.decompress(gz.read_bytes()) == tiny.read_bytes()
    assert not views_assets.stale(tiny)
    made = gz.stat().st_mtime_ns
    views_assets.main([str(root)])
    assert gz.stat().st_mtime_ns == made


def test_a_br_made_is_not_stale_the_next_time(tmp_path):
    """Brotli copies its source's time to the second: the .br must still count as new."""
    source = tmp_path / '0_0.bin'
    source.write_bytes(b'AAVS' + bytes(200))
    os.utime(source, ns=(1_733_300_000_900_000_000,) * 2)
    fake = tmp_path / 'brotli'
    # As brotli -k does: the .br, then the source's time on it (whole seconds).
    fake.write_text('#!/bin/sh\nfor f in "$@"; do case "$f" in -*|9) ;; *)\n'
                    '  cp "$f" "$f.br"; touch -t 202412040833.20 "$f.br";; esac; done\n')
    fake.chmod(0o755)
    assert views_assets.brotli_beside([source], program=str(fake)) == 1
    assert not views_assets.stale(source, '.br')


def test_no_campus_is_said(tmp_path, capsys):
    assert views_assets.main([str(tmp_path)]) == 1
    assert 'pixi run campus' in capsys.readouterr().err

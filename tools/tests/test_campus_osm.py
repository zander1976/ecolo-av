"""campus_osm.py: the campus box round our datum, and metres <-> degrees."""

from pathlib import Path

import campus_osm
import pytest

ROOT = Path(__file__).resolve().parents[2]
NAVSAT = ROOT / 'ros' / 'pose' / 'aav_localization' / 'config' / 'navsat.yaml'
DATUM = (45.3860, -75.6960)


def test_the_datum_comes_from_navsat_yaml():
    lat, lon, yaw = campus_osm.datum_from_navsat(NAVSAT.read_text())
    assert 45.3 < lat < 45.5 and -75.8 < lon < -75.6       # Carleton
    assert yaw == 0.0                                      # x stays east (navsat.yaml)


@pytest.mark.parametrize('text', ['no datum here', 'datum: [1.0, 2.0]', 'datum: [99, 0, 0]'])
def test_a_bad_datum_is_refused(text):
    with pytest.raises(ValueError):
        campus_osm.datum_from_navsat(text)


def test_metres_to_degrees_and_back():
    lat, lon, alt = campus_osm.enu_to_geodetic(*DATUM, 70.0, -300.0, 120.0, 4.0)
    assert lat > DATUM[0] and lon < DATUM[1]                # north and west
    assert alt == pytest.approx(74.0)
    back = campus_osm.geodetic_to_enu(*DATUM, 70.0, lat, lon, alt)
    assert back[:2] == pytest.approx((-300.0, 120.0), abs=1e-6)
    assert back[2] == pytest.approx(4.0, abs=0.01)          # the Earth falls away: 8 mm here


def test_a_degree_of_latitude_is_111_km():
    _, north, _ = campus_osm.geodetic_to_enu(*DATUM, 0.0, DATUM[0] + 1.0, DATUM[1], 0.0)
    assert north == pytest.approx(111_150.0, rel=2e-3)


def test_the_box_holds_the_datum_and_is_the_right_size():
    w, s, e, n = campus_osm.bbox(*DATUM)
    assert w < DATUM[1] < e and s < DATUM[0] < n
    west, south, _ = campus_osm.geodetic_to_enu(*DATUM, 0.0, s, w, 0.0)
    east, north, _ = campus_osm.geodetic_to_enu(*DATUM, 0.0, n, e, 0.0)
    assert (west, south, east, north) == pytest.approx((-900, -900, 700, 700), abs=1.0)
    with pytest.raises(ValueError):
        campus_osm.bbox(*DATUM, around=(-1, 0, 0, 0))


def test_the_helper_prints_the_box(capsys):
    campus_osm.main([str(NAVSAT)])
    lat, lon, w, s, e, n = (float(v) for v in capsys.readouterr().out.split())
    assert w < lon < e and s < lat < n

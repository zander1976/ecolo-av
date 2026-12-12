"""
The views in a browser: two builds, one loader (docs/designs/2026-12-05_screens-in-the-browser.md).

`pixi run web-views` builds ros/hud/aav_web_views/dist/ (not in git): the loader
(index.html), manifest.json and a folder per build named by its hash, a .br and a .gz
beside every file, as aav_web --views sends them. With no dist/ here (CI's main job, a
fresh clone) the build's checks are skipped; the page and the scripts are checked always.

The size only warns (DQ2: no hard limit, the first load is cached): above 15 MB brotli a
build, a warning in the test log, never a failure.
"""

import json
from pathlib import Path
import re
import shutil
import subprocess
import warnings

import pytest
import web_views_check

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / 'ros' / 'hud' / 'aav_web_views'
DIST = APP / 'dist'
WARN_BYTES = 15 * 1000 * 1000


def built():
    if not (DIST / 'manifest.json').is_file():
        pytest.skip('no dist/: pixi run web-views builds it')
    return json.loads((DIST / 'manifest.json').read_text())


def test_the_manifest_names_each_builds_files_in_a_hashed_folder():
    manifest = built()
    assert manifest['version'] == 1
    assert 'webgl2' in manifest['builds'], 'the fallback is always built'
    for gl, build in manifest['builds'].items():
        assert gl in ('webgpu', 'webgl2')
        for kind in ('js', 'wasm'):
            folder, name = build[kind].split('/')
            assert re.fullmatch(gl + r'-[0-9a-f]{12}', folder), folder
            assert (DIST / folder / name).is_file(), build[kind]
        assert build['wasm_bytes'] == (DIST / build['wasm']).stat().st_size


def test_every_file_has_its_brotli_and_gzip_beside_it():
    built()
    files = [f for f in DIST.rglob('*') if f.is_file() and f.suffix not in ('.br', '.gz')]
    for kind in ('.br', '.gz'):
        missing = [str(f.relative_to(DIST)) for f in files
                   if not f.with_name(f.name + kind).is_file()]
        assert not missing, f'no {kind} beside: {missing} (tools/web_views.sh makes them)'


def test_a_build_over_15_mb_brotli_only_warns():
    manifest = built()
    for gl, build in manifest['builds'].items():
        size = sum((DIST / (build[k] + '.br')).stat().st_size for k in ('js', 'wasm'))
        if size > WARN_BYTES:
            warnings.warn(f'{gl}: {size / 1e6:.1f} MB brotli, over 15 MB (DQ2: a warning)')


def test_the_loader_reads_the_manifest_and_falls_back():
    page = (APP / 'index.html').read_text()
    assert page.count('<canvas') == 1 and 'id="views"' in page
    assert 'http://' not in page and 'https://' not in page, 'nothing from the internet'
    # No build's file name is fixed: the manifest names them.
    assert 'manifest.json' in page and 'aav_web_views.js' not in page
    assert 'navigator.gpu' in page and 'requestAdapter' in page
    for name in ('window.aavStarted', 'window.aavFailed', 'sessionStorage', 'START_LIMIT_S',
                 'module_or_path', 'Using exceptions for control flow'):
        assert name in page, name


def test_the_loading_screen_says_what_happens():
    page = (APP / 'index.html').read_text()
    # From the first byte, before the app: the card, its three steps and a bar.
    for part in ('id="loading"', 'id="s-app"', 'id="s-start"', 'id="s-campus"',
                 'id="loading-step"', 'id="bar"', 'id="loading-next"', 'id="loading-error"'):
        assert part in page, part
    # The app's progress, the first frame's watch only while the tab is seen, Safari's
    # WebGPU checked before it is picked, and plain words when the page isn't answering.
    for part in ('window.aavProgress', 'visibilityState', 'getCompilationInfo',
                 "The car's page isn't answering", 'content-length'):
        assert part in page, part


def js_engine():
    """Node (pixi's webviews environment, or the computer's) or a Mac's JavaScriptCore."""
    jsc = Path('/System/Library/Frameworks/JavaScriptCore.framework/Versions/Current'
               '/Helpers/jsc')
    pixi_node = ROOT / '.pixi' / 'envs' / 'webviews' / 'bin' / 'node'
    for engine in (shutil.which('node'), pixi_node, jsc):
        if engine and Path(engine).is_file():
            return str(engine)
    return None


# Bevy 0.20's PBR fragment as composed, cut down: a texture and a sampler in `let`s, a second
# block with its own `texture`, a brace in a comment, a binding array, a parameter.
BEVY_LIKE = """@group(2) @binding(1) var base_color_texture: texture_2d<f32>;
@group(2) @binding(2) var base_color_sampler: sampler;
@group(2) @binding(3) var textures: binding_array<texture_2d<f32>>;
fn load(p: texture_2d<f32>) -> vec4<f32> { let q = p; return textureLoad(q, vec2(0), 0); }
fn frag(uv: vec2<f32>, i: u32) -> vec4<f32> {
    var c = vec4(1.0);
    if (flags != 0u) {
        let texture = base_color_texture; // a } in a comment
        let sampler_ = base_color_sampler;
        c *= textureSampleBias(texture, sampler_, uv, 0.0);
    }
    if (flags == 2u) {
        let texture = textures[i];
        c *= textureSample(texture, base_color_sampler, uv);
    }
    let texture = 2.0;
    return c * texture;
}"""


def test_the_loader_writes_bevys_texture_lets_out_for_safari(tmp_path):
    page = (APP / 'index.html').read_text()
    # Safari's WebGPU refuses a texture in a `let`; the probe has one, and the loader
    # rewrites the app's shaders only where the probe fails and its rewrite compiles.
    assert 'let texture = t;' in page and '"rewrite"' in page and 'rewriteShaders()' in page
    engine = js_engine()
    if engine is None:
        pytest.skip('no JavaScript engine (node or JavaScriptCore) here')
    function = re.search(r'// <wgsl-for-webkit>.*?\n(.*)// </wgsl-for-webkit>', page, re.S)[1]
    script = function + f'\nconst out = wgslForWebKit({json.dumps(BEVY_LIKE)});\n'
    script += 'if (typeof console !== "undefined") console.log(out); else print(out);\n'
    with_file = tmp_path / 'wgsl.js'
    with_file.write_text(script)
    out = subprocess.run([engine, str(with_file)], capture_output=True, text=True,
                         check=True, timeout=30).stdout
    assert 'let texture = base_color_texture' not in out and 'let sampler_' not in out
    assert 'textureSampleBias(base_color_texture, base_color_sampler, uv, 0.0)' in out
    assert 'textureSample((textures[i]), base_color_sampler, uv)' in out
    assert 'textureLoad(p, vec2(0), 0)' in out and 'let q' not in out
    # A `let` that isn't a texture is left as it is, and so are its uses.
    assert 'let texture = 2.0;' in out and 'return c * texture;' in out
    assert 'var c = vec4(1.0);' in out


def test_the_app_calls_the_loader():
    overlay = (APP / 'src' / 'overlay.rs').read_text()
    assert '"aavStarted"' in overlay and '"aavFailed"' in overlay
    assert 'set_hook' in overlay, 'a panic hands the loader aavFailed'
    assert 'RenderErrorHandler' in overlay, 'a GPU error hands the loader aavFailed'
    scene = (APP / 'src' / 'scene.rs').read_text()
    assert '"aavProgress"' in scene, 'the campus load goes to the loading screen'


def test_the_build_never_runs_on_the_car():
    script = (ROOT / 'tools' / 'web_views.sh').read_text()
    assert 'wasm32-unknown-unknown' in script and '--locked' in script
    assert 'webgl2' in script and 'webgpu' in script and 'manifest.json' in script
    assert 'brotli -q 11' in script and 'gzip -9' in script
    assert '--to-orin' in script and 'scp' in script
    # The colcon build never sees it: no package.xml, so the car never compiles Bevy.
    assert not (APP / 'package.xml').exists()


def test_the_views_can_switch_cars_themselves():
    # Ben, 5 Dec: "We lost the ability to actually switch cars". Since step 2 only the
    # page around the views had a picker: /views/ opened alone (as twin-demo opened it)
    # could not switch. The views now list the cars, pick one themselves, and tell the
    # page, whose picker follows.
    camera = (APP / 'src' / 'camera.rs').read_text()
    assert 'Ride with' in camera and 'Free fly' in camera
    assert 'Wanted::pick' in camera or 'pick(' in camera
    feed = (APP / 'src' / 'ws_feed.rs').read_text()
    assert '"ride"' in feed and '"car"' in feed, 'the views take both messages'
    main = (APP / 'src' / 'main.rs').read_text()
    # The world lists them (its Ride with); since step 5 the debug view and the map don't.
    assert 'list_cars = panel.draws_world()' in main and '"aavCars"' in main
    page = (ROOT / 'ros' / 'hud' / 'aav_hud' / 'crates' / 'web-app' / 'web' / 'index.html')
    assert 'pickedCar' in page.read_text(), "the page's picker follows the views' pick"
    # The live check: a pick from inside, followed, or a FAIL.
    assert web_views_check.other_car([{'id': '61'}, {'id': '62'}], '61') == {'id': '62'}
    assert web_views_check.other_car([{'id': '61'}], '61') is None
    ok = {'started': True, 'gl': 'webgpu', 'unexpected': [], 'fps': 60.0}
    one = {**ok, 'switch': {'cars': ['61'], 'to': None, 'followed': False}}
    assert 'not two or more' in web_views_check.verdict(one, None, 0)[0]
    lost = {**ok, 'switch': {'cars': ['61', '62'], 'to': '62', 'followed': False}}
    assert 'never followed' in web_views_check.verdict(lost, None, 0)[0]
    won = {**ok, 'switch': {'cars': ['61', '62'], 'to': '62', 'followed': True}}
    assert web_views_check.verdict(won, None, 0) == []


def test_the_tls_files_stay_out_of_git():
    script = (ROOT / 'tools' / 'tls.sh').read_text()
    assert '.config/aav/tls' in script and 'mkcert' in script
    ignored = (ROOT / '.gitignore').read_text()
    assert '*.pem' in ignored


def test_the_browser_checks_verdict():
    ok = {'started': True, 'gl': 'webgpu', 'unexpected': [], 'fps': 60.0}
    assert web_views_check.verdict(ok, 'webgpu', 30) == []
    assert web_views_check.verdict(ok, 'webgl2', 0) == ['the loader picked webgpu, not webgl2']
    assert web_views_check.verdict({**ok, 'fps': 12.0}, None, 30)
    assert web_views_check.verdict({**ok, 'unexpected': ['boom']}, None, 0)
    assert 'never started' in web_views_check.verdict({'status': 'x'}, None, 0)[0]
    # One window (the screens in the browser, step 5): the app must say it draws that one.
    assert web_views_check.verdict({**ok, 'panel': 'debug'}, None, 0, 'debug') == []
    assert 'not map' in web_views_check.verdict({**ok, 'panel': 'debug'}, None, 0, 'map')[0]
    # A page with no car feed says so in its console: expected, not a fault.
    assert web_views_check.EXPECTED.search('ewebsock: WebSocket connection to ws://x failed')
    assert not web_views_check.EXPECTED.search('panicked at src/main.rs')
    assert '--enable-unsafe-webgpu' not in web_views_check.chrome_args('default', False)
    assert 'gpu' in web_views_check.NO_WEBGPU
    assert '--enable-unsafe-webgpu' in web_views_check.chrome_args('metal', True)

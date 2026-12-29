"""
The Views tab's components against the one canvas, measured in headless Chromium.

Three instances of the views app against one (the screens in the browser, step 5; Playwright).

Opens aav_web's page twice, each time in a fresh browser (an empty cache): the Views tab
with ?layout=all (one instance, three viewports) and ?layout=components (three instances,
the console and the inputs graph). For each window it records when the app started, when
its first picture of the map was in (the loading card shrinks), its frame rate, its wasm
heap, and the bytes it fetched; for the whole browser its processes' memory (and the GPU
process's) and the WebSocket bytes. Then, with --shots DIR: pictures of the Views tab, each
window alone (/views/?panel=...), the Car tab's graph, and the tab after picking another
car (did every window follow?).

  pixi run -e webviews python3 tools/views_components.py --url http://127.0.0.1:8790
      (add --seconds 40 --shots ~/aav-tests/2026-12-components --json out.json --gl webgl2)

Needs a running aav_web with --views (twin-demo). It only reads: the views send no command.
"""

import argparse
import json
from pathlib import Path
import platform
import subprocess
import tempfile
import time

from web_views_check import chrome_args, read_page

ROOT = Path(__file__).resolve().parents[1]

PANELS = ('world', 'debug', 'map', 'all')


def panel_of(url):
    """Return the views window a request came from (`?panel=` of its frame), or 'page'."""
    if '/views/' not in url:
        return 'page'
    for part in url.split('?', 1)[-1].split('#')[0].split('&'):
        if part.startswith('panel='):
            word = part[len('panel='):]
            return word if word in PANELS else 'all'
    return 'all'


def summarise(samples, after=10.0):
    """Return the mean frame rate of `#measure` samples from `after` s, and the last heap."""
    rates = [s['fps_now'] for s in samples if s.get('t', 0) >= after and 'fps_now' in s]
    last = samples[-1] if samples else {}
    return {
        'fps': round(sum(rates) / len(rates), 1) if rates else 0.0,
        'fps_low': round(min(rates), 1) if rates else 0.0,
        'wasm_heap_mb': last.get('memory_mb'),
        'gl': last.get('gl'),
    }


def process_memory(root_pid):
    """Return the RSS (MB) of every process under `root_pid`, and of the GPU's, by `ps`."""
    rows = subprocess.run(['ps', '-axww', '-o', 'pid=,ppid=,rss=,command='], capture_output=True,
                          text=True, check=False).stdout.splitlines()
    table = {}
    for row in rows:
        parts = row.split(None, 3)
        if len(parts) == 4 and parts[0].isdigit() and parts[1].isdigit():
            table[int(parts[0])] = (int(parts[1]), int(parts[2]), parts[3])
    under, todo = set(), [root_pid]
    while todo:
        pid = todo.pop()
        for child, (parent, _, _) in table.items():
            if parent == pid and child not in under:
                under.add(child)
                todo.append(child)
    chrome = [table[p] for p in under if 'hrom' in table[p][2] or 'headless_shell' in table[p][2]]
    total = sum(r for _, r, _ in chrome) / 1024
    gpu = sum(r for _, r, c in chrome if '--type=gpu-process' in c) / 1024
    renderers = sum(r for _, r, c in chrome if '--type=renderer' in c) / 1024
    return {'chrome_mb': round(total), 'gpu_process_mb': round(gpu),
            'renderers_mb': round(renderers), 'processes': len(chrome)}


def views_frames(page):
    """Return the page's views frames, by their panel."""
    out = {}
    for frame in page.frames:
        if '/views/' in frame.url:
            out[panel_of(frame.url)] = frame
    return out


def measure(p, args, layout):
    """Open the Views tab with `layout` in a fresh browser; return what was seen."""
    # A profile of its own, empty: the disk cache a person's browser has (a context
    # without one keeps its cache in memory, where no file over about 6 MB is kept, so
    # the 7.3 MB app would be fetched by every window).
    profile = tempfile.mkdtemp(prefix='aav-views-profile-')
    context = p.chromium.launch_persistent_context(
        profile, headless=True, args=chrome_args(args.angle, True),
        viewport={'width': 1440, 'height': 900})
    if args.gl == 'webgl2':
        # Every window's loader reads the tab's own choice (as after a fallback).
        context.add_init_script("sessionStorage.setItem('aav-gl', 'webgl2');"
                                "sessionStorage.setItem('aav-why', 'asked for by the check');")
    page = context.pages[0] if context.pages else context.new_page()
    errors = []
    page.on('console', lambda m: errors.append(m.text) if m.type == 'error' else None)
    page.on('pageerror', lambda e: errors.append(f'page error: {e}'))
    fetched = {}
    # Chrome's own network events: the bytes that crossed the network (a file from the
    # browser's cache counts 0), by the window (`documentURL`) that asked.
    asked, cached = {}, set()
    cdp = context.new_cdp_session(page)
    cdp.send('Network.enable')

    def will_send(e):
        doc = e.get('documentURL', '')
        asked[e['requestId']] = (panel_of(doc) if '/views/' in doc else 'page',
                                 e['request']['url'])

    def from_cache(e):
        cached.add(e['requestId'])

    def loaded(e):
        key, url = asked.get(e['requestId'], ('page', ''))
        got = int(e.get('encodedDataLength', 0))
        entry = fetched.setdefault(key, {'bytes': 0, 'requests': 0, 'wasm_bytes': 0,
                                         'cached': 0})
        entry['requests'] += 1
        if e['requestId'] in cached:
            entry['cached'] += 1
            return
        entry['bytes'] += got
        if url.endswith('.wasm'):
            entry['wasm_bytes'] += got

    cdp.on('Network.requestWillBeSent', will_send)
    cdp.on('Network.requestServedFromCache', from_cache)
    cdp.on('Network.loadingFinished', loaded)
    ws_bytes = [0]

    def socket(ws):
        ws.on('framereceived', lambda payload: ws_bytes.__setitem__(
            0, ws_bytes[0] + len(payload)))

    page.on('websocket', socket)
    url = f'{args.url}/?car={args.car}&layout={layout}#views'
    if args.hash:
        url += '&' + args.hash
    start = time.monotonic()
    page.goto(url)
    started, ground, samples = {}, {}, {}
    end = start + args.seconds
    while time.monotonic() < end:
        now = time.monotonic() - start
        for panel, frame in views_frames(page).items():
            if panel not in started and read_page(frame, 'window.aavRunning || null'):
                started[panel] = round(now, 2)
            cls = read_page(frame, 'document.getElementById("loading").className') or ''
            if panel not in ground and ('mini' in cls or 'gone' in cls):
                ground[panel] = round(now, 2)
            text = read_page(frame, 'document.getElementById("measure").textContent')
            try:
                samples.setdefault(panel, []).append(json.loads(text))
            except (TypeError, ValueError):
                pass
        time.sleep(0.25)
    memory = process_memory(_driver_root())
    heap = read_page(page, 'performance.memory ? performance.memory.usedJSHeapSize : null')
    windows = {}
    for panel in sorted(set(started) | set(samples)):
        windows[panel] = {
            'started_s': started.get(panel), 'first_picture_s': ground.get(panel),
            **summarise(samples.get(panel, [])), **fetched.get(panel, {}),
        }
    result = {
        'layout': layout, 'windows': windows, 'memory': memory,
        'page_js_heap_mb': round(heap / 1e6, 1) if heap else None,
        'page_bytes': fetched.get('page', {}).get('bytes', 0),
        'ws_kb_per_s': round(ws_bytes[0] / 1e3 / args.seconds, 1),
        'errors': [e for e in errors if 'chunks/objects' not in e and '404' not in e][:10],
    }
    if args.shots:
        page.screenshot(path=str(Path(args.shots) / f'views-{layout}-{args.gl}.png'))
    return context, page, result


def _driver_root():
    """Return this program's pid: Playwright's driver and its Chromium are below it."""
    import os
    return os.getpid()


def follow_check(page, args, shots):
    """Pick another car in the top bar; return which windows followed it, and how fast."""
    cars = read_page(page, "fetch('/api/cars').then(r => r.json())") or []
    other = next((c for c in cars if str(c['id']) != str(args.car)), None)
    if other is None:
        return {'to': None}
    page.select_option('#pick', str(other['id']))
    want = f"{other['name']} ({other['domain']})"
    start = time.monotonic()
    seen = {}
    while time.monotonic() - start < 15 and len(seen) < 3:
        for panel, frame in views_frames(page).items():
            line = read_page(frame, 'document.getElementById("status").textContent') or ''
            if panel not in seen and want in line:
                seen[panel] = round(time.monotonic() - start, 2)
        time.sleep(0.1)
    time.sleep(3)
    if shots:
        page.screenshot(path=str(Path(shots) / 'views-switched.png'))
    console = read_page(page, 'document.getElementById("console").innerText') or ''
    return {'to': other['id'], 'followed_s': seen, 'console_lines': console.count('\n') + 1,
            'console_head': console.splitlines()[:12]}


def shots_alone(p, args):
    """Each window alone, full size, and the Car tab's graph: pictures."""
    out = {}
    browser = p.chromium.launch(headless=True, args=chrome_args(args.angle, True))
    page = browser.new_context(viewport={'width': 1440, 'height': 900}).new_page()
    for panel in ('world', 'debug', 'map'):
        page.goto(f'{args.url}/views/?panel={panel}&car={args.car}#{args.hash}')
        time.sleep(args.alone_seconds)
        page.screenshot(path=str(Path(args.shots) / f'alone-{panel}.png'))
        out[panel] = read_page(page, 'document.getElementById("status").textContent')
    page.goto(f'{args.url}/?car={args.car}#car')
    time.sleep(8)
    page.screenshot(path=str(Path(args.shots) / 'car-tab.png'), full_page=True)
    out['car_inputs'] = read_page(page, 'window.aavInputs || null')
    browser.close()
    return out


def main():
    """Parse, measure both layouts, print the table, write the JSON."""
    from playwright.sync_api import sync_playwright

    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    parser.add_argument('--url', default='http://127.0.0.1:8790', help="aav_web's page")
    parser.add_argument('--car', default='61', help='the car to open on')
    parser.add_argument('--seconds', type=float, default=40.0)
    parser.add_argument('--alone-seconds', type=float, default=20.0)
    parser.add_argument('--angle', default='metal' if platform.system() == 'Darwin'
                        else 'swiftshader')
    parser.add_argument('--gl', choices=('webgpu', 'webgl2'), default='webgpu',
                        help='webgl2: every window on the simpler build')
    parser.add_argument('--hash', default='sun=12:00',
                        help="after the tab: every window's own (#views&sun=12:00)")
    parser.add_argument('--shots', help='a folder for the pictures')
    parser.add_argument('--json', help='write the numbers here')
    args = parser.parse_args()
    if args.shots:
        Path(args.shots).mkdir(parents=True, exist_ok=True)
    results = {}
    with sync_playwright() as p:
        for layout in ('all', 'components'):
            context, page, result = measure(p, args, layout)
            if layout == 'components':
                result['switch'] = follow_check(page, args, args.shots)
            context.close()
            results[layout] = result
        if args.shots:
            results['alone'] = shots_alone(p, args)
    for layout in ('all', 'components'):
        r = results[layout]
        print(f'{layout}: chrome {r["memory"]["chrome_mb"]} MB (GPU process '
              f'{r["memory"]["gpu_process_mb"]} MB, renderers {r["memory"]["renderers_mb"]} MB), '
              f'page JS heap {r["page_js_heap_mb"]} MB, WebSocket {r["ws_kb_per_s"]} kB/s')
        for panel, w in r['windows'].items():
            print(f'  {panel}: {w.get("gl")} {w["fps"]} fps (low {w["fps_low"]}), started '
                  f'{w["started_s"]} s, first picture {w["first_picture_s"]} s, wasm heap '
                  f'{w["wasm_heap_mb"]} MB, {w.get("bytes", 0) / 1e6:.1f} MB in '
                  f'{w.get("requests", 0)} requests (wasm {w.get("wasm_bytes", 0) / 1e6:.1f} MB, '
                  f'{w.get("cached", 0)} from the cache)')
        for e in r['errors']:
            print(f'  ERROR {e[:200]}')
    if 'switch' in results['components']:
        print('switch:', json.dumps(results['components']['switch']))
    if args.json:
        Path(args.json).write_text(json.dumps(results, indent=1))


if __name__ == '__main__':
    main()

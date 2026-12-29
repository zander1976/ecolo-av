# map-edit-web

## Overview

The map editor in the browser: [`map-edit`](../map-edit/README.md)'s own `Editor` behind one
page. A Rust program with no ROS and no car, on the laptop that has the maps. How to use it:
[docs/map-editor.md](../../../../docs/map-editor.md#in-the-browser).

```text
 the Garage ─starts─▶ map-edit-web ── maps.rs: Desk ── map_edit::Editor ─▶ <map>-edit-<n>/
 a browser ──JSON, PNG──▶  lib.rs: routes, who may write
```

## Interface

| File | Holds |
|---|---|
| `src/maps.rs` | `Desk`: the list of maps, the open ones (4 at most), edits, save, check, the pictures. No web |
| `src/lib.rs` | the routes (its top lists them), and which requests are the page's own |
| `src/main.rs` | `map-edit-web [--repo DIR] [--port 8771]`; goes home after 2 h with nobody looking and nothing unsaved |
| `web/index.html` | the page, one file: a canvas, no library |

An edit is sent as the editor's own `Edit`, in JSON: a new kind of edit needs no new route.

## Invariants

- Listens on 127.0.0.1. Every request must name this computer (`Host`); a write must come from
  this page (`Origin`); 128 kB a request.
- A browser names a map by its id from the list (`bags/<drive>/<map>`, `maps/<area>`), never a
  path. A save is always a new folder.
- Each open map has a revision: an edit made on an older one is refused, so two windows can't cross.
- No `Align`: the page draws in the map's frame.

## Testing

```sh
cargo test                                                                    # tools/test.sh runs it
pixi run -e webviews python -m pytest tools/tests/test_map_editor_page.py     # by the mouse, in a browser
```

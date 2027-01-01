# rclrs: the upstream issues and us

Every open issue (74) and pull request (36) in ros2-rust (rclrs), checked on 22 Dec
against the rclrs we built then: 0.8.0 plus our wait fix (rev `97588cf`, see
[Languages](languages.md#rclrs-from-bens-fork)).

**Since 29 Dec we build rev `c09e469`**: fork branch `aav/next-2026-12-29`.

| In it | |
|---|---|
| their latest `main` (`be285c8`) | #716, #728, #643 (services for logging), #735 and the rest since 0.8.0 |
| our open pull requests | #753, #755, #756, #757 |
| ours, not posted | forget a request nobody waits for |
| carried from before | #719, #751, #638, #726, #652 |
| **left out** | our `fix/dropped-worker-thread`: with #652's fix, one dropped worker would stop the whole spin |

**#735 changes a default:** a timer that names no clock now runs on the node's clock, not the
steady one. All our timers name theirs; `tools/tests/test_timers_name_their_clock.py` keeps it so.

**23 to 28 Dec we built rev `a3aedca`**: fork branch `aav/0.8-fixes`, 0.8.0 with our
wait fix and #753, #719, #751, #638, #726, #728, #716 and #652 (22 Dec: `15d1e8f`,
without #652). #660 is not in it (below).

**Posted so far:** [#753](https://github.com/ros2-rust/ros2_rust/pull/753) (22 Dec), only the
ready entities run: approved by a maintainer, all checks green, open for a second look (27
Dec). [#755](https://github.com/ros2-rust/ros2_rust/pull/755) (27 Dec), wait again after an early
timeout: open, no answer yet ([its checks](#755-the-humble-checks)). **Ben posts upstream himself**, in Ben's own words: their
[AI policy](https://github.com/ros2-rust/ros2_rust/blob/main/docs/AI_POLICY.md) wants every
pull request's text and every comment written by a person. The test branches below are
local, in `~/Code/ros2_rust`.

**Written 27 Dec, posted since** as [#756](https://github.com/ros2-rust/ros2_rust/pull/756) and
[#757](https://github.com/ros2-rust/ros2_rust/pull/757), no review yet: each one commit on their latest `main`, with
tests that fail without it. All of rclrs's tests pass on Jazzy and Humble (macOS, Cyclone DDS).

| Branch | Fixes | For us today |
|---|---|---|
| `fix/parameter-override-order` | a parameter under both the node's name and `/**`: the later one wins, as in C++ and Python; names such as `/**/my_node` match | in the version we build on since 29 Dec. `namespace='/'` stays on our nodes: a launch file with `SetParameter` still needs it ([Launch overrides](languages.md)) |
| `fix/read-only-parameter-lifetime` | a read-only parameter stays in `ros2 param` once read ([#720](https://github.com/ros2-rust/ros2_rust/issues/720)); the maintainers have not agreed to it yet | in the version we build on since 29 Dec |

**31 Dec: #753 is merged, and #757 goes another way.** A maintainer asked us to leave the rule
alone: a dropped handle cleans up after itself, or a node that fails half-way through its start
leaves parameters behind. They are right. Keeping one should be asked for, as their
[#692](https://github.com/ros2-rust/ros2_rust/pull/692) does for a group (`load_parameters`).
Ours now ask for it too:

| | |
|---|---|
| Our 25 parameters that are read once, in 11 files | `.read_only()?.keep()` (`aav_watch`'s `kept-param`): the value, and `ros2 param` still sees it |
| Checked with | rclrs without #757 (`15d1e8f`), and with their #692 (`e0e81c8`): passes on both |
| #757 in the version we build on | not needed any more: leave it out at the next one |

**Checked again 29 Dec** on a Mac, on their latest `main` (`be285c8`), Jazzy and Humble: each
new test fails without its fix and passes with it. Their unit tests, 100 runs each on Jazzy, one test at a time:

| Code | Runs that failed | Of those, crashed |
|---|---|---|
| their `main` | 6 | 1 |
| with #756 | 10 | 3 |
| with #757 | 5 | 1 |

Every crash was in the same logging test, on their `main` too. The other failures were tests
of the graph, actions, logging and parameter services. 6 against 10 in 100 is within chance.

### #755: the Humble checks

| Check | Why it failed | Ours? |
|---|---|---|
| Humble | two of our new tests: Humble's `rcl_wait` says OK, not timeout, when it wakes early | **yes**: the tests now skip Humble (`9f402a9`, pushed 27 Dec: Humble passes) |
| Kilted | a download failed (HTTP 503) | no: passes since |
| Rolling | a broken ROS package; their own `main` fails there too | no |
| the rest | cancelled when one failed | no: they pass since |

On Humble the spin just goes round again, so the bug doesn't happen there.

### Found by our own soak, 28 Dec

Each part of rclrs flat out for 4 to 8 minutes, on Jazzy with Cyclone DDS (a Mac). Topics, Workers,
services, logs, graph queries, parameters and an idle node: no growth, no leaks.

| Found | Ours? | For us |
|---|---|---|
| **Timers on the node's clock stop when the wall clock is set back**, as in C++ | rclrs 0.8 lets each timer choose; the next release (#735) makes the node's clock the default | fixed: every timer names its clock (`car_time`), a test checks it |
| A service call nobody answers is kept for ever: about 1 KB each | rclrs (C++ needs the same clean-up by hand) | small: our nodes call about once a second at most |
| A dropped Worker's thread keeps running until the spin ends | rclrs | none: ours are made once, at the start |
| A dropped publisher, subscription or client leaves a few hundred bytes | the layer below: Python's nodes do the same | none: made once |
| A frozen laptop listening to a big topic | no stall with `keep_last`; 9.8 s with `keep_all` | none: no node of ours uses `keep_all` |

## The answer in one table

| Class | Issues | Pull requests |
|---|---|---|
| **Hits us now** | 3 | 2 |
| **Could hit us** | 10 | 8 |
| **Feature we'd use** | 6 | 10 |
| Not ours | 55 | 16 |

The top five, by value to us:

| # | What | Verdict |
|---|---|---|
| 1 | [#753](https://github.com/ros2-rust/ros2_rust/pull/753): run only the entities `rcl_wait` marked ready (ours) | **take now** (fork `fix/wait-set-ready-0.8`) |
| 2 | [#652](https://github.com/ros2-rust/ros2_rust/pull/652): node subscriptions call their callback straight away | **take now**: it also fixes #725, our `keep_last(1)` problem |
| 3 | [#719](https://github.com/ros2-rust/ros2_rust/pull/719) + [#726](https://github.com/ros2-rust/ros2_rust/pull/726): a callback error no longer leaves a wait set broken or unreported | **take now** |
| 4 | [#660](https://github.com/ros2-rust/ros2_rust/pull/660): a panic in a Worker ends the spin | **wait**: its `UnwindSafe` bound breaks our `watch-rclrs` |
| 5 | [#742](https://github.com/ros2-rust/ros2_rust/pull/742): the #741 timeout | **skip**: our fork's retry already answers its review |

## Triage: hits us now

| # | Title | Why |
|---|---|---|
| PR [#753](https://github.com/ros2-rust/ros2_rust/pull/753) | wait_set: execute only the entities rcl_wait marked ready | ours (opened 22 Dec); every node tries a take on every entity after each wake |
| PR [#742](https://github.com/ros2-rust/ros2_rust/pull/742) | a timeout from rcl_wait is not an error when no timeout was given | the #741 fix; we carry a better one in the fork |
| [#741](https://github.com/ros2-rust/ros2_rust/issues/741) | a clock step back makes `rcl_wait` time out, and the wait set stops | fixed in our fork (`97588cf`); hits any build without it |
| [#720](https://github.com/ros2-rust/ros2_rust/issues/720) | dropping a handle tears the entity down | nothing since 31 Dec: our 25 that are read once ask to be kept (`kept-param`) |
| [#627](https://github.com/ros2-rust/ros2_rust/issues/627) | each `spin()` starts a thread | `aav_web`, `arm_when_open`, `drive_to_point` spin in loops; harmless at our rates |

## Triage: could hit us

| # | Title | Why |
|---|---|---|
| PR [#719](https://github.com/ros2-rust/ros2_rust/pull/719) | a failed take ends `spin`; a callback error unregisters the wait set | after one callback error, the next wait runs on null slots (Fast DDS crashes) |
| PR [#726](https://github.com/ros2-rust/ros2_rust/pull/726) | stop every Worker wait set when one ends the spin | 27 of our workspaces use Workers: an error goes unreported |
| PR [#660](https://github.com/ros2-rust/ros2_rust/pull/660) | WaitSetRunner cleanup before passing on callback panics | the safety locks run on Workers (#613) |
| PR [#652](https://github.com/ros2-rust/ros2_rust/pull/652) | synchronous callback path for node subscriptions | fixes #725 for us (tested) |
| PR [#638](https://github.com/ros2-rust/ros2_rust/pull/638) | no panic on an empty YAML array parameter | also fixes a `create_node` deadlock on any error after `rcl_node_init` |
| PR [#751](https://github.com/ros2-rust/ros2_rust/pull/751) | hold the lifecycle lock across context start-up | our crates' tests make contexts on parallel threads (#749) |
| PR [#732](https://github.com/ros2-rust/ros2_rust/pull/732) | dynamic message: no proxy layout check on C sequences | `parts_keeper` subscribes dynamically (#664) |
| PR [#723](https://github.com/ros2-rust/ros2_rust/pull/723) | release v0.9.0 | our next upgrade: timers move to the node clock (#735, breaking) |
| [#613](https://github.com/ros2-rust/ros2_rust/issues/613) | `WaitSetRunner unexpectedly dropped` | a panic in a Worker: the Worker goes deaf, the process lives |
| [#488](https://github.com/ros2-rust/ros2_rust/issues/488) | panicking inside a worker causes a waitset error | the same as #613 |
| [#724](https://github.com/ros2-rust/ros2_rust/issues/724) | `spin_once` blocks on idle Workers; errors go unreported | nodes with Workers and node-scoped entities |
| [#725](https://github.com/ros2-rust/ros2_rust/issues/725) | node subscriptions ignore `keep_last(N)` with a slow callback | HUD camera picture, radar clusters, lidar group's radar |
| [#601](https://github.com/ros2-rust/ros2_rust/issues/601) | a node disappears, its process lives | through #613, #724 or #741 |
| [#636](https://github.com/ros2-rust/ros2_rust/issues/636) | panic on an empty list in params.yaml | none of ours today (checked); one `[]` in a launch file would crash a node |
| [#749](https://github.com/ros2-rust/ros2_rust/issues/749) | first contexts from several threads can segfault | `cargo test` in `panel-feed`, `hud-app`, `world-ros`... |
| [#661](https://github.com/ros2-rust/ros2_rust/issues/661) | `DynamicMessage` frees with the wrong layout (UB) | `parts_keeper`; harmless with the system allocator |
| [#664](https://github.com/ros2-rust/ros2_rust/issues/664) | `proxy_elems` panics on small message arrays | only if `parts_keeper` reads a field |
| [#628](https://github.com/ros2-rust/ros2_rust/issues/628) | per-message copy makes big messages slow | our images and point clouds go through rclrs |

## Triage: features we'd use

| # | Title | Why |
|---|---|---|
| PR [#592](https://github.com/ros2-rust/ros2_rust/pull/592) | serialized publish and subscribe | the web page and developer window could stream any topic raw |
| PR [#687](https://github.com/ros2-rust/ros2_rust/pull/687) | Rust ranges in `.range()` (approved) | shorter bounded parameters; we have one range today |
| PR [#738](https://github.com/ros2-rust/ros2_rust/pull/738) | the same, another author | duplicate of #687 |
| PR [#707](https://github.com/ros2-rust/ros2_rust/pull/707) | parameter conversion | base of the parameter stack below |
| PR [#690](https://github.com/ros2-rust/ros2_rust/pull/690) | descriptor constraints from the type | parameter stack, part 2 |
| PR [#691](https://github.com/ros2-rust/ros2_rust/pull/691) | common Rust types as parameters (`u16`, `Vec<String>`) | we convert by hand in many nodes |
| PR [#692](https://github.com/ros2-rust/ros2_rust/pull/692) | a derive API for parameters, like clap | could replace our 228 `declare_parameter` chains |
| PR [#693](https://github.com/ros2-rust/ros2_rust/pull/693) | derive `ParameterVariant` for enums | enums, not strings, in our parameters |
| PR [#699](https://github.com/ros2-rust/ros2_rust/pull/699) | derive `ParameterSet` for enums | one of several parameter shapes |
| PR [#700](https://github.com/ros2-rust/ros2_rust/pull/700) | a parameter set per map entry | per-sensor parameters from the file |
| [#326](https://github.com/ros2-rust/ros2_rust/issues/326) | `SerializedMessage` | the issue behind #592 |
| [#739](https://github.com/ros2-rust/ros2_rust/issues/739) | count-only subscription | topic rates in the developer window without taking each message |
| [#524](https://github.com/ros2-rust/ros2_rust/issues/524) | clock jump callbacks | reset state when a bag loops in replay |
| [#675](https://github.com/ros2-rust/ros2_rust/issues/675) | Rust ranges in `.range()` | the issue behind #687 |
| [#677](https://github.com/ros2-rust/ros2_rust/issues/677) | read-only parameters that may be unset | we use sentinel defaults today |
| [#245](https://github.com/ros2-rust/ros2_rust/issues/245) | a point cloud iterator | our lidar code reads `PointCloud2` bytes by hand |

## Triage: not ours

Pull requests:

| # | Title | Why not |
|---|---|---|
| [#625](https://github.com/ros2-rust/ros2_rust/pull/625) | gate test interfaces to tests | build tidy-up, draft |
| [#626](https://github.com/ros2-rust/ros2_rust/pull/626) | logging handler in tests | rclrs's own tests, draft |
| [#647](https://github.com/ros2-rust/ros2_rust/pull/647) | `Clock` sleep APIs | we never sleep on the ROS clock |
| [#653](https://github.com/ros2-rust/ros2_rust/pull/653) [#654](https://github.com/ros2-rust/ros2_rust/pull/654) [#655](https://github.com/ros2-rust/ros2_rust/pull/655) [#657](https://github.com/ros2-rust/ros2_rust/pull/657) | a tokio executor (4 parts) | drafts with crashes reported (#667); `aav_web` spins rclrs on plain threads |
| [#665](https://github.com/ros2-rust/ros2_rust/pull/665) | comments on dynamic-message casts | comments only |
| [#669](https://github.com/ros2-rust/ros2_rust/pull/669) | coalesce task wake-ups | doesn't fix #666 (maintainer tested) |
| [#674](https://github.com/ros2-rust/ros2_rust/pull/674) | buffer message types | Lyrical only |
| [#684](https://github.com/ros2-rust/ros2_rust/pull/684) | CI checks | their CI |
| [#709](https://github.com/ros2-rust/ros2_rust/pull/709) | Windows | no Windows |
| [#721](https://github.com/ros2-rust/ros2_rust/pull/721) | skip disabled log calls | we write no debug logs; maintainer asked for a different lock |
| [#733](https://github.com/ros2-rust/ros2_rust/pull/733) | wait for discovery in a test | their test |
| [#734](https://github.com/ros2-rust/ros2_rust/pull/734) | fold the crates into one repo | their layout |
| [#746](https://github.com/ros2-rust/ros2_rust/pull/746) | merge the CI workflows | their CI |

Issues, 55 (one line each):

| # | Why not |
|---|---|
| [#33](https://github.com/ros2-rust/ros2_rust/issues/33), [#135](https://github.com/ros2-rust/ros2_rust/issues/135), [#426](https://github.com/ros2-rust/ros2_rust/issues/426), [#432](https://github.com/ros2-rust/ros2_rust/issues/432), [#682](https://github.com/ros2-rust/ros2_rust/issues/682) | rclrs's own benchmarks, CI and flaky tests |
| [#124](https://github.com/ros2-rust/ros2_rust/issues/124), [#401](https://github.com/ros2-rust/ros2_rust/issues/401), [#431](https://github.com/ros2-rust/ros2_rust/issues/431), [#465](https://github.com/ros2-rust/ros2_rust/issues/465), [#474](https://github.com/ros2-rust/ros2_rust/issues/474), [#487](https://github.com/ros2-rust/ros2_rust/issues/487) | examples, tutorials, docs, debugging help |
| [#181](https://github.com/ros2-rust/ros2_rust/issues/181), [#310](https://github.com/ros2-rust/ros2_rust/issues/310), [#329](https://github.com/ros2-rust/ros2_rust/issues/329), [#335](https://github.com/ros2-rust/ros2_rust/issues/335), [#374](https://github.com/ros2-rust/ros2_rust/issues/374), [#394](https://github.com/ros2-rust/ros2_rust/issues/394), [#397](https://github.com/ros2-rust/ros2_rust/issues/397), [#402](https://github.com/ros2-rust/ros2_rust/issues/402), [#530](https://github.com/ros2-rust/ros2_rust/issues/530), [#549](https://github.com/ros2-rust/ros2_rust/issues/549), [#557](https://github.com/ros2-rust/ros2_rust/issues/557), [#588](https://github.com/ros2-rust/ros2_rust/issues/588) | packaging and message-generation setups; ours builds through `ros-env` |
| [#681](https://github.com/ros2-rust/ros2_rust/issues/681), [#358](https://github.com/ros2-rust/ros2_rust/issues/358), [#473](https://github.com/ros2-rust/ros2_rust/issues/473) | Windows, Bevy inside rclrs, WebAssembly |
| [#659](https://github.com/ros2-rust/ros2_rust/issues/659), [#744](https://github.com/ros2-rust/ros2_rust/issues/744) | Lyrical only (Jazzy's sequences checked) |
| [#120](https://github.com/ros2-rust/ros2_rust/issues/120), [#214](https://github.com/ros2-rust/ros2_rust/issues/214), [#281](https://github.com/ros2-rust/ros2_rust/issues/281) | message internals we don't touch |
| [#121](https://github.com/ros2-rust/ros2_rust/issues/121), [#126](https://github.com/ros2-rust/ros2_rust/issues/126), [#139](https://github.com/ros2-rust/ros2_rust/issues/139), [#184](https://github.com/ros2-rust/ros2_rust/issues/184), [#242](https://github.com/ros2-rust/ros2_rust/issues/242), [#296](https://github.com/ros2-rust/ros2_rust/issues/296) | clocks, executors, composition, logging, guard conditions, lifecycle: done or not used |
| [#144](https://github.com/ros2-rust/ros2_rust/issues/144), [#217](https://github.com/ros2-rust/ros2_rust/issues/217), [#236](https://github.com/ros2-rust/ros2_rust/issues/236), [#243](https://github.com/ros2-rust/ros2_rust/issues/243), [#278](https://github.com/ros2-rust/ros2_rust/issues/278), [#280](https://github.com/ros2-rust/ros2_rust/issues/280), [#479](https://github.com/ros2-rust/ros2_rust/issues/479), [#493](https://github.com/ros2-rust/ros2_rust/issues/493) | API design ideas we don't need |
| [#167](https://github.com/ros2-rust/ros2_rust/issues/167) | unknown ROS arguments: launch checks ours |
| [#188](https://github.com/ros2-rust/ros2_rust/issues/188) | clean exit on Ctrl-C: our nodes use `ctrlc` |
| [#385](https://github.com/ros2-rust/ros2_rust/issues/385) | an old clock API |
| [#604](https://github.com/ros2-rust/ros2_rust/issues/604) | `Clock` sleep (see #647) |
| [#620](https://github.com/ros2-rust/ros2_rust/issues/620), [#666](https://github.com/ros2-rust/ros2_rust/issues/666), [#667](https://github.com/ros2-rust/ros2_rust/issues/667) | tokio and rclrs: `aav_web`'s callbacks are plain |
| [#717](https://github.com/ros2-rust/ros2_rust/issues/717) | disabled logs cost: we write no debug logs |
| [#748](https://github.com/ros2-rust/ros2_rust/issues/748) | logging start-up race: only through `extract_non_ros_args`, which we never call |
| [#750](https://github.com/ros2-rust/ros2_rust/issues/750) | `Logger::set_level` while spinning: we never call it; 0.9's logger service is off by default |

## Audits

Each was cherry-picked onto our rev (`97588cf`) and onto upstream `main`. Tests: rclrs's
`cargo test --lib`, Jazzy, Cyclone DDS, macOS (`~/Code/rclrs-test-env`). "Our crates":
`cargo check --all-targets` of copies of our workspaces: watchdog, ego, navigator,
costmap, MPC, NDT, spine and the developer window (and io_mux, stop zone, self test for #660).

### The four together (branch `audit/0.8-stack`)

Our rev + #753 + #719 + #751 + #638 + #726, plus two fixes already in `main`: #728
(action client dropped responses: we have 6 action clients) and #716 (a stale
`until_promise_resolved` halted a later spin: `aav_ghost` uses it).

| Check | Result |
|---|---|
| rclrs tests | **134 passed**, 3 runs of 3 |
| our crates | all compile |
| conflicts | only tests added at the same place (#719, #726, #716); kept both |

### #753: run only the ready entities (ours)

- **Change:** `is_ready` reads the pointer in the slot, not the slot's address.
- **Correct:** yes; `rcl_wait` nulls what isn't ready.
- **Tests:** fails before, passes after; 124/124 on our rev, 138/138 on `main` (21 Dec).
- **Review:** none yet.
- **Verdict: take now** (`fix/wait-set-ready-0.8`, rev `7bd1826`).

### #652: node subscriptions call back straight away

- **Change:** a plain (not async) node-scoped subscription callback runs on the wait set
  thread right after its take, not as a task on the executor. `Fn + Sync` becomes `FnMut`.
- **Side effect:** the take happens just before the callback, as in rclcpp, so the
  middleware keeps the backlog and `keep_last(N)` works. **This fixes #725.**
- **Tests:** on `audit/0.8-pr652` (our rev + #753 + #652 + the #725 test): 126 passed;
  the #725 test passes 4 runs of 4 (it fails on our rev).
- **Risk:** a node subscription callback that **blocks** on a service answer would now
  deadlock (the answer is taken on the same thread). Ours don't: `aav_routes` blocks on
  its own thread. Callbacks now run beside async tasks, not after them.
- **Review:** none, no comments in 6 months.
- **Verdict: take now** into our fork, with #753.

### #719: a callback error leaves the wait set broken

- **Change:** `WaitSet::wait` re-registers before returning an error; the runner treats a
  failed take as nothing to do.
- **Correct:** yes. On 0.8 the error ends that runner, and the next `spin` reuses the
  runner with its slots nulled: Fast DDS crashes, others miss entities. Our nodes that
  spin in a loop (`aav_web`, `arm_when_open`) would hit it after one error.
- **Fits our fork:** after our retry loop; no overlap.
- **Review:** none.
- **Verdict: take now.**

### #726: one wait set ends, all end

- **Change:** when one wait set finishes, set `halt_spinning` and wake the others.
- **Correct:** yes. On 0.8 an error in one Worker's wait set is not reported while the
  others wait. Now the spin returns with the error, the process exits, launch sees it.
- **Applies to 0.8:** a test-only conflict.
- **Review:** none.
- **Verdict: take now.**

### #751: lock across context start-up

- **Correct:** yes; it holds `ENTITY_LIFECYCLE_MUTEX` over `rcl_init_options_init`,
  `rcl_init` and `fini`, and returns results after unlocking (no self-deadlock).
- **Us:** only parallel `cargo test` in our crates.
- **Verdict: take** when we next move the rev; no hurry.

### #638: empty YAML array

- **Change:** an error naming the parameter instead of a panic; and the context lock is
  taken after the node handle, so an error after `rcl_node_init` no longer
  **deadlocks** `create_node`.
- **Note:** one `expect` stays on another path of the same conversion.
- **Verdict: take** (the deadlock half is the part we want).

### #660: a panic in a Worker

- **Change:** the runner catches the panic, stops the other wait sets, then the panic
  goes on out of `spin`. The last commit adds `UnwindSafe` to every callback.
- **Tests (`audit/0.8-pr660`):** a new test, a Worker's timer panics: `spin` unwinds in
  under 1 s. Passes.
- **Breaks us:** with the `UnwindSafe` bound, `watch-rclrs` (`lib.rs:271`, a node timer
  holding a `Clock` and a `Publisher`) no longer compiles, so neither do navigator,
  costmap, MPC and NDT. rclrs's own `Clock` and `Publisher` aren't `RefUnwindSafe`.
- **Without the bound (`audit/0.8-pr660-no-bound`):** the same tests pass, all our
  crates compile.
- **Review:** a maintainer asked for the bound.
- **Verdict: wait.** Suggest upstream: wrap callbacks in `AssertUnwindSafe` inside rclrs
  instead of a bound on users. Ours meanwhile: `panic = "abort"` in release.

### #742: the #741 timeout

- **Change:** a timeout from `rcl_wait` with no timeout given is `Ok`.
- **Review:** changes requested: it misses finite timeouts, breaks the doc's promise, and
  its test can pass without testing.
- **Ours:** `fix/wait-timeout-retry` (on `main`, `3118625`; our rev on 0.8) already does
  what the reviewer asked: wait again for the time left. Its tests count `rcl_wait`
  calls, so the cancel provably lands during the wait.
- **Verdict: skip #742**; ours is #755 (27 Dec).

### #732: dynamic sequences

- **Correct:** yes, the check compared unrelated sizes. Applies cleanly. Not run.
- **Verdict: wait for merge**; matters only once `parts_keeper` reads fields.

### #723: release 0.9.0

- Brings #728 and #716 (both in our stack), #718 (a stale link path after a new
  workspace) and **#735: timers default to the node clock**. With `use_sim_time`, every
  timer of ours would follow `/clock`. Check Ravensim's clock before moving.
- **Verdict: wait**, then move to 0.9 plus our fixes in one step.

### The parameter stack (#687, #690–#707)

- Approved: #687 only. The rest is a 7-PR stack, mostly by one maintainer.
- **Verdict: wait for merge.** Worth a look once in a release: our parameter code is long.

### #592: serialized topics

- Conflicts with 0.8 and with `main`. Another team runs a version on 0.8.
- **Verdict: wait.** Useful for the web page later.

## Solutions (issues with no pull request)

### #725: `keep_last` ignored

- **Root cause:** `subscription/node_subscription_callback.rs:46-47` takes the message on
  the wait set thread and queues the callback (`executor/basic_executor.rs:207`), so the
  middleware never holds a backlog. The closed #727 added a burst of 64; the maintainer
  asked for rclcpp's way.
- **Fix:** #652 already gives rclcpp's way (take just before the callback). Nothing new to
  write.
- **Test:** fork `test/issue-725` (both node and Worker): fails on our rev, passes with #652.

### #720: dropped handles

- **Root cause:** an entity lives as long as its handle (`parameter.rs:348`), by design.
- **Ours:** ✅ 31 Dec: `.keep()` on the 25 (`kept-param`).
  `tools/tests/test_rclrs_handles.py` already counts them.
- **Upstream sketch:** a `log_debug!` in each entity's `Drop` naming it, and a line on
  every `create_*`: "dropping the handle removes it".

### #613 without the bound

- **Root cause:** `wait_set/wait_set_runner.rs:110-122`: the runner thread panics, its
  promise sender drops, `basic_executor.rs` logs "unexpectedly dropped" and spins on.
- **Fix:** #660's first two commits, with `AssertUnwindSafe` in rclrs instead of the bound.
- **Test:** `a_panic_in_a_worker_callback_unwinds_out_of_spin` (`audit/0.8-pr660-no-bound`).

### #739: count-only subscriptions

- **Sketch:** `rcl_subscription_set_on_new_message_callback` with a counter, never taken,
  not in a wait set; unset it in `Drop` before freeing the counter.
- **Test:** publish N, read N without spinning; drop, publish, still N.
- Not built: worth it only when the developer window's rates cost too much.

### #661: dynamic message layout

- **Root cause:** `dynamic_message.rs:293-302` allocates with alignment 8, then hands the
  memory to a `Box<[u8]>`, which frees it with alignment 1.
- **Fix:** keep the `Layout` and free with it (a small owning type with `Drop`).
- **Test:** only Miri shows it; harmless with the system allocator. Not built.

### Why no `fix/` branch this time

The two issues that matter to us (#725, #613) already have pull requests that work once
taken as tested here. The rest are not cheap or not ours.

## Local branches (in `~/Code/ros2_rust`, not pushed)

| Branch | Worktree | Holds | Tests |
|---|---|---|---|
| `audit/0.8-stack` (`15d1e8f`) | `~/Code/ros2_rust-wt/audit` | our rev + #753, #719, #751, #638, #726, #728, #716 | 134 pass; our crates compile |
| `audit/0.8-stack-652` (`a3aedca`) | `~/Code/ros2_rust-wt/s652` | the above + #652 (= `aav/0.8-fixes` since 23 Dec) | 136 pass; the whole stack (23 Dec) |
| `audit/0.8-pr652` (`7d7b6b5`) | `~/Code/ros2_rust-wt/a652` | our rev + #753 + #652 + the #725 test | 126 pass |
| `audit/0.8-pr660` (`d830789`) | `~/Code/ros2_rust-wt/a660` | our rev + #660 + both #613 tests | old #613 test fails (it expects an error, now a panic); new passes; **our crates don't compile** |
| `audit/0.8-pr660-no-bound` (`721d39c`) | `~/Code/ros2_rust-wt/a660nb` | #660 without its `UnwindSafe` commit | the same; our crates compile |

The fork's earlier branches (`fix/wait-set-ready*`, `fix/wait-timeout-retry`,
`test/issue-725`, `test/issue-613`, `test/wait-set-ready`) are unchanged.

To run one: `cd ~/Code/rclrs-test-env && pixi run bash -c 'cd <worktree>/rclrs && cargo
test --lib'`, with a `CARGO_TARGET_DIR` **of its own per worktree** (a shared one
reuses the last build and tests the wrong code), a `ROS_DOMAIN_ID` of your own and
`DYLD_FALLBACK_LIBRARY_PATH=$CONDA_PREFIX/lib`. For low priority use `renice`, not
`nice`: macOS drops `DYLD_*` when it runs `/usr/bin/nice`.

## What to do next (for Ben, by value)

1. **Move our rev to a fork branch with #753 + #652 + #719 + #726** (+ #728, #716,
   #638, #751): one `[patch.crates-io]` change in 57 workspaces. Run `pixi run test`.
   ✅ 22 Dec without #652: `aav/0.8-fixes` (`15d1e8f`), in all 59. ✅ 23 Dec with #652
   (`a3aedca`), after its own test round: it changes the same wait-set code as #719.
2. **#742:** offer `fix/wait-timeout-retry` to its author, or as a review answer. 27 Dec: its
   review (15 Dec) asks for what our branch does, no answer yet; ours still merges with their
   `main` cleanly. ✅ 27 Dec: our own #755 (Ben's choice), with a comment on #742 pointing to it.
3. **#660:** comment that the `UnwindSafe` bound breaks real code (a node timer holding
   a `Clock` and a `Publisher`), and suggest `AssertUnwindSafe` inside rclrs.
4. **#652:** say it fixes #725 too, with our test; it has had no review in 6 months.
5. **#719 and #726:** a short "tested on 0.8 and main, our nodes need this".
6. **Ours:** `panic = "abort"` in release (#613): ✅ 23 Dec, the car's workspaces; 27 Dec
   `aav_stands` too, a test that keeps it (`tools/tests/test_rust_panic.py`), and each
   program crashed while the car drives (`sim-check --crashes`): #660 can wait. The
   25 parameter handles (#720): ✅ 31 Dec.
7. **0.9.0:** before moving, check every timer under `use_sim_time` (#735).
8. Later: the parameter derive stack and serialized topics, once released.

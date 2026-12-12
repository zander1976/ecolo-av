# world-ros

## Overview

One rclrs context per watched domain, made from world-core's `Plan` and nothing else
(section 6 of [the digital twin](../../../../../docs/designs/2026-12-03_digital-twin.md); step 2
of [screens in the browser](../../../../../docs/designs/2026-12-05_screens-in-the-browser.md)).
No Bevy and no message types: the world sim (`aav_world`) and the web page (`aav_web
--domains`) share it.

## Interface

| Function | Makes |
|---|---|
| `open_context(plan)` | a context on the plan's domain, with its discovery range (42 SUBNET, 61-80 LOCALHOST): the range is in the process's environment only while the context starts, behind one lock |
| `plan_node(executor, plan, name)`, `node_options` | a node: rosout and parameter services as the plan says (off), no global arguments |
| `qos(plan, topic)` | the topic's QoS from the plan; `None` if the plan has no such subscription |
| `publisher_qos(plan, topic)` | a publisher's QoS (latched: reliable, transient local, depth 1); `None` if the plan has no such publisher or fails `Plan::check` (the real car's has none) |

## Invariants

- Every context, node and QoS comes from a `Plan`, so world-core's `Plan::check` is the
  whole of what they may do in the real car's domain.
- Open contexts before other threads start ROS: their own `Context::new` reads the same
  environment.

## Verification

Built by `aav_web` (`colcon build`) and by `aav_world --features ros`. The ROS tests that
use it: `aav_world`'s `tests/real_car_guard.rs`, `aav_web`'s watch-only guard
(`ros/hud/aav_hud/test/test_web_guard.py`).

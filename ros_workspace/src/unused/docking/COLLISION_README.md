# Collision watcher (child vs parent)

Disarms the child if it is about to hit the parent.

```bash
cd ros_workspace/gcs/src/docking
python3 collision_watcher.py --ros-args --params-file collision_watcher.yaml
ros2 topic echo /gcs/collision/status    # idle / clear / danger / tripped / blind / no_reference
```

| File | What it is |
|---|---|
| `collision_watcher.py` | the ROS node: listens to both drones, sends the disarm |
| `collision.py` | the math: is the child too close to the parent, now or in the next 0.5 s? |
| `collision_watcher.yaml` | settings (drone names, sizes, action) |
| `test_collision.py` | tests, no ROS needed: `python3 -m pytest test_collision.py` |

* The parent is treated as a puck: `parent_radius` (props included) wide and `parent_height`
  tall. The child trips the watcher when it is inside the keep-out ring
  (`parent_radius + child_radius + margin`) and not high enough above the parent's top,
  now or within `lookahead` seconds at its current velocity.
* Straight above the platform (`corridor_radius`) is always allowed, so docking never trips it.
* Where the parent is: from `platform_topic` (platform center in the child's frame) when the
  child's camera sees it, otherwise from both drones' positions plus the frame offset learned
  while the child sits on the platform before takeoff.
* Only active while the child is in `watch_states`. It needs `confirm_ticks` dangerous readings
  in a row, then sends `action` to `/gcs/<child>/command` `repeat` times and publishes the reason
  on `/gcs/collision/alert`. It resets when the child reports `disarmed`.
* `COMMAND_DISARM` is a normal disarm, which PX4 usually refuses in the air: the firmware still
  stops the child's mission and PX4 falls back to its failsafe. `COMMAND_KILL` forces the motors
  off and drops the child.

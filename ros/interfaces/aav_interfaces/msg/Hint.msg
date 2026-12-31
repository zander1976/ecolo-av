# One thing another vehicle sees, passed on as a warning, never as a fact. Part of Hints
# (/world/hints, domain 101). docs/designs/2026-12-28_hints-between-vehicles.md.
# observer + number is one of a kind: the same sighting told by three vehicles is still one.

string observer                 # the peer that saw it with its own sensors
uint32 number                   # the observer's number for it
uint8 kind                      # Body.CAR .. Body.OTHER
builtin_interfaces/Time seen_at # when it was last SEEN: the sender's wall clock (UTC)
geometry_msgs/Pose pose         # map frame, on the ground, at seen_at
geometry_msgs/Twist twist       # map frame: m/s, rad/s; 0 for a thing that stands
geometry_msgs/Vector3 size      # m: length, width, height
float32 position_sigma          # m, one sigma: the sighting's doubt and the observer's own place's
float32 confidence              # 0..1: the observer's own
uint8 hops                      # 0: from the observer itself; 1: passed on once. More is dropped

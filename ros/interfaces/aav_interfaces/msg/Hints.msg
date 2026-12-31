# What one vehicle sees, and what it was told first-hand (/world/hints on the world domain
# 101, 5 Hz per peer, best-effort). docs/designs/2026-12-28_hints-between-vehicles.md.
# An empty list does NOT mean "clear": only that this vehicle has nothing to tell.

builtin_interfaces/Time stamp   # the wall clock (UTC), when sent
string peer                     # who sends it, '<computer>/<name>': its PeerInfo (world_link's) must be heard
Hint[] hints

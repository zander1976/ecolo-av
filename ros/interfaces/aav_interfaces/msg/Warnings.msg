# What the other vehicles see and this one does not, for its screens (world_hints, on
# /world/warnings, 5 Hz). docs/designs/2026-12-28_hints-between-vehicles.md.
# Empty means "nobody told me", never "nobody is there".

std_msgs/Header header          # frame_id map; stamp: the car's own clock
Warning[] warnings              # the most trusted first

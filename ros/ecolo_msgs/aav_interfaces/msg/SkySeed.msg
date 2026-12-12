# One sky for every virtual car (docs/designs/2026-12-12_world-systems.md, W2): the seed
# of the GPS error that nearby receivers share (the air's delay). The world sim (aav_world
# --sky) publishes it on /vehicle/sim/sky in each virtual car's domain (61-80, never 42),
# latched (reliable, transient local, depth 1). Only Ravensim reads it: from the seed each
# simulator works out the same shared drift at the same wall-clock second (sim-core
# noise.rs SharedDrift). Counted only before the first fix and at real time.

std_msgs/Header header              # when it was sent (the world sim's clock)
uint64 seed                         # the shared drift's own stream
float64 sigma                       # m, east and north each: the whole drift's settled spread
float64 tau                         # s: how long the drift remembers
float64 shared                      # 0-1: the part of sigma² every receiver shares
builtin_interfaces/Time epoch       # wall clock: the drift's grid starts here

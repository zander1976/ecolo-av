# Something another vehicle sees and this one does not. To SHOW, never to drive on: nothing
# that plans, steers or stops may read it (tools/tests/test_hints_only_shown.py).
# Part of Warnings (/world/warnings, the car's own domain).

uint32 number                   # observers[0]'s number for it: a screen's key with observers[0]
uint8 kind                      # Body.CAR .. Body.OTHER
geometry_msgs/Pose pose         # map frame, moved to the header's stamp
geometry_msgs/Twist twist       # map frame
geometry_msgs/Vector3 size      # m
float32 position_sigma          # m: grows with its age
float32 trust                   # 0..1: less by degree and by age, more for a second real witness
uint8 degree                    # 2: from who saw it; 3: from somebody they told
float32 age                     # s since it was last seen
string[] observers              # who saw it with their own sensors, the most trusted first
float32 empty                   # 0..1: how sure this car's own lidar is that nobody is there: it saw
                                # past the place. trust has lost its share already. Never "clear"

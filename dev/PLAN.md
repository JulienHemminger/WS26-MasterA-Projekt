last left off at:&#x20;

`the muscles at the shoulder Right now only manage to lift the arm horizontally if there's a lot of momentum/swinging of e.g. the lower arm. but they aren't strong enough to always lift the arm horizontally by themselves`





how do i "merge" my brances

* change muscle config in "joint space dev": YES?
* bring controller (+DebugLine, File Structure, ...) to "muscle config" branch: NO?

# Step 1

* build shoulder joint + upper arm bone + muscles (lower arm+finger are dangling)
* validify construction (e.g. with random controller)
* add point aim control for it - GOT TO HERE
* validify construction + control

# Step 2

* add elbow + lower arm
* validify construction
* add point aim control for i (extends shoulder control)
* validify construction+control

# Step 3

* add wrist + finger
* validify construction -> ...

##### Examin range of motion of arm TODO

##### Adjust damping/.. parameters TODO

at some point i will have to find better damping parameters, etc e.g. "damping time" in "controller\_settings.m". in some configurations it causes the arm to lift to much/to little (pretty small error=0.05 tho), sometimes it causes jittering,

##### Visual tweaks

do i move torso "back" (behind arm)?





Master A

• remove [PLAN.md](http://plan.md) [ROADMAP.pm](http://roadmap.pm), etc

• fix readme (run instructions, now includes Documentation-txt values)

• \* remove debuz vizu? test scripts?

• push to main

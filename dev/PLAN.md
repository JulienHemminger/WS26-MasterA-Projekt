"joint space dev"

* lost of superflous muscles. (14, we only need 6)
* controller, plot creation, debug line
* visu: palm and torso

"muscle config"

* poor project structure

bring muscle config from "muscle config" to "joint space" thingy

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

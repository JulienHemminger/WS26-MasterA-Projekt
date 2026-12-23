### Implement ROADMAP for controller

##### Fine tune muscle/damping/bone/angle params

idk why the shoulder angle range is diff now (in muscle\_config it was at most 90°, but now it makes almost 180°)

Teste fehler mit anderen Muskelnparametern.

* if works: control first then tune muscles/angles/params
* if not: fix muscle params, controller should adapt mostly
*

at some point i will have to find better damping parameters, etc e.g. "damping time" in "controller\_settings.m". in some configurations it causes the arm to lift to much/to little (pretty small error=0.05 tho), sometimes it causes jittering,

##### Visual tweaks

do i move torso "back" (behind arm)?&#x20;

Master A

• remove [PLAN.md](http://plan.md) [ROADMAP.pm](http://roadmap.pm), etc

* cleanup schaltbild

• fix readme (run instructions, now includes Documentation-txt values)

• \* remove debuz vizu? test scripts?

• push to main

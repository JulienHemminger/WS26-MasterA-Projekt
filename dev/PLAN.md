remove all debug lines (dont reall need them)

### Implement ROADMAP for controller

**keep retrying?**

**re-do the first steps with ik-setup (from scratch or convert existing to IK-setup) : YESSS**

* (shoulder only) with (claude output, etc), rn my "shoulder\_xy" is just wonky mess

- TODO can i better extend/build upon it then?

**do wrist only**

* i did shoulder -> shoulder + elbow
* what if i did elbow only (e.g. fixed upper arm?)

##### Later

when i have **unreachable points** do i

* transform targetXY to a reachable targetXY point?
* modify the controller to get as close as possible for unreachable points?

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

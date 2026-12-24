# WS26-MasterA-Projekt

## Getting started

In MATLAB, set the project root as the current folder, then run these commands in the Command Window:

```matlab
addpath('src', 'models', 'src\init_muscles\', 'tests')
open_system('TwoSegmentArm_Musclesr2020a')
test_wrist_xy
```

Other testing scripts (see tests/) migth work or not. Sometimes when setting up new tests i(J) broke old ones.

## Infos

is obviously not 100% realistic/human-like (e.g. real humans move their limbs differently, even drawing on wall is motion in 3d, etc..)

arm never goes out of z-plane. is much simpler (less redundancy, less muscles..), we dont need full 3D for drawing on wall/white\_board

#### angle limits

positive angle=counter clockwise

* shoulder 0° means upper arm down/negative z.&#x20;
* elbow 0° means lower arm parallel to upper arm
* wrist 0° means finger parallel to lower arm

###### values

* Shoulder Flexor (SF): $0^\circ \to +90^\circ$.
* Shoulder Extensor (SE): $0^\circ \to -90^\circ$.
* Elbow Flexor (EF): $0^\circ \to +150^\circ$.
* Elbow Extensor (EE): $+150^\circ \to 0^\circ$.
* Wrist Flexor (WF): $0^\circ \to +60^\circ$.
* Wrist Extensor (WE): $0^\circ \to -60^\circ$.

##### lengths

* upper arm: 0.335
* lower arm: 0.263
* finger(includes palm): 0.18
  * d 0.09, Mass 0.5, I 0.0014

## Implementierung

##### do we model fingertip?

(Julien: i tend to NO)

right now only shoulder & elbow muscles are controlled. and it hits targetXY with wrist position. fingertip just hangs loose at the arm. its not controlled/measured, etc.

* Pro
  * allows fingertip to reach some pos, which would be unreachable with just elbow+wrist

* Con
  * in real life when drawing on board, wrist rotates only a little.
  * 3 DOFs but only 2 constraints (targetX, targetY). creates redundancy. for every target now infinite arm configs reach it
    * we have to choose one extra constraint (e.g. keep finger straight - so i.e. no finger, just lower arm extension) to get unique arm solution

#### handle unreachable target points, e.g. by

* transform unreachable targetXY to a reachable closestXY point?
* modify the controller to get as close as possible for unreachable points?
  * controller right now assumes reachable points, calculates positions/angles and moves the muscles there.

##### Fine tune muscle/damping/bone/angle params

maybe double check joint angle limits/ranges, muscle forces, etc.

* in some cases theyre non-realistic (our entire arm is un-realistic but still..) and dont match experimental values to get required range of motion

at some point i will have to find better damping parameters, etc e.g. "damping time" in "controller\_settings.m". in some configurations it causes the arm to lift to much/to little (pretty small error=0.05 tho), often causes jittering when target is close

#### Move Fingertip Along Polygonal Chain (chain of points)

Move fingertip

### Move fingertip along triangles, squares, pentagons, octagons, 100-gons(circle approximation), etc.

maybe: make "drawing" faster and more accurate

maybe: Strichmännchen malen, Schreibschrift schreiben

## Vortrag

**Motivation or potential research question that can be answered with this project**

* entwicklung von bagger-armen, baumstamm-greifer(forstarbeit), greifarmen bei kränen, industri-robotern oder so?
* irgendwas mit leuten mit lähmungen, zittern, prothesen, etc im arm?
* leute die rechten arm verlieren und jetzt mit links schreiben/greifen lernen müssen

**Theory slide with explanation of at least one element (e.g. how is contact modeled, how is**\
**the control set up, how are joints modeled, ...)**

**Slide stating: Welche biologischen Konzepte haben wir verwendet?
Welche Annahmen sind biologisch, welche nicht (sind also Vereinfachungen)?
Was müsste man tun, damit es biologisch realistisch wird?**

* lenghts of upper/lower arm and hand+fingers are realistic

* see PLAN.md in commit "validify bone/joint/DOF configuration" in "julien-dev-selfmade".

* our arm is fixed in z-plane (only movement & rotations in this plane)

* a real human standing in front of a blackboard doesnt move like this. movements are mostly 2d but theres also a bit of mov\&rot in 3d (we sorta ignore this)

* our basic 2d "arm" is obviously not equivalent to a real human arm (3d, different joints, way more muscles, etc).

*


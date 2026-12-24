# WS26-MasterA-Projekt

### Getting started

In MATLAB, set the project root as the current folder, then add the source and
model folders to the path:

```matlab
addpath('src', 'models')
addpath('src/init_muscles');
init
open_system('TwoSegmentArm_Musclesr2020a')
```

## Infos

arm never goes out of z-plane. is much simpler (less redundancy, less muscles..), we dont need full 3D it for drawing on wall/white\_board

is obviously not 100% realistic/human-like (e.g. real humans move their limbs differently, even drawing on wall is motion in 3d, etc..)

Monoarticular Shoulder Flexor (SF): Actuates shoulder flexion ($0^\circ \to +90^\circ$).
Monoarticular Shoulder Extensor (SE): Actuates shoulder extension ($0^\circ \to -90^\circ$).
Monoarticular Elbow Flexor (EF): Actuates elbow flexion ($0^\circ \to +150^\circ$).
Monoarticular Elbow Extensor (EE): Actuates elbow extension ($+150^\circ \to 0^\circ$).
Monoarticular Wrist Flexor (WF): Actuates wrist flexion ($0^\circ \to +60^\circ$).
Monoarticular Wrist Extensor (WE): Actuates wrist extension ($0^\circ \to -60^\circ$).

lengths

* upper arm: 0.335
* lower arm: 0.263
* finger(includes palm): 0.18

## Implementierung

do we model fingertip? NO?

* Pro
  * allows fingertip to reach some pos, which would be unreachable with just elbow+wrist

* Con
  * in real life when drawing on board, wrist rotates only a little.
  * 3 DOFs but only 2 constraints (targetX, targetY). creates redundancy. for every target now infinite arm configs reach it
    * we have to choose one extra constraint (e.g. keep finger straight - so i.e. no finger, just lower arm extension) to get unique arm solution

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

see PLAN.md in commit "validify bone/joint/DOF configuration" in "julien-dev-selfmade".

* our arm is fixed in z-plane (only movement & rotations in this plane)
* a real human standing in front of a blackboard doesnt move like this. movements are mostly 2d but theres also a bit of mov\&rot in 3d (we sorta ignore this)
* our basic 2d "arm" is obviously not equivalent to a real human arm (3d, different joints, way more muscles, etc).

## Documentation

Parameter

Hand+Finger

Length 0.18

d 0.09

Mass 0.5

I 0.0014

* **Shoulder joint angle limits**
  * angle zero = vertical down, negative z-axis;:
  * angle limits $[-90^\circ, +90^\circ]$ in the x-y plane

* **Elbow joint angle limits**
  * angle zero = collinear extension with upper arm (parent link axis)
  * angle limits $[0^\circ, +150^\circ]$ in the x-y plane

* **Wrist joint angle limits**
  * angle zero = collinear extension with lower arm (parent link axis)
  * angle limits $[-60^\circ, +60^\circ]$ in the x-y plane

* add another shoulder muscle

* test adjusting limbs weight: No, set all to 0.1 didnt change anything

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

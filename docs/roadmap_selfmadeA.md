## Shoulder Joint Rotation

#### **rotate shoulder joint to move elbow to plane e.g. z-plane(anyX, anyY, targetZ=0)**

description: one target coordinate, two free coordinates. only muscles that actuate on the shoulder joint matter. what happens at other joints / with other muscles doesnt matter (since it doesnt affect elbow position)

everytime the simulation starts/re-starts a new targetZ gets generated, e.g. z=2, z=4)

test: measure error=abs(elbow pos.z - targetZ)



#### **rotate shoulder joint to move elbow to axis e.g. z-axis(anyX, targetY=2, targetZ=0)**

Two target coordinates, one free coordinate:

everytime the simulation starts a new targetY/targetZ gets generated

desc/test similar to above



#### **rotate shoulder joint to move elbow to point, e.g. (targetX=4, targetY=2, targetZ=0)**

Three target coordinates, no free coordinate:

everytime the simulation starts a new targetX/targetY/targetZ gets generated

desc/test similar to above


## Shoulder+Elbow Joint Rotation

**rotate shoulder + elbow joints to move wrist to plane e.g. z-plane(anyX, anyY, targetZ=0)**

same steps with axis and point...

## Shoulder+Elbow+Wrist Joint Rotation

**rotate shoulder + elbow + wrist joints to move fingertip to plane e.g. z-plane(anyX, anyY, targetZ=0)**

## Move Fingertip along polygonal chain

* if everything worked so far The program can actuate muscles to rotate the shoulder elbow and wrist joints to make the fingertips go to a specific target point
* now we chain this together to a polygonal chain
* polygonal chains (e.g. trace triangle, square, pentagon, octagon, until were doing an 100-gon - which basically looks like a circle)

## Validify Muscle Config: DONE

arm never goes out of z-plane. is much simpler (less redundancy, less muscles..), we dont need full 3D it for drawing on wall/white\_board

elbow joint has rotation limits (only fold, not overextend)

##### create random actuation controllers: DONE

to see DOFs, range, etc

##### validify bone/joint/DOF configuration: DONE

fuck it just use our existing matlab model. nobody cares.

## Do ROADMAP.md: make model draw polypaths

!!!TODO!!!

okay, seems like now the testing setup mostly works.
BUT:

* in the error plot theres still an error of at least 0.02 - 0.05, even after settling in
* can you double check that your inverse kinematics uses the actual measured elbowX position and not the inaccurate estimation "X = −L·sin(q1)"?
* if that is not the cause of the inaccuracies, try finding and fixing the source of the problem? are there local coordinates used when they should be global? or another problem?

note:

* do i move torso back (behind arm) - i just visual


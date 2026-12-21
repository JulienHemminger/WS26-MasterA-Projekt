## Validify Muscle Config: DONE

arm never goes out of z-plane. is much simpler (less redundancy, less muscles..), we dont need full 3D it for drawing on wall/white\_board

elbow joint has rotation limits (only fold, not overextend)

##### create random actuation controllers: DONE

to see DOFs, range, etc

##### validify bone/joint/DOF configuration: DONE

fuck it just use our existing matlab model. nobody cares.

## Do ROADMAP.md:



* ask Tobi for help?
* dont fix it: NO, it is pretty limiting. i wanna fix it
* fix it in current code: NO, copilot isnt able to. tried 10 times or sthm
* fix in e.g. old code (e.g. what tobi sent, or first time i added random controller?)





why cant reach high (only ca. \_\_-- i.e. 30° angle still)

* shoulder joint limits

  * i removed limits, it still cant reach
* too much weight in lower arms, wrist, palm, finger?
* muscles too weak
* muscles wrong configiguration
* something else?

##### Examin range of motion of arm TODO

##### Adjust damping/.. parameters TODO

at some point i will have to find better damping parameters, etc e.g. "damping time" in "controller\_settings.m". in some configurations it causes the arm to lift to much/to little (pretty small error=0.05 tho), sometimes it causes jittering,&#x20;

##### Visual tweaks

do i move torso "back" (behind arm)?

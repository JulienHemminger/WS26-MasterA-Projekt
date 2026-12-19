## Validify Muscle Configuration

* arm never goes out of z-plane

  * much simpler (less redundancy, less muscles..), we dont need full 3D it for drawing on wall/white\_board
* elbow joint has rotation limits (only fold, not overextend)

##### create random actuation controllers: DONE - to see DOFs, range, etc

##### validify bone/joint/DOF configuration: DONE - fuck it just use our existing matlab model. nobody cares.

* no real-life connection: NO?
* real life human board drawing connection:&#x20;

  * haben wir linker/rechter arm? idk flip view? its symm rn
* MODI (3modi.mp4)

  * modi 1

    * is close to model: ?/10
    * Pro: most similar to arm in z-plane
    * Con: restricted movement by torso, wall, head collissions
  * modi 2

    * is close to model: ?/10
  * modi  3: NO, so schreibt keiner auf ne tafel

    * is close to model: ?/10

## Do ROADMAP.md: make model draw polypaths

* need to fix targetXYZs keeping in mind that the arm is fixed in a 2d plane

note:

* do i move torso back (behind arm)
* how do we imagine this? is arm in front of torso?

- saw that e.g. upper arm can go in front of torso. so angle limits might need adjusting


## 1. Shoulder Joint Rotation (Elbow Position Control)

Only muscles that actuate the shoulder joint are controlled. The elbow and wrist joints and their attached muscles are unconstrained and can wobble freely—their states are ignored because they do not alter the position of the elbow.

### Step 1.1: Move Elbow Target Z (1 Target Coordinate, 2 Free Coordinates)

* **Description:** Make the elbow's z-position reach a target Z position ((Z = Z\_{target})). The x and y coordinates of the elbow are free to do whatever. Every time the simulation is run, a new (Z\_{target}) is randomly generated in the reachable range ((Z\_{target} \in \[-0.25\text{ m}, 0.25\text{ m}])).
* **Muscle Control Feature:**
  * Actuate shoulder muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_elbow_z.m`
  * Plot (\text{error}(t) = |Z\_{elbow}(t) - Z\_{target}|) over time.

### Step 1.2: Move Elbow Target X and Z (2 Target Coordinates, 1 Free Coordinate)

* **Description:** Make the elbow reach target X and Z positions ((X = X\_{target}, Z = Z\_{target})). The y coordinate of the elbow is free to do whatever. Every time the simulation is run, new (X\_{target}) and (Z\_{target}) coordinates are randomly generated in the reachable range ((X\_{target} \in \[-0.20\text{ m}, 0.20\text{ m}], Z\_{target} \in \[-0.20\text{ m}, 0.20\text{ m}])).
* **Muscle Control Feature:**
  * Actuate shoulder muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_elbow_xz.m`
  * Plot (\text{error}(t) = \sqrt{(X\_{elbow}(t) - X\_{target})^2 + (Z\_{elbow}(t) - Z\_{target})^2}) over time.

### Step 1.3: Move Elbow Target X, Y, and Z (3 Target Coordinates, 0 Free Coordinates)

* **Description:** Make the elbow reach target X, Y, and Z positions ((X = X\_{target}, Y = Y\_{target}, Z = Z\_{target})). Every time the simulation is run, a new 3D target point ((X\_{target}, Y\_{target}, Z\_{target})) is randomly generated on the reachable sphere ((X^2 + Y^2 + Z^2 = 0.31^2\text{ m}^2)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_elbow_xyz.m`
  * Plot (\text{error}(t) = \sqrt{(X\_{elbow}(t) - X\_{target})^2 + (Y\_{elbow}(t) - Y\_{target})^2 + (Z\_{elbow}(t) - Z\_{target})^2}) over time.

***

## 2. Shoulder + Elbow Joint Rotation (Wrist Position Control)

Muscles that actuate both the shoulder and elbow joints are controlled. The wrist joint and its muscles are unconstrained and can wobble freely—their state is ignored because it does not alter the position of the wrist joint center.

### Step 2.1: Move Wrist Target Z (1 Target Coordinate, 2 Free Coordinates)

* **Description:** Make the wrist's z-position reach a target Z position ((Z = Z\_{target})). The x and y coordinates of the wrist are free to do whatever. Every time the simulation is run, a new (Z\_{target}) is randomly generated in the reachable range ((Z\_{target} \in \[-0.40\text{ m}, 0.40\text{ m}])).
* **Muscle Control Feature:**
  * Actuate shoulder muscles by building on top of the shoulder work done before. Actuate elbow monoarticulars, and biarticular muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_wrist_z.m`
  * Plot (\text{error}(t) = |Z\_{wrist}(t) - Z\_{target}|) over time.

### Step 2.2: Move Wrist Target X and Z (2 Target Coordinates, 1 Free Coordinate)

* **Description:** Make the wrist reach target X and Z positions ((X = X\_{target}, Z = Z\_{target})). The y coordinate of the wrist is free to do whatever. Every time the simulation is run, new (X\_{target}) and (Z\_{target}) coordinates are randomly generated in the reachable range ((X\_{target} \in \[-0.35\text{ m}, 0.35\text{ m}], Z\_{target} \in \[-0.35\text{ m}, 0.35\text{ m}])).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, and biarticular muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_wrist_xz.m`
  * Plot (\text{error}(t) = \sqrt{(X\_{wrist}(t) - X\_{target})^2 + (Z\_{wrist}(t) - Z\_{target})^2}) over time.

### Step 2.3: Move Wrist Target X, Y, and Z (3 Target Coordinates, 0 Free Coordinates)

* **Description:** Make the wrist reach target X, Y, and Z positions ((X = X\_{target}, Y = Y\_{target}, Z = Z\_{target})). Every time the simulation is run, a new 3D target point ((X\_{target}, Y\_{target}, Z\_{target})) is randomly generated in the reachable range ((0.10\text{ m} \le |\mathbf{P}| \le 0.55\text{ m})).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, and biarticular muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_wrist_xyz.m`
  * Plot (\text{error}(t) = \sqrt{(X\_{wrist}(t) - X\_{target})^2 + (Y\_{wrist}(t) - Y\_{target})^2 + (Z\_{wrist}(t) - Z\_{target})^2}) over time.

***

## 3. Shoulder + Elbow + Wrist Joint Rotation (Fingertip Position Control)

Muscles actuating the shoulder, elbow, and wrist joints are all controlled.

### Step 3.1: Move Fingertip Target Z (1 Target Coordinate, 2 Free Coordinates)

* **Description:** Make the fingertip's z-position reach a target Z position ((Z = Z\_{target})). The x and y coordinates of the fingertip are free to do whatever. Every time the simulation is run, a new (Z\_{target}) is randomly generated in the reachable range ((Z\_{target} \in \[-0.50\text{ m}, 0.50\text{ m}])).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors.
* **Testing & Error Script:**
  * **Script:** `tests/test_fingertip_z.m`
  * Plot (\text{error}(t) = |Z\_{fingertip}(t) - Z\_{target}|) over time.

### Step 3.2: Move Fingertip Target X and Z (2 Target Coordinates, 1 Free Coordinate)

* **Description:** Make the fingertip reach target X and Z positions ((X = X\_{target}, Z = Z\_{target})). The y coordinate of the fingertip is free to do whatever. Every time the simulation is run, new (X\_{target}) and (Z\_{target}) coordinates are randomly generated in the reachable range ((X\_{target} \in \[-0.40\text{ m}, 0.40\text{ m}], Z\_{target} \in \[-0.40\text{ m}, 0.40\text{ m}])).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors.
* **Testing & Error Script:**
  * **Script:** `tests/test_fingertip_xz.m`
  * Plot (\text{error}(t) = \sqrt{(X\_{fingertip}(t) - X\_{target})^2 + (Z\_{fingertip}(t) - Z\_{target})^2}) over time.

### Step 3.3: Move Fingertip Target X, Y, and Z (3 Target Coordinates, 0 Free Coordinates)

* **Description:** Make the fingertip reach target X, Y, and Z positions ((X = X\_{target}, Y = Y\_{target}, Z = Z\_{target})). Every time the simulation is run, a new 3D target point ((X\_{target}, Y\_{target}, Z\_{target})) is randomly generated in the reachable range ((0.15\text{ m} \le |\mathbf{P}| \le 0.65\text{ m})).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors.
* **Testing & Error Script:**
  * **Script:** `tests/test_fingertip_xyz.m`
  * Plot (\text{error}(t) = \sqrt{(X\_{fingertip}(t) - X\_{target})^2 + (Y\_{fingertip}(t) - Y\_{target})^2 + (Z\_{fingertip}(t) - Z\_{target})^2}) over time.

***

## 4. Move Fingertip Along Polygonal Chain

Chain together sequential target points to make the fingertip follow polygonal paths of increasing vertex count.

### Step 4.1: Point-to-Point Straight Line Trajectory ((\mathbf{P}\_A \rightarrow \mathbf{P}\_B))

* **Description:** Make the fingertip move along a straight line segment from start point (\mathbf{P}\_A) to end point (\mathbf{P}\_B). Every time the simulation is run, two new points (\mathbf{P}\_A) and (\mathbf{P}\_B) are randomly generated in the reachable range ((0.20\text{ m} \le |\mathbf{P}| \le 0.60\text{ m})).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_line_tracking.m`
  * Plot (\text{error}(t) = \frac{|(\mathbf{P}\_{fingertip}(t) - \mathbf{P}\_A) \times (\mathbf{P}\_B - \mathbf{P}\_A)|\_2}{|\mathbf{P}\_B - \mathbf{P}\_A|\_2}) over time.

### Step 4.2: Triangle Path (3-gon Tracking)

* **Description:** Make the fingertip move along a closed triangular path ((V\_1 \rightarrow V\_2 \rightarrow V\_3 \rightarrow V\_1)). Every time the simulation is run, a new triangle center point ((X\_0, Y\_0, Z\_0)) and orientation are randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_triangle_path.m`
  * Plot (\text{error}(t) = \min\_{\tau} |\mathbf{P}_{fingertip}(t) - \mathbf{P}_{segment}(\tau)|\_2) over time.

### Step 4.3: Square / Diamond Path (4-gon Tracking)

* **Description:** Make the fingertip move along a closed square path ((V\_1 \rightarrow V\_2 \rightarrow V\_3 \rightarrow V\_4 \rightarrow V\_1)). Every time the simulation is run, a new square center point ((X\_0, Y\_0, Z\_0)) is randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_square_path.m`
  * Plot (\text{error}(t) = \min\_{\tau} |\mathbf{P}_{fingertip}(t) - \mathbf{P}_{segment}(\tau)|\_2) over time.

### Step 4.4: Pentagon / Hexagon Path (5-gon / 6-gon Tracking)

* **Description:** Make the fingertip move along regular 5-sided and 6-sided polygon paths. Every time the simulation is run, polygon type ((N=5) or (N=6)) and center location are randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_polygon_5_6_gon.m`
  * Plot (\text{error}(t) = \min\_{\tau} |\mathbf{P}_{fingertip}(t) - \mathbf{P}_{segment}(\tau)|\_2) over time.

### Step 4.5: Octagon Path (8-gon Tracking)

* **Description:** Make the fingertip move along an 8-sided polygon path. Every time the simulation is run, a new octagon center point ((X\_0, Y\_0, Z\_0)) is randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_octagon_path.m`
  * Plot (\text{error}(t) = ||\mathbf{P}\_{fingertip}(t) - \mathbf{P}\_0|_2 - R_{oct}|) over time.

### Step 4.6: High-Order N-gon Path (100-gon / Circle Approximation)

* **Description:** Make the fingertip move along a 100-sided polygon path (approximating a circle). Every time the simulation is run, a new center point ((X\_0, Y\_0, Z\_0)) and radius (R \in \[0.08\text{ m}, 0.15\text{ m}]) are randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_circle_100gon.m`
  * Plot (\text{error}(t) = \sqrt{\left(\sqrt{(X\_f(t)-X\_0)^2 + (Y\_f(t)-Y\_0)^2} - R\right)^2 + (Z\_f(t) - Z\_0)^2}) over time.


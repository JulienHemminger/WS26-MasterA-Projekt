## 1. Shoulder Joint Rotation (Elbow Position Control)

Only muscles that actuate the shoulder joint are controlled. The elbow and wrist joints are unconstrained and can wobble freely—their states are ignored because they do not alter the position of the elbow.

### Step 1.1: Move Elbow Target X (1 Target Coordinate, 1 Free Coordinate)

* **Description:** Make the elbow's x-position reach a target X position ($(X = X_{target}$)). The y coordinate of the elbow is free to do whatever. Every time the simulation is run, a new $(X_{target}$) is randomly generated in the reachable range ($(X_{target} \in [-0.31\text{ m}, 0.31\text{ m}]$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_elbow_x.m`
  * Plot $(\text{error}(t) = |X_{elbow}(t) - X_{target}|$) over time.

### Step 1.2: Move Elbow Target Y (1 Target Coordinate, 1 Free Coordinate)

* **Description:** Make the elbow's y-position reach a target Y position ($(Y = Y_{target}$)). The x coordinate of the elbow is free to do whatever. Every time the simulation is run, a new $(Y_{target}$) is randomly generated in the reachable range ($(Y_{target} \in [-0.31\text{ m}, 0.31\text{ m}]$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_elbow_y.m`
  * Plot $(\text{error}(t) = |Y_{elbow}(t) - Y_{target}|$) over time.

### Step 1.3: Move Elbow Target X and Y (2 Target Coordinates, 0 Free Coordinates)

* **Description:** Make the elbow reach target X and Y positions ($(X = X_{target}, Y = Y_{target}$)). Every time the simulation is run, a new 2D target point $((X_{target}, Y_{target})$) is randomly generated on the reachable circle ($(X^2 + Y^2 = 0.31^2\text{ m}^2$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_elbow_xy.m`
  * there already is a debug line which shows targetX in the code. Create a new debug line that shows targetY.
  * Plot $(\text{error}(t) = \sqrt{(X_{elbow}(t) - X_{target})^2 + (Y_{elbow}(t) - Y_{target})^2}$) over time.

***

## 2. Shoulder + Elbow Joint Rotation (Wrist Position Control)

Muscles that actuate both the shoulder and elbow joints are controlled. The wrist joint and the muscles acting on it are unconstrained and can wobble freely—their state is ignored because it does not alter the position of the wrist joint center.

### Step 2.1: Move Wrist Target X (1 Target Coordinate, 1 Free Coordinate)

* **Description:** Make the wrist's x-position reach a target X position ($(X = X_{target}$)). The y coordinate of the wrist is free to do whatever. Every time the simulation is run, a new $(X_{target}$) is randomly generated in the reachable range ($(X_{target} \in [-0.58\text{ m}, 0.58\text{ m}]$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow muscles.
  * Re-use the shoulder targeting already implemented in the code and extend it.
* **Testing & Error Script:**
  * **Script:** `tests/test_wrist_x.m`
  * move the X-debug line to targetX. hide/remove the Y-debug line.
  * Plot $(\text{error}(t) = |X_{wrist}(t) - X_{target}|$) over time.

### Step 2.2: Move Wrist Target Y (1 Target Coordinate, 1 Free Coordinate)

* **Description:** Make the wrist's y-position reach a target Y position ($(Y = Y_{target}$)). The x coordinate of the wrist is free to do whatever. Every time the simulation is run, a new $(Y_{target}$) is randomly generated in the reachable range ($(Y_{target} \in [0.0\text{ m}, 0.58\text{ m}]$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, and biarticular muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_wrist_y.m`
  * Plot $(\text{error}(t) = |Y_{wrist}(t) - Y_{target}|$) over time.

### Step 2.3: Move Wrist Target X and Y (2 Target Coordinates, 0 Free Coordinates)

* **Description:** Make the wrist reach target X and Y positions ($(X = X_{target}, Y = Y_{target}$)). Every time the simulation is run, a new 2D target point $((X_{target}, Y_{target})$) is randomly generated. in the reachable range (a filled circle, so $(\sqrt{X^2 + Y^2} \le 0.598\text{ m}$)).
* **Muscle Control Feature:**
  * Actuate shoulder and elbow muscles.
* **Testing & Error Script:**
  * **Script:** `tests/test_wrist_xy.m`
  * Add/modify existing debug line for the targetX and targetY (the line visualizes the values for targetX and targetY).
  * re-use the well-tested controller from "Step 2.1: Move Wrist Target X" which in turn re-uses the "move elbow target" controller.
  * Plot $(\text{error}(t) = \sqrt{(X_{wrist}(t) - X_{target})^2 + (Y_{wrist}(t) - Y_{target})^2}$) over time.

***

## 3. Shoulder + Elbow + Wrist Joint Rotation (Fingertip Position Control)

Muscles actuating the shoulder, elbow, and wrist joints are all controlled.

### Step 3.1: Move Fingertip Target X (1 Target Coordinate, 1 Free Coordinate)

* **Description:** Make the fingertip's x-position reach a target X position ($(X = X_{target}$)). The y coordinate of the fingertip is free to do whatever. Every time the simulation is run, a new $(X_{target}$) is randomly generated in the reachable range ($(X_{target} \in [-0.75\text{ m}, 0.75\text{ m}]$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_fingertip_x.m`
  * Plot $(\text{error}(t) = |X_{fingertip}(t) - X_{target}|$) over time.

### Step 3.2: Move Fingertip Target Y (1 Target Coordinate, 1 Free Coordinate)

* **Description:** Make the fingertip's y-position reach a target Y position ($(Y = Y_{target}$)). The x coordinate of the fingertip is free to do whatever. Every time the simulation is run, a new $(Y_{target}$) is randomly generated in the reachable range ($(Y_{target} \in [0.0\text{ m}, 0.75\text{ m}]$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_fingertip_y.m`
  * Plot $(\text{error}(t) = |Y_{fingertip}(t) - Y_{target}|$) over time.

### Step 3.3: Move Fingertip Target X and Y (2 Target Coordinates, 0 Free Coordinates)

* **Description:** Make the fingertip reach target X and Y positions ($(X = X_{target}, Y = Y_{target}$)). Every time the simulation is run, a new 2D target point $((X_{target}, Y_{target})$) is randomly generated in the reachable range ($(0.13\text{ m} \le \sqrt{X^2 + Y^2} \le 0.75\text{ m}$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_fingertip_xy.m`
  * Plot $(\text{error}(t) = \sqrt{(X_{fingertip}(t) - X_{target})^2 + (Y_{fingertip}(t) - Y_{target})^2}$) over time.

***

## 4. Move Fingertip Along Polygonal Chain

Chain together sequential target points in the 2D plane to make the fingertip follow polygonal paths of increasing vertex count.

### Step 4.1: Point-to-Point Straight Line Trajectory ($(\mathbf{P}_A \rightarrow \mathbf{P}_B$))

* **Description:** Make the fingertip move along a straight line segment from start point $(\mathbf{P}_A$) to end point $(\mathbf{P}_B$) in the 2D plane. Every time the simulation is run, two new 2D points $(\mathbf{P}_A$) and $(\mathbf{P}_B$) are randomly generated in the reachable range ($(0.20\text{ m} \le \|\mathbf{P}\| \le 0.60\text{ m}$)).
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_line_tracking.m`
  * Plot $(\text{error}(t) = \frac{|(X_B - X_A)(Y_A - Y_{fingertip}(t)) - (X_A - X_{fingertip}(t))(Y_B - Y_A)|}{\sqrt{(X_B - X_A)^2 + (Y_B - Y_A)^2}}$) over time.

### Step 4.2: Triangle Path (3-gon Tracking)

* **Description:** Make the fingertip move along a closed triangular path ($(V_1 \rightarrow V_2 \rightarrow V_3 \rightarrow V_1$)) in the 2D plane. Every time the simulation is run, a new triangle center point $((X_0, Y_0)$) and orientation are randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_triangle_path.m`
  * Plot $(\text{error}(t) = \min_{\tau} \|\mathbf{P}_{fingertip}(t) - \mathbf{P}_{segment}(\tau)\|_2$) over time.

### Step 4.3: Square / Diamond Path (4-gon Tracking)

* **Description:** Make the fingertip move along a closed square path ($(V_1 \rightarrow V_2 \rightarrow V_3 \rightarrow V_4 \rightarrow V_1$)) in the 2D plane. Every time the simulation is run, a new square center point $((X_0, Y_0)$) is randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_square_path.m`
  * Plot $(\text{error}(t) = \min_{\tau} \|\mathbf{P}_{fingertip}(t) - \mathbf{P}_{segment}(\tau)\|_2$) over time.

### Step 4.4: Pentagon / Hexagon Path (5-gon / 6-gon Tracking)

* **Description:** Make the fingertip move along regular 5-sided and 6-sided polygon paths in the 2D plane. Every time the simulation is run, polygon type ($(N=5$) or $(N=6$)) and center location are randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_polygon_5_6_gon.m`
  * Plot $(\text{error}(t) = \min_{\tau} \|\mathbf{P}_{fingertip}(t) - \mathbf{P}_{segment}(\tau)\|_2$) over time.

### Step 4.5: Octagon Path (8-gon Tracking)

* **Description:** Make the fingertip move along an 8-sided polygon path in the 2D plane. Every time the simulation is run, a new octagon center point $((X_0, Y_0)$) is randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_octagon_path.m`
  * Plot $(\text{error}(t) = |\|\mathbf{P}_{fingertip}(t) - \mathbf{P}_0\|_2 - R_{oct}|$) over time.

### Step 4.6: High-Order N-gon Path (100-gon / Circle Approximation)

* **Description:** Make the fingertip move along a 100-sided polygon path (approximating a circle) in the 2D plane. Every time the simulation is run, a new center point $((X_0, Y_0)$) and radius $(R \in [0.08\text{ m}, 0.15\text{ m}]$) are randomly generated in the reachable range.
* **Muscle Control Feature:**
  * Actuate shoulder muscles, elbow monoarticulars, biarticular muscles, and wrist flexors/extensors (`BEE`, `BEF`).
* **Testing & Error Script:**
  * **Script:** `tests/test_circle_100gon.m`
  * Plot $(\text{error}(t) = \left|\sqrt{(X_f(t)-X_0)^2 + (Y_f(t)-Y_0)^2} - R\right|$) over time.


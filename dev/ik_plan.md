## 1. Forward kinematics in your convention

Let the shoulder angle be θ₁ and the elbow angle be θ₂.

* **Upper arm:** 0° points down (−y), and θ₁ rotates it toward +x. The unit direction is
  u = (sin θ₁, −cos θ₁).
* **Lower arm:** θ₂ is measured counter-clockwise from the upper arm, so its direction is
  v = (sin(θ₁+θ₂), −cos(θ₁+θ₂)).

So:

* **Elbow:** E = L₁·(sin θ₁, −cos θ₁)
* **Wrist:** W = E + L₂·(sin(θ₁+θ₂), −cos(θ₁+θ₂))

With L₁ = 0.335 and L₂ = 0.263.

It helps to use the standard polar angle φ₁ = θ₁ − 90°, so that u = (cos φ₁, sin φ₁). Then the wrist is W = R(φ₁)·(L₁ + L₂·e^{iθ₂}) in complex notation.

## 2. Inverse kinematics

**Step 1: elbow angle (law of cosines).** Since |W|² = L₁² + L₂² + 2L₁L₂ cos θ₂, and the target distance is d² = tx² + ty²:

cos θ₂ = (d² − L₁² − L₂²) / (2·L₁·L₂)

Then clamp θ₂ to the joint limits: θ₂ = min(max(acos(cos θ₂), 0), 150°).

Because θ₂ ≥ 0 is the only allowed sign, the solution is unique. There is no elbow-up/elbow-down ambiguity.

**Step 2: shoulder angle.** Write W = e^{iφ₁}·(L₁ + L₂e^{iθ₂}). The target's argument is then

atan2(ty, tx) = φ₁ + β, where β = atan2(L₂·sin θ₂, L₁ + L₂·cos θ₂)

So φ₁ = atan2(ty, tx) − β, and

θ₁ = φ₁ + 90° = atan2(ty, tx) + 90° − atan2(L₂·sin θ₂, L₁ + L₂·cos θ₂)

**Step 3: positions.** Compute E and W from the forward kinematics in section 1.

**Why the clamping gives the minimum distance:**

* If the target is reachable, the distance is 0 and the formulas are exact.
* If the target is too close (d < L₁ − L₂ region boundary), θ₂ is clamped to 150°. The wrist then lies on the inner boundary circle, in the direction of the target.
* If the target is too far (d > L₁ + L₂), θ₂ = 0 and the arm is fully stretched toward the target.

## 3. Check of the shoulder limit

The shoulder limit (−90° to +90°) means the upper arm always points into y ≤ 0. If the computed θ₁ falls outside \[−90°, 90°], clamp θ₁ to the nearest limit. Then recompute the elbow:

* ψ = atan2(ty − Ey, tx − Ex) is the direction from the elbow to the target.
* θ₂ = ψ − φ₁, wrapped to (−180°, 180°].
* If θ₂ is inside \[0°, 150°], use it.
* Otherwise, pick whichever limit (0° or 150°) is angularly closer to ψ.

## 4. Example check

For target (0.3, −0.4):

* d = 0.5, cos θ₂ ≈ 0.389, so θ₂ ≈ 67.08°
* θ₁ ≈ 7.90°
* E ≈ (0.0461, −0.3318)
* W ≈ (0.3001, −0.4000), which matches the target.

## 5. MATLAB function

```matlab
function [E, W, th1, th2] = arm_ik(tx, ty)
    L1 = 0.335;  L2 = 0.263;

    % elbow angle from law of cosines, clamped to [0, 150 deg]
    d2  = tx^2 + ty^2;
    c2  = (d2 - L1^2 - L2^2) / (2*L1*L2);
    th2 = acos(min(max(c2, -1), 1));
    th2 = min(max(th2, 0), deg2rad(150));

    % shoulder angle
    beta = atan2(L2*sin(th2), L1 + L2*cos(th2));
    th1  = atan2(ty, tx) + pi/2 - beta;
    th1  = atan2(sin(th1), cos(th1));          % wrap to (-pi, pi]

    % positions in your model's coordinate system
    E = L1 * [ sin(th1);        -cos(th1) ];
    W = E  + L2 * [ sin(th1+th2); -cos(th1+th2) ];
end
```

**Simulink/Simscape note:** the revolute joint sign conventions may differ from the ones above. Verify that a positive joint angle in the block produces the rotation you expect, and flip signs if needed.

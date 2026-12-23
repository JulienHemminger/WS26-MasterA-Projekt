# Two-link planar IK with joint limits

## Conventions

I'm assuming the following, since the question leaves some of it open:

* **Shoulder angle θ₁** is the upper arm's absolute angle from the +x axis, so θ₁ = 0° points the upper arm along +x. Limit: θ₁ ∈ \[-90°, 90°].
* **Elbow angle φ** is the relative bend between the arms, so φ = 0° means the forearm continues straight from the upper arm. Limit: φ ∈ \[0°, 150°], bending counter-clockwise. If your elbow bends the other way, negate φ.
* The lower arm's absolute angle is θ₁ + φ.

Forward kinematics:

$$
E = L_1\,(\cos\theta_1,\ \sin\theta_1)
$$

$$
W = E + L_2\,(\cos(\theta_1+\varphi),\ \sin(\theta_1+\varphi))
$$

Using complex numbers this is compact: W = e^{iθ₁}·(L₁ + L₂e^{iφ}), where R(φ) = L₁ + L₂e^{iφ} is the arm vector in the shoulder's frame.

## Step 1: Try the exact solution

If the target is reachable, the wrist can hit it exactly. Let d² = Tx² + Ty². The law of cosines gives

$$
c = \frac{d^2 - L_1^2 - L_2^2}{2L_1L_2}
$$

* If −1 ≤ c ≤ 1, then φ = acos(c). This is the elbow-bent-positive solution.
* The elbow limit requires cos(150°) ≤ c ≤ 1, i.e. c ≥ −0.866.
* Then θ₁ comes from aligning the arm vector with the target:

$$
\theta_1 = \operatorname{atan2}(T_y,T_x) - \operatorname{atan2}\big(L_2\sin\varphi,\ L_1 + L_2\cos\varphi\big)
$$

If φ is within \[0°, 150°] and θ₁ is within \[-90°, 90°], you're done, with error 0.

## Step 2: If that fails, minimize the error over φ

If the target is unreachable or the exact solution violates a limit, pick the best φ by a 1D search. For any fixed φ, the best shoulder angle is the one that points the arm vector at the target, clamped to the shoulder limit:

$$
\theta_1^*(\varphi) = \operatorname{clamp}\Big(\operatorname{atan2}(T_y,T_x) - \arg R(\varphi),\ -90^\circ,\ 90^\circ\Big)
$$

Then evaluate the wrist error |W(θ₁\*, φ) − T| for each φ in \[0°, 150°] and keep the smallest. Sampling 1500 values and refining locally is more than fast enough for real-time use.

The clamp is the right choice because the distance-to-target function is monotonic in angular distance, so the nearest allowed angle is the clamped one.

## Python implementation

```Python
import numpy as np

L1, L2 = 0.335, 0.263                      # upper arm, lower arm (m)
SH_MIN, SH_MAX = np.radians(-90), np.radians(90)
EL_MIN, EL_MAX = np.radians(0),   np.radians(150)

def forward(theta1, phi):
    """Return (elbow, wrist) positions for given shoulder and elbow angles."""
    elbow = L1 * np.array([np.cos(theta1), np.sin(theta1)])
    a2 = theta1 + phi
    wrist = elbow + L2 * np.array([np.cos(a2), np.sin(a2)])
    return elbow, wrist

def best_theta1_for_phi(tx, ty, phi):
    """Shoulder angle that points the arm at the target for a given elbow angle, clamped."""
    arg_R = np.arctan2(L2 * np.sin(phi), L1 + L2 * np.cos(phi))
    th1 = np.arctan2(ty, tx) - arg_R
    return np.clip(th1, SH_MIN, SH_MAX)

def solve_ik(tx, ty):
    """
    Returns (theta1, phi, error) where
      theta1 = shoulder angle (rad), phi = elbow bend (rad),
      error  = distance from wrist to target (m), 0 if exactly reachable.
    """
    d2 = tx * tx + ty * ty

    # --- 1) Exact analytic solution ---
    c = (d2 - L1**2 - L2**2) / (2 * L1 * L2)
    if -1.0 <= c <= 1.0:
        phi = np.arccos(c)
        if EL_MIN <= phi <= EL_MAX:
            th1 = best_theta1_for_phi(tx, ty, phi)
            _, w = forward(th1, phi)
            err = np.linalg.norm(w - np.array([tx, ty]))
            if err < 1e-9:
                return th1, phi, 0.0

    # --- 2) Fallback: 1D search over elbow angle ---
    T = np.array([tx, ty])
    phis = np.linspace(EL_MIN, EL_MAX, 1501)
    errs = []
    for p in phis:
        th1 = best_theta1_for_phi(tx, ty, p)
        _, w = forward(th1, p)
        errs.append(np.linalg.norm(w - T))
    i = int(np.argmin(errs))

    # refine around the best coarse sample
    lo = max(EL_MIN, phis[i] - 2 * (phis[1] - phis[0]))
    hi = min(EL_MAX, phis[i] + 2 * (phis[1] - phis[0]))
    for p in np.linspace(lo, hi, 401):
        th1 = best_theta1_for_phi(tx, ty, p)
        _, w = forward(th1, p)
        e = np.linalg.norm(w - T)
        if e < errs[i]:
            errs[i] = e
            phis_best = p
    # final result
    phi_best = phis_best if 'phis_best' in locals() else phis[i]
    th1 = best_theta1_for_phi(tx, ty, phi_best)
    _, w = forward(th1, phi_best)
    return th1, phi_best, np.linalg.norm(w - T)

if __name__ == "__main__":
    for target in [(0.4, 0.2), (0.6, 0.0), (0.05, 0.0), (-0.3, 0.3)]:
        th1, phi, err = solve_ik(*target)
        elbow, wrist = forward(th1, phi)
        print(f"target={target}")
        print(f"  shoulder={np.degrees(th1):7.2f} deg, elbow bend={np.degrees(phi):7.2f} deg")
        print(f"  elbow=({elbow[0]:.3f}, {elbow[1]:.3f}), wrist=({wrist[0]:.3f}, {wrist[1]:.3f})")
        print(f"  error={err:.4f} m")
```

## Notes

* **Reachable region:** without limits, the wrist can reach the annulus |L₁ − L₂| ≤ d ≤ L₁ + L₂, which is 0.072 m to 0.598 m here. The joint limits shrink that region further, and the fallback handles any target outside it.
* **Why the search is needed:** with no shoulder limit, the best φ is simply clamp(acos(c), 0°, 150°). The shoulder limit can force a worse elbow angle, which is why the search over φ is the general method.
* **Elbow-up versus elbow-down:** with a one-directional elbow limit (0° to 150°) there is only one solution, so you don't need to pick between them. If you allow both bend directions, also try φ = −acos(c) and keep the better result.


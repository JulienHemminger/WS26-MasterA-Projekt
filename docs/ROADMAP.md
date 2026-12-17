### The Definitive Development Roadmap

This definitive roadmap combines the joint-level isolation of ROADMAP 2 with the Cartesian task-space goals of ROADMAP 1, adding critical preliminary steps (kinematics and static muscle equilibrium) and trajectory planning methods required for muscle-actuated movement 12-14.\
Stage 0: Kinematic Foundation (FK / IK)\
│\
Stage 1: Static Equilibrium & Muscle Activation Mapping\
│\
Stage 2: Dynamic Joint Control (1-DOF -> 2-DOF -> 3-DOF)\
│\
Stage 3: Task-Space Point-to-Point Motion (Point A to Point B)\
│\
Stage 4: Continuous Path & Geometric Trajectory Tracking (Circles, Diamonds)

### Stage 0: Mathematical & Kinematic Foundation

Before driving muscles with stimulation signals, you must establish exact mathematical transformations between joint space $((\theta_s, \theta_e, \theta_w)$) and Cartesian fingertip space $((X, Y, Z)$) 2.

#### Substep 0.1: Forward Kinematics (FK) and 3D Stick Visualizer

* **Goal**: Map given joint angles to the 3D position of the elbow, wrist, and fingertip 2.
* **Muscle Control Feature**: None (kinematic setup phase).
* **Code / Script Implementation**:
* **Create Script**: src/kinematics/forward\_kinematics.m
* Define transformation matrices or trigonometric functions for shoulder elevation/rotation, elbow flexion, and wrist flexion/deviation based on segment lengths 2, 15.
* **Create Verification Script**: tests/test\_forward\_kinematics.m
* Input test joint angle vectors (e.g., $(0^\circ, 90^\circ, 0^\circ$)).


#### Substep 0.2: Inverse Kinematics (IK) & Workspace Boundary Solver

* **Goal**: Determine target joint angles $((\theta_{s,des}, \theta_{e,des}, \theta_{w,des})$) given a target Cartesian point $((X, Y, Z)$) for the fingertip 2.
* **Muscle Control Feature**: None.
* **Code / Script Implementation**:
* **Create Script**: src/kinematics/inverse\_kinematics.m
* Implement an analytical or numerical IK solver (e.g., using fsolve or geometric law of cosines) with joint angle limit constraints 1.
* **Create Test Script**: tests/test\_inverse\_kinematics.m
* Test round-trip consistency: compute $(\mathbf{P} = FK(\mathbf{\theta})$), then $(\mathbf{\theta}*{est} = IK(\mathbf{P})$), and measure kinematic error $(E*{kin} = \\|\mathbf{\theta} - \mathbf{\theta}_{est}\\|_2$).
* Map out the reachable 3D workspace envelope of the fingertip to ensure requested target points or paths (like circles or diamonds) fall strictly within reachable space 1.

### Stage 1: Static Position Holding & Equilibrium Mapping

Hill-type muscle models consist of contractile elements (CE), series elastic elements (SEE), and parallel elastic elements (PEE) 4, 13, 14. To hold a fixed pose without sagging due to gravity or passive muscle elasticity, muscles must maintain force equilibrium 13, 14, 16.

#### Substep 1.1: Static Muscle Equilibrium & Feedforward Activation Map

* **Goal**: Calculate baseline feedforward muscle excitation levels $(u_{open}$) for each muscle to maintain target static joint angles $((\theta_s, \theta_e, \theta_w)$) 10, 11, 17, 18.
* **Muscle Control Feature**:
* Utilize and extend existing initialization logic in init\_muscle\_force\_equilib\_with\_Hatze\_ActDyn.m to compute optimal contractile element length $(l_{CE}$) and tendon length $(l_{SEE}$) under static loading 13, 14, 16, 19.
* Establish a baseline mapping table or function u\_open = compute\_static\_feedforward(theta\_target) that balances muscle moments against joint torques 17, 18, 20.
* **Code / Script Implementation**:
* **Modify / Create Script**: src/control/compute\_static\_muscle\_equilibrium.m
* Given target joint angles, calculate required joint torques $(\mathbf{\tau}$), set up static equilibrium equations taking moment arms into account 3, 20, and solve for feedforward stimuli $(u_{open}$) for monoarticular (MEE, MEF, BRA, BRD, DELT1-3, TRIlat, TRImed) and biarticular (BEF, BEE, BIClong, BICshort, TRIlong) muscles 3, 9.
* **Create Test Script**: tests/test\_static\_holding.m
* Load parameters via init.m.txt 1, 9.
* Run Simulink model TwoSegmentArm\_Musclesr2020a for 3 seconds in a fixed pose 1.
* Calculate steady-state joint angle drift: $(E_{drift} = |\theta_{actual}(t=3s) - \theta_{target}|$).
* Plot joint angles $(\theta(t)$) and muscle activation states over time to confirm stability.

#### Substep 1.2: Joint Co-Contraction & Stiffness Calibration

* **Goal**: Adjust baseline antagonist co-contraction to prevent joint collapse while avoiding excess muscle fatigue or stiffness 17, 18, 21.
* **Muscle Control Feature**:
* Introduce a co-contraction command scalar $(\gamma \in 5$) in controller\_settings.m.txt that increases baseline $(u_{open}$) simultaneously for agonist-antagonist pairs (e.g., MEE flexor + MEF extensor) 10, 11, 17, 18.
* **Code / Script Implementation**:
* **Modify Script**: controller\_settings.m.txt
* Define co-contraction levels for flexor/extensor groups across shoulder, elbow, and wrist 10, 11.
* **Create Test Script**: tests/test\_joint\_stiffness.m
* Apply a brief external torque perturbation using perturbation\_control.m.txt 9.
* Measure joint deflection and return time to equilibrium for different values of $(\gamma$). Plot deflection amplitude vs. co-contraction level.

### Stage 2: Progressive Joint-DOF Controller Tuning (Roadmap 2 Core)

Progressively activate joints, moving from 1 DOF to 3 DOF 3. At each level, tune the feedback gains (stretch reflex parameters $(k$) and target lengths $(\lambda$)) and feedforward excitations $(u_{open}$) 10, 11.

#### Substep 2.1: 1-DOF Single-Joint Control (Shoulder Active; Elbow & Wrist Locked)

* **Goal**: Control shoulder angle $(\theta_s$) independently 3.
* **Muscle Control Feature**:
* Lock elbow and wrist joints in Simulink (or set joint accelerations to zero).
* Activate shoulder monoarticular muscles (DELT1, DELT2, DELT3) 9.
* Implement stretch reflex feedback control: $(u_{closed} = k_{DELT} \cdot \max(0, \lambda_{DELT} - l_{MTC})$) combined with feedforward signal $(u_{open}$) 10, 11.
* **Code / Script Implementation**:
* **Modify Script**: controller\_settings.m.txt
* Set modes for shoulder muscles: mode\_DELT = 3 (Feedforward + Feedback) 10, 11.
* **Create Test Script**: tests/test\_step\_response\_1DOF.m
* Execute step command in target shoulder angle (e.g., $(20^\circ \rightarrow 45^\circ$)).
* Measure performance metrics: Rise Time ($(t_r$)), Overshoot percentage ($(M_p$)), Settling Time ($(t_s$)), and Root Mean Square Error (RMSE) of joint angle:
* \\$\text{RMSE}*{\theta} = \sqrt{\frac{1}{N} \sum*{k=1}^N (\theta_{s,act}k - \theta_{s,ref}k)^2}$]
* Plot target vs. actual shoulder angle, along with deltoid muscle stimulation signals $(STIM(t)$) 4, 17.

#### Substep 2.2: 2-DOF Dynamic Control (Shoulder & Elbow Active; Wrist Locked)

* **Goal**: Control shoulder $(\theta_s$) and elbow $(\theta_e$) together, accounting for inter-segmental dynamics and biarticular muscles (BIC, TRIlong) 3, 9.
* **Muscle Control Feature**:
* Unlock elbow joint.
* Activate elbow flexors (BRA, BRD, MEE) and extensors (MEF, TRIlat, TRImed), plus biarticular muscles (BIClong, BICshort, TRIlong) 3, 9.
* Tune feedback parameters ($(k_{MEE}, \lambda_{MEE}, k_{MEF}, \lambda_{MEF}$)) alongside shoulder gains 10, 11.
* **Code / Script Implementation**:
* **Create Test Script**: tests/test\_step\_response\_2DOF.m
* Command coupled joint movements (e.g., Shoulder $(30^\circ \rightarrow 60^\circ$) while Elbow $(45^\circ \rightarrow 90^\circ$)).
* Measure cross-talk and joint coupling errors: compute how elbow movement affects shoulder position and vice versa.
* Plot 2D Cartesian fingertip trajectory during the joint step transition.

#### Substep 2.3: 3-DOF Full Arm Control (Shoulder, Elbow, Wrist Active)

* **Goal**: Simultaneously control all 3 joints ($(\theta_s, \theta_e, \theta_w$)) to position the full arm 2, 3.
* **Muscle Control Feature**:
* Unlock wrist joint and activate wrist muscle parameters (init\_muscle\_BEE.m.txt, init\_muscle\_BEF.m.txt) 9, 13.
* Finalize global stretch reflex gain matrix and feedforward control logic across all 13 muscle sets initialized in init.m.txt 9.
* **Code / Script Implementation**:
* **Create Test Script**: tests/test\_step\_response\_3DOF.m
* Perform multi-joint step posture changes.
* Compute 3D Cartesian fingertip positioning error:
* \\\E\_{3D}(t) = \\|\mathbf{P}*{fingertip}(t) - \mathbf{P}*{target}\\|*2 = \sqrt{(X*{act}-X\_{tar})^2 + (Y\_{act}-Y\_{tar})^2 + (Z\_{act}-Z\_{tar})^2}\$\$
* Plot 3-panel joint responses $((\theta_s(t), \theta_e(t), \theta_w(t))$) and 3D fingertip spatial trace.

### Stage 3: Task-Space Point-to-Point Motion (Point A to Point B)

Direct step inputs in joint space cause high muscle forces and oscillations 12, 22. Smooth movement trajectories are required for muscle-driven control 12.

#### Substep 3.1: Minimum-Jerk Trajectory Planning

* **Goal**: Generate smooth, biologically realistic bell-shaped velocity profiles between Cartesian Point A and Point B 12.
* **Muscle Control Feature**:
* Compute minimal jerk Cartesian trajectory $(\mathbf{P}_{ref}(t)$) over movement duration $(D$) 12:
* $\mathbf{P}_{ref}(t) = \mathbf{P}_A + (\mathbf{P}_B - \mathbf{P}_A) \left(10 \left(\frac{t}{D}\right)^3 - 15 \left(\frac{t}{D}\right)^4 + 6 \left(\frac{t}{D}\right)^5\right)$
* Convert $(\mathbf{P}*{ref}(t)$) into joint angle reference trajectories $(\mathbf{\theta}*{ref}(t)$) using Inverse Kinematics (inverse\_kinematics.m) 2, 12.
* **Code / Script Implementation**:
* **Create Script**: src/trajectories/generate\_min\_jerk\_trajectory.m
* Function accepting $(\mathbf{P}_A, \mathbf{P}_B$), start time $(t_0$), and duration $(D$), returning time series arrays for Cartesian positions, velocities, and corresponding joint angle profiles.
* **Create Test Script**: tests/test\_min\_jerk\_generation.m
* Plot Cartesian position, velocity, and acceleration profiles to ensure zero start/end acceleration.

#### Substep 3.2: Closed-Loop Tracking for Point-to-Point Motion

* **Goal**: Drive the physical arm model from Point A to Point B smoothly using reference trajectory $(\mathbf{\theta}_{ref}(t)$) 12, 17.
* **Muscle Control Feature**:
* Dynamically update stretch reflex target lengths $(\lambda(t)$) as a function of time based on reference joint muscle lengths $(l_{MTC,ref}(t)$) 10, 11, 17.
* Combine feedforward stimulation profile $(u_{open}(t)$) with reflex correction $(u_{closed}(t)$) 10, 11, 17, 21.
* **Code / Script Implementation**:
* **Create Script**: src/control/trajectory\_controller.m
* Computes time-varying muscle stimulation vectors $(STIM(t) = u_{open}(t) + u_{closed}(t)$) 17, 21.
* **Create Test Script**: tests/test\_point\_to\_point.m
* Run point-to-point test between two arbitrary 3D coordinates.
* Calculate Tracking RMSE, Peak Speed Error, and Endpoint Accuracy:
* $\text{Endpoint Error} = \\|\mathbf{P}*{fingertip}(t*{final}) - \mathbf{P}_B\\|_2$
* Plot actual vs. reference 3D trajectory, Cartesian error vs. time, and individual muscle activation profiles.

### Stage 4: Continuous Path & Geometric Trajectory Tracking

Once point-to-point motion is validated, extend the controller to continuous geometry, starting with 2D planar paths (e.g., circles, diamonds on a fixed plane) and extending to general 3D polygonal chains 1.

#### Substep 4.1: 2D Planar Path Tracking (Circle and Diamond on Fixed Z-Plane)

* **Goal**: Make the fingertip trace a predefined shape (e.g., a circle or diamond) on a fixed $(Z=Z_0$) plane (incorporating the core task of ROADMAP 1 & project goals) 1.
* **Muscle Control Feature**:
* Feed a continuous parameterised spatial path $(\mathbf{P}_{ref}(\tau)$) into the inverse kinematic and trajectory controller 1, 2.
* For a circle: $(X(t) = X_0 + R\cos(\omega t)$), $(Y(t) = Y_0 + R\sin(\omega t)$), $(Z(t) = Z_0$) 1.
* For a diamond: piecewise linear segments connecting vertices $((X_0\pm d, Y_0)$) and $((X_0, Y_0\pm d)$) with speed reduction at sharp corners to handle muscle activation delays 1, 4.
* **Code / Script Implementation**:
* **Create Script**: src/trajectories/generate\_shape\_trajectory.m
* Accepts shape type ('circle', 'diamond'), center $((X_0, Y_0, Z_0)$), dimensions (radius $(R$) or side $(d$)), and execution frequency $(\omega$).
* **Create Test Script**: tests/test\_shape\_tracking\_2D.m
* Run simulation for 2 full shape loops 1.
* Calculate Contouring Error (orthogonal distance from actual position to closest point on target path):
* $\text{Contouring Error}(t) = \min_{\tau} \\|\mathbf{P}*{fingertip}(t) - \mathbf{P}*{shape}(\tau)\\|_2$
* Calculate Radial Error for circles: $(E_{radial}(t) = |r_{actual}(t) - R|$).
* Plot 2D spatial trace overlaying target path, contouring error over time, and muscle excitation heatmaps.

#### Substep 4.2: Arbitrary 3D Polygonal Chains & Free Path Generalization

* **Goal**: Generalize tracking to arbitrary 3D polygonal chains (connecting series of points $(P_1 \rightarrow P_2 \rightarrow \dots \rightarrow P_n$)) and arbitrary 3D planes 1.
* **Muscle Control Feature**:
* Implement an automated path segmenter that chains minimum-jerk interpolations across polygon vertices with adaptive velocity profiling based on vertex angles 1, 12.
* **Code / Script Implementation**:
* **Create Script**: src/trajectories/generate\_polygonal\_chain.m
* Generates continuous smooth reference profiles for arbitrary waypoints list $(W = \mathbf{P}_1, \mathbf{P}_2, \dots, \mathbf{P}_n$).
* **Create Test Script**: tests/test\_polygonal\_chain\_3D.m
* Load test waypoint lists (e.g., 3D diamond, 3D star, or arbitrary spatial curve) 1.
* Compute total trajectory execution metrics: Total Path Length, Mean 3D Contouring Error, Maximum Deviation, and Cumulative Muscle Effort:
* $\text{Effort} = \int_{0}^{T} \sum_{i=1}^{M} STIM_i(t)^2 \\, dt$
* Plot full 3D animated trajectory trace of the arm and fingertip alongside target waypoints.



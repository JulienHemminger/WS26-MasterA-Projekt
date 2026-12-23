To actuate a **3-degree-of-freedom (3-DOF) planar arm model** (Shoulder, Elbow, and Wrist) across the requested motion ranges, the muscle architecture can be implemented using either an absolute minimal monoarticular set or an augmented set for full range-of-motion stability.

***

### 1. Minimal Set of Muscles

#### A. Absolute Minimal Set: 6 Monoarticular Muscles

To independently actuate three revolute joints (Shoulder, Elbow, Wrist) in both directions (flexion and extension) without cross-coupling unwanted joint torques, the **theoretical minimum is 6 monoarticular muscles** (1 flexor + 1 extensor per joint):

1. **Monoarticular Shoulder Flexor (SF)**: Actuates shoulder flexion ($(0^\circ \to +90^\circ$)).
2. **Monoarticular Shoulder Extensor (SE)**: Actuates shoulder extension ($(0^\circ \to -90^\circ$)).
3. **Monoarticular Elbow Flexor (EF)**: Actuates elbow flexion ($(0^\circ \to +150^\circ$)).
4. **Monoarticular Elbow Extensor (EE)**: Actuates elbow extension ($(+150^\circ \to 0^\circ$)).
5. **Monoarticular Wrist Flexor (WF)**: Actuates wrist flexion ($(0^\circ \to +60^\circ$)).
6. **Monoarticular Wrist Extensor (WE)**: Actuates wrist extension ($(0^\circ \to -60^\circ$)).

#### B. Practical Recommended Minimal Set: 8 Muscles (6 Monoarticular + 2 Biarticular)

Operating across wide angular ranges ($(180^\circ$) at the shoulder and $(150^\circ$) at the elbow) causes pure monoarticular muscle fibers ($(l_{CE}$)) to shorten or stretch far beyond their optimal fiber length ($(l_{CEopt}$)), resulting in a steep loss of active force on the ascending/descending force-length curve and high passive resistance ($(F_{PEE}$)).

Adding **2 biarticular muscles** across the shoulder and elbow (as implemented in the Kistemaker and Holzbaur models) significantly improves force delivery across extreme joint angles:

1. **Biarticular Shoulder-Elbow Flexor (BEF)**: Spans shoulder and elbow flexor aspects (e.g., Biceps long head).
2. **Biarticular Shoulder-Elbow Extensor (BEE)**: Spans shoulder and elbow extensor aspects (e.g., Triceps long head).

***

### 2. Muscle Parameter & Initialization Matrix

The structural parameters for configuring these Hill-type Muscle-Tendon Units (MTUs) are derived from the project initialization scripts and upper extremity anatomical datasets:

| Muscle Role                | Standard Equivalent                   | $(F_{max}\text{ [N]}$) | $(l_{CEopt}\text{ [m]}$) | $(l_{SEE0}\text{ [m]}$) | Primary Attachment / Routing                        |                   Moment Arm ($(r$))                  |
| :------------------------- | :------------------------------------ | :--------------------: | :----------------------: | :---------------------: | :-------------------------------------------------- | :---------------------------------------------------: |
| **Shoulder Flexor (SF)**   | Anterior Deltoid (`DELT1`)            |       $(1142.6$)       |         $(0.098$)        |        $(0.093$)        | Torso/Clavicle $(\rightarrow$) Humerus              |             $(+0.019\text{ m}$) (Flexion)             |
| **Shoulder Extensor (SE)** | Posterior Deltoid (`DELT3`)           |        $(800.0$)       |         $(0.137$)        |        $(0.038$)        | Torso/Scapula $(\rightarrow$) Humerus               |            $(-0.015\text{ m}$) (Extension)            |
| **Elbow Flexor (EF)**      | Brachialis (`BRA`)                    |        $(987.3$)       |         $(0.086$)        |        $(0.054$)        | Humerus $(\rightarrow$) Ulna/Radius                 |             $(+0.025\text{ m}$) (Flexion)             |
| **Elbow Extensor (EE)**    | Triceps Lat/Med (`TRIlat`)            |       $(1200.0$)       |         $(0.114$)        |        $(0.098$)        | Humerus $(\rightarrow$) Olecranon (Ulna)            |            $(-0.021\text{ m}$) (Extension)            |
| **Wrist Flexor (WF)**      | Flexor Carpi Radialis (`FCR`)         |        $(150.0$)       |         $(0.063$)        |        $(0.244$)        | Distal Radius $(\rightarrow$) Metacarpal II         |             $(+0.014\text{ m}$) (Flexion)             |
| **Wrist Extensor (WE)**    | Extensor Carpi Radialis (`ECRL`)      |        $(304.9$)       |         $(0.081$)        |        $(0.224$)        | Distal Humerus/Radius $(\rightarrow$) Metacarpal II |            $(-0.018\text{ m}$) (Extension)            |
| *(Biarticular Flexor)*     | Biceps Long Head (`BIClong` / `BEF`)  |        $(624.3$)       |         $(0.116$)        |        $(0.272$)        | Torso/Scapula $(\rightarrow$) Radius                | $(+0.025\text{ m}$) (Sh.), $(+0.036\text{ m}$) (Elb.) |
| *(Biarticular Extensor)*   | Triceps Long Head (`TRIlong` / `BEE`) |        $(798.5$)       |         $(0.134$)        |        $(0.143$)        | Torso/Scapula $(\rightarrow$) Olecranon             | $(-0.021\text{ m}$) (Sh.), $(-0.021\text{ m}$) (Elb.) |

***

### 3. Detailed MATLAB Initialization Instructions

To add and initialize any missing muscle in your project, create an initialization script for the muscle (e.g., `init_muscle_FCR.m` for the wrist flexor) adhering to the standard framework established in `Library_mtu_simulink_mtu_standard_parameters.m` and `Library_mtu_simulink_actdyn_standard_parameters.m`:

```matlab
%% Initialization of Wrist Flexor (Flexor Carpi Radialis - FCR)
Param_Mus_FCR.CE.F_max   = 150.0;  % [N] Maximum isometric muscle force
Param_Mus_FCR.CE.l_CEopt = 0.063;  % [m] Optimal fiber length
Param_Mus_FCR.SEE.l_SEE0 = 0.244;  % [m] Tendon slack length

% Load default Hill-type normalized curves (force-length, force-velocity, PEE)
Param_Mus_FCR = Library_mtu_simulink_mtu_standard_parameters(Param_Mus_FCR);

% Load standard Hatze activation dynamics parameters
Param_Mus_FCR.ActDyn = Library_mtu_simulink_actdyn_standard_parameters;

% Calculate initial MTC length based on initial joint posture
% l_MTC_init = l_CEopt + l_SEE0 (at zero displacement posture)
Param_Mus_FCR.l_MTC_init = Param_Mus_FCR.CE.l_CEopt + Param_Mus_FCR.SEE.l_SEE0;
Param_Mus_FCR.ActDyn.u_init = 0; % Initial neural stimulation (0...1)

% Solve for initial static equilibrium of internal fiber length l_CE
fhandle = @(l_CE) init_muscle_force_equilib_with_Hatze_ActDyn( ...
    l_CE, Param_Mus_FCR.l_MTC_init, Param_Mus_FCR.ActDyn.u_init, ...
    Param_Mus_FCR, Param_Mus_FCR.ActDyn);

Param_Mus_FCR.CE.l_CE_init = fzero(fhandle, [0 Param_Mus_FCR.l_MTC_init]);
clear fhandle
```

Repeat this pattern for the Wrist Extensor (`Param_Mus_ECRL`) and any other placeholder muscles, then include the script calls inside `init.m`.

***

### 4. Kinematic Wiring and Model Integration Instructions

To wire the initialized muscles into your Simulink / MATLAB multibody arm model:

#### Step 1: Compute Muscle-Tendon Complex (MTC) Lengths and Velocities

The length $(l_{MTC}$) and contraction velocity $(v_{MTC}$) of each muscle depend on joint angles $(\boldsymbol{\phi} = [\phi_s, \phi_e, \phi_w]^T$) and joint angular velocities $(\boldsymbol{\dot{\phi}} = [\dot{\phi}_s, \dot{\phi}_e, \dot{\phi}_w]^T$):

* **Monoarticular Muscle** (e.g., Wrist Flexor at wrist angle $(\phi_w$)):
  $[l_{MTC, WF}(\phi_w) = l_{MTC, init} - r_{w, WF} \cdot (\phi_w - \phi_{w, 0})$]
  $[v_{MTC, WF}(\dot{\phi}_w) = - r_{w, WF} \cdot \dot{\phi}_w$]

* **Biarticular Muscle** (e.g., Biarticular Flexor spanning shoulder $(\phi_s$) and elbow $(\phi_e$)):
  $[l_{MTC, BEF}(\phi_s, \phi_e) = l_{MTC, init} - r_{s, BEF} \cdot (\phi_s - \phi_{s, 0}) - r_{e, BEF} \cdot (\phi_e - \phi_{e, 0})$]
  $[v_{MTC, BEF}(\dot{\phi}_s, \dot{\phi}_e) = - r_{s, BEF} \cdot \dot{\phi}_s - r_{e, BEF} \cdot \dot{\phi}_e$]

#### Step 2: Feed MTC Inputs into standard MTU Simulink Blocks

Connect the computed $(l_{MTC}(t)$), $(v_{MTC}(t)$), and controller stimulation signal $(u_i(t) \in$) to the inputs of each muscle block (`Library_mtu_simulink`). The MTU block executes the internal activation dynamics and force generation functions to output total muscle force $(F_{MTC, i}(t)$).

#### Step 3: Map Muscle Forces to Joint Torques

Multiply the scalar force output $(F_{MTC, i}$) of each muscle by its respective moment arm matrix to obtain net actuation torques $(\boldsymbol{\tau} = [\tau_s, \tau_e, \tau_w]^T$) for the multibody joint dynamics:

$[\tau_s = r_{s, SF} F_{SF} + r_{s, SE} F_{SE} + r_{s, BEF} F_{BEF} + r_{s, BEE} F_{BEE}$]
$[\tau_e = r_{e, EF} F_{EF} + r_{e, EE} F_{EE} + r_{e, BEF} F_{BEF} + r_{e, BEE} F_{BEE}$]
$[\tau_w = r_{w, WF} F_{WF} + r_{w, WE} F_{WE}$]

Connect the resulting net torque signals $([\tau_s, \tau_e, \tau_w]$) to the torque actuation ports of the shoulder, elbow, and wrist revolute joint blocks in your Simulink arm model.

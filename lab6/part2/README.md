# Lab 6 Part 2

Two-mass spring-damper simulation in Simulink/Simscape.

- [Simulink model](Lab6_Part2.slx): open in MATLAB R2026a with Simulink and Simscape, then click Run. Baseline parameters are stored in Model Workspace.
- [Model diagram](Simulink_Two_Mass_Model.png)
- [Baseline displacement and velocity, 0-60 s](Baseline_Displacement_and_Velocity_0-60s.png)
- [Baseline displacement and velocity, 0-600 s](Baseline_Displacement_and_Velocity_0-600s.png)
- [Coupling stiffness K2 comparison](Coupling_Stiffness_K2_Comparison.png): K2 = 12.5, 25, and 50 N/m.
- [Damping D comparison](Damping_D_Comparison.png): D = 5, 10, and 20 N s/m.
- [Second mass M2 comparison](Second_Mass_M2_Comparison.png): M2 = 40, 80, and 160 kg.
- [Mass 2 displacement settling comparisons](Mass2_Displacement_Settling_Comparisons.png)

Each comparison varies one parameter while keeping the others at baseline: M1 = 8 kg, M2 = 80 kg, K1 = 50 N/m, K2 = 25 N/m, D = 10 N s/m, F1 = 20 N, and F2 = 10 N. The model uses zero initial displacement and velocity and a 600 s simulation interval.

[Reference model](https://github.com/nfrank685/ME-RBE4322/blob/019a1769f32fd1d92a372dfe03fa0d3a9ed3861a/Lab6pt2.slx). AI assistance: Codex helped build and verify the model, generate the parameter comparisons, and organize the files.

# ME4322 Homework 2

Slider-crank kinematics in MATLAB.

- [HW2.m](HW2.m): download the script, set MATLAB's Current Folder to its folder, and run `HW2`. No additional toolboxes are required.
- Inputs: `B0 = [0, 3.81, 0]` cm, `C0 = [14.75, 0, 0]` cm, 20 RPM, `e = 0`, and `branch = 1` (right-side slider).
- Sampling: 360 crank angles, 0–359 degrees, over a 3 s cycle. B0/C0 define the geometry; the calculation starts at 0 degrees.
- Output: `CrankSliderTheoretical.csv`, saved beside the script, contains time, crank/rod angles, slider position, and angular/linear velocities and accelerations. Linear outputs use mm; angular rates use rad/s and rad/s².
- Plots: connecting-rod angular velocity and slider position versus time.

AI assistance: OpenAI Codex simplified the supplied code, updated the requested inputs, and performed numerical checks in MATLAB.

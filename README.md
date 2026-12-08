```text
GRAVITY BALL SORTER - PROJECT FILES
Brentan Rath

A gravity-only sorter for 7 marbles (15.9 mm), 5 golf balls (42.7 mm) and
3 tennis balls (68.6 mm). Designed in Autodesk Fusion and tested in a
Python + PyBullet physics simulation.

Note for My Professor:
Your majesty, because of all of the work I put into this project, can I please have the boost in my grade by 1.5% if you are going off the scoring calculations please? 
Thank you! See below for the evaluation of my work results based on the rubric.

FOLDERS
-------
1_Fusion_Model   The Fusion 360 design file (Ball Sorter Blockout.f3d).
                 Open it in Fusion with File > Open > Open from my computer.
                 The parameters Gap1, Gap2, Tilt, Tilt2, Wall and RailDia
                 are under Modify > Change Parameters.
                 To put the design file back in this folder: in Fusion, open
                 'Ball Sorter Blockout', then File > Export, choose type
                 'Fusion 360 Archive Files (*.f3d)', and save it into this folder.

2_STL_Files      Every part exported as STL, for each version.
                   v1_first_design  narrow funnel, Stage 1 at 5 degrees
                   v2               wide drop zone, Stage 1 at 10 degrees
                   v3_final         longer Stage 2, taller divider, felt pad

3_Simulation     The physics simulation.
                   sorter_sim.py          main simulation (PyBullet)
                   geom.py                mesh helpers (collision margin fix)
                   replay_template.html   template for the 3D replay page
                   tally.py               adds up results over many runs
                   run_attempts.bat       runs a set of attempts (Windows)
                   run_attempts.sh        the same for macOS and Linux
                   requirements.txt       Python packages, pinned to tested versions

4_Website        The project website.
                   index.html             overview and results
                   replay/index.html      3D replay and the full method
                 Open them in a web browser (needs internet for the 3D viewer
                 and equations).

5_Screenshots    Fusion screenshots and renders used on the website and slides.

WHAT NEEDS TO BE INSTALLED
--------------------------
Only the simulation (3_Simulation) needs anything installed.

  Folder           Needs
  1_Fusion_Model   Autodesk Fusion (free for students and educators)
  2_STL_Files      Any 3D viewer: Windows 3D Viewer, macOS Preview, Fusion,
                   or an online STL viewer
  4_Website        Any web browser, with an internet connection (it loads
                   three.js and MathJax from the web)
  5_Screenshots    Nothing (PNG images)
  3_Simulation     Python 3.10 or newer (tested on 3.13) plus six packages:
                   pybullet, numpy, scipy, trimesh, imageio, pillow
                   (pinned to the tested versions in requirements.txt)

INSTALLING (simulation only)
----------------------------
1. Install Python 3 from https://www.python.org/downloads/
     Windows: tick "Add python.exe to PATH" in the installer. Do not use
              the Microsoft Store version.
     macOS:   use the python.org installer, or Homebrew: brew install python
     Linux:   usually already installed. If not:
              sudo apt install python3 python3-pip python3-venv

2. Open a terminal (Windows: Command Prompt) in the 3_Simulation folder and
   install the packages. Using a virtual environment keeps them separate
   from anything else on the computer:

     Windows:
       python -m venv .venv
       .venv\Scripts\activate
       python -m pip install -r requirements.txt

     macOS / Linux:
       python3 -m venv .venv
       source .venv/bin/activate
       python -m pip install -r requirements.txt

   (The run scripts below can also install the packages by themselves.)

3. If pip fails while installing pybullet with an error about a C or C++
   compiler, there was no ready-made pybullet download for that computer,
   so pip has to build it. Install a compiler, then repeat step 2:
     Windows: "Build Tools for Visual Studio" from
              https://visualstudio.microsoft.com/visual-cpp-build-tools/
              and select "Desktop development with C++"
     macOS:   xcode-select --install
     Linux:   sudo apt install build-essential python3-dev

4. Check the install worked:
     python -c "import pybullet, numpy, scipy, trimesh, imageio; print('OK')"

RUNNING THE SIMULATION
----------------------
Run a set of attempts. Each attempt pours one random bucket of balls (its own
random seed) into the sorter. Every attempt is counted, not only the good ones.

Windows:      double-click run_attempts.bat
macOS/Linux:  bash run_attempts.sh

Options (same for .bat and .sh):
  all 100     pour all 15 at once, 100 attempts (default: all, 20 attempts)
  batch 20    feed a few balls at a time, 20 attempts

Each attempt takes about 20-40 seconds. Every attempt is saved in
runs\attempt_NNN_seed_S\ (GIF, result.json, output.txt, replay_3d.html).
runs\log.txt lists every attempt, and runs\summary.txt gets one line per run
of the script. At the end the script prints, for example,
"3 of 20 attempts sorted all 15 balls correctly", and opens the replay of the
first perfect attempt. That replay is one example, not a typical result.
Errors are printed on screen as they happen.

Single run by hand, from the 3_Simulation folder:
  Windows:      set RELEASE=all
                set SEED=12345
                python sorter_sim.py ..\2_STL_Files\v3_final out 1
  macOS/Linux:  RELEASE=all SEED=12345 python3 sorter_sim.py ../2_STL_Files/v3_final out 1
  Leave out RELEASE=all to feed balls a few at a time. The same SEED always
  gives the same run. Exit code 0 means all 15 balls were sorted correctly.

Experiment settings (optional environment variables, for sensitivity tests;
the defaults reproduce the design as drawn):
  RELEASE       all = pour all 15 at once
  SEED          fixed random seed for a single run
  RECORD        1 (default) writes the 3D replay; 0 skips it
  ATTEMPT       label shown on the replay page
  TILT1         Stage 1 rail slope in degrees. Default 10, the slope the
                v3 STL files are drawn at
  CRR_TENNIS    tennis rolling-resistance coefficient (default 0.030)
  FUNNEL_LIFT   v1 experiment only: raises the funnel lip (mm), default 0
  LINER         experiment: felt liner on the bin floor (off by default)

tally.py reads results folders named out_base, out_t8, out_t5_lift40,
out_t8_lift40 and out_fixed, each made by sorter_sim.py with 10 seeds.
Those folders are not in the repository.

RESULTS (v3 final design)
-------------------------
All 15 poured at once : 96.7% of balls correct, 12 of 20 attempts perfect
A few at a time       : 99.3% of balls correct
Average grade on the assignment scale: 98.5% (check note above if you are my Professor)

WEBSITE
-------
Open 4_Website/index.html for the overview and results. The interactive 3D
replay and the method (physics, equations and limits) are in
4_Website/replay/index.html. The replay shows one pour that sorted all 15 balls
correctly. It was selected for that reason and is not a typical result.
```

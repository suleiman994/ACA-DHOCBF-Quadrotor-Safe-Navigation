X500 V1 WALL BENCHMARK — INSTALL IN EXISTING SUCCESSFUL X500_V1_FullDynamics ONLY.
No setup, PX4, QGC or new environment. Close running Gazebo with Ctrl+C.
cd ~/Downloads/X500_V1_FullDynamics
unzip -o ~/Downloads/X500_Wall_Framework.zip
.venv/bin/python run_wall_benchmark.py --out runs/WALL_BENCHMARK --repeats 1
Same command resumes. --suite pilot runs 3 checks; --suite stress runs 7 PD stress/outage/recovery cases. Default all = 22 cases. For more repeats use a new output folder or increase --repeats; each is a fresh world, not randomization. All trials use wall + original cylinders. Existing results untouched. The script creates worlds/direct_wall.sdf from your grounded successful world. No original source files overwritten by this archive.
Analysis: runs/WALL_BENCHMARK/analysis/trials.csv, comparison.csv, plots; per trial flight.csv, safety.csv, wall_clearance.csv, terminal_inner.csv, summary.json, gazebo.log, mission.log. Keep entire directory, not only plots.
Read WALL_THEORY.md for assumptions A1–A9 and conditional proofs T1–T4. Nominal certificate remains tiny; practical radius .25 is diagnostic only. No claim of full Gazebo certificate. Tested offline, native Gazebo execution requires your machine.

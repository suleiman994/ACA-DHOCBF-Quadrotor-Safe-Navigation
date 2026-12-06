X500 FULLDYNAMICS — CROWDED DYNAMIC SAFETY RESEARCH CANDIDATE
=========================================================
Install into the existing successful ~/Downloads/X500_V1_FullDynamics folder.
No PX4/QGC, no new Python environment, no changes to existing nominal controllers or full_model.py.
This is a single additive archive, not a new project or a replacement of previous results.

Terminal 1 only (close other Gazebo sessions with Ctrl+C first):
  cd ~/Downloads/X500_V1_FullDynamics
  unzip -o ~/Downloads/X500_Crowd_RRF_Framework.zip
  bash run_crowd.sh --out runs/CROWD_RRF --repeats 1

The command builds ONLY the additional moving-obstacle plugin, writes independent crowd worlds and
an independent zero-noise LiDAR model copy, runs offline checks, then starts and stops Gazebo for
11 cases. The existing direct motor bridge and .venv must already be present. No sudo or package installation.
Optional first case only: bash run_crowd.sh --out runs/CROWD_RRF --suite pilot --repeats 1
Then rerun the full command to skip valid completed attempts and resume. The same output directory
requires identical code hashes. Simulator/transport errors stop the batch, algorithm failures are saved.

Terminal 2, after completion:
  cd ~/Downloads/X500_V1_FullDynamics
  xdg-open runs/CROWD_RRF/analysis
  zip -r ~/Downloads/CROWD_RRF_RESULTS.zip runs/CROWD_RRF

Read CROWD_THEORY.md for assumptions, conditional proofs, implemented vs unresolved conditions.
OFFLINE_CROWD_RESULTS.json was produced by local Python tests, not actual Gazebo tests.
Gazebo plugin compilation and native scan/pose/contact integration were NOT tested on this host.
The robust mode is an experimental tightened safety + recovery candidate; no certificate is asserted.
Do not transfer to hardware. In particular, the actual robust tube and indefinite moving-obstacle
terminal refuge are not certified; a model prediction/terminal-budget violation is reported as evidence.

Warehouse SWHL V2: repair physical station relocation only.
Stop old runner and Gazebo before extracting. Use a fresh output directory.
Both tabletop and pedestal are moved for pickup and placement. No controller, planner, estimator or safety parameters changed.
Run: bash run_warehouse_large_v2_ablation.sh 3
Results: ~/Downloads/X500_ACA_WAREHOUSE_LARGE_V2_ABLATION_RESULTS.zip
Previous SWHL output remains unchanged.
Validation: Python compile and representative SDF relocation test; offline A* replay on uploaded maps with old pedestal points removed. Actual Gazebo run not performed locally.

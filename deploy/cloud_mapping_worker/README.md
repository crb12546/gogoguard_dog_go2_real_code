# Alibaba Cloud offline mapping worker

This deployment target is intentionally separate from `deploy/mapping_host`.
The field mapping host talks to the robot, records ROS data and provides the
operator UI. The cloud worker accepts only sealed datasets, performs offline
GLIM and artifact generation, and never opens ROS DDS or robot SSH to the
public network.

Production target:

- Ubuntu 24.04 x86_64;
- ROS 2 Jazzy;
- CPU GLIM profile;
- `/data/go2` on a dedicated ext4 data disk;
- no public worker port; Gogoguard SaaS remains the authenticated gateway.

Bootstrap a new host only after its disk and security group have been checked:

```bash
sudo deploy/cloud_mapping_worker/bootstrap_host.sh
sudo tools/install_glim_workspace.sh \
  --lock /opt/go2/gogoguard_dog_go2_real_code/dependencies/glim_jazzy.lock.json \
  --ros-setup /opt/ros/jazzy/setup.bash \
  --workspace /opt/go2/glim_jazzy_ws \
  --dependency-prefix /opt/go2/glim_jazzy_deps \
  --config-root /opt/go2/glim/jazzy-config \
  --profile cpu
```

The cloud worker is not accepted merely because packages compile. A sealed
real rosbag must complete bag validation, GLIM replay, PLY/PCD export and
quality artifact generation before this target may process production jobs.
Every build writes structured `logs/events.jsonl` plus a self-contained
`artifacts/quality/report.html` and fixed-view PNG bundle. A failed geometry
gate keeps those diagnostics but blocks immutable review-map publication.

Run every engineering job through the fail-closed runtime wrapper so the
sealed Python inventory, ROS environment, GLIM overlay and native dependency
path are verified and composed consistently:

```bash
sudo -u go2mapping deploy/cloud_mapping_worker/run_pipeline.sh \
  prepare-session --root /data/go2/mapping-jobs/example \
  --glim-config /opt/go2/glim/jazzy-config \
  --session-id example --site-id example --operator delivery \
  --bag /data/go2/mapping-intake/example --compute-profile cpu
```

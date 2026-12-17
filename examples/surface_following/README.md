# Surface-following example

Build the [shared image](../../README.md#docker), then run
`../../compose.sh build franka-gazebo` in the [FR3 Gazebo directory](../../compliant_controllers_fr3/gazebo/).
Stop any other FR3 simulation on ROS domain 1 before starting this example.

Follow the [display setup](../../docs/troubleshooting.md#x11-and-wayland)
for the Gazebo window, or set `HEADLESS=true`. From this directory, run

```bash
../../compose.sh up --build -d
```

Open [JupyterLab](http://localhost:8889/lab?token=surface) and select
[`surface_following.ipynb`](notebooks/surface_following.ipynb). You can edit
the notebooks and scripts without rebuilding the image.

To use a different port and ROS domain, set them in a local `.env` file or run

```bash
JUPYTER_PORT=8890 ROS_DOMAIN_ID=21 ../../compose.sh up -d
```

Set `JUPYTER_TOKEN` to change the default token (`surface`).

To open the camera viewer in the Gazebo container, run

```bash
ENABLE_SURFACE_CAMERA=true SHOW_CAMERA_VIEWER=true ../../compose.sh up -d
```

You can also run the full demo from the terminal.

```bash
../../compose.sh exec notebook bash /opt/demo/docker/entrypoint.sh \
  python /opt/demo/scripts/surface_demo.py \
  --execute --travel 0.18 --output /opt/demo/notebooks/surface_run.npz
```

Stop Gazebo and JupyterLab with `../../compose.sh down`.

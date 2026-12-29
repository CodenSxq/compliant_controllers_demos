# Manual tests

From the repository root, source the built ROS 2 Humble workspace and run the offline suite with pytest and Docker Compose installed.

```bash
./tests/run.bash
```

For additional FR3 mock integration checks, run `./tests/fr3_offline.bash`.

## Robotiq 2F-85 on Humble (offline experiment)

Run from the repository root. The separate image builds the Robotiq Jazzy
Action plugin on Humble with ROS 2 parallel_gripper_controller 4.22.0.
The default launch still uses GripperCommand. ParallelGripperCommand is
restricted to mock launch. Only the serial test loads the official driver
against a private pseudo-terminal.

The build uses local images `compliant-controllers:humble-desktop-full` and
`compliant-controllers:robotiq`. Prepare any missing source caches once
before going offline. Keep both vendor checkouts clean.

```bash
deps="$HOME/.cache/fr3-robotiq-official-deps"
git clone --depth 1 --branch v1.4.1 https://github.com/robotiq/robotiq-ros.git "$deps/robotiq-ros"
git clone --depth 1 --branch v3.2.0 https://github.com/robotiq/robotiq-sdk.git "$deps/robotiq-sdk"
python3 -B compliant_controllers_fr3/deploy/prepare.py \
  "$HOME/.cache/fr3-robotiq-speed-force-deps" --require-records --sources ..
```

Build and run the checks in order. Keep networking disabled and do not
pass through any devices.

```bash
bash compliant_controllers_tools/scripts/build-robotiq-official.bash
docker run --rm --network none --read-only --tmpfs /run:rw,nosuid,nodev \
  -e HOME=/run -e TMPDIR=/run -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$PWD/tests:/tests:ro" compliant-controllers:robotiq-official-m1 python3 -B -m pytest -p no:cacheprovider -q -s /tests/test_mock_gripper.py
docker run --rm --network none --read-only --tmpfs /run:rw,nosuid,nodev \
  -e HOME=/run -e TMPDIR=/run -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$PWD/tests:/tests:ro" compliant-controllers:robotiq-official-m1 python3 -B /tests/check_robotiq_official_serial.py
```

The mock checks command interfaces. The serial test checks Modbus requests
and simulated object detection. Neither measures grip force. Treat effort
as a requested limit. The Action result does not provide measured force.
Validate speed and force before sending goals, since 4.22.0 accepts
out-of-range and non-finite limits.

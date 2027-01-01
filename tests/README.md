# Manual tests

From the repository root, source the built ROS 2 Humble workspace and run the offline suite with pytest and Docker Compose installed.

```bash
./tests/run.bash
```

For additional FR3 mock integration checks, run `./tests/fr3_offline.bash`.

## Robotiq 2F-85 on Humble

Run from the repository root. Export the pinned sources while online.
With a local Humble desktop build image, the standard Robotiq target
can then build offline. Use a test tag to keep the deployed image intact.

```bash
deps="$HOME/.cache/fr3-robotiq-deps"
python3 -B compliant_controllers_fr3/deploy/prepare.py "$deps" --require-records --sources ..
base=compliant-controllers:humble-desktop-full
docker build --network none --build-context "dependencies=$deps" \
  --build-arg ROBOTIQ_BUILD_IMAGE="$base" --build-arg ROBOTIQ_RUNTIME_IMAGE="$base" \
  -f compliant_controllers_tools/Dockerfile --target robotiq -t compliant-controllers:robotiq-test .
```

Keep networking disabled and pass no devices. The driver uses a private pseudo-terminal.

```bash
docker run --rm --network none --read-only --tmpfs /run:rw,nosuid,nodev \
  -e HOME=/run -e TMPDIR=/run -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$PWD/tests:/tests:ro" compliant-controllers:robotiq-test python3 -B -m pytest -p no:cacheprovider -q -s /tests/test_mock_gripper.py
docker run --rm --network none --read-only --tmpfs /run:rw,nosuid,nodev \
  -e HOME=/run -e TMPDIR=/run -e PYTHONDONTWRITEBYTECODE=1 \
  -v "$PWD/tests:/tests:ro" compliant-controllers:robotiq-test python3 -B /tests/check_robotiq_official_serial.py
```

The mock checks command interfaces. The serial test checks Modbus requests
and simulated object detection. Neither measures grip force. Treat effort
as a requested limit. The Action result does not provide measured force.
Validate speed and force before sending goals, since 4.22.0 accepts
out-of-range and non-finite limits.

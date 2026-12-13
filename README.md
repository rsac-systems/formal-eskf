# formal-eskf

A portable C++20 inertial navigation system (INS) based on an error-state Kalman filter (ESKF).

## Key Features

- **Sensor fusion:** IMU prediction with GNSS, magnetometer and barometer aiding.
- **Portable design:** platform-independent core and runtime with Eigen, PX4 matrix and CMSIS-DSP backends.
- **VeriCoding-inspired development:** AI-assisted code and proof construction with explicit specifications and machine verification.
- **Safety-oriented development:** FHA, FMEA and FTA guide hazard identification, failure analysis and verification.
- **Traceability:** links requirements, code, formal proofs and test evidence.

## Quick Start

Requires a C++20 compiler, CMake 3.21 or newer, Eigen 3.3 or newer and Python 3
for the test tools. On Ubuntu / Debian:

```bash
sudo apt install git build-essential cmake libeigen3-dev python3
git clone https://github.com/recos-dev/formal-eskf.git
cd formal-eskf
cmake -S . -B build/demo -DBUILD_TESTING=ON -DFORMAL_ESKF_BUILD_EXAMPLES=ON
cmake --build build/demo --parallel "$(nproc)"
```

Run the tests:

```bash
python3 scripts/verify_tests.py --build-dir build/demo --no-build --ctest
```

For interactive configuration, use `make menuconfig` followed by `make test`.
See the [configuration guide](docs/guides/configuration.md#kconfiglib-integration) for options.

## Examples and Integration

[Replay a PX4 flight or KITTI drive](docs/guides/validation-data.md) with the INS runtime.
The guide includes sample downloads, Python dependencies and output files.
See the [PX4 application](apps/px4/README.md) for flight stack integration.

## Verification and Traceability

Lean 4 proves mathematical properties; ESBMC checks selected C++ behavior.
Tests, static analysis and sanitizers complement these checks.

The [traceability map](formal/agent-review/traceability-map.json) links
[requirements](docs/spec/README.md), code, proofs and test evidence for agent-assisted review.
Proof claims apply to specified properties and configurations; see the
[verification policy](docs/spec/verification/assurance.md) and [verification guide](docs/guides/verification.md).

This specification-driven approach and retained evidence support future ISO
certification work; the project is not certified.

## Documentation

| Topic | Entry point |
|---|---|
| Architecture and usage | [Architecture](docs/spec/architecture/overview.md), [runtime guide](docs/guides/navigation-runtime.md) |
| Configuration | [Build and deployment settings](docs/guides/configuration.md) |
| Specifications | [Documentation index](docs/README.md) |
| Safety analysis | [FHA, FMEA and FTA inventories](docs/analysis/scenarios/README.md) — functional hazards, component failure modes and potential causes of system failures. |
| Planned work | [Roadmap](docs/roadmap.md) |
| Contributing | [Coding style](docs/guides/coding-style.md), [C++ subset](docs/spec/requirements/common/cpp-subset.md) |

## References

- [Quaternion kinematics for the error-state Kalman filter](https://arxiv.org/abs/1711.02508). 2017.
- [A Computationally Efficient GNSS/INS Design of Multirotor based on Error-state Kalman Filter](https://doi.org/10.23919/SICE59929.2023.10354209). 2023.
- [A benchmark for vericoding: formally verified program synthesis](https://arxiv.org/abs/2509.22908). 2025.

## License

This project is licensed under the [BSD 3-Clause License](LICENSE).

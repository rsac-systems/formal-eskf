# Replay PX4 and KITTI data

Run the commands from the repository root. The [Quick Start](../../README.md#quick-start)
build includes `build/demo/replay_ins`. For a replay-only build, use the same
prerequisites and select the executable directly.

```bash
cmake -S . -B build/demo -DFORMAL_ESKF_BUILD_EXAMPLES=ON
cmake --build build/demo --target replay_ins --parallel "$(nproc)"
```

For another build directory, pass `--binary /path/to/replay_ins` to either
script. Install the [replay dependencies](../../requirements.txt) in a writable
Python environment. On Ubuntu or Debian, `sudo apt install python3-pip curl unzip`
provides pip and the download utilities.

```bash
python3 -m pip install -r requirements.txt
```

Skip the download and extraction commands if you already have the inputs.

## PX4 ULog

This flight is available from [PX4 Flight Review](https://review.px4.io/plot_app?log=e8744135-8493-4f5b-bab8-625c5b287d5a).

```bash
LOG_ID=e8744135-8493-4f5b-bab8-625c5b287d5a
curl --fail --location "https://review.px4.io/download?log=${LOG_ID}" --output "${LOG_ID}.ulg"
python3 examples/replay/px4.py "${LOG_ID}.ulg" --plot
```

For another recording, pass its `.ulg` path to the same command. Check the
[required topics and recorded settings](navigation-runtime.md#recorded-px4-inputs)
before comparing runs.

## KITTI Raw

Use an unsynced `_extract` drive with the original `oxts/` timestamps and data.
Read the [initialization and gap assumptions](navigation-runtime.md#recorded-kitti-inputs)
before interpreting a trajectory.

The [KITTI Raw](https://www.cvlibs.net/datasets/kitti/raw_data.php) download is
approximately 27 GB. The extraction selects only OXTS.

```bash
DRIVE_ID=2011_10_03_drive_0027
curl --fail --location \
    "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/${DRIVE_ID}/${DRIVE_ID}_extract.zip" \
    --output "${DRIVE_ID}_extract.zip"
unzip -n "${DRIVE_ID}_extract.zip" "2011_10_03/${DRIVE_ID}_extract/oxts/*"
python3 examples/replay/kitti.py "2011_10_03/${DRIVE_ID}_extract" --plot
```

## Results

The output directory is `output/replay/px4/<log-stem>/` or
`output/replay/kitti/<drive-name>/`. Inspect `input/source.json` for the input
assumptions and `result/summary.json` for the outcome. The
[host configuration](configuration.md#precedence-and-scope) is separate from the
installed PX4 module.

With `--plot`, the scripts save PNGs under `plots/` and open Matplotlib windows.
Use `MPLBACKEND=Agg` for plots without a display, or omit `--plot` to skip them.
A successful rerun replaces the previous output for the same input path.
Keep any files you want to retain outside the run directory. A different input
with the same name or an unexpected file can prevent replacement.

## Validation limits

| Evidence | What it can support | Limit |
|---|---|---|
| PX4 ULog replay | Observed numerical behavior, source availability, fusion decisions and regression on the recorded inputs | An onboard EKF estimate is another estimate, not independent truth. Check topics, calibration, timing and license per log. |
| KITTI OXTS replay | Reproduction/comparison for the implemented replay pipeline | Do not label the OXTS navigation reference independent when related outputs are also used as measurements. State each signal's role. |
| PX4 SIH tests | Controlled simulated flight/fault scenarios against simulator state | A simulator can be wrong. Retain the known landing/contact failure; simulated truth does not qualify physical sensors or aircraft. |
| Future independent-reference datasets / hardware | Accuracy and recovery metrics within a defined sensor/calibration/envelope | Requires a compatible adapter, independent reference, declared error metrics and acceptance thresholds. No dataset is accepted merely because it is large or public. |

For every accepted run retain data identity/hash, source and tool versions,
profile, frames/units, timestamps/delays, initialization, sensor corrections,
oracle, accepted tolerances and failed/excluded intervals. Report loss/rejection
and validity as well as error statistics; do not silently remove failures.

Check dataset availability and licensing before adoption. New adapters and
batch campaigns need their own reviewed scope.

See [F-07 validation work](../roadmap.md#f-07--deployment-validation),
[deployment scope](../../apps/px4/README.md) and
[verification boundaries](../spec/verification/assurance.md).

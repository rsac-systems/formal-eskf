# ESKF Core

[Specification index](../README.md). Read the selected contract, its Parent and
Uses dependencies; this catalog does not duplicate approval or execution status.

| Requirement | Behavior |
|---|---|
| [E-PRED-AGGREGATE](../requirements/core/aggregate-prediction.md) | Integrated-increment INS prediction |
| [E-PRED-ATTITUDE](../requirements/core/attitude-prediction.md) | Attitude prediction |
| [E-BIAS-RESET](../requirements/core/bias-reset.md) | Selected INS bias and covariance reset |
| [E-BIAS-UPDATE](../requirements/core/bias-update.md) | INS bias-update control |
| [E-STEP](../requirements/core/composed-steps.md) | Atomic composed operations |
| [E-STEP-CORRECT](../requirements/core/correction-step.md) | Complete correction transaction |
| [E-CORRECT](../requirements/core/correction.md) | Measurement correction and Joseph covariance |
| [E-PCOV](../requirements/core/covariance-prediction.md) | Error covariance prediction |
| [E-RESET](../requirements/core/covariance-reset.md) | Post-injection covariance coordinates |
| [E-OBS-ACCEL](../requirements/core/gravity-observation.md) | gravity observation with fixed bias preprocessing |
| [E-STEP-INJECT-RESET](../requirements/core/injection-reset-step.md) | Combined injection and reset |
| [E-INJECT](../requirements/core/injection.md) | Nominal error injection |
| [E-INNOV](../requirements/core/innovation.md) | componentwise innovation gate |
| [E-OBS-MAGNETIC](../requirements/core/magnetic-observation.md) | Fixed-reference magnetic observation |
| [E-MAG-TILT](../requirements/core/magnetic-tilt.md) | magnetic tilt protection |
| [E-OBS](../requirements/core/observations.md) | Observation conventions and model ownership |
| [E-OBS-POSITION](../requirements/core/position-observation.md) | Navigation-frame position observation |
| [E-STEP-PRED](../requirements/core/prediction-step.md) | Combined prediction |
| [E-PRED](../requirements/core/prediction.md) | Nominal prediction |
| [E-NOISE](../requirements/core/process-noise.md) | Discrete process-noise covariance |
| [E-STATE](../requirements/core/state.md) | State, frames and perturbation convention |
| [E-PRED-INS](../requirements/core/translation-prediction.md) | INS translation prediction |
| [E-OBS-VELOCITY](../requirements/core/velocity-observation.md) | Navigation-frame velocity observation |

## Design and acceptance

Use the [numerical architecture](../architecture/numerics.md) and the applicable
[propagation](../verification/tests/core/propagation.md),
[update](../verification/tests/core/update.md),
[observation](../verification/tests/core/observations.md) or
[bias-reset](../verification/tests/core/bias-reset.md) cases.
The [codegen package](../../../codegen/README.md) owns generator reproduction and
its declared dense/generated equivalence boundaries.

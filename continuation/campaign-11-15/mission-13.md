# Mission 13 · Native response and two-authority coupling

## Corrected host acknowledgement

The host can observe a matching delta before its local partner commits. It keeps validating later samples during that wait and applies the configured maximum observation age at confirmation. A newer collision, changed lease, unbounded observation or incompatible response moves the active transaction to `Uncertain`. Reconciliation remains the entry point when either participant may already have changed state.

| Controlled sequence | Original | Corrected |
| --- | --- | --- |
| External commit arrives within the offer deadline, physical observation expired | Applied | Uncertain |
| Collision after the first matching response | Applied | Uncertain |
| Response reversed after the first match | Applied | Uncertain |
| Entity lease changed after the first match | Applied | Uncertain |
| A fresh observation confirms the same result | Applied | Applied |

The fake RAGE port drives the real native exchange. The recorded controls include dispatch failure, duplicate calls, delayed response, deadlines, cancellation, external errors, handle reuse and subsequent reconciliation. [Before trace](evidence/host-before.csv) · [After trace](evidence/host-after.csv) · [Gate](../host/HostAckGate.cs)

## Pulse-to-calibration path

The instrument accepts an optional one-shot plan for the original procedural fixture. It records issue bounds, pose, velocity, angular velocity and raw CG offset. The reducer admits complete matched runs from the same model and nearby starting pose, rejects collisions and lease changes, and subtracts a time-matched sham. The existing estimator fits three linearly independent *offset pairs*: the force stays fixed within each pair while the offset changes sign. Untouched runs supply held-out errors. A unit conversion to N·s requires independent effective mass.

The synthetic transport delayed the observable response by **two script ticks**. Evaluation at 0 and 1 rejected the rank-deficient response. At 2 and 3 the same pipeline recovered `(0.05, −0.04, 0.02) m`, effective gain `0.05` per native unit and the imposed angular response within `1e−12` on these inputs. A held-out angular disturbance left **0.012** residual and a collision invalidated its full measurement window. These are controls of the instrumentation and fit. The RAGE gain, response time, effective mass and contact ownership await observations. [Reducer](impulse_trace.py) · [Qualification](evidence/pulse-qualification.json) · [Existing fitter](../../hybrid/rage/calibrate_wrench.py)

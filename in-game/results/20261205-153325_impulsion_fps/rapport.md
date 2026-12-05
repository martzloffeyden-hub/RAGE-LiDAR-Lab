# impulsion_fps

Dossier : `20261205-153325_impulsion_fps`

| Hypothese | Verdict | Portee |
|---|---|---|
| **H3.7b** Le gain d'impulsion vaut exactement 0,5 si GET_FRAME_TIME du tick <= 1/60 s et 1,0 au-dela | CONFIRMEE | en jeu |
| **H3.7** Une impulsion native ne transmet que la moitie de J/m quand l'image dure moins de 16,7 ms (un seul sous-pas physique) | NON TRANCHEE | en jeu |

- **H3.7b** : {"gain_dt_le_1_60": {"n": 27, "min": 0.4996487494166667, "max": 0.4997762, "mean": 0.49975555680246914, "p50": 0.4997674916666667, "p95": 0.4997751366666667, "p99": 0.49977593783333335}, "gain_dt_gt_1_60": {"n": 3, "min": 0.9996769016666667, "max": 0.9997479341666667, "mean": 0.9997159516666668, "p50": 0.9997230191666667, "p95": 0.9997454426666668, "p99": 0.9997474358666667}}
- **H3.7** : {"n": 30, "images_courtes": 27, "gain_courtes": {"n": 27, "min": 0.4997563083333333, "max": 0.9997479341666667, "mean": 0.5553177767160493, "p50": 0.49976886666666664, "p95": 0.9997091839166667, "p99": 0.9997414562666668}, "gain_longues": {"n": 3, "min": 0.4996487494166667, "max": 0.49966240958333336, "mean": 0.4996559724444445, "p50": 0.4996567583333333, "p95": 0.49966184445833334, "p99": 0.49966229655833333}, "frame_time_s": {"n": 30, "min": 0.0115952, "max": 0.0170656, "mean": 0.01568349342, "p50": 0.01590325, "p95": 0.016830575, "p99": 0.01700586}, "raison": "pas assez d'images courtes ou longues"}

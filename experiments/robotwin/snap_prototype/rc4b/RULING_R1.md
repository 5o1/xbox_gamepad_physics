# Ruling R-1 (reviewer): the R1 gate conflated two effects; continue with a revised, separately labeled gate

Record this ruling verbatim in your report. This is revision round 1 of 3 for Task R.

Root cause: my gate design. The hypothesis under test is about the drive: the force a contact-held drive delivers relative to k times the joint's actual displacement. I wrote the denominator as the commanded depth, which also includes how closely the presser holds the joint at that depth (contact compliance/penetration). Your data separate the two: with the actual displacement mean(q) - H_reference, all 48 kinematic cells match x_pred within 1.39e-6. At 4 ms the joint settles up to 1.996% T short of the commanded depth, which is a separate contact effect.

Decisions:
1. Keep the registered R1 verdict exactly as measured: kinematic path "mixed" (33/48) under the commanded-depth gate. Do not relabel it.
2. Revised drive-mechanism gate, registered now and labeled in the report as a post-hoc revision introduced after seeing the kinematic data: ratio_q = F / (k * (mean(q) - H_reference)) over the same tail window; "confirmed" if |ratio_q - x_pred| <= 0.25*(1 - x_pred) + 0.002 in every cell, "absent" if |ratio_q - 1| <= 0.002 in every cell, otherwise "mixed". Report the commanded-depth ratio and the depth error next to it in every table. Apply it to the kinematic cells already run (state the result) and to every new presser cell.
3. Run your proposed CFM hold control as specified (A/Guide/LB, e=0.3T, 4 ms 64/16 and 128/16, default CFM vs button-link CFM 0, everything else unchanged), report-only. It explains the depth loss; it is not a gate.
4. Continue R1 with presser (ii) dynamic sphere, presser (iii) one-link articulation fingertip, and the qf external-force control, exactly as in the task. The critical stop now applies to the revised gate on the kinematic path only (already satisfied if your auxiliary numbers hold). For (ii)/(iii), any verdict is a result, not a stop.
5. Then proceed with the R2 ladder as written (L1a, L1b if (iii) is absent, L1c, L1d, L2/L4 notes). L1a compensates the drive deficit x; it does not need to address the 4 ms depth loss. Report the depth-loss behavior in the matrix runs if it shows up in K5 or K1.

Everything else (write set, node, core 24 / NUMA 0, nice, metrics, criteria, bug budget, deliverables) is unchanged.

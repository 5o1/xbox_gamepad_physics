# Xbox One S shell correction with N2t normals

Preserves the displacement and physical/algorithm parameters from 2026-11-29-49bb9ab4. The owner adopted N2t in Task C3-t2: production uses an exact-position welded triangle proxy, an upstream-fitted C3-1 smoothing angle, and float64 corner-angle-weighted triangle normals. It carries no polygon mapping. N2w remains a comparison API only. Historical N0 shading operations remain solely for geometry-export record layout and are overwritten by N2t.

All six UV patch switches and topology cleanup are unchanged. The topology thresholds are the owner-fixed minimum triangle height 1e-5 mm and maximum move 1e-4 mm. None is a new physical calibration. All parameter provenance, honest nulls and uncertainties remain in parameters.json. Never overwrite this version.

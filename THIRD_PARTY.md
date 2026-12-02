# Third-party and source assets

## Piper / Piper X single-arm resources

Only the single-arm source URDFs and their referenced STL/DAE meshes are bundled in `vendor/agx_arm_urdf/`.
The original MIT copyright notice is preserved in `vendor/agx_arm_urdf/LICENSE`.
Upstream revision, file hashes, and modifications are recorded in `vendor/agx_arm_urdf/provenance.json`.
No Git submodule or other local ROS description package is needed by this extracted package.

## STEP-derived Open Piper meshes

`meshes/open_piper/` was generated from the STEP files supplied at `/home/shvei/Open Piper`.
Source hashes and tessellation details are recorded in `config/open_piper/*_assembly.json`.
The extraction does not establish or change redistribution rights for the original CAD data.
Verify your rights before publicly redistributing STEP-derived models.

## Optional conversion dependencies

The CAD conversion environment is separate from ROS. Dependency versions are in `scripts/step_requirements.txt`.
Dependencies are not bundled and retain their own licenses.

# Third-party source attribution

This project adapts rather than replaces the existing deployment frameworks.

| Component | Source | License / local original |
|---|---|---|
| State_OmniXtreme, FSM, cnpy copy, manager interfaces | lekangwan/unitree_cpp_deploy | MIT, `vendor/unitree_cpp_deploy/LICENSE`; preserve source notices |
| G1 articulation, environment adapter, utility headers, ORT headers | unitreerobotics/unitree_rl_lab | Apache-2.0, `vendor/unitree_rl_lab/LICENCE`; bundled ORT notices under deploy/thirdparty |
| Inference oracle, ONNX models, G1 MJCF | Perkins729/OmniXtreme | Apache-2.0, `vendor/OmniXtreme/LICENSE` |
| G1Bridge, simulator configuration, joystick sources, native MJCF | unitreerobotics/unitree_mujoco | BSD-3-Clause, `vendor/unitree_mujoco/LICENSE`; joystick notices retained |
| DDS types, channel API, libraries and subscription wrapper | unitreerobotics/unitree_sdk2 | `vendor/unitree_sdk2/LICENSE` and `licenses/` |

Exact revisions are recorded in `repos.lock.json`. Checkpoint and oracle hashes are recorded in `models.lock.json`. Adapted files are in `src/`, `include/`, and `sim/`; original vendor files are retained unmodified. Model weights are loaded directly from the official repository files, never re-exported or retrained. Legacy model symlinks are retained only for older configurations.

The Git repository contains the deployment adaptations and the license copies in
`licenses/`. The `vendor/` directory, model weights, and motion data are downloaded
locally by the setup scripts and are not redistributed in Git. Existing copyright
notices in adapted source files are retained; `patches/` records changes against
the pinned upstream versions. The license texts for cnpy, Isaac Lab, and ONNX
Runtime are also preserved in `licenses/`. No single project-wide license is
declared for the new integration code; the upstream components retain their
respective licenses.

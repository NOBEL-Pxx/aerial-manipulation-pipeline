# External source boundaries

- EGO-Swarm: https://github.com/ZJU-FAST-Lab/ego-planner-swarm , pinned upstream commit `92fe9f7227b2da819133eb8e0e8c7fc000f6ae20`. GPL upstream license must remain with any source checkout. This repository carries the integration patch and launch/bridge code; the full upstream checkout is excluded.
- AM-Planner: https://github.com/SYSU-HILAB/am-planner . Existing FixedRotorArm reports and adapters refer to a separately maintained upstream workspace. Vendored `upstream/` trees are excluded from this import.
- SO-ARM100 / SO101: https://github.com/TheRobotStudio/SO-ARM100 . Original geometry and handle assets are obtained separately, preserving their source licensing.
- CausalPhi: the historical code expects an independently provided group research engine. It is not bundled or represented as public source here.
- PAC/acados and other vendor solver trees are excluded; their wrappers and research reports may remain. Obtain exact upstream versions and licensing from the relevant reproduction notes.

No new blanket open-source license is assigned to the group's original project code in this private collaboration snapshot. Existing source headers and included per-directory license notices retain their meaning.

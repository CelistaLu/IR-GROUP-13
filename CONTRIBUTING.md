# Contribution workflow

1. Start from the latest default branch; create `feature/perception`,
   `feature/odometry`, `feature/mission` or `feature/simulation` as appropriate.
2. Keep each PR focused. Include the problem, change, command used to validate it,
   evidence and limitations. A second member reviews before merging.
3. Agree interface changes in `docs/INTERFACES.md` with the producers and consumers.
4. Run `python3 scripts/check_scaffold.py` and the unit tests before pushing.
   On the VM also build with colcon and run the interface smoke launch.
5. Commit code under your own Git identity. Record actual contributions, not promises.
6. Never force-push the shared default branch or commit tokens, build folders or large bags.

GitHub usernames for A/C/D have not been supplied. No invitations, CODEOWNERS rules,
branch protections or review requests are configured by this scaffold.

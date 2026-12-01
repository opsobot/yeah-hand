# Versions

The Yeah Hand repository holds the hand (hardware), its firmware and its documents.
Each has its own version; a repository release says which versions go together.

| Component | Format | Current version | Where it is shown |
|---|---|---|---|
| Repository release | `vX.Y`, raised at every release (not at every commit) | v1.4 | GitHub tag and release title |
| Hardware (CAD, STL, electronics, BOM) | `HW YY.MM.DD`, date of the last change to the model (same day: `-1`, `-2`, …) | HW 26.11.30 | engraved on a printed part, nameplate, technical file, file names of the CAD files in the release |
| Robot firmware (YeahHandRobot) | `RFW X.Y` | RFW 2.0 | release files; `FACTORY STATUS` shows `fw=v2.0` (from RFW 2.1: `fw=RFW2.1`, no space, every field of FACTORY STATUS is key=value) and the build identifier `elf=` |
| Prosthetic firmware (YeahHandHuman) | `HFW X.Y` | not released | — |
| Assembly instructions (IT, EN) | `Rev X.Y` + date | Rev 1.9 | in the PDF; the translation carries the same revision |

## Release contents

Every release carries, even when they did not change:

- the robot firmware `YeahHandRobot-RFW<version>.bin` (and its `.elf`), with SHA-256 in the release notes;
- the CAD files `YeahHand-HW<version>-blend.zip` and `YeahHand-HW<version>-STL.zip`, with SHA-256 in the release notes (the CAD files are not stored in the repository);
- the assembly instructions in `docs/`.

## History

| Release | Hardware | Robot firmware | Instructions |
|---|---|---|---|
| v1.4 | HW 26.11.30 | RFW 2.0 | Rev 1.9 |
| v1.3 | (October 2026 model) | (before RFW 2.0) | Rev 1.8 |

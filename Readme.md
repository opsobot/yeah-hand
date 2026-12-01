Yeah Hand - An Open Source Robotic Hand for Humans and Robots
=============================================================
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.23397456.svg)](https://doi.org/10.5281/zenodo.23397456)
*First released as Rebelia V2 (Yeah Hand v1.0); current version v1.3.*
**Official development partner: Public Invention** [Public Invention Project Page](https://www.pubinv.org/project/yeah-robotic-hand/)

![image](https://pubinv.b-cdn.net/wp-content/uploads/logo-tight.png)

**Original design by Vittorio Lumare** [Hackaday Project Page](https://hackaday.io/project/204373)

**Successor to OSHWA-certified [Rebelia V1](https://github.com/OPSOBOT/rebelia/tree/V1)**

Licenses: 
- CERN-OHL-S-2.0 (Hardware)
- GPL-3.0-or-later (Software)
- CC-BY-SA (Documentation)

Contributing
------------
- Original hardware, software and documentation by Vittorio Lumare
- Code contributions via Pull Requests to OPSOBOT/yeah-hand
- Public Invention: Official development partner
- All contributions under CERN-OHL-S-2.0 (Hardware), GPL-3.0-or-later (Software), CC-BY-SA-4.0 (Docs)


Overview
========

Welcome to the Yeah Hand Project — an open-source, humanlike robotic hand designed for researchers, students, and robotics enthusiasts.

Our goal is to provide an affordable, high-performance robotic hand under 2000 EUR, open to community contributions and continuous improvement.

NOTE: This version will be certified with OSHWA after is stable, at the moment the only version certified with OSHWA is the Rebelia V1, you can check its branch 'V1' in the rebelia repository.

This project hardware is released under the CERN Open Hardware License (OHL-S), ensuring the design remains open-source and preventing patent claims on its core innovations.

The firmware is released under the GNU GPL, version 3 or (at your option) any later version (GPL-3.0-or-later).

The documentation is released under the CC-BY-SA License.


Features
* Fully 3D-printable design using affordable materials.
* Commercial off-the-shelf components for servos and electronics.
* Custom firmware for precise motor control.
* Modularity for easy upgrades and customization.

Specifications (robotic version)
================================
* Weight: 750 g with covers, 650 g without covers
* Center of mass: at the wrist center
* Degrees of freedom: 5 active, 15 total
* Actuators: 5 x WaveShare ST3215 serial bus servos (20 kg·cm)
* Payload: object lift 8 kg, object grasp 5 kg
* Pinch force: 500 g
* Grasp time: 1 s (high torque) / 2 s (low torque)
* Power: 12 V DC @ 5 A (onboard 24 V to 12 V adapter); current limiter 0.8 A to 5 A
* Robot flanges: ISO 9409-1-50-4-M6, ISO 9409-1-40-4-M6, PCD-40-4-M5, PCD-40-4-M6, Agilex Nero
* Interface: Bluetooth serial; ROS 2 (ros2_control) driver and URDF in [opsobot/yeah_hand_ros](https://github.com/opsobot/yeah_hand_ros)

Our Approach to Open-Source Release
===================================
We use a copyleft open-source license to protect user freedoms and encourage meaningful collaboration, while maintaining a sustainable business model. Our strategy is as follows:

1. Development and Testing: We begin by developing and rigorously testing a new version of our product (including source code, CAD files, documentation, etc.) to ensure it meets our quality and performance standards.

2. Preparation for Launch and Sales: Once the new version is stable, we prepare it for market with dedicated marketing and pre-sales efforts. This phase ensures visibility and early adoption by our community and customers.

3. Open-Source Copyleft Release: We release each version immediately under a copyleft license (e.g., CERN-OHL, GPL), ensuring that the community can study, modify, and share the design—while also preserving those freedoms in derivative works. At the same time, we begin commercial distribution of that version.

4. Sustainable Sales and Ongoing Development: We continue to sell the open-source version for as long as it remains commercially viable, using the generated revenue to support our business, provide user support, and fund future development.

5. Continuous Innovation Cycle: While a version is being sold, we work on the next iteration—improving the design and preparing it for the next release. Once ready, we return to step 2, keeping the cycle of development, open-source release, and sustainable sales in motion.

This strategy ensures that we stay aligned with open-source ethics while securing the resources needed to support our work. It allows us to protect user freedom through copyleft, promote transparency, and build a strong, collaborative community—all while continuing to grow as a business.

Repository Structure
====================

```
/hardware
  ├── LICENSE.txt (CERN OHL-S)
  ├── Electronics/ (prosthetic version board: Gerber, netlist, part list)
  ├── Renders/ (images of the robotic hand)
    ├── LICENSE.txt (CC-BY-SA)
  ├── BOM.md (Bill of Materials — list of components and suppliers)
/firmware
  ├── LICENSE.txt (GNU GPLv3; firmware is GPL-3.0-or-later)
  ├── src/ (YeahHandRobot, YeahHandHuman, Servo Registration)
  ├── README.md (how to compile and upload the firmware)
/docs
  ├── Assembly instructions (IT original and EN translation, PDF)
  ├── defensive-publication/ (technical disclosure for prior-art purposes)
├── LICENSE (licenses description for the whole repo)
├── Readme.md (project overview)
├── VARIANTS.md (alternative embodiments and possible extensions)
├── TRADEMARK.md (use of the Yeah Hand name)
├── CITATION.cff, .zenodo.json (citation and archiving metadata)
```

CAD sources (Blender `.blend`) and STL files are attached to the
[GitHub releases](https://github.com/opsobot/yeah-hand/releases) because they
are too large for the repository.


CAD Files
=========

Our CAD files are hosted on both GitHub and GrabCAD:
* GitHub: attached to the [releases](https://github.com/opsobot/yeah-hand/releases) (Blender source and STL files)
* GrabCAD (for easy preview and download): TODO when development is completed )

Bill of Materials (BOM)
=======================
Find the full list of commercial components required to build the robotic hand in BOM.md.

Firmware
========
The custom firmware is located in the /firmware directory. Instructions for compiling and uploading are available in the Firmware README.

Licensing
=========
This project is licensed under multiple licenses:
* Hardware : released under the CERN Open Hardware License Strongly Reciprocal v2 (CERN OHL-S). [Full license text](https://ohwr.org/project/cernohl/-/wikis/uploads/819d71bea3458f71fba6cf4fb0f2de6b/cern_ohl_s_v2.txt)
* Firmware : released under the GNU General Public License, version 3 or (at your option) any later version (SPDX: GPL-3.0-or-later). [Full license text](https://www.gnu.org/licenses/gpl-3.0.html)
* Documentation and multimedia : released under the Creative Commons Attribution-ShareAlike 4.0 License (CC-BY-SA). [Full license text](https://creativecommons.org/licenses/by-sa/4.0/deed.en)

Anyone may study, build, modify and sell this design or products based on it. In short, if you distribute the design, modified versions or products made from it, you must:
* Credit the original authors and keep the license notices.
* Release modifications or derivatives of the hardware under the same CERN OHL-S license, with their sources, and indicate the Source Location (https://github.com/opsobot/yeah-hand) on products where practicable.
* Release modifications or derivatives of the firmware under the GNU GPL, version 3 or later.
* Release modifications or derivatives of documentation and multimedia content under the CC-BY-SA license.

Both CERN OHL-S v2 and GNU GPLv3 include a patent licence: every contributor grants all users the rights under their patents needed to use what they distribute, and anyone who starts patent litigation over the design loses their rights under the licence. See the LICENSE file for details.

Contributing
============
We welcome contributions! Please:
1. Fork the repo.
2. Create a branch (feature-xyz).
3. Submit a pull request.

Contributions are accepted under the same license as the part of the repository they modify. If you introduce a new technical solution, please also describe it, with any alternatives you considered, in [VARIANTS.md](VARIANTS.md): publishing ideas openly keeps them free for everyone.

Defensive Publication
=====================
This design is publicly released to establish prior art and prevent patenting by third parties.
Our goal is to ensure that the robotic hand remains open and accessible to all: nobody should be able to obtain exclusive rights that stop anyone else from making, improving or selling it.

* First published on GitHub on 26 November 2025 as Rebelia V2, i.e. Yeah Hand v1.0 ([rebelia, branch V2](https://github.com/opsobot/rebelia/tree/V2)); this repository and release v1.2 on 14 September 2026.
* Rebelia V1 (OSHWA IT000021): [repository](https://github.com/opsobot/rebelia), Zenodo [10.5281/zenodo.23394100](https://doi.org/10.5281/zenodo.23394100), [Technical Disclosure Commons](https://www.tdcommons.org/dpubs_series/12266).
* Archived on Zenodo: release v1.3 [10.5281/zenodo.23397456](https://doi.org/10.5281/zenodo.23397456); CAD sources and STL files v1.3 [10.5281/zenodo.23397779](https://doi.org/10.5281/zenodo.23397779)
* Alternative embodiments and extensions: [VARIANTS.md](VARIANTS.md)
* Technical disclosure of the Yeah Hand: [docs/defensive-publication](docs/defensive-publication/technical-disclosure.md) ([PDF](docs/defensive-publication/technical-disclosure.pdf)), published on [Technical Disclosure Commons](https://www.tdcommons.org/dpubs_series/12267)

Trademark
=========
The design is free; the name "Yeah Hand" is a registered EU trademark (EUTM no. 019374244). You are welcome to build and sell your own version under your own name, and to say it is "based on the Yeah Hand". See [TRADEMARK.md](TRADEMARK.md).

How to Cite
===========
Use the "Cite this repository" button on GitHub or the metadata in [CITATION.cff](CITATION.cff).

For further information, visit our website: http://www.robotgarage.org

Contact
=======
For any questions or collaborations, reach out to us at: vittorio.lumare@robotgarage.org.



<h1 align="center">FEIBOT</h1>

<p align="center"><strong>Six-axis robotic arm</strong></p>

<p align="center">
  <a href="#specifications">Specifications</a> ·
  <a href="#design-files">Design files</a> ·
  <a href="#development-status">Development status</a>
</p>

<p align="center">
  <img src="docs/images/feibot-assembly-isometric.png" width="48%" alt="FEIBOT isometric view showing the carbon-fiber links, joints, and base" />
  <img src="docs/images/feibot-assembly-front.png" width="48%" alt="FEIBOT front view showing the arm geometry and actuator layout" />
</p>

<p align="center"><em>FEIBOT mechanical design in isometric and front views.</em></p>

FEIBOT combines parallel carbon-fiber tube links with custom actuator mounts in a six-joint arm. A Raspberry Pi 5 at the base serves as the host in the CAN-based control architecture.

## Specifications

| Parameter | Design specification |
| --- | --- |
| Joint configuration | 6 revolute joints |
| Upper-arm span | 500 mm (J2–J3) |
| Forearm span | 405 mm (J4–J5) |
| Target payload | 1 kg |
| Host controller | Raspberry Pi 5 |
| Joint communication | CAN |

## Design files

| Resource | Description |
| --- | --- |
| [Mechanical CAD](ROBOT_CAD/) | Autodesk Inventor assembly, component drawings, and selected STEP models. |
| [Robot model](kinematics/urdf/feibot.urdf) | URDF with joint axes, offsets, travel limits, and the tool frame. |
| [Joint viewer](kinematics/feibot.m) | Interactive MATLAB viewer for adjusting joint angles and inspecting the resulting tool pose. |
| [Workspace analysis](kinematics/feibot_workspace.m) | Forward-kinematics analysis that samples 50,000 joint configurations to map positional reach. |

## Development status

Hardware assembly is underway. Coordinated six-axis motion and payload capacity are pending physical validation.

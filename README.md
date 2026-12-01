# Safe REDCHO Crazyflies — single position bank

**Edition:** `single-position-v0.3.0` · **ROS package:** `safe_redcho_single_mission` · **Aircraft:** cf2, cf3, cf4

Battery-aware formation acquisition and transport with one order-2 **position
REDCHO bank per aircraft**, derivative-channel velocity/acceleration estimates,
visibility guidance and local hard **HOCBF-QPs**. The hardware receives position
plus yaw. This is the restored 0.3.0 baseline with scoped Ctrl+C cleanup and the
verified duplicate-backend startup fix; publication does not relax safety bounds.

## Paper data

- [Primary single-position hardware release](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/tag/single-position-v0.3.0) — November 6 flight data, numerical preview, analysis scripts, and recordings.
- [Complementary hardware release](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/tag/mission-v0.1.0) — October 30 flight data using separate position and velocity reconstruction.
- [Companion Gazebo validation](https://github.com/khubaib007/Safe-Redcho-Gazebo-Simulation/releases/tag/single-position-v0.1.0) — six-agent simulation data and validation reports.

Each hardware results ZIP already includes its telemetry. Extract it locally and use the included data; no separate telemetry ZIPs are required.

## Real flight data replay

![Single position REDCHO physical flight data replay](docs/single-position/media/Flight_preview_4x.gif)

User-provided real flight data replay for **cf2, cf3 and cf4**, showing measured trajectories and published references. The recorded control interval is shown; **recovery landing is excluded**. The obstacle is displayed as its configured XY footprint; its physical height is not reconstructed.

[Replay details and original GIF](docs/single-position/REAL_FLIGHT_REPLAY.md).

## Hardware recordings

- [Motive View.mp4 — original motion-capture view](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/download/single-position-v0.3.0/Motive-View.mp4)
- [Live stream.MOV — original camera recording](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/download/single-position-v0.3.0/Live-stream.MOV)

Both recordings are preserved unchanged as downloadable release assets. The
live recording was supplied as `.MOV`, rather than `.mp4`.
[Recording details](docs/single-position/HARDWARE_VIDEOS.md).

## Get started

```bash
git clone --branch single-position-v0.3.0 --depth 1 \
  https://github.com/khubaib007/Safe-Redcho-Crazyflies.git safe-redcho-single-position
cd safe-redcho-single-position
bash scripts/setup.sh offline
bash scripts/verify.sh
bash scripts/test.sh
bash scripts/redcho_single_mission.sh combined offline
```

**[Complete installation, capture, preview, checks, telemetry, flight and troubleshooting guide](docs/single-position/START_HERE.md)**

- [Single-bank architecture](src/safe_redcho_single_mission/README.md)
- [Detailed mathematical formulation](src/safe_redcho_single_mission/MATHEMATICAL_FORMULATION.md)
- [HOCBF-QP and routing design](src/safe_redcho_single_mission/ROBUST_AVOIDANCE.md)
- [Validation scope and provenance](docs/single-position/VALIDATION.md)
- [Why duplicate backends blocked readiness](docs/single-position/backend-resolution.md)

Each edition has its own branch/tag; earlier
releases remain unchanged. This checkout retains existing first-party packages
and adds the single-bank package separately in `src/`. Live settings belong in
ignored `config/local/`; no live captured starts or generated profiles are shipped.

| Edition | Purpose | Release |
|---|---|---|
| Commissioning | Pose/estimator checks, hover and serial swaps | [commissioning-v0.1.0](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/tag/commissioning-v0.1.0) |
| Original flight | Six-aircraft implementation | [flight-v0.1.0](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/tag/flight-v0.1.0) |
| Three-aircraft | Earlier three-agent adaptation | [three-v0.1.0](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/tag/three-v0.1.0) |
| Dual-bank mission | Formation acquisition and surveyed obstacles | [mission-v0.1.0](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/tag/mission-v0.1.0) |
| Single position bank | Current single-bank hardware baseline | [single-position-v0.3.0](https://github.com/khubaib007/Safe-Redcho-Crazyflies/releases/tag/single-position-v0.3.0) |

Offline and isolated DDS evidence is included. A clean physical flight of this
final snapshot is not claimed: new hardware installations require actual lab
configuration, capture, preview, ground checks and acquisition commissioning.

Source is MIT licensed; fetched dependencies retain upstream licenses. The
pinned dependency lock and backend patches are inherited from the hardware
repository. See `release.json` for the selected edition and package list.

Companion: [Safe REDCHO Gazebo Simulation](https://github.com/khubaib007/Safe-Redcho-Gazebo-Simulation).

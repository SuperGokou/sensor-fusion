# Project P02: Multi-Sensor Fusion Perception System

> 🌐 English | [中文 / Chinese](README.zh.md)

> Domain: Perception | Priority: P0 (advanced safety redundancy foundation) | Upstream/downstream dependencies: upstream depends on P01 BEV Vision, P03 Occupancy Network, P05 Localization, P10 Domain Controller, P11 Data Closed-Loop, P12 Auto-Labeling; downstream outputs to P06 Prediction, P07 Decision, P15 Functional Safety | Responsible team: Fusion Perception Team | Target mass-production/deployment time: high-end L2++/urban NOA SOP 2027-Q1, L3 redundant perception 2027-Q4

---

## 1. Project Overview and Value

### 1.1 Background
Under the "vision-first + LiDAR/4D radar fusion" strategy, this project builds a multi-modal fusion perception system of **LiDAR (128-line main LiDAR + blind-spot fill) + 4D radar + multi-camera**. On top of the camera-only P01, it provides precise geometric depth, all-weather detection capability, and sensor-level redundancy, serving as the safety redundancy foundation for high-end models to advance toward L3/L4. The system covers spatiotemporal calibration, hardware synchronization, early fusion (BEVFusion-type), and late fusion (object-level fusion), and provides graceful redundancy when sensors degrade.

### 1.2 Core Problems to Solve
1. **Inherent defects of a single modality**: Cameras lack absolute depth and are affected by lighting; LiDAR is attenuated by rain/fog/snow/dust and has sparse points at long range; radar has limited angular resolution and is prone to multipath clutter. Complementary fusion is needed.
2. **Spatiotemporal alignment**: Aligning coordinate systems, timestamps, and motion distortion (vehicle motion during LiDAR scanning) of multi-source sensors is difficult, and mismatch directly causes fusion misalignment.
3. **Early fusion vs late fusion trade-off**: Early fusion has high accuracy but strong coupling and sensitivity to faults; late fusion is robust but loses information. A hybrid architecture is needed.
4. **Degradation redundancy**: When any sensor fails, safe output must still be provided, meeting functional safety requirements.
5. **Mining the value of 4D radar**: Leverage its velocity (Doppler) and height dimensions to improve weak/small/stationary object detection and all-weather capability.

### 1.3 Business and Technical Value
- **Business value**: Supports differentiation of high-end models (the safety prerequisite for L3 liability transfer), is key to availability under complex urban conditions and adverse weather, and directly determines the takeover rate and reputation of advanced NOA (P18).
- **Technical value**: The multi-modal BEV unified representation is a high-quality input for end-to-end (P09) and world models; sensor redundancy is the core evidence chain for functional safety (P15) argumentation.

---

## 2. Technical Background and Status

### 2.1 Industry Status
Advanced mass production generally adopts a two-layer architecture of "BEV early fusion + object-level late fusion": the LiDAR branch (CenterPoint/VoxelNeXt), the vision branch (LSS/BEV), and the radar branch perform feature-level fusion after alignment in unified BEV; meanwhile, independent-modality object-level late fusion is retained as safety redundancy and fault detection. 4D radar (imaging radar) is rapidly proliferating, gradually replacing traditional 3D radar.

### 2.2 Comparison of Mainstream Fusion Routes

| Route | Representative Methods | Fusion Level | Pros | Cons |
|------|----------|----------|------|------|
| Late fusion (object-level) | Kalman/IMM + JPDA/Hungarian association | Decision level | Module decoupling, robust, easy to degrade, interpretable | Information loss, poor for weakly-associated objects |
| Early fusion (data/point-level) | PointPainting / PointAugmenting | Data level | Leverages raw information | Calibration-sensitive, strong coupling |
| Early fusion (feature/BEV-level) | BEVFusion / TransFusion / CMT | Feature-level BEV | High accuracy, unified representation, good for temporal | Compute-heavy, requires precise alignment |
| Radar-vision fusion | RCFusion / CRN | Feature level | All-weather, low cost | Sparse radar requires dedicated encoding |

### 2.3 Selection Conclusion
A **two-layer hybrid architecture** is adopted:
- **Main channel: feature-level BEV early fusion (BEVFusion/CMT approach)** —— the LiDAR, vision, and 4D radar branches are uniformly projected to BEV for cross-modal feature fusion, producing high-precision 3D objects and grids.
- **Redundant channel: object-level late fusion (IMM-UKF + probabilistic data association)** —— each modality independently outputs objects, and after spatiotemporal alignment, performs object-level association and track management, providing fault detection, degradation redundancy, and consistency cross-checking.
- The two channels run in parallel, with late fusion supervising early fusion (cross-checking), satisfying the independence and diversity requirements of functional safety.

---

## 3. System Architecture

### 3.1 Module Decomposition
1. Spatiotemporal calibration and synchronization (extrinsic calibration, time synchronization, motion distortion compensation)
2. Single-modality feature extraction (LiDAR voxel/pillar, vision BEV, radar BEV encoding)
3. Cross-modal BEV alignment and early fusion
4. Fusion detection/segmentation head
5. Object-level late fusion (independent channel) + track management
6. Consistency cross-checking, degradation arbitration, and output

### 3.2 Data Flow ASCII Diagram

```
 ┌──────────┐  ┌──────────┐  ┌──────────┐  ┌──────────────┐
 │128-line   │  │Blind-spot│  │4D radar  │  │Multi-camera  │
 │LiDAR      │  │LiDAR     │  │ x5+      │  │(P01)         │
 │ 10/20Hz  │  │          │  │          │  │BEV feat+image│
 └────┬─────┘  └────┬─────┘  └────┬─────┘  └──────┬───────┘
      └──────┬───────┘             │               │
   Motion distortion comp (ego pose, P05)         │
      ▼                             ▼               ▼
 ┌──────────────┐           ┌──────────────┐ ┌──────────────┐
 │Point cloud    │           │Radar point   │ │Vision BEV     │
 │encoding       │           │cloud encoding│ │lifting        │
 │(Voxel/Pillar)│           │(4D: x,y,z,v) │ │(LSS, from P01)│
 └──────┬───────┘           └──────┬───────┘ └──────┬───────┘
        ▼ LiDAR_BEV                ▼ Radar_BEV       ▼ Cam_BEV
        └───────────────┬──────────┴─────────────────┘
                        ▼
        ┌────────────────────────────────────┐  Spatiotemporal calib/sync
        │  Cross-modal BEV align + early fusion│◄─── (calibration service)
        │  (TransFusion/CMT cross-attention)  │
        └───────────────┬────────────────────┘
                        ▼ Fused_BEV
        ┌───────────────────────────────┐
        │ Fusion det/seg head (3D box+grid)│──┐
        └───────────────────────────────┘   │
                                             │ Cross-check
 ┌─────────────┐ ┌─────────────┐ ┌──────────┴───┐
 │LiDAR indep   │ │Vision indep │ │Radar indep   │   (late fusion channel)
 │detection    │ │detection    │ │detection     │
 └──────┬──────┘ └──────┬──────┘ └──────┬───────┘
        └──────────┬─────┴───────────────┘
                   ▼
        ┌────────────────────────────┐
        │ Object-level late fusion    │
        │ (IMM-UKF+JPDA)             │
        │ + track mgmt + fault detect │
        └──────────────┬─────────────┘
                       ▼
        ┌────────────────────────────────────┐
        │ Consistency cross-check + degradation│
        │ arbiter                              │
        │ Output: fused 3D objs + BEV grid +   │
        │ confidence/health                    │
        └──────────────┬─────────────────────┘
                       ▼
              Downstream: P06 prediction / P07 decision / P15 safety monitoring
```

### 3.3 Input/Output Definitions

| Item | Content | Specification |
|----|------|------|
| Input | LiDAR point cloud | Main 128-line 10–20Hz, several blind-spot; x,y,z,intensity,ring,t |
| Input | 4D radar point cloud | Corner radar + forward, providing x,y,z,doppler,RCS |
| Input | Vision BEV features/images | From **P01**, BEV feature map + 3D boxes |
| Input | ego pose | From **P05**, used for distortion compensation and temporal |
| Input | Occupancy grid | From **P03**, fills the long tail |
| Output | Fused 3D objects | Box + velocity + category + track_id + covariance + source tag |
| Output | Fused BEV grid | Occupancy/drivable/semantics, 200x200@0.5m, range ±50m (forward extendable to 150m) |
| Output | Health/confidence status | Per-sensor health, fusion confidence, degradation level |

---

## 4. Key Technologies and Algorithms

### 4.1 Spatiotemporal Calibration and Synchronization
- **Extrinsic calibration**: LiDAR-camera (based on calibration board/targetless mutual information), LiDAR-radar, LiDAR-IMU (hand-eye calibration); maintain online monitoring of extrinsics.
- **Time synchronization**: PTP/gPTP hardware synchronization, unified master clock; using the LiDAR frame as the time reference, other sensors are interpolated and aligned by timestamp (jitter ≤ 5ms).
- **Motion distortion compensation**: Use P05 high-frequency pose to de-distort LiDAR point by point (scan unwarp), aligning the point cloud within a frame to a unified moment.

### 4.2 Single-Modality Encoding
- **LiDAR branch**: VoxelNeXt / CenterPoint approach —— sparse 3D convolution (spconv) voxel encoding, or PointPillars pillar encoding (lightweight for on-board); PV-RCNN-style point-voxel feature aggregation is used for the R&D upper bound.
- **4D radar branch**: Pillar/voxel encoding of sparse radar points, explicitly retaining Doppler velocity and RCS; the velocity channel assists dynamic/static discrimination and motion compensation.
- **Vision branch**: Reuses the LSS BEV features of **P01**, avoiding redundant compute.

### 4.3 Early Fusion (Feature-level BEV)
- The three-way BEV features are unified to the same BEV grid;
- Cross-modal fusion: TransFusion/CMT style —— initialize queries with LiDAR, and use cross-attention to sample and supplement from image and radar features; or simple robust channel concatenation + convolution fusion (on-board).
- Fusion detection head: CenterPoint-style center heatmap regression (classification Focal + box L1 + velocity L1 + IoU-aware).

### 4.4 Late Fusion (Object-level)
- Each modality detects independently → spatiotemporal alignment → **IMM-UKF** (Interacting Multiple Model Unscented Kalman Filter, matching CV/CTRV/CA motion models) for state estimation;
- Data association: **JPDA / Hungarian + Mahalanobis distance gating**;
- Track management: track initiation (M-of-N), confirmation, deletion, ID maintenance;
- Fault detection: chi-square consistency test (innovation gating), identifying abnormal modalities.

### 4.5 Degradation Redundancy Arbitration
- The arbiter dynamically weights or switches based on each sensor's health and consistency;
- Define degradation levels (full fusion → LiDAR+vision → vision+radar → vision-only), each level corresponding to ODD shrinking and downstream strategy, outputting health status to **P15**.

---

## 5. Functional Requirements and Technical Specifications

### 5.1 Perception Accuracy KPIs

| Metric | Target | Range/Condition |
|------|--------|-----------|
| Fusion 3D detection mAP | ≥ 0.72 | 0–100m, in-house multi-modal set |
| Fusion NDS | ≥ 0.70 | Full range |
| Longitudinal ranging error | ≤ 1% or ±0.15m | 0–100m, whichever is larger |
| Lateral position error | ≤ 0.15m | 0–80m |
| Velocity estimation error (mAVE) | ≤ 0.25 m/s | Dynamic objects |
| Stationary/slow object recall | ≥ 0.97 | 0–120m (radar+LiDAR) |
| Pedestrian/cyclist recall | ≥ 0.98 | 0–60m |
| Small object (cone/fallen-object) recall | ≥ 0.90 | 0–80m (collaborate with P03) |
| Adverse weather (rain-fog) mAP retention rate | ≥ 85% | Relative to clear weather |
| Track ID switch rate (IDSW) | ≤ 1.5% | Multi-object tracking |
| MOTA (Multi-Object Tracking Accuracy) | ≥ 0.75 | BEV |

### 5.2 Performance and System KPIs

| Metric | Target |
|------|--------|
| End-to-end fusion latency | ≤ 100ms (P99 ≤ 130ms) |
| Fusion output frame rate | ≥ 10fps (aligned to LiDAR frame) |
| Multi-source time alignment jitter | ≤ 5ms |
| Single-sensor failure detection latency | ≤ 100ms |
| Degradation switching latency | ≤ 200ms |
| SoC compute usage | ≤ 90 TOPS equivalent, power ≤ 45W |
| False positive rate (FP/frame, urban) | ≤ 0.03 |
| Critical object missed detection (forward 80m) | ≤ 0.5% |

---

## 6. Data Requirements and Data Flow

### 6.1 Data Types and Scale

| Data Type | Purpose | Scale (before milestone) |
|----------|------|------------------|
| Multi-modal synchronized clips (LiDAR+radar+camera+pose) | Training/labeling/calibration | ≥ 30,000 clips (20s) |
| LiDAR 3D box ground truth | Detection/tracking ground truth | ≥ 40 million box instances |
| 4D radar labeling/alignment | Radar branch training | ≥ 10 million frames |
| Adverse weather scenarios | Robustness | ≥ 5,000 clips (rain/fog/snow/dust) |
| Sensor failure/degradation scenarios | Redundancy validation | ≥ 2,000 clips (injection + real) |
| Calibration dataset | Extrinsic/time calibration | Continuously maintained |

### 6.2 Collection and Labeling Requirements
- Collection: Multi-modal hardware-synchronized collection vehicles (P14 fleet), covering day/night/rain-fog-snow/tunnel/elevated/construction.
- Labeling: 4D sequence 3D box labeling primarily based on LiDAR point cloud (P12 auto pre-labeling + manual refinement); radar point cloud for association labeling.
- Closed-loop: Fault/degradation and adverse-weather hard cases are triggered and fed back by P14, processed by P11/P12, then injected back for training.

### 6.3 Data Format
- Multi-modal container: LiDAR .bin + radar point cloud + image + pose, unified timestamp index (nuScenes-like multi-modal schema).
- Calibration: extrinsics/intrinsics/time offset YAML, version-managed.
- Training cache: voxel/BEV feature pre-computed cache (LMDB).

---

## 7. Software and Hardware Dependencies

### 7.1 Sensors (On-board, target specs)

| Sensor | Model/Parameters | Quantity |
|--------|-----------|------|
| Main LiDAR | 128-line (equivalent), 200m@10% reflectivity, horizontal 120°, 10–20Hz | 1 (roof-mounted/forward) |
| Blind-spot LiDAR | Short-range wide-angle (~30m, 180° FOV) | 2–4 |
| 4D imaging radar | Forward + 4 corner radars, providing pitch/Doppler | 5 |
| Multi-camera | See P01 specs | 7–11 |
| Integrated inertial navigation/GNSS | High-frequency pose (from P05) | 1 |

### 7.2 Compute and Frameworks

| Item | Specification |
|----|------|
| On-board SoC | In-house domain controller + Orin-X class (from **P10**), requires spconv/voxel operator support |
| Training cluster | A100/H100 card pool (scheduled by P11) |
| Training framework | PyTorch + MMDetection3D/OpenPCDet customization |
| Deployment framework | TensorRT + in-house runtime; sparse convolution on-board operator library |
| Calibration tools | In-house multi-sensor calibration and time synchronization toolchain |

### 7.3 Interfaces with Other Projects

| Interface Object | Direction | Content |
|----------|------|------|
| P01 Vision | Input | BEV features + vision 3D boxes |
| P03 Occupancy | Input | Occupancy grid (long-tail backup) |
| P05 Localization | Input | High-frequency ego pose (distortion compensation) |
| P10 Domain Controller | Dependency | Compute, deterministic scheduling, sensor drivers, time synchronization |
| P06/P07 | Output | Fused objects, grids, tracks |
| P15 Safety | Output | Sensor health, degradation level (safety monitoring) |
| P11/P12/P13 | Bidirectional | Data closed-loop, auto-labeling, simulation regression |

---

## 8. Development Plan and Milestones

| Phase | Period | Deliverables | Exit Criteria |
|------|------|--------|----------|
| M0 Calibration and sync infrastructure | 2026-Q1 (3 months) | Multi-sensor calibration + hardware sync + de-distortion | Time alignment ≤ 5ms, extrinsic residual meeting target |
| M1 Single-modality baseline | 2026-Q2 (3 months) | LiDAR/radar detection baseline | LiDAR 3D mAP ≥ 0.65 |
| M2 Late fusion channel | 2026-Q2~Q3 | IMM-UKF + JPDA tracks | MOTA ≥ 0.70, IDSW ≤ 2% |
| M3 Early fusion (BEVFusion) | 2026-Q3 (3 months) | Feature-level BEV fusion model | Fusion mAP ≥ 0.72 |
| M4 Degradation redundancy | 2026-Q4 (3 months) | Fault detection + arbiter | Failure detection ≤ 100ms, degradation validated |
| M5 On-board deployment and road test | 2026-Q4~2027-Q1 | On-board engine + real-vehicle calibration | Latency ≤ 100ms, critical miss ≤ 0.5% |
| M6 SOP (high-end) | 2027-Q1 | Production firmware + acceptance | Pass P17 release |
| M7 L3 redundant perception | 2027-Q2~Q4 | High-reliability redundancy version | Meet L3 safety redundancy threshold (P15) |

---

## 9. Team Configuration and Division of Labor

| Role | Headcount | Responsibilities |
|------|------|------|
| Project lead | 1 | Architecture, cross-project coordination |
| LiDAR point cloud algorithm engineer | 5 | Point cloud detection, sparse convolution, tracking |
| 4D radar algorithm engineer | 3 | Radar encoding, Doppler utilization, radar-vision fusion |
| Fusion architecture engineer (early/late fusion) | 4 | BEVFusion, IMM-UKF, arbiter |
| Calibration and synchronization engineer | 3 | Extrinsic/time calibration, de-distortion, online monitoring |
| Deployment/operator optimization engineer | 4 | spconv operators, quantization, TensorRT |
| Data/evaluation engineer | 3 | Multi-modal data pipeline, tracking metric regression |
| Safety/degradation engineer | 2 | Fault detection, redundancy, interface with P15 |
| Simulation/test engineer | 2 | Multi-modal simulation, adverse weather injection |
| System integration engineer | 2 | Integration with domain controller/middleware |
| **Total** | **29** | |

---

## 10. Testing and Validation Plan

| Level | Content | Method/Tools |
|------|------|-----------|
| Unit test | Calibration transform, de-distortion, association algorithm, UKF numerics | pytest + numerical cross-checking |
| Module test | Independent detection and tracking accuracy of each modality | Offline mAP/MOTA regression |
| Fusion test | Early/late fusion consistency, cross-checking | Multi-modal evaluation set |
| Degradation test | Injected sensor failure (occlusion/stream interruption/calibration drift) | Fault injection framework + simulation |
| Simulation test | Adverse weather, sparse point cloud, strong interference | **P13 simulation**, rain-fog/dust modeling |
| Road test | All-weather multi-scenario real vehicle | Shadow mode (P14) + intervention records |
| Metric regression | Full evaluation per iteration | CI + metric dashboard (P11) |

Degradation-specific gate: any single-sensor failure scenario must maintain safe output and degrade correctly, otherwise the release is blocked.

---

## 11. Safety and Compliance

### 11.1 Functional Safety (ISO 26262) and SOTIF (ISO 21448)
- Multi-sensor redundancy is the core of L3 functional safety argumentation: this system is designed by **ASIL-D decomposition** (fusion channel + independent late-fusion channel providing diversity redundancy), graded jointly with **P15**.
- SOTIF touchpoints: adverse weather attenuation, radar multipath clutter, LiDAR misjudgment of low-reflectivity/water puddles, cross-modal mismatch, etc.; maintain a scenario coverage matrix.

### 11.2 Failure Modes and Degradation Strategies

| Failure Mode | Detection Means | Degradation Strategy |
|----------|----------|----------|
| LiDAR failure/occlusion/dirt | Point cloud density/blind-zone monitoring + heartbeat | Switch to vision+radar, shrink ODD, prompt cleaning |
| Radar failure/strong interference | Clutter rate/heartbeat monitoring | Rely on LiDAR+vision, weaken all-weather capability |
| Vision failure | Health signal from P01 | Rely on LiDAR+radar geometry |
| Calibration drift | Projection residual/cross-modal consistency | Online micro-calibration, degrade if over threshold |
| Strong cross-modal inconsistency | Chi-square consistency test | Late-fusion arbitration takes conservative objects, alarm |
| Fusion latency overrun | Frame time monitoring | Degrade to late-fusion light channel, notify planning to slow down |

### 11.3 Compliance
- LiDAR/camera raw data anonymization and surveying-and-mapping compliance go through the unified channel (same as P01).

---

## 12. Risks and Countermeasures

| Risk | Level | Impact | Countermeasure |
|------|------|------|------|
| Calibration/sync error causing fusion misalignment | High | Accuracy and safety degradation | Hardware sync + online monitoring + automatic micro-calibration |
| Insufficient on-board performance of sparse convolution operators | High | Latency not meeting target | In-house operators + Pillar lightweight fallback |
| 4D radar value below expectation (high noise) | Medium | Limited all-weather gain | Doppler filtering + radar-vision feature fusion |
| Early fusion sensitive to single-modality faults | High | Robustness | Late-fusion redundant channel + arbitration backup |
| Scarcity of adverse-weather data | Medium | Insufficient robustness evaluation | Dedicated collection + simulation weather modeling (P13) |
| High multi-modal labeling cost | Medium | Schedule/cost | P12 auto-labeling + LiDAR-dominant labeling |
| Complexity of L3 safety argumentation | High | Mass-production milestone | Early joint safety decomposition and evidence collection with P15 |

---

## 13. Cost and Resource Budget (Order-of-Magnitude Estimate)

| Item | Estimate |
|------|------|
| Personnel | 29 people × about 15 months (to high-end SOP) |
| Training compute | 200+ GPU cards peak, about 1.5 million GPU·hours/year (spconv training is heavier) |
| Data collection | Multi-modal collection fleet (shared with P14) + dedicated adverse-weather collection |
| Labeling cost | LiDAR-dominant + auto-labeling cost reduction, 40 million box budget |
| Storage | Multi-modal data at PB scale (LiDAR point cloud is large in volume, hosted by P11) |
| On-board hardware | LiDAR/radar BOM counted in vehicle; compute reuses P10 |

---

## 14. Deliverables

- Code: multi-sensor calibration/synchronization toolchain, single-modality and fusion training frameworks, late-fusion (IMM-UKF/JPDA) library, arbiter, deployment tools.
- Models: LiDAR/radar/fusion models (R&D + on-board engine) + versioned model library.
- Documentation: fusion architecture design, calibration specification, degradation strategy description, interface IDL, safety decomposition document (in coordination with P15).
- Tools: multi-modal visualization debugger, fault injection framework, tracking metric regression tool, calibration residual monitoring.
- Data assets: multi-modal aligned set, adverse weather set, degradation scenario set.

---

## 15. Acceptance Criteria

Acceptance is passed when all of the following conditions are met:

1. **Accuracy**: Core KPIs in Section 5.1 are met (fusion mAP ≥ 0.72, longitudinal ranging ≤ ±0.15m, stationary object recall ≥ 0.97, MOTA ≥ 0.75).
2. **Performance**: End-to-end fusion latency ≤ 100ms (P99 ≤ 130ms), fusion ≥ 10fps, SoC usage ≤ 90 TOPS, ≤ 45W.
3. **Redundancy**: Any single-sensor failure detection ≤ 100ms, degradation switching ≤ 200ms, maintaining safe output and correctly shrinking ODD after degradation.
4. **Robustness**: Adverse-weather mAP retention rate ≥ 85%, cross-modal consistency check passed.
5. **Reliability**: Missed detection of critical objects within forward 80m ≤ 0.5%, urban false positives ≤ 0.03/frame, IDSW ≤ 1.5%.
6. **Integration**: Interface joint debugging with P01/P03/P05/P06/P07/P15 passed.
7. **Safety**: Complete ASIL decomposition and SOTIF scenario argumentation jointly with P15; pass all gates of the **P17** safety release system.

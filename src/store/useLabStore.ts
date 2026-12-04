import { create } from 'zustand';
import {
  buildDefaultCartesianWaypoints,
  CartesianInterpMethod,
  CartesianPlanResult,
  CartesianWaypoint,
  planCartesianTrajectory,
} from '../math/cartesian';
import {
  CollisionObstacle,
  PathCollisionValidation,
  validatePathCollisions,
} from '../math/collision';
import {
  compareControllers,
  ControllerArchitecture,
  ControllerComparisonReport,
  scaleLinkInertialParams,
  simulateAdvancedController,
} from '../math/advancedControl';
import { computeForwardKinematics, DHRow } from '../math/dh';
import {
  DEFAULT_EARTH_GRAVITY,
  getDefaultInertialParams,
  LinkInertialParams,
} from '../math/dynamics';
import {
  IKResult,
  IKSolveReport,
  solveAllInverseKinematics,
  solveInverseKinematics,
} from '../math/kinematics';
import {
  Mat4,
  mat4Clone,
  mat4ExtractP,
  mat4ExtractR,
  mat4Identity,
  projectToSE3,
  rpyToMat3,
  validateSE3,
  Vec3,
} from '../math/matrix';
import { cloneDHRows, ROBOT_PRESETS, RobotId } from '../math/robots';
import {
  ClosedLoopSimResult,
  getDefaultJointGains,
  JointPIDGains,
  simulateClosedLoopControl,
} from '../math/simulation';
import {
  MultiJointTrajectoryResult,
  planMultiJointTrajectory,
  TrajectoryMethod,
} from '../math/trajectory';
import {
  attachObjectToRobot,
  buildDualRobotCollabSequence,
  buildWorldBaseTransform,
  createDefaultManipulatedObject,
  createRobotInstance,
  DualRobotCollabSequence,
  EvaluatedCollabState,
  evaluateDualRobotCollabAtTime,
  GraspPlanResult,
  GraspType,
  ManipulatedObject,
  planAndEvaluateGrasp,
  releaseObject,
  RobotInstance,
  updateGraspedObjectPose,
  computeRobotInstanceWorldFK,
} from '../math/multiRobot';
import {
  CalibrationResult,
  defaultPerturbationForRobot,
  runRobotCalibration,
} from '../math/calibration';
import {
  ImpedanceSimResult,
  simulateCartesianImpedance,
} from '../math/impedance';
import {
  runSensorSimulationAndEstimation,
  SensorEstimationReport,
} from '../math/sensors';
import {
  planPRM,
  planRRT,
  SamplingPlanResult,
} from '../math/planners';
import {
  DEFAULT_DIFF_DRIVE_PARAMS,
  DiffDriveParams,
  MobileCommand,
  MobilePose2D,
  resolveClampedMobileCommand,
  stepDiffDriveRK4,
  wheelSpeedsToTwist,
  wrapAngle,
} from '../math/mobileRobot';
import {
  DEFAULT_LIDAR_CONFIG,
  DEFAULT_MOBILE_ARENA_OBSTACLES,
  LidarConfig,
  LidarObstacle2D,
  LidarScanResult,
  simulateLidarScan,
} from '../math/lidar';
import {
  createOccupancyGrid,
  OccupancyGrid,
  UnknownSpacePolicy,
  updateGridFromLidarScan,
} from '../math/occupancyGrid';
import {
  computePurePursuitCommand,
  DEFAULT_PURE_PURSUIT_CONFIG,
  MobilePlanResult,
  planAStarGrid,
  PurePursuitCommand,
  PurePursuitConfig,
} from '../math/mobilePlanning';
import {
  DEFAULT_LOCALIZATION_CONFIG,
  DEFAULT_LOCALIZATION_LANDMARKS,
  ekfPredictStep,
  ekfUpdateLandmark,
  EKFState,
  LocalizationConfig,
  LocalizationSimResult,
  simulateLocalizationExperiment,
  stepWheelOdometry,
} from '../math/localization';
import {
  buildMobileManipScenario,
  evaluateMobileManipAtTime,
  MobileManipEvalState,
  MobileManipScenario,
} from '../math/mobileManipulation';
import {
  CameraCalibrationSummary,
  CameraIntrinsics,
  CameraMountMode,
  createIntrinsicsFromFov,
  DEFAULT_CAMERA_INTRINSICS,
  evaluateCalibrationReprojection,
  getCameraPresetWorldPose,
} from '../math/camera';
import {
  HsvSegmentationParams,
  ImageBufferRGBA,
  renderSyntheticCameraScene,
  segmentHsvColor,
} from '../math/imageProcessing';
import { extractConnectedComponents, VisionComponent } from '../math/vision';
import {
  localizeDetectionToWorld,
  ObjectLocalizationResult,
  ObjectTrackEntry,
  updateObjectTrack,
} from '../math/objectPose';
import {
  simulateVisualServoLoop,
  VisualServoMode,
  VisualServoResult,
} from '../math/visualServoing';
import {
  AssemblyScenarioId,
  componentsToSyntheticShapes,
  DEFAULT_ASSEMBLY_COMPONENTS,
} from '../math/assembly';
import {
  AutonomousMissionRuntime,
  cancelAutonomousMission,
  createAutonomousMission,
  MissionFaultPreset,
  stepAutonomousMission,
} from '../math/robotMission';
import {
  computeGuidedDemoBundle,
  DEMO_JOINT_VELOCITIES,
  DEMO_TARGET_REF_Q,
  getDemoPumaGains,
  GUIDED_DEMO_STAGES,
  GuidedDemoBundle,
} from '../demo/guidedDemo';

export type TransformMode = 'robot' | 'direct-matrix';
export type CameraPreset = 'iso' | 'top' | 'front' | 'side';
export type MatrixViewSelection = 'ee' | 'selected-cumulative' | 'selected-local' | `frame-${number}`;
export type InspectorTab =
  | 'inspector'
  | 'ik'
  | 'cartesian'
  | 'jacobian'
  | 'workspace'
  | 'dynamics'
  | 'trajectory'
  | 'control'
  | 'collision'
  | 'multi-robot'
  | 'grasp'
  | 'calibration'
  | 'impedance'
  | 'sensors'
  | 'planners'
  | 'mobile-base'
  | 'mobile-lidar'
  | 'mobile-nav'
  | 'mobile-ekf'
  | 'mobile-manip'
  | 'vision-cam'
  | 'vision-cv'
  | 'vision-servo'
  | 'vision-bt'
  | 'vision-mission';

export interface IKTargetPose {
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
  useOrientation: boolean;
}

export const MILESTONE_ROBOT_IDS: RobotId[] = [
  'planar-2r',
  'rrp-spherical',
  'rpp-cylindrical',
  'scara',
  'puma-560',
];

const STORAGE_KEY = 'robotics-lab-kinematics-config-v2';

interface SavedConfig {
  robotId: RobotId;
  dhRows: DHRow[];
  isCustomDH: boolean;
  q: number[];
  baseHeight: number;
  baseRadius: number;
  transformMode: TransformMode;
  directMatrix: Mat4;
  savedAt: string;
}

export interface LabState {
  robotId: RobotId;
  dhRows: DHRow[];
  isCustomDH: boolean;
  q: number[];

  // Mechanical base pedestal dimensions (visual mount beneath Frame {0})
  baseHeight: number;
  baseRadius: number;

  // Mode separation: Robot Mode (DH-driven) vs Direct Matrix Mode (editable 4x4)
  transformMode: TransformMode;
  directMatrix: Mat4;
  selectedFrameIndex: number; // 0 = Base, 1..n = Joint/EE frames
  matrixViewSelection: MatrixViewSelection;

  // Collapsible workspace panels
  leftPanelOpen: boolean;
  rightPanelOpen: boolean;
  guideSectionOpen: boolean;
  activeInspectorTab: InspectorTab;

  // IK state
  ikBranch: number;
  lastIKResult: IKResult | null;
  ikTarget: IKTargetPose;
  ikReport: IKSolveReport | null;
  selectedIKIndex: number;
  showIKTarget: boolean;

  // Jacobian velocity lab state
  qDot: number[];

  // Workspace sampling density (bounded [100, 3000])
  workspaceDensity: number;

  // Dynamics Lab state (general n-DOF RNEA)
  linkInertialParams: LinkInertialParams[];
  gravityVec: Vec3;
  dynamicsIncludeFriction: boolean;
  dynQDot: number[];
  dynQDDot: number[];

  // Trajectory Planning Lab state
  trajMethod: TrajectoryMethod;
  trajStartQ: number[];
  trajTargetQ: number[];
  trajDuration: number;
  trajVMax: number[];
  trajAMax: number[];
  trajResult: MultiJointTrajectoryResult | null;
  trajPlaying: boolean;
  trajTime: number;
  trajSpeed: number;

  // Motion Control Lab state
  ctrlGains: JointPIDGains[];
  ctrlGravityComp: boolean;
  ctrlEnforceLimits: boolean;
  ctrlDuration: number;
  ctrlSimResult: ClosedLoopSimResult | null;
  ctrlPlaying: boolean;
  ctrlPlayTime: number;
  ctrlArchitecture: ControllerArchitecture;
  ctrlMismatchScale: number;
  ctrlComparisonReport: ControllerComparisonReport | null;

  // Cartesian Motion Planning Lab state
  cartWaypoints: CartesianWaypoint[];
  cartMethod: CartesianInterpMethod;
  cartDuration: number;
  cartSamplesPerSeg: number;
  cartEnforceOrientation: boolean;
  cartResult: CartesianPlanResult | null;
  cartPlaying: boolean;
  cartPlayTime: number;

  // Collision Detection & Environment Obstacles state
  collisionCheckingEnabled: boolean;
  obstacles: CollisionObstacle[];
  pathCollisionReport: PathCollisionValidation | null;

  // Granular 3D Visualization Controls (all wired directly to Three.js scene)
  showAxis: boolean; // Master "Enable to show Axis" switch
  showWorldFrame: boolean;
  showJointFrames: boolean;
  showEEFrame: boolean;
  showGroundGrid: boolean;
  showLabels: boolean;
  showWorkspace: boolean;
  showTrail: boolean;
  showCollisionProxies: boolean;
  showObstacles: boolean;
  showComMarkers: boolean;
  showEEVelocityVectors: boolean;
  showTorqueIndicators: boolean;
  showDesiredVsActualPath: boolean;
  showSingularityIndicator: boolean;

  // Milestone 9: Multi-Robot & Collaborative Manipulation Framework
  multiRobotEnabled: boolean;
  robotInstances: RobotInstance[];
  manipulatedObject: ManipulatedObject;
  collabSequence: DualRobotCollabSequence | null;
  collabState: EvaluatedCollabState | null;
  collabPlaying: boolean;
  collabTime: number;

  // Milestone 9: Grasp Planning & Manipulation Analysis
  graspType: GraspType;
  graspApproachM: number;
  graspPlanResult: GraspPlanResult | null;

  // Milestone 9: Robot Calibration
  calibNoiseStdM: number;
  calibPoseCount: number;
  calibSeed: number;
  calibEstBase: boolean;
  calibEstTool: boolean;
  calibResult: CalibrationResult | null;

  // Milestone 9: Impedance & Surface Contact Control
  impWallEnabled: boolean;
  impWallZ: number;
  impMd: number;
  impBd: number;
  impKd: number;
  impEnvK: number;
  impEnvB: number;
  impResult: ImpedanceSimResult | null;

  // Milestone 9: Sensor Simulation & State Estimation
  sensorBias: number;
  sensorNoiseStd: number;
  sensorQuantStep: number;
  sensorRateHz: number;
  sensorDelaySteps: number;
  sensorMaWin: number;
  sensorLpfAlpha: number;
  sensorSeed: number;
  sensorReport: SensorEstimationReport | null;

  // Milestone 9: Sampling-Based Planners (RRT & PRM)
  plannerType: 'RRT' | 'PRM';
  plannerGoalQ: number[];
  plannerSeed: number;
  plannerMaxIter: number;
  plannerSmoothing: boolean;
  plannerResult: SamplingPlanResult | null;
  plannerPlaying: boolean;
  plannerPlayTime: number;
  showPlannerOverlay: boolean;

  // Milestone 10: Mobile Robotics, LiDAR, Occupancy Grid, A*, Pure Pursuit, EKF & Mobile Manipulation
  mobileModeEnabled: boolean;
  mobileRobotParams: DiffDriveParams;
  mobilePose: MobilePose2D;
  mobileCommand: MobileCommand;
  mobileSimPlaying: boolean;
  mobileSimTime: number;
  mobileSimSpeed: number;
  mobileWheelAngleL: number;
  mobileWheelAngleR: number;
  mobileTrail: Array<[number, number]>;
  mobileObstacles: LidarObstacle2D[];
  lidarConfig: LidarConfig;
  lidarScan: LidarScanResult | null;
  lidarScanNonce: number;
  occupancyGrid: OccupancyGrid;
  mobileGoalXY: [number, number];
  mobileAStarAllowDiag: boolean;
  mobileAStarInflationM: number;
  mobileUnknownPolicy: UnknownSpacePolicy;
  mobilePlanResult: MobilePlanResult | null;
  purePursuitConfig: PurePursuitConfig;
  mobileNavPlaying: boolean;
  mobileLastPPCommand: PurePursuitCommand | null;
  mobileOdomPose: MobilePose2D;
  mobileEkfState: EKFState;
  localizationConfig: LocalizationConfig;
  localizationReport: LocalizationSimResult | null;
  mobileShowGridOverlay: boolean;
  mobileShowLidarRays: boolean;
  mobileManipScenario: MobileManipScenario | null;
  mobileManipState: MobileManipEvalState | null;
  mobileManipPlaying: boolean;
  mobileManipTime: number;

  // Milestone 11: Camera, Computer Vision, Object Pose, Visual Servoing, BT, Assembly & Mission
  cameraMountMode: CameraMountMode;
  cameraIntrinsics: CameraIntrinsics;
  cameraCustomPos: Vec3;
  cameraCustomRpy: { roll: number; pitch: number; yaw: number };
  showCameraFrustum: boolean;
  showAssemblyWorkstation: boolean;
  cameraCalibrationSummary: CameraCalibrationSummary | null;
  visionCaptureNonce: number;
  visionCapturedRgba: ImageBufferRGBA | null;
  visionCapturedDepth: Float32Array | null;
  visionFilterOp: 'none' | 'grayscale' | 'blur' | 'median' | 'threshold' | 'adaptive' | 'sobel' | 'canny';
  visionThresholdVal: number;
  visionHsvParams: HsvSegmentationParams;
  visionDetectedComponents: VisionComponent[];
  visionLocalization: ObjectLocalizationResult | null;
  visionDepthNoiseStdM: number;
  visionPixelNoiseStd: number;
  visionTrackEntry: ObjectTrackEntry | null;
  assemblyPartPositions: Record<string, Vec3>;

  servoMode: VisualServoMode;
  servoLambda: number;
  servoResult: VisualServoResult | null;
  servoPlaying: boolean;
  servoPlayIdx: number;

  missionScenarioId: AssemblyScenarioId;
  missionFaultPreset: MissionFaultPreset;
  missionRuntime: AutonomousMissionRuntime | null;
  missionPlaying: boolean;
  missionVersion: number;

  // Simulation playback & viewport camera
  isAnimatingDemo: boolean;
  isViewportFullscreen: boolean;
  cameraPreset: CameraPreset;
  cameraResetNonce: number;
  trailNonce: number;

  // Persistence & status feedback
  hasSavedConfig: boolean;
  statusMessage: string | null;

  // Guided Engineering Demonstration mode (non-destructive snapshot)
  guidedDemoActive: boolean;
  guidedDemoStage: number;
  guidedDemoBundle: GuidedDemoBundle | null;
  demoSnapshot: {
    robotId: RobotId;
    dhRows: DHRow[];
    isCustomDH: boolean;
    q: number[];
    baseHeight: number;
    baseRadius: number;
    transformMode: TransformMode;
    directMatrix: Mat4;
    selectedFrameIndex: number;
    matrixViewSelection: MatrixViewSelection;
    activeInspectorTab: InspectorTab;
    leftPanelOpen: boolean;
    rightPanelOpen: boolean;
    showIKTarget: boolean;
    ikTarget: IKTargetPose;
    showWorkspace: boolean;
    showAxis: boolean;
    showLabels: boolean;
    multiRobotEnabled: boolean;
    mobileModeEnabled: boolean;
    showCameraFrustum: boolean;
    showAssemblyWorkstation: boolean;
  } | null;

  // Actions
  selectRobot: (id: RobotId, overrideQ?: number[]) => void;
  setJointValue: (index: number, value: number) => void;
  setAllJoints: (q: number[]) => void;
  setJointLimits: (index: number, min: number, max: number) => void;
  setBaseDimensions: (height: number, radius: number) => void;
  resetHome: () => void;
  setSelectedFrameIndex: (index: number) => void;
  setMatrixViewSelection: (sel: MatrixViewSelection) => void;

  // Panel collapse & tab controls
  setLeftPanelOpen: (open: boolean) => void;
  setRightPanelOpen: (open: boolean) => void;
  toggleLeftPanel: () => void;
  toggleRightPanel: () => void;
  setGuideSectionOpen: (open: boolean) => void;
  setActiveInspectorTab: (tab: InspectorTab) => void;

  // IK Lab actions
  setIKTargetField: <K extends keyof IKTargetPose>(field: K, value: IKTargetPose[K]) => void;
  syncIKTargetFromEE: () => void;
  solveIKTarget: () => IKSolveReport;
  selectIKSolution: (index: number) => void;
  setShowIKTarget: (show: boolean) => void;

  // Jacobian Lab actions
  setJointVelocity: (index: number, value: number) => void;
  resetJointVelocities: () => void;

  // Workspace Analysis actions
  setWorkspaceDensity: (count: number) => void;

  // Dynamics Lab actions
  setLinkMass: (index: number, mass: number) => void;
  setLinkFriction: (index: number, kind: 'viscous' | 'coulomb', val: number) => void;
  setGravityVec: (g: Vec3) => void;
  setDynamicsIncludeFriction: (v: boolean) => void;
  setDynQDot: (index: number, val: number) => void;
  setDynQDDot: (index: number, val: number) => void;
  resetInertialDefaults: () => void;

  // Trajectory Lab actions
  setTrajMethod: (m: TrajectoryMethod) => void;
  setTrajStartQ: (index: number, val: number) => void;
  setTrajTargetQ: (index: number, val: number) => void;
  setTrajDuration: (dur: number) => void;
  setTrajVMax: (index: number, val: number) => void;
  setTrajAMax: (index: number, val: number) => void;
  generateTrajectory: () => MultiJointTrajectoryResult;
  setTrajPlaying: (playing: boolean) => void;
  setTrajTime: (t: number) => void;
  setTrajSpeed: (speed: number) => void;
  resetTrajectoryPlayback: () => void;

  // Motion Control Lab actions
  setCtrlGain: (index: number, field: keyof JointPIDGains, val: number) => void;
  setCtrlGravityComp: (v: boolean) => void;
  setCtrlEnforceLimits: (v: boolean) => void;
  setCtrlDuration: (dur: number) => void;
  runClosedLoopSimulation: () => ClosedLoopSimResult;
  setCtrlPlaying: (playing: boolean) => void;
  setCtrlPlayTime: (t: number) => void;
  resetControlDefaults: () => void;

  // DH editing
  updateDHParam: (
    rowIndex: number,
    field: 'thetaOffset' | 'dOffset' | 'a' | 'alpha',
    value: number
  ) => void;
  resetDHToPreset: () => void;

  // Direct 4x4 Matrix Mode
  setTransformMode: (mode: TransformMode) => void;
  setDirectMatrixCell: (row: number, col: number, value: number) => void;
  resetDirectMatrixIdentity: () => void;
  syncDirectMatrixFromFK: () => void;
  projectDirectMatrixToSE3: () => void;
  perturbDirectMatrixShear: () => void;
  applyDirectMatrixViaIK: () => IKResult;

  // Visualization toggles
  setShowAxis: (v: boolean) => void;
  setShowWorldFrame: (v: boolean) => void;
  setShowJointFrames: (v: boolean) => void;
  setShowEEFrame: (v: boolean) => void;
  setShowGroundGrid: (v: boolean) => void;
  setShowLabels: (v: boolean) => void;
  setShowWorkspace: (v: boolean) => void;
  setShowTrail: (v: boolean) => void;
  setShowCollisionProxies: (v: boolean) => void;
  setShowObstacles: (v: boolean) => void;
  setShowComMarkers: (v: boolean) => void;
  setShowEEVelocityVectors: (v: boolean) => void;
  setShowTorqueIndicators: (v: boolean) => void;
  setShowDesiredVsActualPath: (v: boolean) => void;
  setShowSingularityIndicator: (v: boolean) => void;

  // Cartesian Motion Planning actions
  setCartMethod: (m: CartesianInterpMethod) => void;
  setCartDuration: (d: number) => void;
  setCartSamplesPerSeg: (n: number) => void;
  setCartEnforceOrientation: (v: boolean) => void;
  addCartWaypoint: () => void;
  updateCartWaypoint: (id: string, patch: Partial<CartesianWaypoint>) => void;
  removeCartWaypoint: (id: string) => void;
  resetCartWaypointsFromRobot: () => void;
  planCartesianMotion: () => CartesianPlanResult;
  setCartPlaying: (playing: boolean) => void;
  setCartPlayTime: (t: number) => void;

  // Collision & Obstacle actions
  setCollisionCheckingEnabled: (v: boolean) => void;
  addObstacle: (shape: CollisionObstacle['shape']) => void;
  updateObstacle: (id: string, patch: Partial<CollisionObstacle>) => void;
  removeObstacle: (id: string) => void;
  validateActivePathCollisions: (source: 'cartesian' | 'trajectory') => PathCollisionValidation;

  // Advanced Control Comparison actions
  setCtrlArchitecture: (arch: ControllerArchitecture) => void;
  setCtrlMismatchScale: (scale: number) => void;
  runControllerComparison: () => ControllerComparisonReport;

  // Playback & Camera
  setAnimatingDemo: (active: boolean) => void;
  toggleViewportFullscreen: () => void;
  setViewportFullscreen: (fs: boolean) => void;
  triggerCameraPreset: (preset: CameraPreset) => void;
  clearTrail: () => void;

  // Persistence
  saveConfiguration: () => void;
  restoreConfiguration: () => void;
  clearStatusMessage: () => void;

  // Guided Engineering Demonstration
  enterGuidedDemo: () => void;
  setGuidedDemoStage: (stageIndex: number) => void;
  exitGuidedDemo: () => void;

  // Milestone 9 Actions: Multi-Robot & Collab Manipulation
  setMultiRobotEnabled: (enabled: boolean) => void;
  setRobotInstanceModel: (instanceId: string, modelId: RobotId) => void;
  setRobotInstanceJoint: (instanceId: string, jointIdx: number, val: number) => void;
  setRobotInstanceBase: (instanceId: string, pos: Vec3, yawRad: number) => void;
  setRobotInstanceVisible: (instanceId: string, visible: boolean) => void;
  updateManipulatedObject: (patch: Partial<ManipulatedObject>) => void;
  manualGraspObject: (robotId: string) => void;
  manualReleaseObject: () => void;
  buildCollabSequenceAction: () => DualRobotCollabSequence;
  setCollabPlaying: (playing: boolean) => void;
  setCollabTime: (t: number) => void;
  stepCollabStage: (dir: 1 | -1) => void;

  // Grasp Lab Actions
  setGraspType: (t: GraspType) => void;
  setGraspApproachM: (m: number) => void;
  evaluateGraspAction: (robotId?: string) => GraspPlanResult;

  // Calibration Lab Actions
  setCalibConfig: (patch: Partial<Pick<LabState, 'calibNoiseStdM' | 'calibPoseCount' | 'calibSeed' | 'calibEstBase' | 'calibEstTool'>>) => void;
  runCalibrationAction: () => CalibrationResult;

  // Impedance Control Actions
  setImpedanceConfig: (patch: Partial<Pick<LabState, 'impWallEnabled' | 'impWallZ' | 'impMd' | 'impBd' | 'impKd' | 'impEnvK' | 'impEnvB'>>) => void;
  runImpedanceAction: () => ImpedanceSimResult;

  // Sensor Simulation Actions
  setSensorConfig: (patch: Partial<Pick<LabState, 'sensorBias' | 'sensorNoiseStd' | 'sensorQuantStep' | 'sensorRateHz' | 'sensorDelaySteps' | 'sensorMaWin' | 'sensorLpfAlpha' | 'sensorSeed'>>) => void;
  runSensorAction: () => SensorEstimationReport;

  // RRT/PRM Sampling Planner Actions
  setPlannerConfig: (patch: Partial<Pick<LabState, 'plannerType' | 'plannerSeed' | 'plannerMaxIter' | 'plannerSmoothing' | 'showPlannerOverlay'>>) => void;
  setPlannerGoalJoint: (idx: number, val: number) => void;
  runSamplingPlannerAction: () => SamplingPlanResult;
  setPlannerPlaying: (playing: boolean) => void;
  setPlannerPlayTime: (t: number) => void;

  // Milestone 10 Actions: Mobile Robotics, LiDAR, Mapping, A* Navigation, EKF & Mobile Manipulation
  setMobileModeEnabled: (enabled: boolean) => void;
  setMobileRobotParams: (patch: Partial<DiffDriveParams>) => void;
  setMobileCommand: (patch: Partial<MobileCommand>) => void;
  setMobilePose: (pose: MobilePose2D) => void;
  setMobileSimPlaying: (playing: boolean) => void;
  setMobileSimSpeed: (speed: number) => void;
  tickMobileSimulation: (dt: number) => void;
  resetMobileRobot: () => void;
  setLidarConfig: (patch: Partial<LidarConfig>) => void;
  runLidarScanAction: (updateMap?: boolean) => LidarScanResult;
  clearOccupancyGridAction: () => void;
  runMultiScanMappingDemo: () => void;
  setMobileNavConfig: (patch: {
    goalXY?: [number, number];
    allowDiag?: boolean;
    inflationM?: number;
    unknownPolicy?: UnknownSpacePolicy;
    lookaheadDistanceM?: number;
    targetSpeedMps?: number;
    showGridOverlay?: boolean;
    showLidarRays?: boolean;
  }) => void;
  planMobileAStarAction: () => MobilePlanResult;
  setMobileNavPlaying: (playing: boolean) => void;
  tickMobileNavFollow: (dt: number) => void;
  setLocalizationConfig: (patch: Partial<LocalizationConfig>) => void;
  runLocalizationComparisonAction: () => LocalizationSimResult;
  buildMobileManipAction: () => MobileManipScenario;
  setMobileManipPlaying: (playing: boolean) => void;
  setMobileManipTime: (t: number) => void;
  stepMobileManipStage: (dir: 1 | -1) => void;

  // Milestone 11 Actions: Camera, Vision, Visual Servoing, BT & Mission
  setCameraConfig: (patch: {
    mountMode?: CameraMountMode;
    fovDeg?: number;
    fx?: number;
    fy?: number;
    cx?: number;
    cy?: number;
    customPos?: Vec3;
    customRpy?: { roll: number; pitch: number; yaw: number };
    showCameraFrustum?: boolean;
    showAssemblyWorkstation?: boolean;
  }) => void;
  runCameraCalibrationCheckAction: (perturbedFx?: number) => CameraCalibrationSummary;
  requestLiveCameraCapture: () => void;
  processVisionFrame: (liveRgba?: ImageBufferRGBA | null) => void;
  setVisionParams: (patch: {
    filterOp?: LabState['visionFilterOp'];
    thresholdVal?: number;
    hsvParams?: HsvSegmentationParams;
    depthNoiseStdM?: number;
    pixelNoiseStd?: number;
  }) => void;
  setServoConfig: (patch: { mode?: VisualServoMode; lambda?: number }) => void;
  runVisualServoAction: () => VisualServoResult;
  setServoPlaying: (playing: boolean) => void;
  stepServoIndex: (idx: number) => void;
  initMissionAction: (scenarioId?: AssemblyScenarioId, faultPreset?: MissionFaultPreset) => void;
  stepMissionAction: () => void;
  setMissionPlaying: (playing: boolean) => void;
  cancelMissionAction: () => void;
}

function checkHasSavedConfig(): boolean {
  try {
    return typeof window !== 'undefined' && Boolean(window.localStorage.getItem(STORAGE_KEY));
  } catch {
    return false;
  }
}

function fkToTargetPose(dhRows: DHRow[], q: number[], robotId: RobotId): IKTargetPose {
  const fk = computeForwardKinematics(dhRows, q);
  return {
    x: Number(fk.position[0].toFixed(4)),
    y: Number(fk.position[1].toFixed(4)),
    z: Number(fk.position[2].toFixed(4)),
    roll: fk.rpy.roll,
    pitch: fk.rpy.pitch,
    yaw: fk.rpy.yaw,
    useOrientation: robotId === 'puma-560' || robotId === 'scara',
  };
}

function defaultScaledControlGains(dhRows: DHRow[]): JointPIDGains[] {
  return getDefaultJointGains(dhRows).map((g, idx) =>
    idx >= 3 && dhRows[idx]?.jointType === 'R'
      ? {
          kp: idx === 3 ? 3.5 : idx === 4 ? 2.6 : 1.6,
          ki: 0.4,
          kd: idx === 3 ? 0.35 : idx === 4 ? 0.25 : 0.14,
          effortLimit: 10,
        }
      : g
  );
}

function buildLabDefaults(dhRows: DHRow[], q: number[], robotId: RobotId) {
  const n = dhRows.length;
  const trajStartQ = [...q];
  const trajTargetQ = dhRows.map((row, idx) => {
    const base = q[idx] ?? row.home;
    const span = row.max - row.min;
    const delta = row.jointType === 'R' ? 0.55 : 0.14;
    const candidate = base + (base + delta <= row.max ? delta : -Math.min(delta, span * 0.4));
    return Math.max(row.min, Math.min(row.max, candidate));
  });
  const trajVMax = dhRows.map((row) => (row.jointType === 'R' ? 2.2 : 0.6));
  const trajAMax = dhRows.map((row) => (row.jointType === 'R' ? 4.5 : 1.5));

  return {
    ikTarget: fkToTargetPose(dhRows, q, robotId),
    ikReport: null as IKSolveReport | null,
    selectedIKIndex: 0,
    qDot: new Array<number>(n).fill(0),
    linkInertialParams: getDefaultInertialParams(dhRows, robotId),
    gravityVec: [...DEFAULT_EARTH_GRAVITY] as Vec3,
    dynamicsIncludeFriction: true,
    dynQDot: new Array<number>(n).fill(0),
    dynQDDot: new Array<number>(n).fill(0),
    trajMethod: 'quintic' as TrajectoryMethod,
    trajStartQ,
    trajTargetQ,
    trajDuration: 2.5,
    trajVMax,
    trajAMax,
    trajResult: null as MultiJointTrajectoryResult | null,
    trajPlaying: false,
    trajTime: 0,
    trajSpeed: 1,
    ctrlGains: defaultScaledControlGains(dhRows),
    ctrlGravityComp: true,
    ctrlEnforceLimits: true,
    ctrlDuration: 2.5,
    ctrlSimResult: null as ClosedLoopSimResult | null,
    ctrlPlaying: false,
    ctrlPlayTime: 0,
    ctrlArchitecture: 'pid-gravity' as ControllerArchitecture,
    ctrlMismatchScale: 1.0,
    ctrlComparisonReport: null as ControllerComparisonReport | null,
    cartWaypoints: buildDefaultCartesianWaypoints(dhRows, q),
    cartMethod: 'quintic' as CartesianInterpMethod,
    cartDuration: 3.0,
    cartSamplesPerSeg: 24,
    cartEnforceOrientation: robotId === 'puma-560' || robotId === 'scara',
    cartResult: null as CartesianPlanResult | null,
    cartPlaying: false,
    cartPlayTime: 0,
    pathCollisionReport: null as PathCollisionValidation | null,
  };
}

const initialPreset = ROBOT_PRESETS['planar-2r'];
const initialDH = cloneDHRows(initialPreset.dh);
const initialQ = [...initialPreset.readyPose];
const initialFK = computeForwardKinematics(initialDH, initialQ);
const initialLabDefaults = buildLabDefaults(initialDH, initialQ, 'planar-2r');

export const useLabStore = create<LabState>((set, get) => ({
  robotId: 'planar-2r',
  dhRows: initialDH,
  isCustomDH: false,
  q: initialQ,

  baseHeight: initialPreset.visualMountHeight,
  baseRadius: 0.16,

  transformMode: 'robot',
  directMatrix: mat4Clone(initialFK.endEffector),
  selectedFrameIndex: initialDH.length,
  matrixViewSelection: 'ee',

  leftPanelOpen: true,
  rightPanelOpen: true,
  guideSectionOpen: false,
  activeInspectorTab: 'inspector',

  ikBranch: 0,
  lastIKResult: null,
  showIKTarget: false,
  workspaceDensity: 700,
  ...initialLabDefaults,

  showAxis: true,
  showWorldFrame: true,
  showJointFrames: true,
  showEEFrame: true,
  showGroundGrid: true,
  showLabels: true,
  showWorkspace: false,
  showTrail: true,
  collisionCheckingEnabled: true,
  obstacles: [
    {
      id: 'obs-1',
      label: 'Safety Post (Sphere)',
      shape: 'sphere',
      enabled: true,
      visible: true,
      center: [0.42, 0.35, 0.25],
      radius: 0.09,
      halfExtents: [0.09, 0.09, 0.09],
      capsuleEndB: [0.42, 0.35, 0.35],
      capsuleAxis: 'z',
      capsuleLength: 0.24,
    },
  ],
  showCollisionProxies: false,
  showObstacles: false,
  showComMarkers: false,
  showEEVelocityVectors: false,
  showTorqueIndicators: false,
  showDesiredVsActualPath: true,
  showSingularityIndicator: true,

  // Milestone 9 initial defaults
  multiRobotEnabled: false,
  robotInstances: [
    createRobotInstance({
      id: 'robot-a',
      label: 'Robot A (Pick & Transfer)',
      modelId: 'puma-560',
      basePosition: [-0.50, 0.0, 0.6718],
      baseYawRad: 0,
      accentColor: '#22D3EE',
    }),
    createRobotInstance({
      id: 'robot-b',
      label: 'Robot B (Receive & Place)',
      modelId: 'puma-560',
      basePosition: [0.50, 0.0, 0.6718],
      baseYawRad: Math.PI,
      accentColor: '#34D399',
    }),
  ],
  manipulatedObject: createDefaultManipulatedObject([-0.08, 0.40, 0.16]),
  collabSequence: null,
  collabState: null,
  collabPlaying: false,
  collabTime: 0,

  graspType: 'top-down',
  graspApproachM: 0.08,
  graspPlanResult: null,

  calibNoiseStdM: 0.0005,
  calibPoseCount: 16,
  calibSeed: 2026,
  calibEstBase: true,
  calibEstTool: true,
  calibResult: null,

  impWallEnabled: true,
  impWallZ: 0.25,
  impMd: 2.0,
  impBd: 35.0,
  impKd: 180.0,
  impEnvK: 1200.0,
  impEnvB: 25.0,
  impResult: null,

  sensorBias: 0.03,
  sensorNoiseStd: 0.012,
  sensorQuantStep: 0.002,
  sensorRateHz: 100,
  sensorDelaySteps: 1,
  sensorMaWin: 5,
  sensorLpfAlpha: 0.25,
  sensorSeed: 42,
  sensorReport: null,

  plannerType: 'RRT',
  plannerGoalQ: [...initialLabDefaults.trajTargetQ],
  plannerSeed: 101,
  plannerMaxIter: 300,
  plannerSmoothing: true,
  plannerResult: null,
  plannerPlaying: false,
  plannerPlayTime: 0,
  showPlannerOverlay: true,

  // Milestone 10 defaults
  mobileModeEnabled: false,
  mobileRobotParams: { ...DEFAULT_DIFF_DRIVE_PARAMS },
  mobilePose: { x: -1.5, y: -0.9, theta: 0.35 },
  mobileCommand: { mode: 'wheel-speeds', omegaL: 4.5, omegaR: 5.5, v: 0.4, omega: 0.22 },
  mobileSimPlaying: false,
  mobileSimTime: 0,
  mobileSimSpeed: 1.0,
  mobileWheelAngleL: 0,
  mobileWheelAngleR: 0,
  mobileTrail: [[-1.5, -0.9]],
  mobileObstacles: DEFAULT_MOBILE_ARENA_OBSTACLES.map((o) => ({ ...o })),
  lidarConfig: { ...DEFAULT_LIDAR_CONFIG },
  lidarScan: null,
  lidarScanNonce: 0,
  occupancyGrid: createOccupancyGrid({ width: 76, height: 76, resolution: 0.1 }),
  mobileGoalXY: [1.9, 1.8],
  mobileAStarAllowDiag: true,
  mobileAStarInflationM: 0.28,
  mobileUnknownPolicy: 'allow-unknown',
  mobilePlanResult: null,
  purePursuitConfig: { ...DEFAULT_PURE_PURSUIT_CONFIG },
  mobileNavPlaying: false,
  mobileLastPPCommand: null,
  mobileOdomPose: { x: -1.5, y: -0.9, theta: 0.35 },
  mobileEkfState: {
    pose: { x: -1.5, y: -0.9, theta: 0.35 },
    covariance: [
      [0.01, 0, 0],
      [0, 0.01, 0],
      [0, 0, 0.01],
    ],
  },
  localizationConfig: { ...DEFAULT_LOCALIZATION_CONFIG },
  localizationReport: null,
  mobileShowGridOverlay: true,
  mobileShowLidarRays: true,
  mobileManipScenario: null,
  mobileManipState: null,
  mobileManipPlaying: false,
  mobileManipTime: 0,

  // Milestone 11 defaults
  cameraMountMode: 'overhead',
  cameraIntrinsics: { ...DEFAULT_CAMERA_INTRINSICS },
  cameraCustomPos: [0.6, -1.5, 1.2],
  cameraCustomRpy: { roll: -2.0, pitch: 0, yaw: 0 },
  showCameraFrustum: false,
  showAssemblyWorkstation: false,
  cameraCalibrationSummary: null,
  visionCaptureNonce: 0,
  visionCapturedRgba: null,
  visionCapturedDepth: null,
  visionFilterOp: 'sobel',
  visionThresholdVal: 95,
  visionHsvParams: { hueMinDeg: 340, hueMaxDeg: 20, satMin: 0.45, valMin: 0.35 },
  visionDetectedComponents: [],
  visionLocalization: null,
  visionDepthNoiseStdM: 0.0,
  visionPixelNoiseStd: 0.0,
  visionTrackEntry: null,
  assemblyPartPositions: Object.fromEntries(
    DEFAULT_ASSEMBLY_COMPONENTS.map((c) => [c.id, [...c.initialPos] as Vec3])
  ),

  servoMode: 'IBVS',
  servoLambda: 1.4,
  servoResult: null,
  servoPlaying: false,
  servoPlayIdx: 0,

  missionScenarioId: 'vision-pick-place',
  missionFaultPreset: 'nominal',
  missionRuntime: null,
  missionPlaying: false,
  missionVersion: 0,

  isAnimatingDemo: false,
  isViewportFullscreen: false,
  cameraPreset: 'iso',
  cameraResetNonce: 0,
  trailNonce: 0,

  hasSavedConfig: checkHasSavedConfig(),
  statusMessage: null,

  guidedDemoActive: false,
  guidedDemoStage: 0,
  guidedDemoBundle: null,
  demoSnapshot: null,

  selectRobot: (id, overrideQ) => {
    const preset = ROBOT_PRESETS[id];
    const dhRows = cloneDHRows(preset.dh);
    const q = overrideQ ? [...overrideQ] : [...preset.readyPose];
    const fk = computeForwardKinematics(dhRows, q);
    set((s) => ({
      robotId: id,
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: preset.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      matrixViewSelection: 'ee',
      ikBranch: 0,
      lastIKResult: null,
      ...buildLabDefaults(dhRows, q, id),
      directMatrix: mat4Clone(fk.endEffector),
      isAnimatingDemo: false,
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: null,
    }));
  },

  setJointValue: (index, value) =>
    set((s) => {
      if (!Number.isFinite(value)) return s;
      const nextQ = [...s.q];
      const row = s.dhRows[index];
      nextQ[index] = row ? Math.max(row.min, Math.min(row.max, value)) : value;
      const nextState: Partial<LabState> = { q: nextQ, isAnimatingDemo: false };
      if (s.transformMode === 'robot') {
        const fk = computeForwardKinematics(s.dhRows, nextQ);
        nextState.directMatrix = mat4Clone(fk.endEffector);
      }
      return nextState;
    }),

  setAllJoints: (q) =>
    set((s) => {
      const nextState: Partial<LabState> = { q: [...q] };
      if (s.transformMode === 'robot') {
        const fk = computeForwardKinematics(s.dhRows, q);
        nextState.directMatrix = mat4Clone(fk.endEffector);
      }
      return nextState;
    }),

  setJointLimits: (index, min, max) =>
    set((s) => {
      if (!Number.isFinite(min) || !Number.isFinite(max) || min >= max) return s;
      const nextDH = s.dhRows.map((row, idx) =>
        idx === index ? { ...row, min, max } : row
      );
      const nextQ = s.q.map((val, idx) =>
        idx === index ? Math.max(min, Math.min(max, val)) : val
      );
      const fk = computeForwardKinematics(nextDH, nextQ);
      return {
        dhRows: nextDH,
        q: nextQ,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
      };
    }),

  setBaseDimensions: (height, radius) =>
    set((s) => ({
      baseHeight: Number.isFinite(height) ? Math.max(0.04, Math.min(0.85, height)) : s.baseHeight,
      baseRadius: Number.isFinite(radius) ? Math.max(0.1, Math.min(0.26, radius)) : s.baseRadius,
    })),

  resetHome: () => {
    const s = get();
    const preset = ROBOT_PRESETS[s.robotId];
    const dhRows = cloneDHRows(preset.dh);
    const q = [...preset.readyPose];
    const fk = computeForwardKinematics(dhRows, q);
    set({
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: preset.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      matrixViewSelection: 'ee',
      isAnimatingDemo: false,
      lastIKResult: null,
      ...buildLabDefaults(dhRows, q, s.robotId),
      transformMode: 'robot',
      directMatrix: mat4Clone(fk.endEffector),
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: `Reset ${preset.shortName} to default dimensions and home pose.`,
    });
  },

  setSelectedFrameIndex: (index) =>
    set((s) => ({
      selectedFrameIndex: Math.max(0, Math.min(s.dhRows.length, index)),
    })),

  setMatrixViewSelection: (sel) =>
    set((s) => {
      const next: Partial<LabState> = { matrixViewSelection: sel };
      if (sel === 'ee') {
        next.selectedFrameIndex = s.dhRows.length;
      } else if (sel.startsWith('frame-')) {
        const idx = Number(sel.replace('frame-', ''));
        if (Number.isFinite(idx)) {
          next.selectedFrameIndex = Math.max(0, Math.min(s.dhRows.length, idx));
        }
      }
      return next;
    }),

  setLeftPanelOpen: (open) => set({ leftPanelOpen: open }),
  setRightPanelOpen: (open) => set({ rightPanelOpen: open }),
  toggleLeftPanel: () => set((s) => ({ leftPanelOpen: !s.leftPanelOpen })),
  toggleRightPanel: () => set((s) => ({ rightPanelOpen: !s.rightPanelOpen })),
  setGuideSectionOpen: (open) => set({ guideSectionOpen: open }),
  setActiveInspectorTab: (tab) =>
    set((s) => {
      const isMobileTab = tab.startsWith('mobile-');
      const isVisionTab = tab.startsWith('vision-');
      const isMultiTab = tab === 'multi-robot' || tab === 'grasp';
      const next: Partial<LabState> = {
        activeInspectorTab: tab,
        showIKTarget: tab === 'ik' ? true : s.showIKTarget,
      };
      if (isMobileTab) {
        next.mobileModeEnabled = true;
        next.multiRobotEnabled = false;
        if (!s.lidarScan) {
          const scan = simulateLidarScan(s.mobilePose, s.mobileObstacles, s.lidarConfig, 0);
          next.lidarScan = scan;
          next.occupancyGrid = updateGridFromLidarScan(s.occupancyGrid, scan);
        }
      } else if (isVisionTab) {
        next.showAssemblyWorkstation = true;
        next.showCameraFrustum = true;
        if (tab === 'vision-mission' || tab === 'vision-bt') {
          next.mobileModeEnabled = true;
          next.multiRobotEnabled = false;
          if (!s.lidarScan) {
            const scan = simulateLidarScan(s.mobilePose, s.mobileObstacles, s.lidarConfig, 0);
            next.lidarScan = scan;
            next.occupancyGrid = updateGridFromLidarScan(s.occupancyGrid, scan);
          }
        } else if (tab === 'vision-servo') {
          next.mobileModeEnabled = false;
          next.multiRobotEnabled = false;
        }
        next.visionCaptureNonce = s.visionCaptureNonce + 1;
      } else if (isMultiTab) {
        next.mobileModeEnabled = false;
      } else if (s.mobileModeEnabled) {
        next.mobileModeEnabled = false;
      }
      return next;
    }),

  setIKTargetField: (field, value) =>
    set((s) => ({
      ikTarget: { ...s.ikTarget, [field]: value },
    })),

  syncIKTargetFromEE: () =>
    set((s) => ({
      ikTarget: fkToTargetPose(s.dhRows, s.q, s.robotId),
      ikReport: null,
      statusMessage: 'Synced IK target pose from current end-effector.',
    })),

  solveIKTarget: () => {
    const s = get();
    const t = s.ikTarget;
    const orientation = t.useOrientation ? rpyToMat3(t.roll, t.pitch, t.yaw) : undefined;
    const report = solveAllInverseKinematics(
      s.robotId,
      s.dhRows,
      {
        position: [t.x, t.y, t.z],
        orientation,
        yaw: s.robotId === 'scara' ? t.yaw : undefined,
      },
      s.q,
      s.isCustomDH
    );

    const best = report.solutions[0] ?? null;
    if (best && best.success) {
      const fk = computeForwardKinematics(s.dhRows, best.q);
      set({
        q: best.q,
        ikReport: report,
        selectedIKIndex: 0,
        lastIKResult: best,
        showIKTarget: true,
        isAnimatingDemo: false,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        statusMessage: report.summary,
      });
    } else {
      set({
        ikReport: report,
        selectedIKIndex: 0,
        lastIKResult: best,
        showIKTarget: true,
        statusMessage: report.summary,
      });
    }
    return report;
  },

  selectIKSolution: (index) =>
    set((s) => {
      const sol = s.ikReport?.solutions[index];
      if (!sol) return s;
      if (!sol.success) {
        return {
          selectedIKIndex: index,
          lastIKResult: sol,
          statusMessage: sol.message,
        };
      }
      const fk = computeForwardKinematics(s.dhRows, sol.q);
      return {
        q: sol.q,
        selectedIKIndex: index,
        lastIKResult: sol,
        isAnimatingDemo: false,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        statusMessage: `Applied branch: ${sol.branchLabel}`,
      };
    }),

  setShowIKTarget: (show) => set({ showIKTarget: show }),

  setJointVelocity: (index, value) =>
    set((s) => {
      if (!Number.isFinite(value)) return s;
      const next = [...s.qDot];
      while (next.length < s.dhRows.length) next.push(0);
      next[index] = Math.max(-5, Math.min(5, value));
      return { qDot: next };
    }),

  resetJointVelocities: () =>
    set((s) => ({
      qDot: new Array(s.dhRows.length).fill(0),
    })),

  setWorkspaceDensity: (count) =>
    set({
      workspaceDensity: Number.isFinite(count)
        ? Math.max(100, Math.min(3000, Math.round(count)))
        : 700,
    }),

  setLinkMass: (index, mass) =>
    set((s) => {
      const next = s.linkInertialParams.map((item, idx) =>
        idx === index ? { ...item, mass } : item
      );
      return { linkInertialParams: next };
    }),

  setLinkFriction: (index, kind, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = s.linkInertialParams.map((item, idx) =>
        idx === index
          ? {
              ...item,
              ...(kind === 'viscous'
                ? { viscousFriction: Math.max(0, val) }
                : { coulombFriction: Math.max(0, val) }),
            }
          : item
      );
      return { linkInertialParams: next };
    }),

  setGravityVec: (g) =>
    set((s) => ({
      gravityVec: g.every(Number.isFinite) ? [g[0], g[1], g[2]] : s.gravityVec,
    })),

  setDynamicsIncludeFriction: (v) => set({ dynamicsIncludeFriction: v }),

  setDynQDot: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = [...s.dynQDot];
      while (next.length < s.dhRows.length) next.push(0);
      next[index] = Math.max(-10, Math.min(10, val));
      return { dynQDot: next };
    }),

  setDynQDDot: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = [...s.dynQDDot];
      while (next.length < s.dhRows.length) next.push(0);
      next[index] = Math.max(-25, Math.min(25, val));
      return { dynQDDot: next };
    }),

  resetInertialDefaults: () =>
    set((s) => ({
      linkInertialParams: getDefaultInertialParams(s.dhRows, s.robotId),
      gravityVec: [...DEFAULT_EARTH_GRAVITY],
      dynQDot: new Array(s.dhRows.length).fill(0),
      dynQDDot: new Array(s.dhRows.length).fill(0),
      statusMessage: 'Restored educational illustrative inertial parameters and Earth gravity.',
    })),

  setTrajMethod: (m) => set({ trajMethod: m, trajResult: null, trajPlaying: false, trajTime: 0 }),

  setTrajStartQ: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const row = s.dhRows[index];
      const next = [...s.trajStartQ];
      next[index] = row ? Math.max(row.min, Math.min(row.max, val)) : val;
      return { trajStartQ: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  setTrajTargetQ: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const row = s.dhRows[index];
      const next = [...s.trajTargetQ];
      next[index] = row ? Math.max(row.min, Math.min(row.max, val)) : val;
      return { trajTargetQ: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  setTrajDuration: (dur) =>
    set({
      trajDuration: Number.isFinite(dur) ? Math.max(0.2, Math.min(10, dur)) : 2.5,
      trajResult: null,
      trajPlaying: false,
      trajTime: 0,
    }),

  setTrajVMax: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val) || val <= 0) return s;
      const next = [...s.trajVMax];
      next[index] = Math.max(0.05, Math.min(15, val));
      return { trajVMax: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  setTrajAMax: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val) || val <= 0) return s;
      const next = [...s.trajAMax];
      next[index] = Math.max(0.1, Math.min(30, val));
      return { trajAMax: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  generateTrajectory: () => {
    const s = get();
    const res = planMultiJointTrajectory({
      method: s.trajMethod,
      startQ: s.trajStartQ,
      targetQ: s.trajTargetQ,
      vMax: s.trajVMax,
      aMax: s.trajAMax,
      duration: s.trajDuration,
      sampleCount: 160,
    });
    const first = res.evaluateAt(0);
    set({
      trajResult: res,
      trajPlaying: false,
      trajTime: 0,
      q: first.q,
      isAnimatingDemo: false,
      statusMessage: res.durationExtended
        ? `Trajectory synced to ${res.duration.toFixed(2)} s to respect velocity/acceleration limits.`
        : `Generated ${res.method} trajectory (${res.duration.toFixed(2)} s).`,
    });
    return res;
  },

  setTrajPlaying: (playing) =>
    set((s) => {
      if (!s.trajResult) return { trajPlaying: false };
      if (playing && s.trajTime >= s.trajResult.duration - 1e-4) {
        const startSample = s.trajResult.evaluateAt(0);
        return { trajPlaying: true, trajTime: 0, q: startSample.q, ctrlPlaying: false };
      }
      return { trajPlaying: playing, ctrlPlaying: false };
    }),

  setTrajTime: (t) =>
    set((s) => {
      if (!s.trajResult) return { trajTime: 0, trajPlaying: false };
      const clamped = Math.max(0, Math.min(s.trajResult.duration, t));
      const sample = s.trajResult.evaluateAt(clamped);
      const fk = computeForwardKinematics(s.dhRows, sample.q);
      return {
        trajTime: clamped,
        q: sample.q,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        ...(clamped >= s.trajResult.duration ? { trajPlaying: false } : {}),
      };
    }),

  setTrajSpeed: (speed) =>
    set({ trajSpeed: Number.isFinite(speed) ? Math.max(0.25, Math.min(4, speed)) : 1 }),

  resetTrajectoryPlayback: () =>
    set((s) => {
      const q0 = s.trajResult ? s.trajResult.evaluateAt(0).q : [...s.trajStartQ];
      const fk = computeForwardKinematics(s.dhRows, q0);
      return {
        trajPlaying: false,
        trajTime: 0,
        q: q0,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
      };
    }),

  setCtrlGain: (index, field, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = s.ctrlGains.map((g, idx) =>
        idx === index
          ? { ...g, [field]: field === 'effortLimit' ? Math.max(0.5, val) : Math.max(0, val) }
          : g
      );
      return { ctrlGains: next };
    }),

  setCtrlGravityComp: (v) => set({ ctrlGravityComp: v }),
  setCtrlEnforceLimits: (v) => set({ ctrlEnforceLimits: v }),
  setCtrlDuration: (dur) =>
    set({ ctrlDuration: Number.isFinite(dur) ? Math.max(0.4, Math.min(8, dur)) : 2.5 }),

  runClosedLoopSimulation: () => {
    const s = get();
    const traj =
      s.trajResult ??
      planMultiJointTrajectory({
        method: s.trajMethod,
        startQ: s.trajStartQ,
        targetQ: s.trajTargetQ,
        vMax: s.trajVMax,
        aMax: s.trajAMax,
        duration: Math.min(s.trajDuration, s.ctrlDuration),
        sampleCount: 120,
      });

    const simDur = Math.max(s.ctrlDuration, traj.duration);
    let res: ClosedLoopSimResult;
    if (s.ctrlArchitecture === 'computed-torque' || Math.abs(s.ctrlMismatchScale - 1.0) > 1e-6) {
      const adv = simulateAdvancedController({
        architecture: s.ctrlArchitecture,
        dhRows: s.dhRows,
        plantLinks: s.linkInertialParams,
        controllerLinks:
          Math.abs(s.ctrlMismatchScale - 1.0) > 1e-6
            ? scaleLinkInertialParams(s.linkInertialParams, s.ctrlMismatchScale)
            : s.linkInertialParams,
        initialQ: s.trajStartQ,
        referenceStateAt: (t) => {
          const smp = traj.evaluateAt(Math.min(t, traj.duration));
          const pastEnd = t > traj.duration;
          return {
            q: smp.q,
            qDot: pastEnd ? smp.qDot.map(() => 0) : smp.qDot,
            qDDot: pastEnd ? smp.qDDot.map(() => 0) : smp.qDDot,
          };
        },
        gains: s.ctrlGains,
        gravity: s.gravityVec,
        enforceEffortLimits: s.ctrlEnforceLimits,
        includePlantFriction: s.dynamicsIncludeFriction,
        compensateFriction: s.dynamicsIncludeFriction,
        duration: simDur,
        dt: s.dhRows.length >= 4 ? 0.002 : 0.004,
      });
      res = {
        status: adv.status,
        statusMessage: adv.statusMessage,
        dt: adv.dt,
        duration: adv.duration,
        idealizedUnlimitedEffort: !s.ctrlEnforceLimits,
        samples: adv.samples,
        jointMetrics: adv.jointMetrics,
        warnings: adv.warnings,
      };
    } else {
      res = simulateClosedLoopControl({
        dhRows: s.dhRows,
        links: s.linkInertialParams,
        initialQ: s.trajStartQ,
        referenceAt: (t) => traj.evaluateAt(Math.min(t, traj.duration)).q,
        gains: s.ctrlGains,
        gravity: s.gravityVec,
        gravityCompensation: s.ctrlGravityComp,
        enforceEffortLimits: s.ctrlEnforceLimits,
        includeFriction: s.dynamicsIncludeFriction,
        duration: simDur,
        dt: s.dhRows.length >= 4 ? 0.002 : 0.004,
      });
    }

    const first = res.samples[0];
    set({
      ctrlSimResult: res,
      ctrlPlaying: false,
      ctrlPlayTime: 0,
      ...(first ? { q: [...first.q] } : {}),
      statusMessage: res.statusMessage,
    });
    return res;
  },

  setCtrlPlaying: (playing) =>
    set((s) => {
      if (!s.ctrlSimResult || s.ctrlSimResult.samples.length === 0) {
        return { ctrlPlaying: false };
      }
      if (playing && s.ctrlPlayTime >= s.ctrlSimResult.duration - 1e-4) {
        return { ctrlPlaying: true, ctrlPlayTime: 0, trajPlaying: false };
      }
      return { ctrlPlaying: playing, trajPlaying: false };
    }),

  setCtrlPlayTime: (t) =>
    set((s) => {
      const sim = s.ctrlSimResult;
      if (!sim || sim.samples.length === 0) return { ctrlPlayTime: 0, ctrlPlaying: false };
      const clamped = Math.max(0, Math.min(sim.duration, t));
      const idx = Math.min(
        sim.samples.length - 1,
        Math.round((clamped / Math.max(1e-4, sim.duration)) * (sim.samples.length - 1))
      );
      const qSample = sim.samples[idx].q;
      const fk = computeForwardKinematics(s.dhRows, qSample);
      return {
        ctrlPlayTime: clamped,
        q: [...qSample],
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        ...(clamped >= sim.duration ? { ctrlPlaying: false } : {}),
      };
    }),

  resetControlDefaults: () =>
    set((s) => ({
      ctrlGains: defaultScaledControlGains(s.dhRows),
      ctrlGravityComp: true,
      ctrlEnforceLimits: true,
      ctrlDuration: 2.5,
      ctrlSimResult: null,
      ctrlPlaying: false,
      ctrlPlayTime: 0,
      statusMessage: 'Restored default per-joint PID gains and effort limits.',
    })),

  updateDHParam: (rowIndex, field, value) =>
    set((s) => {
      if (!Number.isFinite(value)) return s;
      const nextDH = s.dhRows.map((row, idx) =>
        idx === rowIndex ? { ...row, [field]: value } : row
      );
      const nextQ = s.q.map((val, idx) => {
        const r = nextDH[idx];
        return Math.max(r.min, Math.min(r.max, val));
      });
      const fk = computeForwardKinematics(nextDH, nextQ);
      return {
        dhRows: nextDH,
        q: nextQ,
        isCustomDH: true,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        trailNonce: s.trailNonce + 1,
      };
    }),

  resetDHToPreset: () => {
    const s = get();
    const preset = ROBOT_PRESETS[s.robotId];
    const dhRows = cloneDHRows(preset.dh);
    const q = [...preset.readyPose];
    const fk = computeForwardKinematics(dhRows, q);
    set({
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: preset.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      directMatrix: mat4Clone(fk.endEffector),
      trailNonce: s.trailNonce + 1,
      statusMessage: `Restored default ${preset.shortName} DH parameters.`,
    });
  },

  setTransformMode: (mode) =>
    set((s) => {
      if (mode === 'direct-matrix') {
        return { transformMode: mode };
      }
      const fk = computeForwardKinematics(s.dhRows, s.q);
      return {
        transformMode: mode,
        directMatrix: mat4Clone(fk.endEffector),
      };
    }),

  setDirectMatrixCell: (row, col, value) =>
    set((s) => {
      if (row < 0 || row > 3 || col < 0 || col > 3 || !Number.isFinite(value)) {
        return s;
      }
      // Never silently alter invalid matrix values
      const next = mat4Clone(s.directMatrix);
      next[row][col] = value;
      return {
        transformMode: 'direct-matrix',
        directMatrix: next,
      };
    }),

  resetDirectMatrixIdentity: () =>
    set({
      transformMode: 'direct-matrix',
      directMatrix: mat4Identity(),
      statusMessage: 'Direct matrix reset to 4×4 identity I₄.',
    }),

  syncDirectMatrixFromFK: () =>
    set((s) => {
      const fk = computeForwardKinematics(s.dhRows, s.q);
      return {
        directMatrix: mat4Clone(fk.endEffector),
        statusMessage: 'Copied physical end-effector transform into Direct Matrix Mode.',
      };
    }),

  projectDirectMatrixToSE3: () =>
    set((s) => ({
      directMatrix: projectToSE3(s.directMatrix),
      statusMessage: 'Projected matrix onto nearest valid SE(3) rigid transformation.',
    })),

  perturbDirectMatrixShear: () =>
    set((s) => {
      const m = mat4Clone(s.directMatrix);
      m[0][1] = Number((m[0][1] + 0.35).toFixed(4));
      m[1][1] = Number((m[1][1] * 1.18).toFixed(4));
      return {
        transformMode: 'direct-matrix',
        directMatrix: m,
        statusMessage: 'Applied shear perturbation to demonstrate SE(3) rigid validation.',
      };
    }),

  applyDirectMatrixViaIK: () => {
    const s = get();
    const val = validateSE3(s.directMatrix);
    if (!val.isValidSE3) {
      const fail: IKResult = {
        success: false,
        method: 'Analytical',
        q: s.q,
        branchLabel: 'Blocked (Invalid SE(3))',
        positionError: NaN,
        orientationError: NaN,
        withinLimits: false,
        fkVerified: false,
        message: `Blocked: matrix is ${val.classification}. Project to SE(3) before solving IK.`,
      };
      set({ lastIKResult: fail, statusMessage: fail.message });
      return fail;
    }

    const pos = mat4ExtractP(s.directMatrix);
    const ori = mat4ExtractR(s.directMatrix);
    const res = solveInverseKinematics(
      s.robotId,
      s.dhRows,
      { position: pos, orientation: ori, branchIndex: s.ikBranch },
      s.q,
      s.isCustomDH
    );
    if (res.success) {
      set({ q: res.q, lastIKResult: res, isAnimatingDemo: false, statusMessage: res.message });
    } else {
      set({ lastIKResult: res, statusMessage: res.message });
    }
    return res;
  },

  setShowAxis: (v) => set({ showAxis: v }),
  setShowWorldFrame: (v) => set({ showWorldFrame: v }),
  setShowJointFrames: (v) => set({ showJointFrames: v }),
  setShowEEFrame: (v) => set({ showEEFrame: v }),
  setShowGroundGrid: (v) => set({ showGroundGrid: v }),
  setShowLabels: (v) => set({ showLabels: v }),
  setShowWorkspace: (v) => set({ showWorkspace: v }),
  setShowTrail: (v) => set({ showTrail: v }),
  setShowCollisionProxies: (v) => set({ showCollisionProxies: v }),
  setShowObstacles: (v) => set({ showObstacles: v }),
  setShowComMarkers: (v) => set({ showComMarkers: v }),
  setShowEEVelocityVectors: (v) => set({ showEEVelocityVectors: v }),
  setShowTorqueIndicators: (v) => set({ showTorqueIndicators: v }),
  setShowDesiredVsActualPath: (v) => set({ showDesiredVsActualPath: v }),
  setShowSingularityIndicator: (v) => set({ showSingularityIndicator: v }),

  setCartMethod: (m) => set({ cartMethod: m }),
  setCartDuration: (d) => set({ cartDuration: Math.max(0.2, Math.min(30, d)) }),
  setCartSamplesPerSeg: (n) => set({ cartSamplesPerSeg: Math.max(4, Math.min(80, Math.round(n))) }),
  setCartEnforceOrientation: (v) => set({ cartEnforceOrientation: v }),

  addCartWaypoint: () =>
    set((s) => {
      const fk = computeForwardKinematics(s.dhRows, s.q);
      const nextNum = s.cartWaypoints.length + 1;
      return {
        cartWaypoints: [
          ...s.cartWaypoints,
          {
            id: `wp-${Date.now()}-${nextNum}`,
            label: `Waypoint ${nextNum}`,
            position: [...fk.position] as Vec3,
            rpy: { ...fk.rpy },
          },
        ],
      };
    }),

  updateCartWaypoint: (id, patch) =>
    set((s) => ({
      cartWaypoints: s.cartWaypoints.map((w) => (w.id === id ? { ...w, ...patch } : w)),
    })),

  removeCartWaypoint: (id) =>
    set((s) => ({
      cartWaypoints:
        s.cartWaypoints.length > 2 ? s.cartWaypoints.filter((w) => w.id !== id) : s.cartWaypoints,
    })),

  resetCartWaypointsFromRobot: () =>
    set((s) => ({
      cartWaypoints: buildDefaultCartesianWaypoints(s.dhRows, s.q),
      cartResult: null,
      cartPlaying: false,
      cartPlayTime: 0,
      statusMessage: 'Reset Cartesian Start/End waypoints from current robot configuration.',
    })),

  planCartesianMotion: () => {
    const s = get();
    const res = planCartesianTrajectory({
      robotId: s.robotId,
      dhRows: s.dhRows,
      waypoints: s.cartWaypoints,
      initialQ: s.q,
      method: s.cartMethod,
      duration: s.cartDuration,
      samplesPerSegment: s.cartSamplesPerSeg,
      isCustomDH: s.isCustomDH,
      enforceOrientation: s.cartEnforceOrientation,
    });
    const first = res.samples[0];
    const colCheck = s.collisionCheckingEnabled
      ? validatePathCollisions(
          s.dhRows,
          res.samples.map((smp) => ({ t: smp.t, q: smp.q })),
          s.obstacles,
          s.robotId,
          s.baseHeight
        )
      : null;
    set({
      cartResult: res,
      pathCollisionReport: colCheck,
      cartPlaying: false,
      cartPlayTime: 0,
      ...(first && first.reachable ? { q: [...first.q] } : {}),
      statusMessage:
        res.failures.length > 0
          ? res.failures[0]
          : `Planned ${res.totalSamples} Cartesian samples (${res.completionPct.toFixed(0)}% reachable, max err ${(res.maxPosError * 1000).toFixed(2)} mm).`,
    });
    return res;
  },

  setCartPlaying: (playing) =>
    set((s) => {
      if (!s.cartResult || s.cartResult.samples.length === 0) return { cartPlaying: false };
      if (playing && s.cartPlayTime >= s.cartResult.duration - 1e-4) {
        return { cartPlaying: true, cartPlayTime: 0, trajPlaying: false, ctrlPlaying: false };
      }
      return { cartPlaying: playing, trajPlaying: false, ctrlPlaying: false };
    }),

  setCartPlayTime: (t) =>
    set((s) => {
      const res = s.cartResult;
      if (!res || res.samples.length === 0) return { cartPlayTime: 0, cartPlaying: false };
      const clamped = Math.max(0, Math.min(res.duration, t));
      let idx = 0;
      let bestDiff = Infinity;
      for (let i = 0; i < res.samples.length; i++) {
        const diff = Math.abs(res.samples[i].t - clamped);
        if (diff < bestDiff) {
          bestDiff = diff;
          idx = i;
        }
      }
      const qSample = res.samples[idx].q;
      const fk = computeForwardKinematics(s.dhRows, qSample);
      return {
        cartPlayTime: clamped,
        q: [...qSample],
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        ...(clamped >= res.duration ? { cartPlaying: false } : {}),
      };
    }),

  setCollisionCheckingEnabled: (v) => set({ collisionCheckingEnabled: v }),

  addObstacle: (shape) =>
    set((s) => {
      const n = s.obstacles.length + 1;
      const label =
        shape === 'sphere'
          ? `Obstacle ${n} (Sphere)`
          : shape === 'box'
          ? `Obstacle ${n} (Box)`
          : `Obstacle ${n} (Capsule)`;
      return {
        showObstacles: true,
        obstacles: [
          ...s.obstacles,
          {
            id: `obs-${Date.now()}-${n}`,
            label,
            shape,
            enabled: true,
            visible: true,
            center: [0.35 + n * 0.05, 0.25, 0.2],
            radius: 0.08,
            halfExtents: [0.09, 0.09, 0.09],
            capsuleEndB: [0.35 + n * 0.05, 0.25, 0.35],
            capsuleAxis: 'z',
            capsuleLength: 0.26,
          },
        ],
      };
    }),

  updateObstacle: (id, patch) =>
    set((s) => ({
      obstacles: s.obstacles.map((o) => (o.id === id ? { ...o, ...patch } : o)),
    })),

  removeObstacle: (id) =>
    set((s) => ({
      obstacles: s.obstacles.filter((o) => o.id !== id),
    })),

  validateActivePathCollisions: (source) => {
    const s = get();
    const rawSamples =
      source === 'cartesian' && s.cartResult
        ? s.cartResult.samples.map((smp) => ({ t: smp.t, q: smp.q }))
        : s.trajResult
        ? s.trajResult.samples.map((smp) => ({ t: smp.t, q: smp.q }))
        : [{ t: 0, q: s.q }];
    const report = validatePathCollisions(s.dhRows, rawSamples, s.obstacles, s.robotId, s.baseHeight);
    set({
      pathCollisionReport: report,
      statusMessage: report.hasCollision
        ? `Collision detected at sample #${report.firstCollisionSample} (t=${report.firstCollisionTime?.toFixed(2)}s): ${report.collidingLinks.join(', ')}`
        : `Path collision-free across ${report.totalSamples} sample(s) (min clearance ${(report.minClearance * 1000).toFixed(1)} mm).`,
    });
    return report;
  },

  setCtrlArchitecture: (arch) =>
    set({
      ctrlArchitecture: arch,
      ctrlGravityComp: arch !== 'pid',
    }),

  setCtrlMismatchScale: (scale) =>
    set({ ctrlMismatchScale: Math.max(0.25, Math.min(2.5, scale)) }),

  runControllerComparison: () => {
    const s = get();
    const traj =
      s.trajResult ??
      planMultiJointTrajectory({
        method: s.trajMethod,
        startQ: s.trajStartQ,
        targetQ: s.trajTargetQ,
        vMax: s.trajVMax,
        aMax: s.trajAMax,
        duration: Math.min(s.trajDuration, s.ctrlDuration),
        sampleCount: 120,
      });
    const simDur = Math.max(s.ctrlDuration, traj.duration);
    const report = compareControllers({
      dhRows: s.dhRows,
      plantLinks: s.linkInertialParams,
      controllerMassScale: s.ctrlMismatchScale,
      initialQ: s.trajStartQ,
      referenceStateAt: (t) => {
        const smp = traj.evaluateAt(Math.min(t, traj.duration));
        const pastEnd = t > traj.duration;
        return {
          q: smp.q,
          qDot: pastEnd ? smp.qDot.map(() => 0) : smp.qDot,
          qDDot: pastEnd ? smp.qDDot.map(() => 0) : smp.qDDot,
        };
      },
      gains: s.ctrlGains,
      gravity: s.gravityVec,
      enforceEffortLimits: s.ctrlEnforceLimits,
      includePlantFriction: s.dynamicsIncludeFriction,
      compensateFriction: s.dynamicsIncludeFriction,
      duration: simDur,
      dt: s.dhRows.length >= 4 ? 0.002 : 0.004,
    });
    const activeRun =
      s.ctrlArchitecture === 'computed-torque'
        ? report.computedTorque
        : s.ctrlArchitecture === 'pid-gravity'
        ? report.pidGravity
        : report.pid;
    set({
      ctrlComparisonReport: report,
      ctrlSimResult: {
        status: activeRun.status,
        statusMessage: activeRun.statusMessage,
        dt: activeRun.dt,
        duration: activeRun.duration,
        idealizedUnlimitedEffort: !s.ctrlEnforceLimits,
        samples: activeRun.samples,
        jointMetrics: activeRun.jointMetrics,
        warnings: activeRun.warnings,
      },
      ctrlPlaying: false,
      ctrlPlayTime: 0,
      statusMessage: `Compared PID, PID+G(q), and Computed-Torque (${simDur.toFixed(1)} s RK4).`,
    });
    return report;
  },

  setAnimatingDemo: (active) => set({ isAnimatingDemo: active }),
  toggleViewportFullscreen: () => set((s) => ({ isViewportFullscreen: !s.isViewportFullscreen })),
  setViewportFullscreen: (fs) => set({ isViewportFullscreen: fs }),
  triggerCameraPreset: (preset) =>
    set((s) => ({ cameraPreset: preset, cameraResetNonce: s.cameraResetNonce + 1 })),
  clearTrail: () => set((s) => ({ trailNonce: s.trailNonce + 1 })),

  saveConfiguration: () => {
    const s = get();
    const payload: SavedConfig = {
      robotId: s.robotId,
      dhRows: cloneDHRows(s.dhRows),
      isCustomDH: s.isCustomDH,
      q: [...s.q],
      baseHeight: s.baseHeight,
      baseRadius: s.baseRadius,
      transformMode: s.transformMode,
      directMatrix: mat4Clone(s.directMatrix),
      savedAt: new Date().toISOString(),
    };
    try {
      window.localStorage.setItem(STORAGE_KEY, JSON.stringify(payload));
      set({
        hasSavedConfig: true,
        statusMessage: `Saved ${ROBOT_PRESETS[s.robotId].shortName} configuration to browser storage.`,
      });
    } catch {
      set({ statusMessage: 'Could not write to browser storage in this context.' });
    }
  },

  restoreConfiguration: () => {
    try {
      const raw = window.localStorage.getItem(STORAGE_KEY);
      if (!raw) {
        set({ hasSavedConfig: false, statusMessage: 'No saved configuration found.' });
        return;
      }
      const parsed = JSON.parse(raw) as SavedConfig;
      if (!parsed.robotId || !ROBOT_PRESETS[parsed.robotId] || !Array.isArray(parsed.dhRows)) {
        set({ statusMessage: 'Saved configuration format was invalid.' });
        return;
      }
      const preset = ROBOT_PRESETS[parsed.robotId];
      const nextDH = cloneDHRows(parsed.dhRows);
      const nextQ = Array.isArray(parsed.q) ? [...parsed.q] : [...preset.readyPose];
      set((s) => ({
        robotId: parsed.robotId,
        dhRows: nextDH,
        isCustomDH: Boolean(parsed.isCustomDH),
        q: nextQ,
        baseHeight: Number.isFinite(parsed.baseHeight) ? parsed.baseHeight : preset.visualMountHeight,
        baseRadius: Number.isFinite(parsed.baseRadius) ? parsed.baseRadius : 0.16,
        selectedFrameIndex: nextDH.length,
        matrixViewSelection: 'ee',
        ...buildLabDefaults(nextDH, nextQ, parsed.robotId),
        transformMode: parsed.transformMode === 'direct-matrix' ? 'direct-matrix' : 'robot',
        directMatrix: parsed.directMatrix ? mat4Clone(parsed.directMatrix) : mat4Identity(),
        isAnimatingDemo: false,
        cameraPreset: 'iso',
        cameraResetNonce: s.cameraResetNonce + 1,
        trailNonce: s.trailNonce + 1,
        hasSavedConfig: true,
        statusMessage: `Restored saved ${preset.shortName} configuration.`,
      }));
    } catch {
      set({ statusMessage: 'Failed to restore saved configuration.' });
    }
  },

  clearStatusMessage: () => set({ statusMessage: null }),

  enterGuidedDemo: () => {
    const s = get();
    const snapshot = s.guidedDemoActive
      ? s.demoSnapshot
      : {
          robotId: s.robotId,
          dhRows: cloneDHRows(s.dhRows),
          isCustomDH: s.isCustomDH,
          q: [...s.q],
          baseHeight: s.baseHeight,
          baseRadius: s.baseRadius,
          transformMode: s.transformMode,
          directMatrix: mat4Clone(s.directMatrix),
          selectedFrameIndex: s.selectedFrameIndex,
          matrixViewSelection: s.matrixViewSelection,
          activeInspectorTab: s.activeInspectorTab,
          leftPanelOpen: s.leftPanelOpen,
          rightPanelOpen: s.rightPanelOpen,
          showIKTarget: s.showIKTarget,
          ikTarget: { ...s.ikTarget },
          showWorkspace: s.showWorkspace,
          showAxis: s.showAxis,
          showLabels: s.showLabels,
          multiRobotEnabled: s.multiRobotEnabled,
          mobileModeEnabled: s.mobileModeEnabled,
          showCameraFrustum: s.showCameraFrustum,
          showAssemblyWorkstation: s.showAssemblyWorkstation,
        };

    const bundle = computeGuidedDemoBundle();
    const puma = ROBOT_PRESETS['puma-560'];
    const dhRows = cloneDHRows(puma.dh);
    const q = [...bundle.readyQ];
    const fk = computeForwardKinematics(dhRows, q);

    set({
      guidedDemoActive: true,
      guidedDemoStage: 0,
      guidedDemoBundle: bundle,
      demoSnapshot: snapshot,
      multiRobotEnabled: false,
      mobileModeEnabled: false,
      showCameraFrustum: false,
      showAssemblyWorkstation: false,
      collabPlaying: false,
      plannerPlaying: false,
      mobileSimPlaying: false,
      mobileNavPlaying: false,
      mobileManipPlaying: false,
      servoPlaying: false,
      missionPlaying: false,
      robotId: 'puma-560',
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: puma.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      matrixViewSelection: 'ee',
      transformMode: 'robot',
      directMatrix: mat4Clone(fk.endEffector),
      activeInspectorTab: 'inspector',
      leftPanelOpen: true,
      rightPanelOpen: true,
      showAxis: true,
      showLabels: true,
      showIKTarget: false,
      ...buildLabDefaults(dhRows, q, 'puma-560'),
      showWorkspace: false,
      isAnimatingDemo: false,
      trajPlaying: false,
      ctrlPlaying: false,
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: 'Entered Guided Engineering Demonstration (PUMA 560).',
    });
  },

  setGuidedDemoStage: (stageIndex) => {
    const s = get();
    const clamped = Math.max(0, Math.min(GUIDED_DEMO_STAGES.length - 1, stageIndex));
    const bundle = s.guidedDemoBundle ?? computeGuidedDemoBundle();
    const stageSpec = GUIDED_DEMO_STAGES[clamped];
    const puma = ROBOT_PRESETS['puma-560'];
    const dhRows = s.robotId === 'puma-560' && !s.isCustomDH ? s.dhRows : cloneDHRows(puma.dh);

    let nextQ = [...bundle.readyQ];
    let showIKTarget = false;
    let ikTarget = s.ikTarget;
    let ikReport = s.ikReport;
    let qDot = new Array(6).fill(0);
    let trajResult = s.trajResult;
    let trajPlaying = false;
    let trajTime = 0;
    let ctrlSimResult = s.ctrlSimResult;
    let ctrlPlaying = false;
    let ctrlPlayTime = 0;

    if (clamped === 0) {
      nextQ = [...bundle.readyQ];
    } else if (clamped === 1 || clamped === 2) {
      nextQ = [...bundle.stage2Q];
    } else if (clamped === 3) {
      showIKTarget = true;
      ikReport = bundle.ikReport;
      ikTarget = {
        x: Number(bundle.ikTargetPos[0].toFixed(4)),
        y: Number(bundle.ikTargetPos[1].toFixed(4)),
        z: Number(bundle.ikTargetPos[2].toFixed(4)),
        roll: bundle.ikTargetRpy.roll,
        pitch: bundle.ikTargetRpy.pitch,
        yaw: bundle.ikTargetRpy.yaw,
        useOrientation: true,
      };
      nextQ = bundle.ikReport.solutions[0]?.q ? [...bundle.ikReport.solutions[0].q] : [...DEMO_TARGET_REF_Q];
    } else if (clamped === 4) {
      nextQ = [...bundle.stage2Q];
      qDot = [...DEMO_JOINT_VELOCITIES];
    } else if (clamped === 5) {
      trajResult = bundle.trajectory;
      trajTime = 0;
      trajPlaying = true;
      nextQ = [...bundle.readyQ];
    } else if (clamped === 6) {
      ctrlSimResult = bundle.controlSim;
      ctrlPlayTime = 0;
      ctrlPlaying = true;
      nextQ = bundle.controlSim.samples[0]?.q ? [...bundle.controlSim.samples[0].q] : [...bundle.readyQ];
    } else if (clamped === 7) {
      nextQ = [...DEMO_TARGET_REF_Q];
      ikReport = bundle.ikReport;
      trajResult = bundle.trajectory;
      ctrlSimResult = bundle.controlSim;
    }

    const fk = computeForwardKinematics(dhRows, nextQ);
    set({
      guidedDemoActive: true,
      guidedDemoStage: clamped,
      guidedDemoBundle: bundle,
      robotId: 'puma-560',
      dhRows,
      isCustomDH: false,
      q: nextQ,
      directMatrix: mat4Clone(fk.endEffector),
      transformMode: 'robot',
      matrixViewSelection: 'ee',
      activeInspectorTab: stageSpec.inspectorTab,
      showIKTarget,
      ikTarget,
      ikReport,
      selectedIKIndex: 0,
      qDot,
      trajMethod: 'quintic',
      trajStartQ: [...bundle.readyQ],
      trajTargetQ: [...DEMO_TARGET_REF_Q],
      trajDuration: 2.5,
      trajResult,
      trajPlaying,
      trajTime,
      ctrlGains: getDemoPumaGains(dhRows),
      ctrlGravityComp: true,
      ctrlEnforceLimits: true,
      ctrlDuration: 2.5,
      ctrlSimResult,
      ctrlPlaying,
      ctrlPlayTime,
      isAnimatingDemo: false,
    });
  },

  exitGuidedDemo: () => {
    const s = get();
    const snap = s.demoSnapshot;
    if (!snap) {
      set({
        guidedDemoActive: false,
        guidedDemoStage: 0,
        guidedDemoBundle: null,
        trajPlaying: false,
        ctrlPlaying: false,
      });
      return;
    }

    set({
      guidedDemoActive: false,
      guidedDemoStage: 0,
      guidedDemoBundle: null,
      demoSnapshot: null,
      robotId: snap.robotId,
      dhRows: cloneDHRows(snap.dhRows),
      isCustomDH: snap.isCustomDH,
      q: [...snap.q],
      baseHeight: snap.baseHeight,
      baseRadius: snap.baseRadius,
      transformMode: snap.transformMode,
      directMatrix: mat4Clone(snap.directMatrix),
      selectedFrameIndex: snap.selectedFrameIndex,
      matrixViewSelection: snap.matrixViewSelection,
      activeInspectorTab: snap.activeInspectorTab,
      leftPanelOpen: snap.leftPanelOpen,
      rightPanelOpen: snap.rightPanelOpen,
      ...buildLabDefaults(snap.dhRows, snap.q, snap.robotId),
      showIKTarget: snap.showIKTarget,
      ikTarget: { ...snap.ikTarget },
      showWorkspace: snap.showWorkspace,
      showAxis: snap.showAxis,
      showLabels: snap.showLabels,
      multiRobotEnabled: snap.multiRobotEnabled,
      mobileModeEnabled: snap.mobileModeEnabled,
      showCameraFrustum: snap.showCameraFrustum,
      showAssemblyWorkstation: snap.showAssemblyWorkstation,
      trajPlaying: false,
      ctrlPlaying: false,
      collabPlaying: false,
      plannerPlaying: false,
      mobileSimPlaying: false,
      mobileNavPlaying: false,
      mobileManipPlaying: false,
      servoPlaying: false,
      missionPlaying: false,
      isAnimatingDemo: false,
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: 'Exited Guided Demonstration and restored previous workbench configuration.',
    });
  },

  // Milestone 9 Actions
  setMultiRobotEnabled: (enabled) => set({ multiRobotEnabled: enabled }),

  setRobotInstanceModel: (instanceId, modelId) =>
    set((s) => {
      const nextInstances = s.robotInstances.map((inst) =>
        inst.id === instanceId
          ? createRobotInstance({
              id: inst.id,
              label: inst.label,
              modelId,
              basePosition: [
                inst.basePose.position[0],
                inst.basePose.position[1],
                ROBOT_PRESETS[modelId].visualMountHeight,
              ],
              baseYawRad: inst.basePose.rpy.yaw,
              accentColor: inst.accentColor,
            })
          : inst
      );
      return {
        robotInstances: nextInstances,
        collabSequence: null,
        collabState: null,
        collabPlaying: false,
        statusMessage: `Updated ${instanceId} model to ${ROBOT_PRESETS[modelId].shortName}.`,
      };
    }),

  setRobotInstanceJoint: (instanceId, jointIdx, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      let updatedInst: RobotInstance | null = null;
      const nextInstances = s.robotInstances.map((inst) => {
        if (inst.id !== instanceId) return inst;
        const row = inst.dhRows[jointIdx];
        if (!row) return inst;
        const clamped = Math.max(row.min, Math.min(row.max, val));
        const nextQ = inst.q.map((qVal, i) => (i === jointIdx ? clamped : qVal));
        updatedInst = { ...inst, q: nextQ };
        return updatedInst;
      });

      let nextObj = s.manipulatedObject;
      if (updatedInst && nextObj.graspState === 'grasped' && nextObj.attachedRobotId === instanceId) {
        const fk = computeRobotInstanceWorldFK(updatedInst);
        nextObj = updateGraspedObjectPose(nextObj, fk.worldEndEffector);
      }

      return { robotInstances: nextInstances, manipulatedObject: nextObj };
    }),

  setRobotInstanceBase: (instanceId, pos, yawRad) =>
    set((s) => {
      let updatedInst: RobotInstance | null = null;
      const nextInstances = s.robotInstances.map((inst) => {
        if (inst.id !== instanceId) return inst;
        const basePose = { position: [...pos] as Vec3, rpy: { roll: 0, pitch: 0, yaw: yawRad } };
        updatedInst = {
          ...inst,
          basePose,
          worldBaseTransform: buildWorldBaseTransform(basePose),
          baseHeight: Math.max(0.04, pos[2]),
        };
        return updatedInst;
      });
      let nextObj = s.manipulatedObject;
      if (updatedInst && nextObj.graspState === 'grasped' && nextObj.attachedRobotId === instanceId) {
        const fk = computeRobotInstanceWorldFK(updatedInst);
        nextObj = updateGraspedObjectPose(nextObj, fk.worldEndEffector);
      }
      return {
        robotInstances: nextInstances,
        manipulatedObject: nextObj,
        collabSequence: null,
        collabState: null,
      };
    }),

  setRobotInstanceVisible: (instanceId, visible) =>
    set((s) => ({
      robotInstances: s.robotInstances.map((inst) =>
        inst.id === instanceId ? { ...inst, visible } : inst
      ),
    })),

  updateManipulatedObject: (patch) =>
    set((s) => ({ manipulatedObject: { ...s.manipulatedObject, ...patch } })),

  manualGraspObject: (robotId) =>
    set((s) => {
      const inst = s.robotInstances.find((r) => r.id === robotId);
      if (!inst) return s;
      const fk = computeRobotInstanceWorldFK(inst);
      const nextObj = attachObjectToRobot(s.manipulatedObject, robotId, fk.worldEndEffector);
      return {
        manipulatedObject: nextObj,
        statusMessage: `Object attached rigidly to ${inst.label}.`,
      };
    }),

  manualReleaseObject: () =>
    set((s) => ({
      manipulatedObject: releaseObject(s.manipulatedObject),
      statusMessage: 'Object released at current world pose.',
    })),

  buildCollabSequenceAction: () => {
    const s = get();
    const robA = s.robotInstances[0];
    const robB = s.robotInstances[1];
    const seq = buildDualRobotCollabSequence(robA, robB);
    const eval0 = evaluateDualRobotCollabAtTime(seq, robA, robB, 0);
    const nextInstances = s.robotInstances.map((r, idx) =>
      idx === 0 ? { ...r, q: [...eval0.qA] } : idx === 1 ? { ...r, q: [...eval0.qB] } : r
    );
    set({
      multiRobotEnabled: true,
      collabSequence: seq,
      collabState: eval0,
      collabTime: 0,
      collabPlaying: false,
      robotInstances: nextInstances,
      manipulatedObject: {
        ...s.manipulatedObject,
        worldPose: eval0.objectWorldPose,
        graspState: eval0.objectOwner === 'free' ? 'free' : 'grasped',
        attachedRobotId: eval0.objectOwner === 'free' ? null : eval0.objectOwner,
      },
      statusMessage: seq.summary,
    });
    return seq;
  },

  setCollabPlaying: (playing) =>
    set((s) => {
      const seq = s.collabSequence;
      if (!seq) return { collabPlaying: false };
      if (playing && s.collabTime >= seq.totalDuration - 1e-4) {
        return { collabPlaying: true, collabTime: 0, trajPlaying: false, ctrlPlaying: false, cartPlaying: false };
      }
      return { collabPlaying: playing, trajPlaying: false, ctrlPlaying: false, cartPlaying: false };
    }),

  setCollabTime: (t) =>
    set((s) => {
      const seq = s.collabSequence;
      if (!seq) return { collabTime: 0, collabPlaying: false };
      const robA = s.robotInstances[0];
      const robB = s.robotInstances[1];
      const clamped = Math.max(0, Math.min(seq.totalDuration, t));
      const evalState = evaluateDualRobotCollabAtTime(seq, robA, robB, clamped);
      const nextInstances = s.robotInstances.map((r, idx) =>
        idx === 0 ? { ...r, q: [...evalState.qA] } : idx === 1 ? { ...r, q: [...evalState.qB] } : r
      );
      return {
        collabTime: clamped,
        collabState: evalState,
        robotInstances: nextInstances,
        manipulatedObject: {
          ...s.manipulatedObject,
          worldPose: evalState.objectWorldPose,
          graspState: evalState.objectOwner === 'free' ? 'free' : 'grasped',
          attachedRobotId: evalState.objectOwner === 'free' ? null : evalState.objectOwner,
          gripperOpening: evalState.objectOwner === 'free' ? 0.09 : 0.045,
        },
        ...(clamped >= seq.totalDuration ? { collabPlaying: false } : {}),
      };
    }),

  stepCollabStage: (dir) => {
    const s = get();
    const seq = s.collabSequence;
    if (!seq) return;
    const curStage = s.collabState?.stageIndex ?? 0;
    const nextStage = Math.max(0, Math.min(seq.stages.length - 1, curStage + dir));
    let targetT = 0;
    for (let i = 0; i < nextStage; i++) targetT += seq.stages[i].duration;
    s.setCollabTime(targetT + 0.01);
  },

  setGraspType: (t) => set({ graspType: t }),
  setGraspApproachM: (m) => set({ graspApproachM: Math.max(0.04, Math.min(0.35, m)) }),

  evaluateGraspAction: (robotId = 'robot-a') => {
    const s = get();
    const robot = s.robotInstances.find((r) => r.id === robotId) ?? s.robotInstances[0];
    const res = planAndEvaluateGrasp({
      robot,
      object: s.manipulatedObject,
      graspType: s.graspType,
      approachOffsetM: s.graspApproachM,
      obstacles: s.obstacles,
    });
    set({
      graspPlanResult: res,
      statusMessage: res.geometricallyFeasible
        ? `Grasp (${s.graspType}) feasible: alignment ${res.alignmentErrorDeg.toFixed(1)}°.`
        : res.notes[0] ?? 'Grasp failed geometric feasibility checks.',
    });
    return res;
  },

  setCalibConfig: (patch) => set(patch),

  runCalibrationAction: () => {
    const s = get();
    const pert = defaultPerturbationForRobot(s.dhRows);
    const res = runRobotCalibration({
      dhRows: s.dhRows,
      nominalBasePosition: [0, 0, s.baseHeight],
      truePerturbation: pert,
      poseCount: s.calibPoseCount,
      positionNoiseStdM: s.calibNoiseStdM,
      seed: s.calibSeed,
      estimateBaseOffset: s.calibEstBase,
      estimateToolOffset: s.calibEstTool,
    });
    set({ calibResult: res, statusMessage: res.statusMessage });
    return res;
  },

  setImpedanceConfig: (patch) => set(patch),

  runImpedanceAction: () => {
    const s = get();
    const fk = computeForwardKinematics(s.dhRows, s.q);
    const desired: Vec3 = [
      fk.position[0],
      fk.position[1],
      s.impWallEnabled ? s.impWallZ - 0.03 : fk.position[2] - 0.08,
    ];
    const res = simulateCartesianImpedance({
      dhRows: s.dhRows,
      qRefPose: s.q,
      desiredPosition: desired,
      initialPosition: [fk.position[0], fk.position[1], Math.max(fk.position[2], s.impWallZ + 0.08)],
      Md: [s.impMd, s.impMd, s.impMd],
      Bd: [s.impBd, s.impBd, s.impBd],
      Kd: [s.impKd, s.impKd, s.impKd],
      wallEnabled: s.impWallEnabled,
      wallAxis: 'z',
      wallCoordinate: s.impWallZ,
      wallNormalPositive: true,
      envStiffness: s.impEnvK,
      envDamping: s.impEnvB,
      duration: 2.5,
      dt: 0.002,
    });
    set({ impResult: res, statusMessage: res.statusMessage });
    return res;
  },

  setSensorConfig: (patch) => set(patch),

  runSensorAction: () => {
    const s = get();
    const rep = runSensorSimulationAndEstimation({
      duration: 3.0,
      motionFreqHz: 0.6,
      motionAmplitude: 0.8,
      encoderCfg: {
        bias: s.sensorBias,
        noiseStd: s.sensorNoiseStd,
        quantizationStep: s.sensorQuantStep,
        sampleRateHz: s.sensorRateHz,
        delaySamples: s.sensorDelaySteps,
        seed: s.sensorSeed,
      },
      movingAvgWindow: s.sensorMaWin,
      lowPassAlpha: s.sensorLpfAlpha,
      kalmanProcessAccelVar: 8.0,
      kalmanMeasVar: Math.max(1e-6, s.sensorNoiseStd * s.sensorNoiseStd),
      estimatedEncoderBiasCorrection: s.sensorBias,
    });
    set({
      sensorReport: rep,
      statusMessage: `Sensor Kalman Vel RMS ${(rep.kalmanVelRms * 1000).toFixed(1)} mrad/s vs Raw Diff ${(rep.rawFiniteDiffVelRms * 1000).toFixed(1)} mrad/s.`,
    });
    return rep;
  },

  setPlannerConfig: (patch) => set(patch),

  setPlannerGoalJoint: (idx, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const goal = [...s.plannerGoalQ];
      while (goal.length < s.dhRows.length) goal.push(s.dhRows[goal.length].home);
      const r = s.dhRows[idx];
      if (!r) return s;
      goal[idx] = Math.max(r.min, Math.min(r.max, val));
      return { plannerGoalQ: goal };
    }),

  runSamplingPlannerAction: () => {
    const s = get();
    const goalQ = s.dhRows.map((r, i) => s.plannerGoalQ[i] ?? s.trajTargetQ[i] ?? r.home);
    const cfg = {
      dhRows: s.dhRows,
      robotId: s.robotId,
      baseHeight: s.baseHeight,
      obstacles: s.obstacles,
      startQ: [...s.q],
      goalQ,
      seed: s.plannerSeed,
      maxIterations: s.plannerMaxIter,
      applySmoothing: s.plannerSmoothing,
      trajectoryDuration: 2.5,
    };
    const res = s.plannerType === 'RRT' ? planRRT(cfg) : planPRM(cfg);
    set({
      plannerResult: res,
      showPlannerOverlay: true,
      plannerPlaying: false,
      plannerPlayTime: 0,
      statusMessage: res.statusMessage,
    });
    return res;
  },

  setPlannerPlaying: (playing) =>
    set((s) => {
      if (!s.plannerResult || !s.plannerResult.success || s.plannerResult.finalPathQ.length < 2) {
        return { plannerPlaying: false };
      }
      if (playing && s.plannerPlayTime >= 2.5 - 1e-4) {
        return { plannerPlaying: true, plannerPlayTime: 0, trajPlaying: false, ctrlPlaying: false, collabPlaying: false };
      }
      return { plannerPlaying: playing, trajPlaying: false, ctrlPlaying: false, collabPlaying: false };
    }),

  setPlannerPlayTime: (t) =>
    set((s) => {
      const res = s.plannerResult;
      if (!res || !res.success || res.finalPathQ.length < 2) return { plannerPlayTime: 0, plannerPlaying: false };
      const clamped = Math.max(0, Math.min(2.5, t));
      const u = clamped / 2.5;
      const segs = res.finalPathQ.length - 1;
      const scaled = u * segs;
      const i0 = Math.min(segs - 1, Math.floor(scaled));
      const f = scaled - i0;
      const qA = res.finalPathQ[i0];
      const qB = res.finalPathQ[i0 + 1];
      const qSample = qA.map((v, i) => v + f * (qB[i] - v));
      const fk = computeForwardKinematics(s.dhRows, qSample);
      return {
        plannerPlayTime: clamped,
        q: qSample,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        ...(clamped >= 2.5 ? { plannerPlaying: false } : {}),
      };
    }),

  // Milestone 10 Mobile Robotics & Autonomy Actions
  setMobileModeEnabled: (enabled) =>
    set((s) => {
      const next: Partial<LabState> = {
        mobileModeEnabled: enabled,
        ...(enabled ? { multiRobotEnabled: false } : { mobileSimPlaying: false, mobileNavPlaying: false, mobileManipPlaying: false }),
      };
      if (enabled && !s.lidarScan) {
        const scan = simulateLidarScan(s.mobilePose, s.mobileObstacles, s.lidarConfig, 0);
        next.lidarScan = scan;
        next.occupancyGrid = updateGridFromLidarScan(s.occupancyGrid, scan);
      }
      return next;
    }),

  setMobileRobotParams: (patch) =>
    set((s) => {
      const candidate = { ...s.mobileRobotParams, ...patch };
      if (candidate.wheelRadius <= 0 || candidate.wheelSeparation <= 0) return s;
      return {
        mobileRobotParams: candidate,
        lidarConfig: { ...s.lidarConfig, mountOffset: [...candidate.lidarMountOffset] },
      };
    }),

  setMobileCommand: (patch) =>
    set((s) => {
      const nextCmd = { ...s.mobileCommand, ...patch };
      const r = s.mobileRobotParams.wheelRadius;
      const L = s.mobileRobotParams.wheelSeparation;
      if (nextCmd.mode === 'wheel-speeds') {
        const tw = wheelSpeedsToTwist(nextCmd.omegaL, nextCmd.omegaR, r, L);
        nextCmd.v = tw.v;
        nextCmd.omega = tw.omega;
      } else {
        const wL = (nextCmd.v - 0.5 * L * nextCmd.omega) / r;
        const wR = (nextCmd.v + 0.5 * L * nextCmd.omega) / r;
        nextCmd.omegaL = wL;
        nextCmd.omegaR = wR;
      }
      return { mobileCommand: nextCmd };
    }),

  setMobilePose: (pose) =>
    set((s) => {
      const wrapped = { x: pose.x, y: pose.y, theta: wrapAngle(pose.theta) };
      const scan = simulateLidarScan(wrapped, s.mobileObstacles, s.lidarConfig, s.lidarScanNonce + 1);
      return {
        mobilePose: wrapped,
        lidarScan: scan,
        lidarScanNonce: s.lidarScanNonce + 1,
        occupancyGrid: updateGridFromLidarScan(s.occupancyGrid, scan),
      };
    }),

  setMobileSimPlaying: (playing) =>
    set({
      mobileSimPlaying: playing,
      mobileNavPlaying: false,
      mobileManipPlaying: false,
    }),

  setMobileSimSpeed: (speed) =>
    set({ mobileSimSpeed: Math.max(0.25, Math.min(3.0, speed)) }),

  tickMobileSimulation: (dt) =>
    set((s) => {
      if (!s.mobileSimPlaying) return s;
      const effDt = Math.min(0.1, Math.max(0.004, dt * s.mobileSimSpeed));
      const cmd = resolveClampedMobileCommand(s.mobileCommand, s.mobileRobotParams);
      const nextPose = stepDiffDriveRK4(s.mobilePose, cmd.v, cmd.omega, effDt);
      const nextTime = s.mobileSimTime + effDt;

      // Deterministic pseudo-random encoder jitter from step count for educational odom vs EKF comparison
      const stepIdx = s.lidarScanNonce + 1;
      const pseudoA = Math.sin(stepIdx * 12.9898) * 0.5;
      const pseudoB = Math.cos(stepIdx * 78.233) * 0.5;
      const omLMeas = cmd.omegaL * (1 + s.localizationConfig.wheelBiasLeftPct) + s.localizationConfig.encoderNoiseStd * pseudoA;
      const omRMeas = cmd.omegaR * (1 + s.localizationConfig.wheelBiasRightPct) + s.localizationConfig.encoderNoiseStd * pseudoB;
      const nextOdom = stepWheelOdometry(s.mobileOdomPose, omLMeas, omRMeas, effDt, s.mobileRobotParams);
      let nextEkf = ekfPredictStep(s.mobileEkfState, omLMeas, omRMeas, effDt, s.localizationConfig, s.mobileRobotParams);

      if (stepIdx % 4 === 0) {
        for (const lm of DEFAULT_LOCALIZATION_LANDMARKS) {
          const dx = lm.x - nextPose.x;
          const dy = lm.y - nextPose.y;
          const dist = Math.hypot(dx, dy);
          if (dist <= s.localizationConfig.maxLandmarkRange) {
            const bear = wrapAngle(Math.atan2(dy, dx) - nextPose.theta);
            nextEkf = ekfUpdateLandmark(
              nextEkf,
              lm,
              {
                landmarkId: lm.id,
                range: Math.max(0.1, dist + s.localizationConfig.landmarkRangeNoiseStd * pseudoA * 0.4),
                bearing: wrapAngle(bear + s.localizationConfig.landmarkBearingNoiseStd * pseudoB * 0.4),
                valid: true,
              },
              s.localizationConfig.landmarkRangeNoiseStd,
              s.localizationConfig.landmarkBearingNoiseStd
            ).state;
          }
        }
      }

      const prevTail = s.mobileTrail[s.mobileTrail.length - 1];
      const nextTrail =
        !prevTail || Math.hypot(nextPose.x - prevTail[0], nextPose.y - prevTail[1]) > 0.05
          ? [...s.mobileTrail.slice(-280), [nextPose.x, nextPose.y] as [number, number]]
          : s.mobileTrail;

      const scan = simulateLidarScan(nextPose, s.mobileObstacles, s.lidarConfig, stepIdx);
      const nextGrid = stepIdx % 3 === 0 ? updateGridFromLidarScan(s.occupancyGrid, scan) : s.occupancyGrid;

      return {
        mobilePose: nextPose,
        mobileSimTime: nextTime,
        mobileWheelAngleL: s.mobileWheelAngleL + cmd.omegaL * effDt,
        mobileWheelAngleR: s.mobileWheelAngleR + cmd.omegaR * effDt,
        mobileTrail: nextTrail,
        mobileOdomPose: nextOdom,
        mobileEkfState: nextEkf,
        lidarScan: scan,
        lidarScanNonce: stepIdx,
        occupancyGrid: nextGrid,
      };
    }),

  resetMobileRobot: () =>
    set((s) => {
      const start = { x: -1.5, y: -0.9, theta: 0.35 };
      const grid = createOccupancyGrid({ width: 76, height: 76, resolution: 0.1 });
      const scan = simulateLidarScan(start, s.mobileObstacles, s.lidarConfig, 0);
      const updated = updateGridFromLidarScan(grid, scan);
      return {
        mobilePose: start,
        mobileOdomPose: { ...start },
        mobileEkfState: {
          pose: { ...start },
          covariance: [
            [0.01, 0, 0],
            [0, 0.01, 0],
            [0, 0, 0.01],
          ],
        },
        mobileSimPlaying: false,
        mobileNavPlaying: false,
        mobileManipPlaying: false,
        mobileSimTime: 0,
        mobileWheelAngleL: 0,
        mobileWheelAngleR: 0,
        mobileTrail: [[start.x, start.y]],
        lidarScan: scan,
        lidarScanNonce: 1,
        occupancyGrid: updated,
        mobilePlanResult: null,
        mobileLastPPCommand: null,
        statusMessage: 'Reset mobile robot pose, odometry/EKF, and occupancy grid.',
      };
    }),

  setLidarConfig: (patch) =>
    set((s) => {
      const cfg = { ...s.lidarConfig, ...patch };
      const scan = simulateLidarScan(s.mobilePose, s.mobileObstacles, cfg, s.lidarScanNonce + 1);
      return { lidarConfig: cfg, lidarScan: scan, lidarScanNonce: s.lidarScanNonce + 1 };
    }),

  runLidarScanAction: (updateMap = true) => {
    const s = get();
    const nextNonce = s.lidarScanNonce + 1;
    const scan = simulateLidarScan(s.mobilePose, s.mobileObstacles, s.lidarConfig, nextNonce);
    const nextGrid = updateMap ? updateGridFromLidarScan(s.occupancyGrid, scan) : s.occupancyGrid;
    set({
      lidarScan: scan,
      lidarScanNonce: nextNonce,
      occupancyGrid: nextGrid,
      statusMessage: `LiDAR scan captured (${scan.validHitsCount} hits, ${scan.invalidCount} dropped).`,
    });
    return scan;
  },

  clearOccupancyGridAction: () =>
    set({
      occupancyGrid: createOccupancyGrid({ width: 76, height: 76, resolution: 0.1 }),
      mobilePlanResult: null,
      statusMessage: 'Cleared occupancy grid back to unknown prior.',
    }),

  runMultiScanMappingDemo: () =>
    set((s) => {
      let grid = createOccupancyGrid({ width: 76, height: 76, resolution: 0.1 });
      const sweepPoses: MobilePose2D[] = [
        { x: -1.5, y: -0.9, theta: 0.35 },
        { x: -1.6, y: 0.6, theta: 0.0 },
        { x: -1.4, y: 1.7, theta: -0.35 },
        { x: 0.0, y: 1.65, theta: -1.4 },
        { x: 1.4, y: 2.0, theta: -2.2 },
        { x: 2.1, y: 0.1, theta: 2.5 },
        { x: 1.7, y: -1.6, theta: 2.6 },
        { x: 0.0, y: -2.0, theta: 1.57 },
      ];
      let lastScan = s.lidarScan;
      sweepPoses.forEach((p, idx) => {
        const sc = simulateLidarScan(p, s.mobileObstacles, { ...s.lidarConfig, fovRad: 2 * Math.PI, numRays: 200 }, idx + 1);
        grid = updateGridFromLidarScan(grid, sc);
        if (idx === 0) lastScan = sc;
      });
      const curScan = simulateLidarScan(s.mobilePose, s.mobileObstacles, s.lidarConfig, s.lidarScanNonce + 1);
      grid = updateGridFromLidarScan(grid, curScan);
      return {
        occupancyGrid: grid,
        lidarScan: curScan ?? lastScan,
        lidarScanNonce: s.lidarScanNonce + 1,
        statusMessage: `Built multi-scan arena map (${grid.scanCount} scans integrated).`,
      };
    }),

  setMobileNavConfig: (patch) =>
    set((s) => ({
      ...(patch.goalXY !== undefined ? { mobileGoalXY: patch.goalXY } : {}),
      ...(patch.allowDiag !== undefined ? { mobileAStarAllowDiag: patch.allowDiag } : {}),
      ...(patch.inflationM !== undefined ? { mobileAStarInflationM: patch.inflationM } : {}),
      ...(patch.unknownPolicy !== undefined ? { mobileUnknownPolicy: patch.unknownPolicy } : {}),
      ...(patch.showGridOverlay !== undefined ? { mobileShowGridOverlay: patch.showGridOverlay } : {}),
      ...(patch.showLidarRays !== undefined ? { mobileShowLidarRays: patch.showLidarRays } : {}),
      purePursuitConfig: {
        ...s.purePursuitConfig,
        ...(patch.lookaheadDistanceM !== undefined ? { lookaheadDistanceM: patch.lookaheadDistanceM } : {}),
        ...(patch.targetSpeedMps !== undefined ? { targetSpeedMps: patch.targetSpeedMps } : {}),
      },
    })),

  planMobileAStarAction: () => {
    const s = get();
    const res = planAStarGrid(s.occupancyGrid, [s.mobilePose.x, s.mobilePose.y], s.mobileGoalXY, {
      allowDiagonal: s.mobileAStarAllowDiag,
      inflationRadiusM: s.mobileAStarInflationM,
      unknownPolicy: s.mobileUnknownPolicy,
      smoothPath: true,
    });
    set({
      mobilePlanResult: res,
      mobileNavPlaying: false,
      mobileLastPPCommand: null,
      statusMessage: res.success
        ? `A* planned ${res.path.length} waypoints (${res.pathLengthM.toFixed(2)} m, ${res.expandedNodes} nodes).`
        : res.failureReason ?? 'A* failed to find a path.',
    });
    return res;
  },

  setMobileNavPlaying: (playing) =>
    set((s) => {
      if (playing && (!s.mobilePlanResult || !s.mobilePlanResult.success || s.mobilePlanResult.path.length < 2)) {
        return { mobileNavPlaying: false, statusMessage: 'Plan an A* path before starting Pure Pursuit navigation.' };
      }
      return {
        mobileNavPlaying: playing,
        mobileSimPlaying: false,
        mobileManipPlaying: false,
      };
    }),

  tickMobileNavFollow: (dt) =>
    set((s) => {
      if (!s.mobileNavPlaying || !s.mobilePlanResult || !s.mobilePlanResult.success) return s;
      const effDt = Math.min(0.08, Math.max(0.005, dt * s.mobileSimSpeed));
      const cmd = computePurePursuitCommand(
        s.mobilePose,
        s.mobilePlanResult.path,
        s.purePursuitConfig,
        s.mobileRobotParams
      );
      if (cmd.goalReached) {
        return {
          mobileNavPlaying: false,
          mobileLastPPCommand: cmd,
          statusMessage: `Goal reached! Final distance ${(cmd.distanceToGoalM * 100).toFixed(1)} cm.`,
        };
      }
      const nextPose = stepDiffDriveRK4(s.mobilePose, cmd.v, cmd.omega, effDt);
      const r = s.mobileRobotParams.wheelRadius;
      const L = s.mobileRobotParams.wheelSeparation;
      const omL = (cmd.v - 0.5 * L * cmd.omega) / r;
      const omR = (cmd.v + 0.5 * L * cmd.omega) / r;
      const stepIdx = s.lidarScanNonce + 1;
      const scan = simulateLidarScan(nextPose, s.mobileObstacles, s.lidarConfig, stepIdx);
      const nextGrid = stepIdx % 3 === 0 ? updateGridFromLidarScan(s.occupancyGrid, scan) : s.occupancyGrid;
      const prevTail = s.mobileTrail[s.mobileTrail.length - 1];
      const nextTrail =
        !prevTail || Math.hypot(nextPose.x - prevTail[0], nextPose.y - prevTail[1]) > 0.05
          ? [...s.mobileTrail.slice(-280), [nextPose.x, nextPose.y] as [number, number]]
          : s.mobileTrail;

      return {
        mobilePose: nextPose,
        mobileSimTime: s.mobileSimTime + effDt,
        mobileWheelAngleL: s.mobileWheelAngleL + omL * effDt,
        mobileWheelAngleR: s.mobileWheelAngleR + omR * effDt,
        mobileLastPPCommand: cmd,
        mobileTrail: nextTrail,
        lidarScan: scan,
        lidarScanNonce: stepIdx,
        occupancyGrid: nextGrid,
      };
    }),

  setLocalizationConfig: (patch) =>
    set((s) => ({ localizationConfig: { ...s.localizationConfig, ...patch } })),

  runLocalizationComparisonAction: () => {
    const s = get();
    const rep = simulateLocalizationExperiment({
      durationSec: 12,
      dt: 0.04,
      config: s.localizationConfig,
      robotParams: s.mobileRobotParams,
      useLandmarkUpdates: true,
    });
    set({
      localizationReport: rep,
      statusMessage: `EKF RMS error ${rep.rmsEkfPosErrorM.toFixed(3)} m vs raw Odometry ${rep.rmsOdomPosErrorM.toFixed(3)} m.`,
    });
    return rep;
  },

  buildMobileManipAction: () => {
    const scen = buildMobileManipScenario();
    const st = evaluateMobileManipAtTime(scen, 0);
    set({
      mobileModeEnabled: true,
      multiRobotEnabled: false,
      mobileManipScenario: scen,
      mobileManipState: st,
      mobileManipPlaying: false,
      mobileManipTime: 0,
      mobilePose: st.mobilePose,
      statusMessage: scen.allIKOk
        ? 'Planned 7-stage Mobile Manipulation mission (Dock -> Pick -> Stow -> Place).'
        : scen.failureReason ?? 'Mobile Manipulation planning failed.',
    });
    return scen;
  },

  setMobileManipPlaying: (playing) =>
    set((s) => {
      const scen = s.mobileManipScenario ?? buildMobileManipScenario();
      const startAtZero = playing && s.mobileManipTime >= scen.totalDuration - 0.01;
      const nextT = startAtZero ? 0 : s.mobileManipTime;
      const st = evaluateMobileManipAtTime(scen, nextT);
      return {
        mobileManipScenario: scen,
        mobileManipState: st,
        mobileManipPlaying: playing,
        mobileManipTime: nextT,
        mobilePose: st.mobilePose,
        mobileSimPlaying: false,
        mobileNavPlaying: false,
      };
    }),

  setMobileManipTime: (t) =>
    set((s) => {
      const scen = s.mobileManipScenario;
      if (!scen) return s;
      const clamped = Math.max(0, Math.min(scen.totalDuration, t));
      const st = evaluateMobileManipAtTime(scen, clamped);
      return {
        mobileManipTime: clamped,
        mobileManipState: st,
        mobilePose: st.mobilePose,
        ...(clamped >= scen.totalDuration ? { mobileManipPlaying: false } : {}),
      };
    }),

  stepMobileManipStage: (dir) =>
    set((s) => {
      const scen = s.mobileManipScenario ?? buildMobileManipScenario();
      const curIdx = s.mobileManipState?.stage.index ?? 0;
      const targetIdx = Math.max(0, Math.min(scen.stages.length - 1, curIdx + dir));
      const stage = scen.stages[targetIdx];
      const st = evaluateMobileManipAtTime(scen, stage.startTime);
      return {
        mobileManipScenario: scen,
        mobileManipState: st,
        mobileManipPlaying: false,
        mobileManipTime: stage.startTime,
        mobilePose: st.mobilePose,
      };
    }),

  // Milestone 11: Camera, Computer Vision, Visual Servoing & Integrated Mission Actions
  setCameraConfig: (patch) =>
    set((s) => {
      let nextIntr = { ...s.cameraIntrinsics };
      if (patch.fovDeg !== undefined) {
        nextIntr = createIntrinsicsFromFov(nextIntr.width, nextIntr.height, patch.fovDeg, nextIntr.near, nextIntr.far);
      }
      if (patch.fx !== undefined && Number.isFinite(patch.fx) && patch.fx > 10) nextIntr.fx = patch.fx;
      if (patch.fy !== undefined && Number.isFinite(patch.fy) && patch.fy > 10) nextIntr.fy = patch.fy;
      if (patch.cx !== undefined && Number.isFinite(patch.cx)) nextIntr.cx = patch.cx;
      if (patch.cy !== undefined && Number.isFinite(patch.cy)) nextIntr.cy = patch.cy;
      return {
        cameraMountMode: patch.mountMode ?? s.cameraMountMode,
        cameraIntrinsics: nextIntr,
        cameraCustomPos: patch.customPos ?? s.cameraCustomPos,
        cameraCustomRpy: patch.customRpy ?? s.cameraCustomRpy,
        showCameraFrustum: patch.showCameraFrustum ?? s.showCameraFrustum,
        showAssemblyWorkstation: patch.showAssemblyWorkstation ?? s.showAssemblyWorkstation,
        visionCaptureNonce: s.visionCaptureNonce + 1,
      };
    }),

  runCameraCalibrationCheckAction: (perturbedFx) => {
    const s = get();
    const fk = computeForwardKinematics(s.dhRows, s.q);
    const mobMat = mat4Clone([
      [Math.cos(s.mobilePose.theta), -Math.sin(s.mobilePose.theta), 0, s.mobilePose.x],
      [Math.sin(s.mobilePose.theta), Math.cos(s.mobilePose.theta), 0, s.mobilePose.y],
      [0, 0, 1, 0],
      [0, 0, 0, 1],
    ]);
    const truthPose = getCameraPresetWorldPose(
      s.cameraMountMode,
      { pos: s.cameraCustomPos, rpy: s.cameraCustomRpy },
      fk.endEffector,
      mobMat
    );
    const truthIntr = DEFAULT_CAMERA_INTRINSICS;
    const candIntr =
      perturbedFx !== undefined
        ? { ...s.cameraIntrinsics, fx: perturbedFx, fy: perturbedFx }
        : s.cameraIntrinsics;
    const summary = evaluateCalibrationReprojection({
      truthIntrinsics: truthIntr,
      truthWorldPose: truthPose,
      candidateIntrinsics: candIntr,
      candidateWorldPose: truthPose,
    });
    set({
      cameraCalibrationSummary: summary,
      statusMessage: `Camera reprojection RMS: ${summary.rmsReprojectionErrorPx.toFixed(2)} px (${summary.validSamples}/${summary.totalSamples} pts).`,
    });
    return summary;
  },

  requestLiveCameraCapture: () =>
    set((s) => ({ visionCaptureNonce: s.visionCaptureNonce + 1 })),

  processVisionFrame: (liveRgba) => {
    const s = get();
    const fk = computeForwardKinematics(s.dhRows, s.q);
    const mobMat = mat4Clone([
      [Math.cos(s.mobilePose.theta), -Math.sin(s.mobilePose.theta), 0, s.mobilePose.x],
      [Math.sin(s.mobilePose.theta), Math.cos(s.mobilePose.theta), 0, s.mobilePose.y],
      [0, 0, 1, 0],
      [0, 0, 0, 1],
    ]);
    const camPose = getCameraPresetWorldPose(
      s.cameraMountMode,
      { pos: s.cameraCustomPos, rpy: s.cameraCustomRpy },
      fk.endEffector,
      mobMat
    );
    const shapes = componentsToSyntheticShapes(DEFAULT_ASSEMBLY_COMPONENTS, s.assemblyPartPositions);
    const synth = renderSyntheticCameraScene(s.cameraIntrinsics, camPose, shapes);
    const rgba = liveRgba ?? synth.rgba;

    const mask = segmentHsvColor(rgba, s.visionHsvParams);
    const comps = extractConnectedComponents(mask, 4);
    const topComp = comps[0] ?? null;

    let loc: ObjectLocalizationResult | null = null;
    if (topComp) {
      const px = Math.max(0, Math.min(synth.rgba.width - 1, Math.round(topComp.centroid[0])));
      const py = Math.max(0, Math.min(synth.rgba.height - 1, Math.round(topComp.centroid[1])));
      let depthM = synth.depthBuffer[py * synth.rgba.width + px];
      if (!Number.isFinite(depthM) || depthM > 50) {
        depthM = 2.89; // Overhead workstation nominal optical depth fallback when WebGL mask pixel differs slightly
      }
      loc = localizeDetectionToWorld({
        component: topComp,
        depthM,
        intrinsics: s.cameraIntrinsics,
        cameraWorldPose: camPose,
        trueWorldPos: s.assemblyPartPositions['part-red'],
        pixelNoiseStd: s.visionPixelNoiseStd,
        depthNoiseStdM: s.visionDepthNoiseStdM,
        noiseSeed: 2026 + s.visionCaptureNonce,
      });
    } else {
      loc = localizeDetectionToWorld({
        component: null,
        depthM: Number.NaN,
        intrinsics: s.cameraIntrinsics,
        cameraWorldPose: camPose,
      });
    }
    const nextTrack = updateObjectTrack(s.visionTrackEntry, loc, 0.1);
    set({
      visionCapturedRgba: rgba,
      visionCapturedDepth: synth.depthBuffer,
      visionDetectedComponents: comps,
      visionLocalization: loc,
      visionTrackEntry: nextTrack,
    });
  },

  setVisionParams: (patch) => {
    set((s) => ({
      visionFilterOp: patch.filterOp ?? s.visionFilterOp,
      visionThresholdVal: patch.thresholdVal ?? s.visionThresholdVal,
      visionHsvParams: patch.hsvParams ?? s.visionHsvParams,
      visionDepthNoiseStdM: patch.depthNoiseStdM ?? s.visionDepthNoiseStdM,
      visionPixelNoiseStd: patch.pixelNoiseStd ?? s.visionPixelNoiseStd,
    }));
    const cur = get();
    cur.processVisionFrame(cur.visionCapturedRgba);
  },

  setServoConfig: (patch) =>
    set((s) => ({
      servoMode: patch.mode ?? s.servoMode,
      servoLambda: patch.lambda !== undefined ? Math.max(0.1, Math.min(3.0, patch.lambda)) : s.servoLambda,
    })),

  runVisualServoAction: () => {
    const s = get();
    const puma = ROBOT_PRESETS['puma-560'];
    const dh = cloneDHRows(puma.dh);
    const q0 = [0, 0.78, -0.95, 0, 0.55, 0];
    const fk0 = computeForwardKinematics(dh, q0);
    const c = fk0.origins[6];
    const z = fk0.zAxes[6];
    const x: Vec3 = [fk0.endEffector[0][0], fk0.endEffector[1][0], fk0.endEffector[2][0]];
    const y: Vec3 = [fk0.endEffector[0][1], fk0.endEffector[1][1], fk0.endEffector[2][1]];
    const p: Vec3 = [
      c[0] + 0.52 * z[0] + 0.035 * x[0] - 0.025 * y[0],
      c[1] + 0.52 * z[1] + 0.035 * x[1] - 0.025 * y[1],
      c[2] + 0.52 * z[2] + 0.035 * x[2] - 0.025 * y[2],
    ];
    const r = 0.05;
    const targets: Vec3[] = [
      [p[0] - r * x[0] - r * y[0], p[1] - r * x[1] - r * y[1], p[2] - r * x[2] - r * y[2]],
      [p[0] + r * x[0] - r * y[0], p[1] + r * x[1] - r * y[1], p[2] + r * x[2] - r * y[2]],
      [p[0] + r * x[0] + r * y[0], p[1] + r * x[1] + r * y[1], p[2] + r * x[2] + r * y[2]],
      [p[0] - r * x[0] + r * y[0], p[1] - r * x[1] + r * y[1], p[2] - r * x[2] + r * y[2]],
    ];
    const res = simulateVisualServoLoop({
      mode: s.servoMode,
      dhRows: dh,
      robotId: 'puma-560',
      initialQ: q0,
      intrinsics: s.cameraIntrinsics,
      targetWorldPoints: targets,
      desiredPixels: [
        [s.cameraIntrinsics.cx - 10.4, s.cameraIntrinsics.cy - 10.4],
        [s.cameraIntrinsics.cx + 10.4, s.cameraIntrinsics.cy - 10.4],
        [s.cameraIntrinsics.cx + 10.4, s.cameraIntrinsics.cy + 10.4],
        [s.cameraIntrinsics.cx - 10.4, s.cameraIntrinsics.cy + 10.4],
      ],
      lambdaGain: s.servoLambda,
      maxSteps: 80,
      tolPx: 2.0,
    });
    set({
      ...buildLabDefaults(dh, q0, 'puma-560'),
      robotId: 'puma-560',
      dhRows: dh,
      isCustomDH: false,
      q: q0,
      baseHeight: puma.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dh.length,
      matrixViewSelection: 'ee',
      transformMode: 'robot',
      mobileModeEnabled: false,
      multiRobotEnabled: false,
      servoResult: res,
      servoPlaying: false,
      servoPlayIdx: 0,
      statusMessage: res.statusMessage,
    });
    return res;
  },

  setServoPlaying: (playing) =>
    set((s) => {
      const res = s.servoResult;
      if (!res || res.samples.length === 0) return { servoPlaying: false };
      const restart = playing && s.servoPlayIdx >= res.samples.length - 1;
      return {
        servoPlaying: playing,
        servoPlayIdx: restart ? 0 : s.servoPlayIdx,
      };
    }),

  stepServoIndex: (idx) =>
    set((s) => {
      const res = s.servoResult;
      if (!res || res.samples.length === 0) return { servoPlaying: false };
      const clamped = Math.max(0, Math.min(res.samples.length - 1, idx));
      const samp = res.samples[clamped];
      const fk = computeForwardKinematics(s.dhRows, samp.q);
      return {
        servoPlayIdx: clamped,
        q: [...samp.q],
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        ...(clamped >= res.samples.length - 1 ? { servoPlaying: false } : {}),
      };
    }),

  initMissionAction: (scenarioId, faultPreset) =>
    set((s) => {
      const nextScen = scenarioId ?? s.missionScenarioId;
      const nextFault = faultPreset ?? s.missionFaultPreset;
      const rt = createAutonomousMission({
        scenarioId: nextScen,
        faultPreset: nextFault,
        obstacles3D: s.obstacles,
      });
      const bb = rt.ctx.blackboard;
      return {
        missionScenarioId: nextScen,
        missionFaultPreset: nextFault,
        missionRuntime: rt,
        missionPlaying: false,
        missionVersion: s.missionVersion + 1,
        mobileModeEnabled: true,
        multiRobotEnabled: false,
        showAssemblyWorkstation: true,
        showCameraFrustum: true,
        mobilePose: bb.mobilePose,
        assemblyPartPositions: { ...bb.partPositions },
        mobileManipState: {
          t: 0,
          stage: { index: 0, name: bb.currentPhaseLabel, phase: 'drive', startTime: 0, endTime: 1, description: '' },
          mobilePose: bb.mobilePose,
          armInstance: bb.armInstance,
          object: bb.manipulatedObject,
          eeWorldPos: [0, 0, 0],
          armQ: bb.armQ,
        },
        statusMessage: `Initialized ${nextScen} mission (${nextFault}).`,
      };
    }),

  stepMissionAction: () =>
    set((s) => {
      const rt =
        s.missionRuntime ??
        createAutonomousMission({
          scenarioId: s.missionScenarioId,
          faultPreset: s.missionFaultPreset,
          obstacles3D: s.obstacles,
        });
      const prevStatus = rt.status;
      if (prevStatus === 'success' || prevStatus === 'failure' || prevStatus === 'cancelled') {
        return { missionPlaying: false };
      }
      const nextStatus = stepAutonomousMission(rt, 0.1);
      const bb = rt.ctx.blackboard;
      const terminal = nextStatus === 'success' || nextStatus === 'failure' || nextStatus === 'cancelled';
      return {
        missionRuntime: rt,
        missionVersion: s.missionVersion + 1,
        mobilePose: bb.mobilePose,
        assemblyPartPositions: { ...bb.partPositions },
        mobilePlanResult:
          bb.aStarDropPath.length > 0
            ? {
                success: true,
                failureReason: null,
                rawPath: bb.aStarDropPath,
                path: bb.aStarDropPath,
                pathLengthM: 3.5,
                rawPathLengthM: 3.5,
                expandedNodes: 120,
                durationMs: 4,
                inflatedBlockedCells: 0,
              }
            : bb.aStarPickPath.length > 0
            ? {
                success: true,
                failureReason: null,
                rawPath: bb.aStarPickPath,
                path: bb.aStarPickPath,
                pathLengthM: 3.2,
                rawPathLengthM: 3.2,
                expandedNodes: 100,
                durationMs: 4,
                inflatedBlockedCells: 0,
              }
            : s.mobilePlanResult,
        mobileManipState: {
          t: rt.ctx.tick * 0.1,
          stage: {
            index: bb.completedSteps.length,
            name: bb.currentPhaseLabel,
            phase: 'drive',
            startTime: 0,
            endTime: 1,
            description: bb.missionSummary ?? '',
          },
          mobilePose: bb.mobilePose,
          armInstance: bb.armInstance,
          object: bb.manipulatedObject,
          eeWorldPos: computeRobotInstanceWorldFK(bb.armInstance).worldPosition,
          armQ: bb.armQ,
        },
        ...(terminal ? { missionPlaying: false, statusMessage: bb.missionSummary ?? `Mission ${nextStatus}.` } : {}),
      };
    }),

  setMissionPlaying: (playing) =>
    set((s) => {
      if (playing && (!s.missionRuntime || s.missionRuntime.status !== 'idle' && s.missionRuntime.status !== 'running')) {
        const rt = createAutonomousMission({
          scenarioId: s.missionScenarioId,
          faultPreset: s.missionFaultPreset,
          obstacles3D: s.obstacles,
        });
        return { missionRuntime: rt, missionPlaying: true, missionVersion: s.missionVersion + 1, mobileModeEnabled: true, showAssemblyWorkstation: true };
      }
      return { missionPlaying: playing };
    }),

  cancelMissionAction: () =>
    set((s) => {
      if (!s.missionRuntime) return { missionPlaying: false };
      cancelAutonomousMission(s.missionRuntime);
      const bb = s.missionRuntime.ctx.blackboard;
      return {
        missionPlaying: false,
        missionVersion: s.missionVersion + 1,
        mobileManipState: {
          t: s.missionRuntime.ctx.tick * 0.1,
          stage: { index: 0, name: bb.currentPhaseLabel, phase: 'release', startTime: 0, endTime: 1, description: '' },
          mobilePose: bb.mobilePose,
          armInstance: bb.armInstance,
          object: bb.manipulatedObject,
          eeWorldPos: computeRobotInstanceWorldFK(bb.armInstance).worldPosition,
          armQ: bb.armQ,
        },
        statusMessage: 'Cancelled mission safely; manipulator stowed.',
      };
    }),
}));

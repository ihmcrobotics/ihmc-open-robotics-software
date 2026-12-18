package us.ihmc.stateEstimation.invariantEstimator;

import java.util.Objects;

import gnu.trove.map.TObjectDoubleMap;
import org.apache.commons.math3.distribution.ChiSquaredDistribution;
import org.ejml.data.DMatrixRMaj;

import us.ihmc.euclid.Axis3D;
import us.ihmc.euclid.matrix.Matrix3D;
import us.ihmc.euclid.matrix.RotationMatrix;
import us.ihmc.euclid.referenceFrame.FramePoint3D;
import us.ihmc.euclid.referenceFrame.FramePose3D;
import us.ihmc.euclid.referenceFrame.FrameVector3D;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.transform.interfaces.RigidBodyTransformReadOnly;
import us.ihmc.euclid.tuple3D.Point3D;
import us.ihmc.euclid.tuple3D.Vector3D;
import us.ihmc.euclid.tuple3D.interfaces.Tuple3DReadOnly;
import us.ihmc.humanoidRobotics.communication.packets.sensing.StateEstimatorMode;
import us.ihmc.humanoidRobotics.frames.HumanoidReferenceFrames;
import us.ihmc.mecano.frames.MovingReferenceFrame;
import us.ihmc.mecano.spatial.interfaces.TwistReadOnly;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotics.robotSide.RobotSide;
import us.ihmc.robotics.robotSide.SideDependentList;
import us.ihmc.sensorProcessing.sensorProcessors.SensorOutputMapReadOnly;
import us.ihmc.scs2.definition.visual.ColorDefinitions;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicDefinitionFactory;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicGroupDefinition;
import us.ihmc.sensorProcessing.stateEstimation.IMUSensorReadOnly;
import us.ihmc.stateEstimation.humanoid.StateEstimatorController;
import us.ihmc.stateEstimation.humanoid.kinematicsBasedStateEstimation.IMUBiasProvider;
import us.ihmc.stateEstimation.jointLevel.ZeroIMUBiasProvider;
import us.ihmc.yoVariables.euclid.referenceFrame.YoFramePoint3D;
import us.ihmc.yoVariables.euclid.referenceFrame.YoFrameVector3D;
import us.ihmc.yoVariables.euclid.referenceFrame.YoFrameYawPitchRoll;
import us.ihmc.yoVariables.euclid.YoQuaternion;
import us.ihmc.stateEstimation.consistency.RollingANIS;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoInteger;

/**
 * Adapter that runs the {@link InvariantEKF} as an IHMC {@link StateEstimatorController}.
 *
 * <p>Intended as a <em>secondary</em> (evaluation) estimator: it runs alongside the main estimator,
 * reads the same sensors, produces its own floating-base estimate, and exposes it as YoVariables for
 * comparison. It does not write to the shared robot model and does not drive the controller.</p>
 *
 * <p>Per tick it (1) reads the IMU ω and a and expresses them in the pelvis (base) frame, predicts;
 * then (2) for each foot it forms the body-frame contact measurement y = sole-origin-in-pelvis-frame
 * (= Rᵀ(p_Cᵢ − p_B)) and applies a contact update. For this first standing version both feet are
 * treated as always in contact — no touchdown/lift-off bookkeeping.</p>
 *
 * <p>Forward kinematics use the shared estimator robot model, whose joints are updated upstream each
 * tick (the main estimator runs first); base-relative quantities like the sole-in-pelvis position are
 * independent of the base pose, so they are valid regardless of which estimator owns the root.</p>
 */
public class InvariantEKFStateEstimator implements StateEstimatorController
{
   private static final int NUMBER_OF_CONTACTS = 2; // left, right feet

   /**
    * Contact-array index for a side. {@link RobotSide} declares LEFT then RIGHT, so this IS {@code ordinal()};
    * it is a named method rather than a bare call so the layout contract shared by {@code contactPositions[]},
    * {@link #NUMBER_OF_CONTACTS}, {@code InvariantState.contactTangentIndex} and {@code InvariantEKF.update}
    * has exactly one home. Replaces a {@code SideDependentList<Integer>} that boxed on every per-tick read.
    */
   private static int contactIndex(RobotSide side)
   {
      return side.ordinal();
   }

   // Filter-consistency check: each contact update is a 3-DOF position measurement, so its NIS is
   // χ²-distributed with 3 DOF. The two-sided CONSISTENCY_CONFIDENCE band gives the acceptance interval
   // NIS should stay inside (~CONSISTENCY_CONFIDENCE of the time) when the filter is well-tuned.
   private static final int CONTACT_MEASUREMENT_DOF = 3;
   private static final double CONSISTENCY_CONFIDENCE = 0.95;

   private final String name = getClass().getSimpleName();
   private final YoRegistry registry = new YoRegistry(name);

   private final InvariantEKF ekf;
   private final double dt;
   private final double initialCovariance;

   private final HumanoidReferenceFrames referenceFrames;
   private final MovingReferenceFrame pelvisFrame;
   private final SideDependentList<MovingReferenceFrame> soleFrames = new SideDependentList<>();

   private final SensorOutputMapReadOnly sensorOutputMap;
   private final IMUSensorReadOnly imuSensor;
   private final IMUBiasProvider imuBiasProvider;
   /**
    * When installed, replaces the provider's accelerometer bias (zero from the joint-level KF) with a bias
    * estimated once from the start-up standing window and held. See {@link StaticAccelerometerBiasEstimator}.
    */
   private StaticAccelerometerBiasEstimator staticAccelerometerBias = null;

   private ContactMeasurementNoiseProvider contactMeasurementNoiseProvider;

   // Per-tick temporaries.
   private final FrameVector3D angularVelocity = new FrameVector3D();
   /** RAW gyro in the pelvis frame (no bias correction). The quasi-static gate must not see a runaway bias. */
   private final FrameVector3D rawAngularVelocity = new FrameVector3D();
   private final FrameVector3D linearAcceleration = new FrameVector3D();

   // Safeguard on the gyro bias handed up by the joint-level pre-filter. That bias is subtracted from the raw
   // gyro and integrated straight into base orientation, so a runaway upstream estimate (observed ~0.45 rad/s on
   // hardware, 2026-07-10) drives the base pitch to drift. A physical MEMS gyro bias is ~0.001-0.01 rad/s; clamp
   // per axis so a bad upstream bias cannot destroy the estimate, and PUBLISH the applied bias (previously an
   // unlogged black box that had to be backed out arithmetically from the drift).
   // 0.02 rad/s = 1.1 deg/s. The previous 0.05 was not a safeguard: it licensed 2.9 deg/s (172 deg/min) of
   // open-loop drift, and in log 20260712_163634 the applied bias sat PINNED at +-0.05 on two of three axes for
   // minutes (JointKF truth: 0.152/-0.021/0.072). A saturating clamp is a tripwire that has already fired, not a
   // fix -- the fix is the stance-anchor gauge restoration in JointLevelKFPreFilter (FINDINGS.md Part F). With
   // that in place a healthy bias is O(0.001-0.01), so invariantGyroBiasClampCount should now stay ~0; a rising
   // count means the gauge is unfixed again.
   private static final double MAX_GYRO_BIAS = 0.02; // rad/s per axis
   private final FrameVector3D appliedGyroBias = new FrameVector3D();
   /**
    * The same applied bias, re-expressed in the pelvis frame for logging only. The pelvis IMU is mounted yawed
    * +90 deg about Z (PELVIS_IMU_JOINT rpy="0.005114 -0.0001262 1.570796"), so an IMU-frame bias axis is NOT the
    * pelvis axis of the same name: pelvis_X(roll) = -imu_Y and pelvis_Y(pitch) = +imu_X. Publishing the bias only
    * in the IMU frame next to pelvis-frame rates invites reading a pitch bias as a roll bias. Kept separate from
    * {@link #appliedGyroBias}, which MUST stay in the IMU frame for the frame-checked sub() below.
    */
   private final FrameVector3D appliedGyroBiasInPelvis = new FrameVector3D();
   private final FramePoint3D contactInBody = new FramePoint3D();
   private final FramePoint3D contactInWorld = new FramePoint3D();
   private final RotationMatrix tempRotation = new RotationMatrix();
   private final Vector3D tempVector = new Vector3D();
   private final FramePose3D mainEstimatePelvisPose = new FramePose3D();
   private final FrameVector3D mainLinearVelocity = new FrameVector3D();           // DRC root linear velocity → world
   private final Vector3D invariantLinearVelocityWorld = new Vector3D();           // invariant base velocity (world)
   private final Vector3D mainAngularVelocityBody = new Vector3D();                // DRC root angular velocity (body)
   private final Vector3D invariantAngularVelocityBody = new Vector3D();           // gyro the filter integrates (body)
   private final Vector3D velocityErrorTemp = new Vector3D();

   /**
    * True when this filter has been promoted to main and drives the shared robot model's root joint (see
    * {@link InvariantMainStateEstimator}). In that mode the shared pelvis frame is this filter's own
    * previous-tick output, so the "invariantMinusMain*" comparisons would be stale self-comparisons; they
    * are set to NaN instead so they cannot be misread as a DRC comparison.
    */
   private boolean runningAsMain = false;
   private StateEstimatorMode operatingMode = StateEstimatorMode.NORMAL;
   private boolean heldLastTick = false;
   /**
    * Both feet below the contact threshold for at most this long (s) is a short flight, not hanging: the filter keeps
    * integrating the IMU (no contact or kinematic-velocity updates) instead of zeroing the base velocity and
    * re-anchoring with zero velocity afterwards. 0 keeps the original immediate hold; default 0.15 s. In the 11/05 replay
    * the RL gait's fast steps briefly drop both foot switches below 0.5 for ~60 ms at 0.87 m/s; the hold then reset
    * the velocity to zero mid-stride (a 14 cm/s RMS error over the following 3 s).
    */
   private final YoDouble yoNoContactHoldDelay = new YoDouble("invariantNoContactHoldDelay", registry);
   public static final double DEFAULT_NO_CONTACT_HOLD_DELAY = 0.15; // s
   private final YoDouble yoNoContactDuration = new YoDouble("invariantNoContactDuration", registry);
   private final YoBoolean yoShortFlight = new YoBoolean("invariantShortFlight", registry);
   private static final double CONTACT_HOLD_THRESHOLD = 0.5; // both feet below -> base translation will be unobservable
   private final Vector3D zeroVelocity = new Vector3D(); // final, stays zero
   private final Vector3D heldBasePosition = new Vector3D();

   // Gravity-leveling (tilt) update: the accelerometer-as-gravity-reference measurement that gives roll/pitch a
   // DIRECT observation (the contact update's Jacobian has a zero rotation block, so without this pitch/roll only
   // drift open-loop off the gyro). Applied only when quasi-static so real linear acceleration isn't mistaken for
   // tilt; the tilt-error DIAGNOSTIC is computed every tick regardless. TODO(retune) the gate/variance vs NIS.
   private boolean gravityLevelingEnabled = true;
   private static final double QUASI_STATIC_ACCEL_TOLERANCE = 0.05; // ‖a‖ within ±5% of |g|
   private static final double QUASI_STATIC_GYRO_THRESHOLD = 0.15;  // rad/s; "barely rotating"
   private static final double QUASI_STATIC_HORIZONTAL_ACCEL_THRESHOLD = 0.5; // m/s²; horizontal specific force (≈2.9° tilt at |g|)

   // Optional: restrict the PITCH leveling to double support (roll is always leveled). Fore-aft accel — which
   // fakes pitch tilt and leans the base forward — is smallest with both feet planted. Default OFF: the
   // anisotropic σ_pitch + horizontal-accel gate are the primary defense, and keeping pitch observable in single
   // support leaves the tilt diagnostic live to root-cause any residual pitch divergence (rather than hide it).
   private boolean gatePitchOnDoubleSupport = false;
   private static final double DOUBLE_SUPPORT_CONTACT_PROBABILITY = 0.5; // per-foot p above which a foot counts as planted

   // Soft contact handling: a per-foot contact probability p ∈ [0,1] drives two covariance knobs each tick.
   // The default provider is forward-kinematics only (runs on hardware); ContactNet replaces it later.
   private ContactProbabilityProvider contactProbabilityProvider;
   private final double baseContactVariance;                  // σ_c² at full contact (p = 1)
   private double swingMeasurementInflation = 9.0e1;          // R_i  ×= inflation^(1−p): muted swing foot at p → 0
   private double swingSlipInflation = 9.0e1;                 // σ_{c,i}² ×= inflation^(1−p): forgetful anchor at p → 0
   private final Matrix3D inflatedContactCovariance = new Matrix3D();
   private final SideDependentList<YoDouble> yoContactProbability;

   // Filter-consistency: per-foot Normalized Innovation Squared (NIS = rᵀS⁻¹r) from the contact update,
   // plus the shared two-sided χ² acceptance band it should stay inside (same DOF for both feet, so one
   // pair). Set NaN on ticks where the contact update is skipped (frozen / no contact).
   private final SideDependentList<YoDouble> yoContactNIS;
   private final YoDouble yoContactNISLowerBound = new YoDouble("invariantContactNISLowerBound", registry);
   private final YoDouble yoContactNISUpperBound = new YoDouble("invariantContactNISUpperBound", registry);

   // S-decomposition diagnostics (2026-07-16, NIS-miscalibration investigation): S = H·P·Hᵀ + R per contact
   // update. The constant-R sweeps moved NIS only ~3x at R/70 (replay A/B), so these attribute the S trace to
   // its three inputs: the state-covariance share (HPHᵀ), the applied measurement noise AFTER the swing-foot
   // probability inflation (R), and the inflation factor itself. P-block traces attribute HPHᵀ further:
   // trace(HPHᵀ) = tr(P_base) + tr(P_contact) − 2·tr(P_cross) for this H (±I blocks).
   private final SideDependentList<YoDouble> yoContactSHPHtTrace;
   private final SideDependentList<YoDouble> yoContactSRTrace;
   private final SideDependentList<YoDouble> yoContactRInflation;
   private final SideDependentList<YoDouble> yoContactPContactTrace;
   private final YoDouble yoContactPBaseTrace = new YoDouble("invariantContactPBaseTrace", registry);

   // H4 (anchor-switch transient) diagnostics: the applied state correction K·r per contact update,
   // split by tangent block. If intra-stance error is released as a pulse when the anchor set
   // changes, these spike at jointKFActiveAnchorCount transitions relative to mid-stance.
   private final SideDependentList<YoDouble> yoContactCorrectionRotNorm;
   private final SideDependentList<YoDouble> yoContactCorrectionVelNorm;
   private final SideDependentList<YoDouble> yoContactCorrectionPosNorm;

   // H4 Phase 2: touchdown anchor re-seed (see InvariantEKF.reseedContact and the 2026-07-16
   // derivation note). Kill switch defaults ON for replay evaluation; one-shot-per-cycle hysteresis
   // guards edge chatter: re-seed fires once on the rising probability crossing and re-arms only
   // after probability stays below the (lower) re-arm threshold for a sustained dwell — a chattering
   // edge cannot re-zero the residual repeatedly (which would silently degenerate into DRC-style
   // permanent foothold trust), and a mid-strike probability collapse (the joint-torque switch's
   // CoP-under-ankle dropout, log 20260717_112516) cannot re-arm and double-fire within one touchdown.
   private static final double RESEED_TRIGGER_PROBABILITY = 0.5;
   private static final double RESEED_REARM_PROBABILITY = 0.1;
   private static final double RESEED_REARM_DWELL_SECONDS = 0.1; // genuine swing, not a mid-strike dropout
   private final SideDependentList<TouchdownReseedLatch> reseedLatches;
   private final YoBoolean yoReseedEnabled = new YoBoolean("invariantContactReseedEnabled", registry);
   private final SideDependentList<YoBoolean> yoReseedArmed;
   private final SideDependentList<YoInteger> yoReseedCount;
   private final SideDependentList<YoDouble> yoReseedResidual;

   // Gravity-leveling (tilt) diagnostics — the hardware-available "is pitch/roll wrong" signal (no ground truth
   // needed): the angle/roll/pitch between the measured gravity direction and the filter's estimate, computed
   // EVERY tick even when the update is gated off. yoGravityUpdateActive flags the ticks the tilt update fired.
   private final YoDouble yoGravityTiltErrorAngle = new YoDouble("invariantGravityTiltErrorAngle", registry);
   private final YoDouble yoGravityTiltErrorPitch = new YoDouble("invariantGravityTiltErrorPitch", registry);
   private final YoDouble yoGravityTiltErrorRoll = new YoDouble("invariantGravityTiltErrorRoll", registry);
   private final YoBoolean yoGravityUpdateActive = new YoBoolean("invariantGravityUpdateActive", registry);
   private final YoBoolean yoGravityPitchObservable = new YoBoolean("invariantGravityPitchObservable", registry);
   /** Watchdog: seconds since the tilt update last fired. A corrector that stops firing must be visible — the
    *  old gate latched off silently for the last 247 s of hardware log 20260712_163634 (FINDINGS.md §F.3). */
   private final YoDouble yoGravitySecondsSinceUpdate = new YoDouble("invariantGravitySecondsSinceUpdate", registry);
   /** NIS of the gravity-leveling update on the ticks it is applied, NaN otherwise. Its informative dimension is 2
    *  (roll and pitch; the residual of two unit vectors has no first-order component along gravity), 1 when pitch is
    *  gated off (σ_pitch² is then 1e6, so the pitch direction contributes nothing). */
   private final YoDouble yoGravityNIS = new YoDouble("invariantGravityNIS", registry);

   // Onboard consistency monitor (logging only): rolling ANIS/d per measurement channel, so the per-channel NIS the
   // evaluation protocol reports is readable from a closed-loop robot log with no motion capture. Ideal value 1;
   // above 1 the channel is overconfident. Exponentially weighted over APPLIED updates only, time constant
   // invariantConsistencyMonitorWindow (s). See RollingANIS.
   public static final double DEFAULT_CONSISTENCY_MONITOR_WINDOW = 5.0;
   private final YoDouble yoConsistencyMonitorWindow = new YoDouble("invariantConsistencyMonitorWindow", registry);
   /** Kinematic body velocity, both feet pooled (3 per applied foot). */
   private final RollingANIS anisKinematicVelocity = new RollingANIS("invariantAnisKinematicVelocity", yoConsistencyMonitorWindow, registry);
   /** Contact position, both feet pooled, stance feet only (probability above 0.5): a swing foot's update runs with an
    *  inflated R whose NIS is ~0 by construction and says nothing about the stance tuning. */
   private final RollingANIS anisContact = new RollingANIS("invariantAnisContact", yoConsistencyMonitorWindow, registry);
   /** Gravity leveling, quasi-static ticks only. */
   private final RollingANIS anisGravity = new RollingANIS("invariantAnisGravity", yoConsistencyMonitorWindow, registry);

   // Per-foot contact-update conditioning diagnostics (mirrors the JointKF S-conditioning): cond(S) proxy (log10),
   // residual norm, and whether the update was applied (the conditioning gate can skip it). Plus a global
   // gate-skip counter across contact + gravity updates.
   private final SideDependentList<YoDouble> yoContactCondSProxyLog10;
   private final SideDependentList<YoDouble> yoContactResidualNorm;
   private final SideDependentList<YoBoolean> yoContactUpdateApplied;
   private final YoInteger yoInvariantUpdateGateSkipCount = new YoInteger("invariantUpdateGateSkipCount", registry);

   /**
    * Contact innovation gate: a contact update whose NIS exceeds this has its R scaled by NIS / gate, which
    * bounds its correction (see {@link InvariantUpdater}). Such an update is a foot declared in contact that
    * is not where a stationary foot would be -- on the 2026-09-28 Alex RL log, swing feet the foot switch
    * called loaded, at NIS up to 1.8e4, 6.8% of applied updates against 0.1% expected.
    * <p>
    * OFF by default (NaN), because it measured much worse there: at the χ²₃ 99.9% point (16.27) the
    * invariant arm 4's mean walking v_z went from -41 to -1082 mm/s. The high-NIS updates are mostly the
    * stance feet pulling an already-drifted state back; bounding them lets the drift run. Kept as a live
    * switch for diagnosis: set a positive threshold to enable.
    */
   public static final double DEFAULT_CONTACT_NIS_GATE_PROBABILITY = 0.999;
   private final YoDouble yoContactNISGate = new YoDouble("invariantContactNISGate", registry);
   private final SideDependentList<YoDouble> yoContactInnovationInflation = new SideDependentList<>(new YoDouble("invariantContactInnovationInflationLeft", registry),
                                                                                                    new YoDouble("invariantContactInnovationInflationRight", registry));
   private final YoInteger yoContactInnovationInflatedCount = new YoInteger("invariantContactInnovationInflatedCount", registry);

   /**
    * Kinematic base-velocity measurement (see {@link InvariantEKF#updateBodyVelocity}): each foot in contact
    * (probability above 0.5) gives the body velocity {@code −(ω × r + ṙ)} from leg kinematics, applied after the
    * contact updates. It is what keeps the kinematics-based estimator's velocity from running away; the contact
    * update alone observes velocity only through position, and on the 2026-09-28 Alex RL log a few tens of
    * milliseconds of wrong contact grew into multi-m/s divergence before position caught it. Live switch (on by
    * default) and isotropic body-frame standard deviation.
    */
   private final YoBoolean yoKinematicVelocityEnabled = new YoBoolean("invariantKinematicVelocityEnabled", registry);
   private final YoDouble yoKinematicVelocityStd = new YoDouble("invariantKinematicVelocityStd", registry);
   /** Diagnostics: the per-foot kinematic body-velocity measurement y (pelvis frame), NaN when the foot is not applied. */
   private final SideDependentList<YoDouble[]> yoKinematicVelocityMeasurement = new SideDependentList<>(
         new YoDouble[] {new YoDouble("invariantKinematicVelocityMeasuredXLeft", registry), new YoDouble("invariantKinematicVelocityMeasuredYLeft", registry), new YoDouble("invariantKinematicVelocityMeasuredZLeft", registry)},
         new YoDouble[] {new YoDouble("invariantKinematicVelocityMeasuredXRight", registry), new YoDouble("invariantKinematicVelocityMeasuredYRight", registry), new YoDouble("invariantKinematicVelocityMeasuredZRight", registry)});
   /**
    * Array-observed kinematic-velocity noise: the kinematic velocity assumes a rigid leg, and the IMU array measures
    * how badly that leg is violating rigidity right now (fast off-axis residual of its IMU pairs, previous tick).
    * On 11/05 that violation predicted the per-foot kinematic-velocity error (Spearman +0.55..+0.63, top quintile
    * 3x the bottom). R_v gets gain * violation^2 on its diagonal. 0 = off; default 30 (arm 6, A20), inert without an off-axis provider.
    */
   private final YoDouble yoKinematicVelocityArrayViolationGain = new YoDouble("invariantKinematicVelocityArrayViolationGain", registry);
   /**
    * Encoder-only counterpart of the array-violation term (ablation, P3): adds {@code gain * sum(qd^2)} over the leg's
    * joints to each diagonal entry of the KV covariance. 0 (default) = off.
    */
   private final YoDouble yoKinematicVelocityJointSpeedGain = new YoDouble("invariantKinematicVelocityJointSpeedGain", registry);
   private final SideDependentList<YoDouble> yoKinematicVelocityJointSpeedSquared = new SideDependentList<>(side -> new YoDouble(
         "invariantKinematicVelocityJointSpeedSquared" + side.getPascalCaseName(), registry));
   public static final double DEFAULT_KINEMATIC_VELOCITY_ARRAY_VIOLATION_GAIN = 30.0;
   private final SideDependentList<YoDouble> yoKinematicVelocityArrayViolation = new SideDependentList<>(new YoDouble("invariantKinematicVelocityArrayViolationLeft", registry),
                                                                                                         new YoDouble("invariantKinematicVelocityArrayViolationRight", registry));
   private java.util.function.ToDoubleFunction<RobotSide> legViolationSource = null;

   private final SideDependentList<YoDouble> yoKinematicVelocityNIS = new SideDependentList<>(new YoDouble("invariantKinematicVelocityNISLeft", registry),
                                                                                               new YoDouble("invariantKinematicVelocityNISRight", registry));
   private final SideDependentList<YoBoolean> yoKinematicVelocityApplied = new SideDependentList<>(new YoBoolean("invariantKinematicVelocityAppliedLeft", registry),
                                                                                                   new YoBoolean("invariantKinematicVelocityAppliedRight", registry));
   private final us.ihmc.mecano.spatial.Twist soleRelativeTwist = new us.ihmc.mecano.spatial.Twist();
   private final FrameVector3D soleRelativeVelocity = new FrameVector3D();
   private final FramePoint3D soleInPelvis = new FramePoint3D();
   private final us.ihmc.euclid.tuple3D.Vector3D kinematicBodyVelocity = new us.ihmc.euclid.tuple3D.Vector3D();
   private final us.ihmc.euclid.matrix.Matrix3D kinematicVelocityCovariance = new us.ihmc.euclid.matrix.Matrix3D();

   /**
    * Joint-velocity covariance in the kinematic velocity noise: N_v = sigma_v^2 I + s * J_c Sigma_qd J_c^T, with J_c
    * the Jacobian from the leg's joint rates to the velocity of the stationary point c relative to the pelvis (in
    * the pelvis frame) and Sigma_qd the joint-level filter's velocity covariance. Why: the measurement is built
    * from that filter's qd, so its uncertainty is the joint uncertainty pushed through J_c. With the contact anchors
    * weak (invariantContactVarianceWithKinematicVelocity), this is the only path by which the joint-level
    * covariance -- and so the IMU-pair noise model -- reaches the base estimate; with a constant N_v only the
    * joint-level MEAN does. Active only when a source with a covariance is installed
    * ({@link #setKinematicVelocityJointCovarianceSource}); joints the source does not carry (the ankles) get
    * {@code invariantKinematicVelocityUnfilteredJointVelocityVariance}.
    */
   private final YoBoolean yoKinematicVelocityUseJointCovariance = new YoBoolean("invariantKinematicVelocityUseJointCovariance", registry);
   private final YoDouble yoKinematicVelocityJointCovarianceScale = new YoDouble("invariantKinematicVelocityJointCovarianceScale", registry);
   private final YoDouble yoKinematicVelocityUnfilteredJointVelocityVariance = new YoDouble("invariantKinematicVelocityUnfilteredJointVelocityVariance",
                                                                                            registry);
   private final SideDependentList<YoDouble> yoKinematicVelocityJointNoiseTrace = new SideDependentList<>(new YoDouble("invariantKinematicVelocityJointNoiseTraceLeft",
                                                                                                                       registry),
                                                                                                          new YoDouble("invariantKinematicVelocityJointNoiseTraceRight",
                                                                                                                       registry));
   public static final double DEFAULT_UNFILTERED_JOINT_VELOCITY_VARIANCE = 0.1 * 0.1; // JointKFParameters.SIGMA_QD_UNFILTERED^2
   private us.ihmc.stateEstimation.jointLevel.OneDoFJointStateSource kinematicVelocityJointSource = null;
   private final SideDependentList<us.ihmc.mecano.algorithms.GeometricJacobianCalculator> legJacobians = new SideDependentList<>();
   private final SideDependentList<us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics[]> legJoints = new SideDependentList<>();
   private final SideDependentList<DMatrixRMaj> pointJacobianInPelvis = new SideDependentList<>();
   private final SideDependentList<DMatrixRMaj> legVelocityCovariance = new SideDependentList<>();
   private final SideDependentList<DMatrixRMaj> pointJacobianTimesCovariance = new SideDependentList<>();
   private final DMatrixRMaj jointVelocityNoise = new DMatrixRMaj(3, 3);
   private final us.ihmc.euclid.matrix.RotationMatrix soleToPelvisRotation = new us.ihmc.euclid.matrix.RotationMatrix();
   private final us.ihmc.euclid.transform.RigidBodyTransform soleToPelvisTransform = new us.ihmc.euclid.transform.RigidBodyTransform();
   public static final double DEFAULT_KINEMATIC_VELOCITY_STD = 0.1; // m/s

   /**
    * Which point of a stance foot the kinematic velocity measurement assumes is not moving. The sole origin is
    * violated by a rolling foot: rolling onto the toe lifts the sole origin, which biases the measured pelvis
    * velocity downward (-13..-18 mm/s on the 2026-09-28 Alex RL log). With this on, the point is the foot's
    * center of pressure from its foot switch -- low-pass filtered, projected into the foot polygon when noise
    * puts it outside, the sole origin when the switch has none (too little force) -- as the kinematics-based
    * estimator does ({@code trustCoPAsNonSlippingContactPoint}). Needs {@link #setCenterOfPressureSources}.
    */
   private final YoBoolean yoKinematicVelocityUseCoP = new YoBoolean("invariantKinematicVelocityUseCoP", registry);
   private final YoDouble yoCoPFilterBreakFrequency = new YoDouble("invariantKinematicVelocityCoPBreakFrequency", registry);
   public static final double DEFAULT_COP_FILTER_BREAK_FREQUENCY = 40.0; // Hz, Alex's DRC CoP filter
   private SideDependentList<? extends us.ihmc.robotics.sensors.FootSwitchInterface> copSources = null;
   private final SideDependentList<us.ihmc.euclid.referenceFrame.FrameConvexPolygon2D> footPolygons = new SideDependentList<>();
   private final SideDependentList<us.ihmc.yoVariables.euclid.referenceFrame.YoFramePoint2D> yoFilteredCoP = new SideDependentList<>();
   private final SideDependentList<boolean[]> copFilterInitialized = new SideDependentList<>(new boolean[1], new boolean[1]);
   private final us.ihmc.euclid.referenceFrame.FramePoint2D rawCoP = new us.ihmc.euclid.referenceFrame.FramePoint2D();
   private final FramePoint3D stationaryPoint = new FramePoint3D();

   /**
    * Which stance feet feed the kinematic velocity measurement, by load: with this on, a foot is trusted once its
    * vertical force exceeds {@code invariantKinematicVelocityTrustLoad} of body weight and released below
    * {@code invariantKinematicVelocityUntrustLoad} -- the kinematics-based estimator's rule (35% / 25% on Alex,
    * {@code getForceInPercentOfWeightThresholdToTrustFoot}). Contact probability above 0.5 is still required.
    * Contact detection holds a lifting foot for tens of milliseconds after it unloads, and a rising foot biases
    * the measured pelvis velocity downward; the load releases it first. Uses the foot switches of
    * {@link #setCenterOfPressureSources} ({@code getFootLoadPercentage}).
    */
   private final YoBoolean yoKinematicVelocityUseLoadGate = new YoBoolean("invariantKinematicVelocityUseLoadGate", registry);
   private final YoDouble yoKinematicVelocityTrustLoad = new YoDouble("invariantKinematicVelocityTrustLoad", registry);
   private final YoDouble yoKinematicVelocityUntrustLoad = new YoDouble("invariantKinematicVelocityUntrustLoad", registry);
   /**
    * Seconds a foot must have been in trusted contact (probability above 0.5) before its kinematic velocity is used;
    * 0 = from the first trusted tick (the original behaviour). Right after touchdown the sole is not yet stationary: on
    * a hard landing it is pressed into the ground and pushed back out. In MuJoCo (perceptive walking, 2026-11-17) a
    * foot landing on a stair step at ~0.5 m/s rose 6-7 mm over the first ~100 ms of trusted contact (sole up to
    * 150 mm/s), read as the pelvis sinking: about -10 mm of height error per step up, the same in the DRC estimator.
    */
   private final YoDouble yoKinematicVelocityTouchdownDelay = new YoDouble("invariantKinematicVelocityTouchdownDelay", registry);
   /**
    * Extra standard deviation (m/s) on the world-vertical component of the kinematic velocity for the first
    * {@code invariantKinematicVelocityTouchdownVerticalWindow} seconds a foot is trusted (0 = off). In MuJoCo the landed
    * sole is still pushed back up out of the ground (0.7-3.3 mm over ~100 ms, 2026-11-18) while it is already trusted,
    * so the stationary-foot velocity reads the pelvis as sinking: -5 mm/s on flat, -25 climbing, -13 descending. Unlike
    * the touchdown delay, the horizontal components stay in.
    */
   private final YoDouble yoKinematicVelocityTouchdownVerticalStd = new YoDouble("invariantKinematicVelocityTouchdownVerticalStd", registry);
   private final YoDouble yoKinematicVelocityTouchdownVerticalWindow = new YoDouble("invariantKinematicVelocityTouchdownVerticalWindow", registry);
   private final us.ihmc.euclid.matrix.RotationMatrix touchdownRotation = new us.ihmc.euclid.matrix.RotationMatrix();
   private final us.ihmc.euclid.tuple3D.Vector3D touchdownVerticalInBody = new us.ihmc.euclid.tuple3D.Vector3D();
   private final SideDependentList<YoDouble> yoKinematicVelocityTrustedContactTime = new SideDependentList<>(side -> new YoDouble(
         "invariantKinematicVelocityTrustedContactTime" + side.getPascalCaseName(),
         registry));
   private final SideDependentList<YoBoolean> yoKinematicVelocityLoadTrusted = new SideDependentList<>(new YoBoolean("invariantKinematicVelocityLoadTrustedLeft", registry),
                                                                                                        new YoBoolean("invariantKinematicVelocityLoadTrustedRight", registry));
   public static final double DEFAULT_KINEMATIC_VELOCITY_TRUST_LOAD = 0.35;

   /**
    * Contact position-update variance (m², isotropic) used while the kinematic velocity measurement is enabled;
    * non-positive or NaN keeps the configured contact noise. The position anchors sit at the sole origin, which a
    * rolling foot lifts, and their update then drags velocity down: on the 2026-09-28 Alex RL log, with the
    * kinematic velocity measurement on, the steady vertical velocity bias fell monotonically from -9 mm/s at the
    * configured 1 cm to +-1 mm/s at 1 m, and the rest-height drift fell with it. The contact update has no
    * rotation block, so this costs only global position, which the velocity measurement no longer needs. The
    * touchdown re-seed keeps the configured covariance.
    */
   private final YoDouble yoContactVarianceWithKinematicVelocity = new YoDouble("invariantContactVarianceWithKinematicVelocity", registry);
   public static final double DEFAULT_CONTACT_VARIANCE_WITH_KINEMATIC_VELOCITY = 1.0; // (1 m)^2
   public static final double DEFAULT_KINEMATIC_VELOCITY_UNTRUST_LOAD = 0.25;

   /**
    * Rear-foot early release (off by default). In double support the foot being unloaded is rolling about its toe line
    * while the kinematic velocity treats the filtered CoP, 7-8 cm behind it, as stationary; and its leg is springing
    * back as ~200 N leaves it. Both bias that foot's measurement downward (KV z error -16 and -29 mm/s in the last two
    * stance deciles on 11/05 mocap), which is most of the InEKF height drift. With this on, a trusted foot whose load is
    * below {@code invariantKinematicVelocityRearReleaseLoad} and has been falling over the last
    * {@value RearFootReleaseLatch#RATE_WINDOW} ticks, while the other foot is trusted, is released until it lifts (load below
    * the untrust load) -- the existing hysteresis would otherwise re-trust it at once, since its load is still above
    * the trust load. The loading front foot is never released (its load is rising).
    */
   private final YoBoolean yoKinematicVelocityRearRelease = new YoBoolean("invariantKinematicVelocityRearRelease", registry);
   private final YoDouble yoKinematicVelocityRearReleaseLoad = new YoDouble("invariantKinematicVelocityRearReleaseLoad", registry);
   private final SideDependentList<YoBoolean> yoKinematicVelocityRearReleased = new SideDependentList<>(new YoBoolean("invariantKinematicVelocityRearReleasedLeft", registry),
                                                                                                         new YoBoolean("invariantKinematicVelocityRearReleasedRight", registry));
   public static final double DEFAULT_KINEMATIC_VELOCITY_REAR_RELEASE_LOAD = 0.5;
   /** Unloading rate (load fraction per second) below which a light foot is standing sway, not a weight transfer. */
   private final YoDouble yoKinematicVelocityRearReleaseRate = new YoDouble("invariantKinematicVelocityRearReleaseRate", registry);
   public static final double DEFAULT_KINEMATIC_VELOCITY_REAR_RELEASE_RATE = 1.0; // 1/s: 0.02 over the 20 ms window
   private final RearFootReleaseLatch rearFootReleaseLatch = new RearFootReleaseLatch();

   /**
    * Toe pivot (off by default: pitch rate 0). A sole pitching toe-down about its front edge (heel-off) is stationary at
    * that edge, not at the CoP: the torque-estimated, low-pass-filtered CoP stays 7-8 cm behind the toe line while the
    * heel lifts (11/05 mocap: filtered CoP at +3.5..+4.1 cm from the sole center, the toe line at +10.5..+11.6 cm), so the
    * kinematic velocity of that foot reads the foot's rotation as a base velocity, downward. While the sole's pitch rate
    * (sole frame, toe-down positive) exceeds {@code invariantKinematicVelocityPivotPitchRate} and the raw CoP is ahead
    * of the sole center, the stationary point's x is moved to {@code invariantKinematicVelocityPivotEdgeX}. The heel
    * edge is deliberately NOT used at heel-strike: that early-stance positive error partly offsets the late negative
    * one, and pivoting both edges made the drift worse in replay (−4.3 vs −3.4 mm/s on morning walk 1).
    */
   private final YoDouble yoKinematicVelocityPivotPitchRate = new YoDouble("invariantKinematicVelocityPivotPitchRate", registry);
   private final YoDouble yoKinematicVelocityPivotEdgeX = new YoDouble("invariantKinematicVelocityPivotEdgeX", registry);
   /**
    * The raw CoP must be at least this far ahead of the sole center (m) for the toe pivot. 0 (the original rule) lets it
    * fire at touchdown too: in the 11/05 replay half of all pivot ticks fall in the first 20% of stance, while the foot
    * flattens about its HEEL with the CoP behind center (median -1.9 cm, p90 up to +1.8 cm).
    */
   private final YoDouble yoKinematicVelocityPivotMinCoPX = new YoDouble("invariantKinematicVelocityPivotMinCoPX", registry);
   private final SideDependentList<YoDouble> yoKinematicVelocitySolePitchRate = new SideDependentList<>(new YoDouble("invariantKinematicVelocitySolePitchRateLeft", registry),
                                                                                                        new YoDouble("invariantKinematicVelocitySolePitchRateRight", registry));
   private final SideDependentList<YoBoolean> yoKinematicVelocityPivoting = new SideDependentList<>(new YoBoolean("invariantKinematicVelocityPivotingLeft", registry),
                                                                                                     new YoBoolean("invariantKinematicVelocityPivotingRight", registry));
   public static final double DEFAULT_KINEMATIC_VELOCITY_PIVOT_PITCH_RATE = 0.1; // rad/s, when enabled
   public static final double DEFAULT_KINEMATIC_VELOCITY_PIVOT_EDGE_X = 0.105; // m ahead of the sole center (Alex V2 toe line)
   private final us.ihmc.mecano.spatial.Twist soleTwist = new us.ihmc.mecano.spatial.Twist();

   /**
    * Initial roll/pitch standard deviation (rad, world x/y rotation error) used when the filter is initialized;
    * non-positive or NaN keeps the isotropic {@code initialCovariance}. With P = 1·I the tilt σ is 1 rad, and the
    * first velocity residual is explained as tilt through the velocity-rotation coupling the propagation builds
    * (δθ ≈ Δv / (g t)): in simulation the robot drops ~30 ms before landing, the free-fall integration leaves
    * 0.3 m/s for the kinematic velocity measurement to remove, and the estimate swung 0.5-0.8 rad in pitch within
    * 50 ms, tripping the RL base-angle failure detector (45 deg) in 9 of 10 starts. The initial pose comes from a
    * source that already levels tilt (simulation ground truth, or the gyro/gravity-leveled pose on re-anchor),
    * so roll/pitch are known to a few degrees; yaw keeps the isotropic value.
    */
   private final YoDouble yoInitialTiltStd = new YoDouble("invariantInitialTiltStd", registry);
   public static final double DEFAULT_INITIAL_TILT_STD = 0.05;
   /**
    * If true, re-anchoring after a hold keeps the rotation covariance block the filter carried through the hold
    * (gravity leveling keeps it informed) instead of resetting it; velocity, position and contacts still reset.
    */
   private final YoBoolean yoReAnchorKeepsRotationCovariance = new YoBoolean("invariantReAnchorKeepsRotationCovariance", registry);
   /**
    * Start-up settle: after (re)initialization the filter stays on the hold path (gyro + gravity leveling, base
    * velocity zeroed, no contact or velocity updates) until a foot is in contact and the accelerometer has been
    * quasi-static for {@link #yoStartupSettleDuration}, or {@link #yoStartupSettleTimeout} has passed. In
    * simulation the robot starts ~5 mm above the floor: the foot switches already report contact (they read
    * joint torque, and the controller is pushing), the accelerometer reads free fall for ~30 ms and then a landing
    * transient of up to 15 m/s², and the filter integrated 0.3 m/s it then had to remove through the
    * velocity-rotation coupling -- pitch swung 20-45 deg. The timeout keeps a robot that starts moving at once
    * from being held indefinitely.
    */
   private final YoBoolean yoStartupSettleEnabled = new YoBoolean("invariantStartupSettleEnabled", registry);
   private final YoDouble yoStartupSettleDuration = new YoDouble("invariantStartupSettleDuration", registry);
   private final YoDouble yoStartupSettleTimeout = new YoDouble("invariantStartupSettleTimeout", registry);
   private final YoBoolean yoStartupSettled = new YoBoolean("invariantStartupSettled", registry);
   private final YoDouble yoStartupQuietTime = new YoDouble("invariantStartupQuietTime", registry);
   private final YoDouble yoStartupElapsed = new YoDouble("invariantStartupElapsed", registry);
   /**
    * While the start-up settle holds the filter with a foot in contact, move the base with the stance feet (leg
    * odometry: each trusted foot keeps the world point where it was first trusted) instead of freezing it. A robot
    * that starts moving at once, as an RL policy does in simulation, otherwise drifts away from a frozen estimate for
    * the whole timeout (60-140 mm in the perceptive walking test, kept for the rest of the run). Hanging and FROZEN
    * keep the frozen position: nothing measures translation there.
    */
   private final YoBoolean yoStartupHoldTracksKinematics = new YoBoolean("invariantStartupHoldTracksKinematics", registry);
   private final SideDependentList<Point3D> startupHoldFootAnchors = new SideDependentList<>(new Point3D(), new Point3D());
   private final boolean[] startupHoldFootAnchored = new boolean[RobotSide.values.length];
   private final FramePoint3D startupHoldSoleInBody = new FramePoint3D();
   private final Vector3D startupHoldBasePosition = new Vector3D();
   private final Point3D startupHoldCandidate = new Point3D();
   private final Vector3D startupHoldSoleInWorld = new Vector3D();
   private final RotationMatrix startupHoldRotation = new RotationMatrix();

   /**
    * Yaw audit: how much each kind of measurement update turned the estimated heading this tick (rad, world z), and
    * the world-yaw standard deviation. Heading is unobservable for this filter, so only the gyro should turn it; an
    * update that does is pulling an innovation into the unobservable direction through the covariance.
    */
   private final YoDouble yoYawChangeContact = new YoDouble("invariantYawChangeContact", registry);
   private final YoDouble yoYawChangeKinematicVelocity = new YoDouble("invariantYawChangeKinematicVelocity", registry);
   private final YoDouble yoYawChangeGravity = new YoDouble("invariantYawChangeGravity", registry);
   private final YoDouble yoYawChangeFromUpdates = new YoDouble("invariantYawChangeFromUpdatesIntegrated", registry);
   private final YoDouble yoYawStd = new YoDouble("invariantYawStd", registry);
   /**
    * Kinematic-velocity updates may not turn the heading or move the yaw-axis gyro bias (Schmidt consider on those two
    * rows; on by default, false restores the original update). The kinematic velocity carries the gyro bias through its lever arm, -(omega - b) x r, and propagation
    * correlates the bias with the unobservable heading, so a large horizontal innovation (a slipping or rebounding foot)
    * otherwise turns the heading: 5-7 deg per stairs run in MuJoCo, with the gyro exact.
    */
   private final YoBoolean yoKinematicVelocityHeadingConsider = new YoBoolean("invariantKinematicVelocityHeadingConsider", registry);
   /**
    * Soft innovation gate for the kinematic velocity (NIS, 3 dof; 0 or NaN = off, the original behaviour): above it the
    * measurement noise is inflated by NIS / gate. Without it a foot that is still moving when it becomes trusted (a hard
    * touchdown on a stair edge) can throw the base velocity by 1 m/s in one tick: MuJoCo stairs, 2026-11-17.
    */
   private final YoDouble yoKinematicVelocityNISGate = new YoDouble("invariantKinematicVelocityNISGate", registry);
   /**
    * Kinematic-velocity updates may not move the world positions (base and contact anchors; Schmidt consider). Absolute
    * position is unobservable and its covariance grows with its correlation to velocity, so a large kinematic-velocity
    * innovation (a hard touchdown going down a step) otherwise moved the base by 0.4-4.7 m in one tick in MuJoCo.
    */
   private final YoBoolean yoKinematicVelocityPositionConsider = new YoBoolean("invariantKinematicVelocityPositionConsider", registry);
   /**
    * Position consider on the world x and y only (default true). Considering the height too wrecked it on the 11/05
    * motion-capture replays (drift -0.4 to -2...-4.4 mm/s): the velocity-height correlation is doing real work there.
    */
   private final YoBoolean yoKinematicVelocityPositionConsiderHorizontalOnly = new YoBoolean("invariantKinematicVelocityPositionConsiderHorizontalOnly", registry);
   /**
    * Position consider applies only to kinematic-velocity updates with NIS above this (0 = every update). Always
    * considering cost 0.5% of the path in horizontal error on 11/05; the MuJoCo jumps came from NIS 9-8000 updates.
    */
   private final YoDouble yoKinematicVelocityPositionConsiderNIS = new YoDouble("invariantKinematicVelocityPositionConsiderNIS", registry);
   /** Height of each contact anchor and their difference: on stairs the feet stand a step apart (diagnostic). */
   private final YoDouble yoContactAnchorHeightDifference = new YoDouble("invariantContactAnchorHeightDifference", registry);
   private final YoDouble yoContactAnchorHeightLeft = new YoDouble("invariantContactAnchorHeightLeft", registry);
   private final YoDouble yoContactAnchorHeightRight = new YoDouble("invariantContactAnchorHeightRight", registry);
   private final us.ihmc.euclid.tuple3D.Vector3D contactAnchorLeft = new us.ihmc.euclid.tuple3D.Vector3D();
   private final us.ihmc.euclid.tuple3D.Vector3D contactAnchorRight = new us.ihmc.euclid.tuple3D.Vector3D();
   private final RotationMatrix yawAuditRotation = new RotationMatrix();

   /**
    * Height audit (diagnostic): per tick, the base height change made by each phase (predict, gravity, contact,
    * kinematic velocity), the part of it a rotation correction makes by rotating the world position about the origin
    * (right-invariant retraction p+ = dR p + J xi_p), and the running totals. Added 2026-11-19 to tell where height goes
    * on Alex002 stair logs; with the contact anchor heights it also tells whether the feet were really a step apart.
    */
   private final String[] heightAuditPhases = {"Predict", "Gravity", "Contact", "KinematicVelocity"};
   private final YoDouble[] yoHeightChange = new YoDouble[heightAuditPhases.length];
   private final YoDouble[] yoHeightChangeFromRotation = new YoDouble[heightAuditPhases.length];
   private final YoDouble[] yoHeightChangeIntegrated = new YoDouble[heightAuditPhases.length];
   private final YoDouble[] yoHeightChangeFromRotationIntegrated = new YoDouble[heightAuditPhases.length];
   {
      for (int i = 0; i < heightAuditPhases.length; i++)
      {
         yoHeightChange[i] = new YoDouble("invariantHeightChange" + heightAuditPhases[i], registry);
         yoHeightChangeFromRotation[i] = new YoDouble("invariantHeightChangeFromRotation" + heightAuditPhases[i], registry);
         yoHeightChangeIntegrated[i] = new YoDouble("invariantHeightChangeIntegrated" + heightAuditPhases[i], registry);
         yoHeightChangeFromRotationIntegrated[i] = new YoDouble("invariantHeightChangeFromRotationIntegrated" + heightAuditPhases[i], registry);
      }
   }
   private final RotationMatrix heightAuditRotationBefore = new RotationMatrix();
   private final RotationMatrix heightAuditRotationAfter = new RotationMatrix();
   private final us.ihmc.euclid.tuple3D.Vector3D heightAuditPositionBefore = new us.ihmc.euclid.tuple3D.Vector3D();
   private final us.ihmc.euclid.tuple3D.Vector3D heightAuditPositionAfter = new us.ihmc.euclid.tuple3D.Vector3D();
   private final us.ihmc.euclid.tuple3D.Vector3D heightAuditRotated = new us.ihmc.euclid.tuple3D.Vector3D();

   private void heightAuditBefore()
   {
      ekf.getRotation(heightAuditRotationBefore);
      ekf.getState().getBasePosition(heightAuditPositionBefore);
   }

   private void heightAuditAfter(int phase)
   {
      ekf.getRotation(heightAuditRotationAfter);
      ekf.getState().getBasePosition(heightAuditPositionAfter);
      double change = heightAuditPositionAfter.getZ() - heightAuditPositionBefore.getZ();
      // dR = R_after R_before^T applied to the position before: the height change a pure rotation correction makes.
      heightAuditRotationBefore.inverseTransform(heightAuditPositionBefore, heightAuditRotated);
      heightAuditRotationAfter.transform(heightAuditRotated);
      double fromRotation = heightAuditRotated.getZ() - heightAuditPositionBefore.getZ();
      yoHeightChange[phase].set(change);
      yoHeightChangeFromRotation[phase].set(fromRotation);
      yoHeightChangeIntegrated[phase].add(change);
      yoHeightChangeFromRotationIntegrated[phase].add(fromRotation);
   }

   private double auditYaw()
   {
      ekf.getRotation(yawAuditRotation);
      return yawAuditRotation.getYaw();
   }

   private void recordYawChange(YoDouble perTick, double yawBefore)
   {
      double change = us.ihmc.euclid.tools.EuclidCoreTools.angleDifferenceMinusPiToPi(auditYaw(), yawBefore);
      perTick.add(change);
      yoYawChangeFromUpdates.add(change);
   }
   public static final double DEFAULT_STARTUP_SETTLE_DURATION = 0.1;
   public static final double DEFAULT_STARTUP_SETTLE_TIMEOUT = 2.0;
   private final org.ejml.data.DMatrixRMaj startCovariance = new org.ejml.data.DMatrixRMaj(15 + 3 * NUMBER_OF_CONTACTS, 15 + 3 * NUMBER_OF_CONTACTS);
   /**
    * Start-up tilt alignment: before the start-up settle ends, the first {@link #STARTUP_TILT_ALIGNMENT_WINDOW} of
    * quasi-static accelerometer readings sets roll/pitch directly (yaw kept from the initial pose), and the filter
    * restarts from the aligned pose with the start covariance. Until then gravity leveling is not applied. The
    * initial pose is level, but Alex hangs from the hoist with the pelvis pitched ~11 deg (2026-10-13 logs): leveling
    * then corrected 11 deg over ~3 s, and with the gyro bias as a state the bias took part of it, -45 mrad/s in pitch
    * at t = 2 s and +6 mrad/s in yaw that stayed until the first rest.
    */
   private final YoBoolean yoStartupTiltAlignmentEnabled = new YoBoolean("invariantStartupTiltAlignment", registry);
   private final YoBoolean yoStartupTiltAligned = new YoBoolean("invariantStartupTiltAligned", registry);
   private final YoDouble yoStartupTiltAlignmentAngle = new YoDouble("invariantStartupTiltAlignmentAngle", registry);
   private static final double STARTUP_TILT_ALIGNMENT_WINDOW = 0.05; // s of quasi-static samples averaged
   private final Vector3D startupSpecificForceSum = new Vector3D();
   private double startupSpecificForceTime = 0.0;
   private final Vector3D alignedUp = new Vector3D();
   private final Vector3D alignedBasePosition = new Vector3D();

   // Gyro bias as a filter state (the "imperfect" InEKF): pitch/roll bias become observable while walking through
   // gravity and the kinematic velocity/contact updates, which the joint-level KF cannot provide (its stance
   // anchors are invalid on rolling feet, see JointKFParameters.ANCHOR_RESIDUAL_GATE). Rest estimates from
   // RestGyroBiasEstimator enter as direct bias measurements, which also pin yaw. Off by default; when on, the
   // filter's own b̂ replaces both the upstream provider's bias and invariantUseRestGyroBias.
   private final YoBoolean yoEstimateGyroBias = new YoBoolean("invariantEstimateGyroBias", registry);
   private final YoDouble yoGyroBiasRandomWalkStd = new YoDouble("invariantGyroBiasRandomWalkStd", registry);
   private final YoDouble yoGyroBiasInitialStd = new YoDouble("invariantGyroBiasInitialStd", registry);
   private final YoDouble yoRestGyroBiasMeasurementStd = new YoDouble("invariantRestGyroBiasMeasurementStd", registry);
   private final YoDouble yoGyroBiasStateX = new YoDouble("invariantGyroBiasStateInPelvisFrameX", registry);
   private final YoDouble yoGyroBiasStateY = new YoDouble("invariantGyroBiasStateInPelvisFrameY", registry);
   private final YoDouble yoGyroBiasStateZ = new YoDouble("invariantGyroBiasStateInPelvisFrameZ", registry);
   private final YoDouble yoGyroBiasStateStdX = new YoDouble("invariantGyroBiasStateStdX", registry);
   private final YoDouble yoGyroBiasStateStdY = new YoDouble("invariantGyroBiasStateStdY", registry);
   private final YoDouble yoGyroBiasStateStdZ = new YoDouble("invariantGyroBiasStateStdZ", registry);

   // The kinematic body-velocity measurement's time-correlated error (see KinematicVelocityErrorModel). WHITE by
   // default, which leaves the filter exactly as before; STATE / CONSIDER carry a Gauss-Markov block (τ, σ).
   private final us.ihmc.yoVariables.variable.YoEnum<KinematicVelocityErrorModel> yoKinematicVelocityErrorModel
         = new us.ihmc.yoVariables.variable.YoEnum<>("invariantKinematicVelocityErrorModel", registry, KinematicVelocityErrorModel.class);
   private final YoDouble yoKinematicVelocityErrorTimeConstant = new YoDouble("invariantKinematicVelocityErrorTimeConstant", registry);
   private final YoDouble yoKinematicVelocityErrorStd = new YoDouble("invariantKinematicVelocityErrorStd", registry);
   /** Vertical (body z) stationary std of the error state; the horizontal one is invariantKinematicVelocityErrorStd. */
   private final YoDouble yoKinematicVelocityErrorStdZ = new YoDouble("invariantKinematicVelocityErrorStdZ", registry);
   private final YoDouble yoKinematicVelocityErrorX = new YoDouble("invariantKinematicVelocityErrorX", registry);
   private final YoDouble yoKinematicVelocityErrorY = new YoDouble("invariantKinematicVelocityErrorY", registry);
   private final YoDouble yoKinematicVelocityErrorZ = new YoDouble("invariantKinematicVelocityErrorZ", registry);
   private final YoDouble yoKinematicVelocityErrorStateStd = new YoDouble("invariantKinematicVelocityErrorStateStd", registry);
   public static final double DEFAULT_KINEMATIC_VELOCITY_ERROR_TIME_CONSTANT = 0.1; // s
   public static final double DEFAULT_KINEMATIC_VELOCITY_ERROR_STD = 0.03; // m/s, x and y
   public static final double DEFAULT_KINEMATIC_VELOCITY_ERROR_STD_Z = 0.03; // m/s; isotropic until the per-axis replay is in
   private KinematicVelocityErrorModel kinematicVelocityErrorModelInUse = KinematicVelocityErrorModel.WHITE;
   private double kinematicVelocityErrorParametersInUse = Double.NaN;
   /**
    * (rad/s)/sqrt(s). Replay of the 2026-10-06 Alex002 logs: 1e-5 gives the smallest bias error at rest entry
    * (0.6/1.2/0.4 mrad/s roll/pitch/yaw); 1e-4 and 1e-3 let walking drag the bias (up to 4 mrad/s yaw, 1.6 deg/min).
    */
   public static final double DEFAULT_GYRO_BIAS_RANDOM_WALK_STD = 1.0e-5;
   public static final double DEFAULT_GYRO_BIAS_INITIAL_STD = 0.01;
   public static final double DEFAULT_REST_GYRO_BIAS_MEASUREMENT_STD = 1.0e-3;
   private boolean gyroBiasEstimationWasActive = false;
   private int lastRestGyroBiasUpdates = 0;
   private final FrameVector3D restBiasInPelvis = new FrameVector3D();

   // The gyro bias actually subtracted from the raw gyro this tick, AFTER the MAX_GYRO_BIAS clamp, plus a count
   // of ticks the clamp bound. This is the "is the upstream bias sane" diagnostic.
   //
   // Published in BOTH frames, with the frame in the name. The pelvis IMU is yawed +90 deg about Z relative to
   // the pelvis, so the IMU-frame axes are NOT the pelvis axes of the same name (pelvis roll = -imu_Y, pelvis
   // pitch = +imu_X). Every one of these variables used to be IMU-frame with nothing in the name saying so,
   // sitting directly beside pelvis-frame rates -- which is exactly how a pitch bias gets read as a roll bias.
   // The bias is ESTIMATED in the IMU frame (that is where it physically lives), so that stays the primary; the
   // pelvis-frame copy is what you want when correlating against roll/pitch drift.
   // The gyro bias re-measured at every two-foot standing rest (RestGyroBiasEstimator). It always runs, so every
   // invariant log carries it beside the applied bias; invariantUseRestGyroBias makes the filter subtract it in
   // place of the upstream provider's (zero until the first rest completes a window).
   private final RestGyroBiasEstimator restGyroBias = new RestGyroBiasEstimator(registry);
   private final YoBoolean yoUseRestGyroBias = new YoBoolean("invariantUseRestGyroBias", registry);
   private final us.ihmc.euclid.transform.RigidBodyTransform imuToSoleTransform = new us.ihmc.euclid.transform.RigidBodyTransform();
   private final SideDependentList<us.ihmc.euclid.tuple4D.Quaternion> imuInSole = new SideDependentList<>(new us.ihmc.euclid.tuple4D.Quaternion(),
                                                                                                         new us.ihmc.euclid.tuple4D.Quaternion());
   private static final double REST_CONTACT_PROBABILITY = 0.9;
   private final YoDouble yoAppliedGyroBiasImuX = new YoDouble("invariantAppliedGyroBiasInIMUFrameX", registry);
   private final YoDouble yoAppliedGyroBiasImuY = new YoDouble("invariantAppliedGyroBiasInIMUFrameY", registry);
   private final YoDouble yoAppliedGyroBiasImuZ = new YoDouble("invariantAppliedGyroBiasInIMUFrameZ", registry);
   private final YoDouble yoAppliedGyroBiasPelvisX = new YoDouble("invariantAppliedGyroBiasInPelvisFrameX", registry);
   private final YoDouble yoAppliedGyroBiasPelvisY = new YoDouble("invariantAppliedGyroBiasInPelvisFrameY", registry);
   private final YoDouble yoAppliedGyroBiasPelvisZ = new YoDouble("invariantAppliedGyroBiasInPelvisFrameZ", registry);
   // Frame-invariant, so it needs no frame in the name and the old name is kept.
   private final YoDouble yoAppliedGyroBiasNorm = new YoDouble("invariantAppliedGyroBiasNorm", registry);
   private final YoInteger yoGyroBiasClampCount = new YoInteger("invariantGyroBiasClampCount", registry);

   // The RAW (un-bias-corrected) gyro expressed in the PELVIS frame -- the apples-to-apples partner for
   // invariantRootAngularVelocityBody{X,Y,Z}. Without this, the only raw gyro in the log is IMU-frame
   // (gyroscope_pelvis_imu*, pelvis_imuAngularVelocityInIMUFrame*), and comparing either of those against the
   // pelvis-frame estimate shows the mount rotation, not an estimator error: invariant_X tracks -raw_Y, so the
   // two "agree" in sign only when raw_X*raw_Y < 0, i.e. it flips with the motion quadrant and reads as an
   // intermittent, configuration-dependent sign error. It is not one. Diff THESE two and you see the bias, and
   // nothing else.
   private final YoDouble yoRawAngularVelocityBodyX = new YoDouble("invariantRawAngularVelocityBodyX", registry);
   private final YoDouble yoRawAngularVelocityBodyY = new YoDouble("invariantRawAngularVelocityBodyY", registry);
   private final YoDouble yoRawAngularVelocityBodyZ = new YoDouble("invariantRawAngularVelocityBodyZ", registry);

   // Estimate outputs for logging/comparison.
   private final YoFramePoint3D yoBasePosition = new YoFramePoint3D("invariantFilterPelvisBasePosition", ReferenceFrame.getWorldFrame(), registry);
   private final YoQuaternion yoBaseOrientation = new YoQuaternion("invariantFilterPelvisBaseOrientation", registry);
   private final YoFrameVector3D yoBaseVelocity = new YoFrameVector3D("invariantFilterPelvisBaseVelocity", ReferenceFrame.getWorldFrame(), registry);

   // Body-frame (pelvis-frame) views of the estimate. RPY is the estimated base orientation as
   // yaw-pitch-roll (world->body), addressing the earlier TODO for a controller-convention comparison; the
   // body velocity is the world base velocity rotated into the estimated pelvis frame (Rᵀ v). These are set
   // raw from the filter's own rotation, so the YoFrameVector3D is world-frame-labelled but holds body-frame
   // numbers (the name carries the frame), matching the existing "...Body" comparison variables.
   private final YoFrameYawPitchRoll yoBaseOrientationRPY = new YoFrameYawPitchRoll("invariantFilterPelvisOrientation",
                                                                                    ReferenceFrame.getWorldFrame(),
                                                                                    registry);
   private final YoFrameVector3D yoBaseVelocityBody = new YoFrameVector3D("invariantFilterPelvisBaseVelocityBody",
                                                                          ReferenceFrame.getWorldFrame(),
                                                                          registry);

   // 1-sigma covariance envelope around the base estimate: upper/lower = estimate +/- sqrt(diag(P)), read
   // from the filter's tangent-ordered covariance [δφ; δv; δp; …]. Position and velocity get a full
   // upper/lower envelope in the world frame; orientation exposes its per-axis tangent standard deviation
   // (rad) directly, since a +/- band on a rotation is not a meaningful world-frame vector.
   private final YoFramePoint3D yoBasePositionUpperBound = new YoFramePoint3D("invariantFilterPelvisBasePositionUpperBound",
                                                                              ReferenceFrame.getWorldFrame(),
                                                                              registry);
   private final YoFramePoint3D yoBasePositionLowerBound = new YoFramePoint3D("invariantFilterPelvisBasePositionLowerBound",
                                                                              ReferenceFrame.getWorldFrame(),
                                                                              registry);
   private final YoFrameVector3D yoBaseVelocityUpperBound = new YoFrameVector3D("invariantFilterPelvisBaseVelocityUpperBound",
                                                                                ReferenceFrame.getWorldFrame(),
                                                                                registry);
   private final YoFrameVector3D yoBaseVelocityLowerBound = new YoFrameVector3D("invariantFilterPelvisBaseVelocityLowerBound",
                                                                                ReferenceFrame.getWorldFrame(),
                                                                                registry);
   private final YoFrameVector3D yoBaseOrientationStandardDeviation = new YoFrameVector3D("invariantFilterPelvisOrientationStdDev",
                                                                                          ReferenceFrame.getWorldFrame(),
                                                                                          registry);

   // Per-tick temporary for the body-frame base velocity (Rᵀ v); pre-allocated to keep doControl allocation-free.
   private final Vector3D invariantLinearVelocityBody = new Vector3D();

   // Main (DRC) estimator's pelvis pose, kept only for the 3D marker (position is unobservable so it drifts).
   private final YoFramePoint3D yoMainBasePosition = new YoFramePoint3D("mainFilterPelvisBasePosition", ReferenceFrame.getWorldFrame(), registry);
   private final YoQuaternion yoMainBaseOrientation = new YoQuaternion("mainFilterPelvisBaseOrientation", registry);

   // Observable comparisons against the DRC estimator: orientation, and root-joint linear/angular velocity.
   private final YoDouble yoBaseOrientationErrorAngle = new YoDouble("invariantMinusMainOrientationErrorAngle", registry);

   private final YoFrameVector3D yoMainRootLinearVelocity = new YoFrameVector3D("mainRootLinearVelocityWorld", ReferenceFrame.getWorldFrame(), registry);
   private final YoFrameVector3D yoInvariantRootLinearVelocity = new YoFrameVector3D("invariantRootLinearVelocityWorld",
                                                                                     ReferenceFrame.getWorldFrame(),
                                                                                     registry);
   private final YoDouble yoLinearVelocityErrorMagnitude = new YoDouble("invariantMinusMainLinearVelocityErrorMagnitude", registry);

   // Body-frame numbers stored in world-frame-labelled vars (set raw); names carry the frame.
   private final YoFrameVector3D yoMainRootAngularVelocity = new YoFrameVector3D("mainRootAngularVelocityBody", ReferenceFrame.getWorldFrame(), registry);
   private final YoFrameVector3D yoInvariantRootAngularVelocity = new YoFrameVector3D("invariantRootAngularVelocityBody",
                                                                                      ReferenceFrame.getWorldFrame(),
                                                                                      registry);
   private final YoDouble yoAngularVelocityErrorMagnitude = new YoDouble("invariantMinusMainAngularVelocityErrorMagnitude", registry);

   //TODO: add YoVariable of body-frame RPY for comparison to controller convention

   /**
    * @param fullRobotModel             the (shared) estimator robot model used for forward kinematics.
    * @param sensorOutputMap            processed sensor outputs (IMU + joints).
    * @param primaryImuName             sensor name of the pelvis (base) IMU to use, e.g.
    *                                   {@code sensorInformation.getPrimaryBodyImu()}. Matched against
    *                                   {@link IMUSensorReadOnly#getSensorName()} in {@code sensorOutputMap}.
    * @param dt                         estimator timestep Δt (s).
    * @param gyroVariance               continuous gyro noise variance σ_ω² for the propagator.
    * @param accelVariance              continuous accel noise variance σ_a² for the propagator.
    * @param contactVariance            continuous contact-slip noise variance σ_c² for the propagator.
    * @param contactMeasurementVariance per-axis body-frame contact measurement variance (m²).
    * @param initialCovariance          scalar for the initial P = initialCovariance · I.
    * @param gravitationalAcceleration  the robot process's gravitational acceleration (m/s²), i.e.
    *                                   {@code AvatarEstimatorThreadFactory.getGravity()}. Sign not considered.
    */
   public InvariantEKFStateEstimator(FullHumanoidRobotModel fullRobotModel,
                                     SensorOutputMapReadOnly sensorOutputMap,
                                     String primaryImuName,
                                     double dt,
                                     double gyroVariance,
                                     double accelVariance,
                                     double contactVariance,
                                     double contactMeasurementVariance,
                                     double initialCovariance,
                                     double gravitationalAcceleration)
   {
      this(fullRobotModel,
           sensorOutputMap,
           primaryImuName,
           new ZeroIMUBiasProvider(), // no upstream bias estimation: subtracting an exact zero changes no arithmetic
           dt,
           gyroVariance,
           accelVariance,
           contactVariance,
           contactMeasurementVariance,
           initialCovariance,
           gravitationalAcceleration);
   }

   /**
    * @param imuBiasProvider upstream bias estimates for the primary IMU (e.g. the joint-level
    *                        pre-filter, or {@link ZeroIMUBiasProvider} for none). Biases are
    *                        subtracted from the raw measurements in the IMU measurement frame,
    *                        before the pelvis-frame transform.
    */
   public InvariantEKFStateEstimator(FullHumanoidRobotModel fullRobotModel,
                                     SensorOutputMapReadOnly sensorOutputMap,
                                     String primaryImuName,
                                     IMUBiasProvider imuBiasProvider,
                                     double dt,
                                     double gyroVariance,
                                     double accelVariance,
                                     double contactVariance,
                                     double contactMeasurementVariance,
                                     double initialCovariance,
                                     double gravitationalAcceleration)
   {
      this.dt = dt;
      this.initialCovariance = initialCovariance;
      this.sensorOutputMap = sensorOutputMap;
      this.imuBiasProvider = Objects.requireNonNull(imuBiasProvider, "imuBiasProvider must not be null (use ZeroIMUBiasProvider)");

      ekf = new InvariantEKF(NUMBER_OF_CONTACTS, gyroVariance, accelVariance, contactVariance, gravitationalAcceleration, true, true);
      // Defaults = the recommended configuration (2026-11-20, A20 retune on 11/05 mocap): Gauss-Markov KV error state
      // (tau 0.1 s, sigma 0.03 m/s), short-flight hold 0.15 s, leg-violation gain 30 (inert without the off-axis
      // artifact: the violation is NaN until an off-axis provider is installed, so arm 4 is unaffected).
      yoKinematicVelocityErrorModel.set(KinematicVelocityErrorModel.STATE);
      yoNoContactHoldDelay.set(DEFAULT_NO_CONTACT_HOLD_DELAY);
      yoKinematicVelocityArrayViolationGain.set(DEFAULT_KINEMATIC_VELOCITY_ARRAY_VIOLATION_GAIN);
      yoKinematicVelocityErrorTimeConstant.set(DEFAULT_KINEMATIC_VELOCITY_ERROR_TIME_CONSTANT);
      yoKinematicVelocityTouchdownVerticalWindow.set(0.1);
      yoKinematicVelocityPositionConsiderHorizontalOnly.set(true);
      // On by default (2026-11-18): removes the 0.5-4 m horizontal jumps on hard touchdowns in MuJoCo; on the 11/05
      // motion-capture replays velocity, NEES and height drift are unchanged (|drift change| <= 0.06 mm/s).
      yoKinematicVelocityPositionConsider.set(true);
      yoKinematicVelocityPositionConsiderNIS.set(9.0);
      // On by default (2026-11-18): a stiff touchdown's first trusted tick can read 5-7 m/s (MuJoCo stairs, solref 0.005);
      // at 100 only gross outliers are touched, and the 11/05 motion-capture results are unchanged (drift <= 0.07 mm/s).
      yoKinematicVelocityNISGate.set(100.0);
      yoKinematicVelocityErrorStd.set(DEFAULT_KINEMATIC_VELOCITY_ERROR_STD);
      yoKinematicVelocityErrorStdZ.set(DEFAULT_KINEMATIC_VELOCITY_ERROR_STD_Z);
      yoGyroBiasRandomWalkStd.set(DEFAULT_GYRO_BIAS_RANDOM_WALK_STD);
      yoGyroBiasInitialStd.set(DEFAULT_GYRO_BIAS_INITIAL_STD);
      yoRestGyroBiasMeasurementStd.set(DEFAULT_REST_GYRO_BIAS_MEASUREMENT_STD);

      referenceFrames = new HumanoidReferenceFrames(fullRobotModel);
      pelvisFrame = referenceFrames.getPelvisFrame();
      for (RobotSide side : RobotSide.values)
         soleFrames.put(side, referenceFrames.getSoleFrame(side));

      Objects.requireNonNull(primaryImuName, "primaryImuName must not be null");
      imuSensor = sensorOutputMap.getIMUOutputs()
                                 .stream()
                                 .filter(imu -> imu.getSensorName().equals(primaryImuName))
                                 .findFirst()
                                 .orElseThrow(() -> new IllegalArgumentException("No IMU named '" + primaryImuName
                                                                                 + "' found in sensor output map. Available: "
                                                                                 + sensorOutputMap.getIMUOutputs()
                                                                                                   .stream()
                                                                                                   .map(IMUSensorReadOnly::getSensorName)
                                                                                                   .toList()));

      contactMeasurementNoiseProvider = new ConstantContactMeasurementNoiseProvider(contactMeasurementVariance);

      this.baseContactVariance = contactVariance;
      yoContactProbability = new SideDependentList<>(new YoDouble("invariantContactProbabilityLeft", registry),
                                                     new YoDouble("invariantContactProbabilityRight", registry));

      yoContactNIS = new SideDependentList<>(new YoDouble("invariantContactNISLeft", registry),
                                             new YoDouble("invariantContactNISRight", registry));
      yoContactCondSProxyLog10 = new SideDependentList<>(new YoDouble("invariantContactCondSProxyLog10Left", registry),
                                                         new YoDouble("invariantContactCondSProxyLog10Right", registry));
      yoContactResidualNorm = new SideDependentList<>(new YoDouble("invariantContactResidualNormLeft", registry),
                                                      new YoDouble("invariantContactResidualNormRight", registry));
      yoContactUpdateApplied = new SideDependentList<>(new YoBoolean("invariantContactUpdateAppliedLeft", registry),
                                                       new YoBoolean("invariantContactUpdateAppliedRight", registry));
      yoContactSHPHtTrace = new SideDependentList<>(new YoDouble("invariantContactSHPHtTraceLeft", registry),
                                                    new YoDouble("invariantContactSHPHtTraceRight", registry));
      yoContactSRTrace = new SideDependentList<>(new YoDouble("invariantContactSRTraceLeft", registry),
                                                 new YoDouble("invariantContactSRTraceRight", registry));
      yoContactRInflation = new SideDependentList<>(new YoDouble("invariantContactRInflationLeft", registry),
                                                    new YoDouble("invariantContactRInflationRight", registry));
      yoContactPContactTrace = new SideDependentList<>(new YoDouble("invariantContactPContactTraceLeft", registry),
                                                       new YoDouble("invariantContactPContactTraceRight", registry));
      yoContactCorrectionRotNorm = new SideDependentList<>(new YoDouble("invariantContactCorrectionRotNormLeft", registry),
                                                           new YoDouble("invariantContactCorrectionRotNormRight", registry));
      yoContactCorrectionVelNorm = new SideDependentList<>(new YoDouble("invariantContactCorrectionVelNormLeft", registry),
                                                           new YoDouble("invariantContactCorrectionVelNormRight", registry));
      yoContactCorrectionPosNorm = new SideDependentList<>(new YoDouble("invariantContactCorrectionPosNormLeft", registry),
                                                           new YoDouble("invariantContactCorrectionPosNormRight", registry));
      yoReseedArmed = new SideDependentList<>(new YoBoolean("invariantContactReseedArmedLeft", registry),
                                              new YoBoolean("invariantContactReseedArmedRight", registry));
      yoReseedCount = new SideDependentList<>(new YoInteger("invariantContactReseedCountLeft", registry),
                                              new YoInteger("invariantContactReseedCountRight", registry));
      yoReseedResidual = new SideDependentList<>(new YoDouble("invariantContactReseedResidualLeft", registry),
                                                 new YoDouble("invariantContactReseedResidualRight", registry));
      yoReseedEnabled.set(true);
      int rearmDwellTicks = Math.max(1, (int) Math.round(RESEED_REARM_DWELL_SECONDS / dt));
      reseedLatches = new SideDependentList<>(new TouchdownReseedLatch(RESEED_TRIGGER_PROBABILITY, RESEED_REARM_PROBABILITY, rearmDwellTicks, false),
                                              new TouchdownReseedLatch(RESEED_TRIGGER_PROBABILITY, RESEED_REARM_PROBABILITY, rearmDwellTicks, false));
      for (RobotSide side : RobotSide.values)
         yoReseedArmed.get(side).set(false); // arm only after a clean sustained swing (prob < re-arm threshold for the dwell)
      // Two-sided χ² acceptance band for the contact-update NIS (constant: fixed DOF and confidence).
      ChiSquaredDistribution contactNISDistribution = new ChiSquaredDistribution(CONTACT_MEASUREMENT_DOF);
      double lowerTail = 0.5 * (1.0 - CONSISTENCY_CONFIDENCE);
      yoContactNISLowerBound.set(contactNISDistribution.inverseCumulativeProbability(lowerTail));
      yoContactNISUpperBound.set(contactNISDistribution.inverseCumulativeProbability(1.0 - lowerTail));
      yoConsistencyMonitorWindow.set(DEFAULT_CONSISTENCY_MONITOR_WINDOW);
      yoGravityNIS.setToNaN();
      yoContactNISGate.set(Double.NaN); // off; chi2_3(DEFAULT_CONTACT_NIS_GATE_PROBABILITY) = 16.27 when enabled for diagnosis
      // Defaults measured on the 2026-09-28 Alex RL log (replay, full session): no divergence (time at |v| > 2 m/s
      // 1.4-3.2% -> 0 on the invariant arms) and a steady vertical velocity bias of +-1 mm/s (DRC: +4).
      yoKinematicVelocityEnabled.set(true);
      yoKinematicVelocityStd.set(DEFAULT_KINEMATIC_VELOCITY_STD);
      yoKinematicVelocityUseCoP.set(true);
      yoKinematicVelocityUseLoadGate.set(true);
      yoContactVarianceWithKinematicVelocity.set(DEFAULT_CONTACT_VARIANCE_WITH_KINEMATIC_VELOCITY);
      yoInitialTiltStd.set(DEFAULT_INITIAL_TILT_STD);
      yoKinematicVelocityUseJointCovariance.set(true);
      yoKinematicVelocityJointCovarianceScale.set(1.0);
      yoKinematicVelocityUnfilteredJointVelocityVariance.set(DEFAULT_UNFILTERED_JOINT_VELOCITY_VARIANCE);
      yoReAnchorKeepsRotationCovariance.set(true);
      yoStartupSettleEnabled.set(true);
      yoStartupSettleDuration.set(DEFAULT_STARTUP_SETTLE_DURATION);
      yoStartupSettleTimeout.set(DEFAULT_STARTUP_SETTLE_TIMEOUT);
      yoStartupHoldTracksKinematics.set(true);
      // On by default (2026-11-17): on the 11/05 replays it changes nothing (velocity, drift and NEES identical, heading
      // -0.1 to -0.3 deg); on MuJoCo stairs it removes the update-driven heading excursions (up to 110-140 deg).
      yoKinematicVelocityHeadingConsider.set(true);
      yoStartupTiltAlignmentEnabled.set(true);
      yoKinematicVelocityTrustLoad.set(DEFAULT_KINEMATIC_VELOCITY_TRUST_LOAD);
      yoKinematicVelocityRearRelease.set(false);
      yoKinematicVelocityRearReleaseLoad.set(DEFAULT_KINEMATIC_VELOCITY_REAR_RELEASE_LOAD);
      yoKinematicVelocityRearReleaseRate.set(DEFAULT_KINEMATIC_VELOCITY_REAR_RELEASE_RATE);
      yoKinematicVelocityPivotPitchRate.set(0.0); // off; DEFAULT_KINEMATIC_VELOCITY_PIVOT_PITCH_RATE when turned on
      yoKinematicVelocityPivotEdgeX.set(DEFAULT_KINEMATIC_VELOCITY_PIVOT_EDGE_X);
      yoKinematicVelocityUntrustLoad.set(DEFAULT_KINEMATIC_VELOCITY_UNTRUST_LOAD);
      yoCoPFilterBreakFrequency.set(DEFAULT_COP_FILTER_BREAK_FREQUENCY);
      // Default fallback: forward-kinematics-only contact detection on the estimator's own sole frames
      // (already refreshed each tick in doControl, so no frame-updater hook is needed here).
      contactProbabilityProvider = new KinematicContactDetector(soleFrames, null, dt);
   }

   /** Whether the last tick held translation (no foot in contact, frozen, or the start-up hold). */
   public boolean isHoldingTranslation()
   {
      return heldLastTick;
   }

   /** The base IMU this filter propagates with (its own attitude estimate feeds the health monitor). */
   public IMUSensorReadOnly getImuSensor()
   {
      return imuSensor;
   }

   /** Rolling kinematic-velocity ANIS per DoF (the consistency monitor's value; NaN before any update). */
   public double getKinematicVelocityAnisPerDof()
   {
      return anisKinematicVelocity.getValue();
   }

   @Override
   public void initializeEstimator(RigidBodyTransformReadOnly rootJointTransform, TObjectDoubleMap<String> jointPositions)
   {
      referenceFrames.updateFrames();

      tempRotation.set(rootJointTransform.getRotation());
      Point3D basePosition = new Point3D(rootJointTransform.getTranslation());

      Tuple3DReadOnly[] contactPositions = new Tuple3DReadOnly[NUMBER_OF_CONTACTS];
      for (RobotSide side : RobotSide.values)
      {
         contactInWorld.setToZero(soleFrames.get(side));
         contactInWorld.changeFrame(ReferenceFrame.getWorldFrame());
         contactPositions[contactIndex(side)] = new Point3D(contactInWorld);
      }

      ekf.initialize(tempRotation, new Vector3D(), basePosition, contactPositions, startCovariance(false));
      resetStartupSettle();
      updateYoVariables();
   }

   private void resetStartupSettle()
   {
      yoStartupSettled.set(false);
      java.util.Arrays.fill(startupHoldFootAnchored, false);
      yoStartupQuietTime.set(0.0);
      yoStartupElapsed.set(0.0);
      yoStartupTiltAligned.set(false);
      startupSpecificForceSum.setToZero();
      startupSpecificForceTime = 0.0;
   }

   /** @return true while the start-up tilt alignment is still to come (gravity leveling waits for it). */
   private boolean isStartupTiltAlignmentPending()
   {
      return yoStartupTiltAlignmentEnabled.getBooleanValue() && yoStartupSettleEnabled.getBooleanValue() && !yoStartupTiltAligned.getBooleanValue()
             && !yoStartupSettled.getBooleanValue();
   }

   /**
    * Averages quasi-static specific force (pelvis frame, bias-corrected) over {@link #STARTUP_TILT_ALIGNMENT_WINDOW},
    * then restarts the filter with roll/pitch from it and yaw, base position and velocity from the current
    * estimate; contacts are re-placed by FK about the new pose.
    */
   private void updateStartupTiltAlignment()
   {
      if (!isStartupTiltAlignmentPending())
         return;
      if (!ekf.isGravityQuasiStatic(linearAcceleration,
                                    rawAngularVelocity,
                                    QUASI_STATIC_ACCEL_TOLERANCE,
                                    QUASI_STATIC_GYRO_THRESHOLD,
                                    QUASI_STATIC_HORIZONTAL_ACCEL_THRESHOLD))
      {
         startupSpecificForceSum.setToZero();
         startupSpecificForceTime = 0.0;
         return;
      }
      startupSpecificForceSum.add(linearAcceleration);
      startupSpecificForceTime += dt;
      if (startupSpecificForceTime < STARTUP_TILT_ALIGNMENT_WINDOW)
         return;

      // f = Rᵀ·e_z·|g| at rest; with R = Rz(yaw)·Ry(pitch)·Rx(roll): f ∝ (−sin p, sin r cos p, cos r cos p).
      alignedUp.setAndNormalize(startupSpecificForceSum);
      ekf.getRotation(tempRotation);
      double yaw = tempRotation.getYaw();
      double pitch = Math.atan2(-alignedUp.getX(), Math.sqrt(alignedUp.getY() * alignedUp.getY() + alignedUp.getZ() * alignedUp.getZ()));
      double roll = Math.atan2(alignedUp.getY(), alignedUp.getZ());
      tempRotation.transform(alignedUp); // the measured up in world with the old pose: its angle to e_z is the correction
      yoStartupTiltAlignmentAngle.set(Math.acos(Math.max(-1.0, Math.min(1.0, alignedUp.getZ()))));
      tempRotation.setYawPitchRoll(yaw, pitch, roll);

      ekf.getBasePosition(alignedBasePosition);
      for (RobotSide side : RobotSide.values)
      {
         contactInBody.setToZero(soleFrames.get(side));
         contactInBody.changeFrame(pelvisFrame);
         Point3D contact = reAnchorContactPositions[contactIndex(side)];
         tempRotation.transform(contactInBody, contact);
         contact.add(alignedBasePosition);
      }
      ekf.initialize(tempRotation, zeroVelocity, alignedBasePosition, reAnchorContactPositions, startCovariance(false));
      yoStartupTiltAligned.set(true);
   }

   /** @return true while the start-up settle still holds the filter (see {@link #yoStartupSettleEnabled}). */
   private boolean updateStartupSettle(boolean noContact)
   {
      if (yoStartupSettled.getBooleanValue() || !yoStartupSettleEnabled.getBooleanValue())
         return false;

      yoStartupElapsed.add(dt);
      boolean quasiStatic = ekf.isGravityQuasiStatic(linearAcceleration,
                                                     rawAngularVelocity,
                                                     QUASI_STATIC_ACCEL_TOLERANCE,
                                                     QUASI_STATIC_GYRO_THRESHOLD,
                                                     QUASI_STATIC_HORIZONTAL_ACCEL_THRESHOLD);
      if (!noContact && quasiStatic)
         yoStartupQuietTime.add(dt);
      else
         yoStartupQuietTime.set(0.0);

      if (yoStartupQuietTime.getDoubleValue() >= yoStartupSettleDuration.getDoubleValue()
          || yoStartupElapsed.getDoubleValue() >= yoStartupSettleTimeout.getDoubleValue())
      {
         yoStartupSettled.set(true);
         return false;
      }
      return true;
   }

   /**
    * Leg odometry for the start-up hold (see {@link #yoStartupHoldTracksKinematics}): a foot is anchored at its current
    * world position when it becomes trusted (contact probability above 0.5), and the base is placed so that the
    * anchored feet stay where they were, averaged over them. A foot that lifts loses its anchor and is re-anchored where
    * it lands. Position only; the hold keeps the velocity at zero and the re-anchor at release seeds the contacts.
    */
   private void trackBaseWithStanceFeet()
   {
      ekf.getRotation(startupHoldRotation);
      ekf.getState().getBasePosition(startupHoldBasePosition);
      startupHoldCandidate.setToZero();
      int anchoredFeet = 0;
      for (RobotSide side : RobotSide.values)
      {
         int index = side.ordinal();
         if (getContactProbability(side) <= 0.5)
         {
            startupHoldFootAnchored[index] = false;
            continue;
         }
         startupHoldSoleInBody.setToZero(soleFrames.get(side));
         startupHoldSoleInBody.changeFrame(pelvisFrame);
         startupHoldRotation.transform(startupHoldSoleInBody, startupHoldSoleInWorld); // R r: sole relative to the base, in world
         if (!startupHoldFootAnchored[index])
         {
            startupHoldFootAnchors.get(side).add(startupHoldBasePosition, startupHoldSoleInWorld);
            startupHoldFootAnchored[index] = true;
         }
         startupHoldCandidate.add(startupHoldFootAnchors.get(side));
         startupHoldCandidate.sub(startupHoldSoleInWorld);
         anchoredFeet++;
      }
      if (anchoredFeet == 0)
         return;
      startupHoldCandidate.scale(1.0 / anchoredFeet);
      ekf.getState().setBasePosition(startupHoldCandidate);
   }

   /**
    * P = initialCovariance·I with the world roll/pitch block set from {@link #yoInitialTiltStd}, or, when
    * {@code keepRotation} and enabled, the filter's current rotation block (cross terms dropped).
    */
   private org.ejml.data.DMatrixRMaj startCovariance(boolean keepRotation)
   {
      int r = ekf.getState().rotationTangentIndex();
      org.ejml.data.DMatrixRMaj current = ekf.getState().getCovariance();
      boolean keep = keepRotation && yoReAnchorKeepsRotationCovariance.getBooleanValue();

      startCovariance.zero();
      for (int i = 0; i < startCovariance.getNumRows(); i++)
         startCovariance.set(i, i, initialCovariance);

      int b = ekf.getState().gyroBiasTangentIndex();
      if (b >= 0)
      {
         // The bias block: kept across a re-anchor (the bias did not change because the feet moved), the initial
         // variance otherwise, and zero while bias estimation is off so the block stays decoupled.
         boolean active = ekf.isGyroBiasEstimationActive();
         double initialVariance = us.ihmc.euclid.tools.EuclidCoreTools.square(yoGyroBiasInitialStd.getDoubleValue());
         for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
               startCovariance.set(b + i, b + j, !active ? 0.0 : keepRotation ? current.get(b + i, b + j) : (i == j ? initialVariance : 0.0));
      }

      int bv = ekf.getState().kinematicVelocityBiasTangentIndex();
      if (bv >= 0)
      {
         // The measurement-error block starts at its stationary variance when modelled, zero (decoupled) otherwise.
         boolean modelled = ekf.isKinematicVelocityErrorModelActive();
         for (int i = 0; i < 3; i++)
         {
            double std = i < 2 ? yoKinematicVelocityErrorStd.getDoubleValue() : yoKinematicVelocityErrorStdZ.getDoubleValue();
            for (int j = 0; j < 3; j++)
               startCovariance.set(bv + i, bv + j, i == j && modelled ? std * std : 0.0);
         }
         ekf.getKinematicVelocityBias().setToZero();
      }

      if (keep)
      {
         for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
               startCovariance.set(r + i, r + j, current.get(r + i, r + j));
      }
      else
      {
         double tiltStd = yoInitialTiltStd.getDoubleValue();
         if (tiltStd > 0.0)
         {
            startCovariance.set(r, r, tiltStd * tiltStd);
            startCovariance.set(r + 1, r + 1, tiltStd * tiltStd);
         }
      }
      return startCovariance;
   }

   /**
    * Re-seed the flter when resuming from a held state: base pose from the current (gyro-tracked) pelvis frame,
    * contact anchors from current sole FK, zero velocity, covariance reset to P = initialCovariance * I except the
    * rotation block, which is kept (see {@link #yoReAnchorKeepsRotationCovariance}).
    * Runs only on the hold->active transition, so the allication here is not when the estimator is actively running yet.
    */
   /**
    * Replaces the contact FK measurement noise source (default: the constant isotropic diagonal).
    * This is the step-8 injection point for a covariance-routing provider (J Sigma_q J^T from a
    * joint-level pre-filter with {@code hasCovariance()}).
    */
   public void setContactMeasurementNoiseProvider(ContactMeasurementNoiseProvider contactMeasurementNoiseProvider)
   {
      this.contactMeasurementNoiseProvider = Objects.requireNonNull(contactMeasurementNoiseProvider);
   }

   private final Point3D reAnchorBasePosition = new Point3D();
   private final Vector3D reAnchorVelocity = new Vector3D();
   private final Point3D[] reAnchorContactPositions = {new Point3D(), new Point3D()};

   public void reAnchor()
   {
      referenceFrames.updateFrames();

      mainEstimatePelvisPose.setToZero(pelvisFrame);
      mainEstimatePelvisPose.changeFrame(ReferenceFrame.getWorldFrame());
      tempRotation.set(mainEstimatePelvisPose.getOrientation());
      reAnchorBasePosition.set(mainEstimatePelvisPose.getPosition());

      // Preallocated: this runs whenever both feet come back after a hold, which can happen mid-walk.
      for (RobotSide side: RobotSide.values)
      {
         contactInWorld.setToZero(soleFrames.get(side));
         contactInWorld.changeFrame(ReferenceFrame.getWorldFrame());
         reAnchorContactPositions[contactIndex(side)].set(contactInWorld);
      }

      ekf.initialize(tempRotation, reAnchorVelocity, reAnchorBasePosition, reAnchorContactPositions, startCovariance(true));
      updateYoVariables();
   }

   @Override
   public void doControl()
   {
      referenceFrames.updateFrames();

      // Refresh per-foot contact probabilities, then apply knob 2 (contact-position process noise) before
      // the prediction's covariance step consumes Q_c: a swing foot's anchor is given large slip noise so
      // it re-anchors softly on touchdown instead of kicking the base.
      contactProbabilityProvider.update();
      for (RobotSide side : RobotSide.values)
      {
         double contactProbability = clamp(contactProbabilityProvider.getContactProbability(side));
         yoContactProbability.get(side).set(contactProbability);
         ekf.setContactSlipVariance(contactIndex(side), contactSlipVariance(contactProbability));
      }

      // IMU omega and a: bias-corrected in the measurement frame (where the bias is estimated),
      // THEN expressed in the pelvis frame. Frame-checked sub() throws on a wrong-frame provider.
      angularVelocity.setIncludingFrame(imuSensor.getMeasurementFrame(), imuSensor.getAngularVelocityMeasurement());
      // Clamp the upstream gyro bias to a physically plausible range before subtracting: a runaway bias would
      // otherwise be integrated straight into base orientation (the pitch-drift mechanism). Publish the applied
      // (post-clamp) bias for visibility.
      updateRestGyroBias();
      syncGyroBiasEstimation();
      syncKinematicVelocityErrorModel();
      boolean clamped = false;
      if (ekf.isGyroBiasEstimationActive())
      {
         // The filter's own b̂ (pelvis frame), expressed in the IMU frame for the frame-checked sub() below. Not
         // clamped: the filter's model must see exactly the bias it subtracts.
         appliedGyroBias.setIncludingFrame(pelvisFrame, ekf.getGyroBias());
         appliedGyroBias.changeFrame(imuSensor.getMeasurementFrame());
      }
      else
      {
         if (yoUseRestGyroBias.getValue())
            appliedGyroBias.setIncludingFrame(imuSensor.getMeasurementFrame(), restGyroBias.getBias());
         else
            appliedGyroBias.setIncludingFrame(imuSensor.getMeasurementFrame(), imuBiasProvider.getAngularVelocityBiasInIMUFrame(imuSensor));
         clamped = clampGyroBias(appliedGyroBias);
      }
      if (clamped)
         yoGyroBiasClampCount.set(yoGyroBiasClampCount.getValue() + 1);
      yoAppliedGyroBiasImuX.set(appliedGyroBias.getX());
      yoAppliedGyroBiasImuY.set(appliedGyroBias.getY());
      yoAppliedGyroBiasImuZ.set(appliedGyroBias.getZ());
      yoAppliedGyroBiasNorm.set(appliedGyroBias.norm()); // frame-invariant
      // Same bias in the pelvis frame, for correlating against roll/pitch drift. Uses its own scratch: rotating
      // appliedGyroBias itself would break the frame-checked sub() below, which needs it in the IMU frame.
      appliedGyroBiasInPelvis.setIncludingFrame(appliedGyroBias);
      appliedGyroBiasInPelvis.changeFrame(pelvisFrame);
      yoAppliedGyroBiasPelvisX.set(appliedGyroBiasInPelvis.getX());
      yoAppliedGyroBiasPelvisY.set(appliedGyroBiasInPelvis.getY());
      yoAppliedGyroBiasPelvisZ.set(appliedGyroBiasInPelvis.getZ());
      // Keep the RAW gyro too: the quasi-static gate and its gravity reference must be built from sensors only,
      // never from a filter state or an upstream bias that could itself be diverging (FINDINGS.md §F.3).
      rawAngularVelocity.setIncludingFrame(imuSensor.getMeasurementFrame(), imuSensor.getAngularVelocityMeasurement());
      rawAngularVelocity.changeFrame(pelvisFrame);
      // Publish it: this is the pelvis-frame raw gyro, the ONLY correct thing to diff against
      // invariantRootAngularVelocityBody*. Their difference is exactly the applied bias, by construction.
      yoRawAngularVelocityBodyX.set(rawAngularVelocity.getX());
      yoRawAngularVelocityBodyY.set(rawAngularVelocity.getY());
      yoRawAngularVelocityBodyZ.set(rawAngularVelocity.getZ());
      angularVelocity.sub(appliedGyroBias);
      angularVelocity.changeFrame(pelvisFrame);
      linearAcceleration.setIncludingFrame(imuSensor.getMeasurementFrame(), imuSensor.getLinearAccelerationMeasurement());
      if (staticAccelerometerBias != null)
      {
         // Raw specific force and raw gyro (norm is frame-invariant), before any bias: the estimate is of the sensor.
         staticAccelerometerBias.update(linearAcceleration, rawAngularVelocity.norm(), dt);
         linearAcceleration.sub(staticAccelerometerBias.getBias());
      }
      else
      {
         linearAcceleration.sub(imuBiasProvider.getLinearAccelerationBiasInIMUFrame(imuSensor));
      }
      linearAcceleration.changeFrame(pelvisFrame);

      // Advance the gate's sensor-only gravity reference every tick, on both the held and the normal path.
      ekf.updateGravityReference(linearAcceleration, rawAngularVelocity, dt);

      boolean noContact = getContactProbability(RobotSide.LEFT) < CONTACT_HOLD_THRESHOLD && getContactProbability(RobotSide.RIGHT) < CONTACT_HOLD_THRESHOLD;

      updateStartupTiltAlignment();
      boolean startupHold = updateStartupSettle(noContact);

      yoNoContactDuration.set(noContact ? yoNoContactDuration.getDoubleValue() + dt : 0.0);
      boolean shortFlight = noContact && !heldLastTick && operatingMode != StateEstimatorMode.FROZEN && !startupHold
                            && yoNoContactDuration.getDoubleValue() <= yoNoContactHoldDelay.getDoubleValue();
      yoShortFlight.set(shortFlight);
      if (shortFlight)
      {
         // Short flight: nothing measures translation, but the velocity is real -- keep integrating it. The touchdown
         // re-seed re-anchors each foot when its probability rises again, so no re-anchor (and no velocity reset).
         ekf.predict(angularVelocity, linearAcceleration, dt);
         updateGravityLeveling();
         for (RobotSide side : RobotSide.values)
         {
            yoContactNIS.get(side).setToNaN();
            yoContactUpdateApplied.get(side).set(false);
         }
         updateYoVariables();
         return;
      }

      if (operatingMode == StateEstimatorMode.FROZEN || noContact || startupHold)
      {
         // Base translation is unobservable (frozen/hanging). Integrate
         // gyro as usual, but hold translation: zero the base velocity so the accel/gravity residual can't ramp
         // it (the -2 m/s drift in Z while hanging). Contact updates skipped by returning
         ekf.getState().getBasePosition(heldBasePosition);
         ekf.predict(angularVelocity, linearAcceleration, dt);
         // Gravity leveling is the ONLY roll/pitch observation available while hanging/no-contact. Its H has no
         // translation columns, but the right-invariant correction still moves the position: p+ = dR p + J xi_p
         // rotates it about the WORLD ORIGIN, by |p| times the correction angle (Alex002 11/24: 12.8 m in 263 s of
         // DIAGNOSTICS, 10 m from the origin). Nothing observes translation here, so put the held position back.
         updateGravityLeveling();
         ekf.getState().setBaseVelocity(zeroVelocity);
         ekf.getState().setBasePosition(heldBasePosition);
         if (startupHold && !noContact && operatingMode != StateEstimatorMode.FROZEN && yoStartupHoldTracksKinematics.getValue())
            trackBaseWithStanceFeet();
         heldLastTick = true;
         for (RobotSide side : RobotSide.values)
         {
            yoContactNIS.get(side).setToNaN();
            yoContactUpdateApplied.get(side).set(false);
         }
         updateYoVariables();
         return;
      }

      if (heldLastTick)
      {
         // First observable tick after a hold, feet have moved, so the contact anchors are stale
         // Need to re-ssed anchors form current FK before using contact update appropriately
         reAnchor();
         heldLastTick = false;
      }

      heightAuditBefore();
      ekf.predict(angularVelocity, linearAcceleration, dt);
      heightAuditAfter(0);

      // Gravity-leveling: the roll/pitch anchor the contact update cannot provide (its Jacobian has a zero
      // rotation block). Diagnostic refreshed every tick; update applied only when quasi-static.
      yoYawChangeContact.set(0.0);
      yoYawChangeKinematicVelocity.set(0.0);
      yoYawChangeGravity.set(0.0);
      double yawBefore = auditYaw();
      heightAuditBefore();
      updateGravityLeveling();
      heightAuditAfter(1);
      recordYawChange(yoYawChangeGravity, yawBefore);

      // Knob 1 (measurement covariance): inflate a swing foot's contact FK noise so it stops dragging the
      // base velocity, while a stance foot keeps constraining it.
      yoContactPBaseTrace.set(covarianceBlockTrace(ekf.getState().basePositionTangentIndex()));
      yawBefore = auditYaw();
      heightAuditBefore();
      ekf.setContactNISGate(yoContactNISGate.getDoubleValue());
      for (RobotSide side : RobotSide.values)
      {
         double contactProbability = yoContactProbability.get(side).getDoubleValue();
         contactInBody.setToZero(soleFrames.get(side));
         contactInBody.changeFrame(pelvisFrame);
         contactMeasurementNoiseProvider.packContactCovariance(side, inflatedContactCovariance);

         // H4 Phase 2: one-shot touchdown re-seed, BEFORE this side's update consumes the residual.
         // Uses the UN-inflated FK covariance (the re-seeded anchor is as good as the FK that placed it).
         if (yoReseedEnabled.getBooleanValue())
         {
            if (reseedLatches.get(side).advance(contactProbability))
            {
               yoReseedResidual.get(side).set(ekf.reseedContact(contactIndex(side), contactInBody, inflatedContactCovariance));
               yoReseedCount.get(side).increment();
            }
            yoReseedArmed.get(side).set(reseedLatches.get(side).isArmed());
         }

         double weakVariance = yoContactVarianceWithKinematicVelocity.getDoubleValue();
         if (yoKinematicVelocityEnabled.getBooleanValue() && weakVariance > 0.0)
         {
            inflatedContactCovariance.setIdentity();
            inflatedContactCovariance.scale(weakVariance);
         }
         double inflation = measurementInflation(contactProbability);
         inflatedContactCovariance.scale(inflation);
         yoContactRInflation.get(side).set(inflation);
         yoContactPContactTrace.get(side).set(covarianceBlockTrace(ekf.getState().contactTangentIndex(contactIndex(side))));
         ekf.update(contactIndex(side), contactInBody, inflatedContactCovariance);
         yoContactNIS.get(side).set(ekf.getLastNormalizedInnovationSquared());
         if (ekf.wasLastUpdateApplied() && contactProbability > 0.5)
            anisContact.add(ekf.getLastNormalizedInnovationSquared(), CONTACT_MEASUREMENT_DOF);
         yoContactInnovationInflation.get(side).set(ekf.getLastInnovationInflation());
         yoContactCondSProxyLog10.get(side).set(Math.log10(ekf.getLastConditionProxy()));
         yoContactResidualNorm.get(side).set(ekf.getLastResidualNorm());
         yoContactUpdateApplied.get(side).set(ekf.wasLastUpdateApplied());
         yoContactSHPHtTrace.get(side).set(ekf.getLastHPHtTrace());
         yoContactSRTrace.get(side).set(ekf.getLastMeasurementNoiseTrace());
         yoContactCorrectionRotNorm.get(side).set(ekf.getLastCorrectionRotationNorm());
         yoContactCorrectionVelNorm.get(side).set(ekf.getLastCorrectionVelocityNorm());
         yoContactCorrectionPosNorm.get(side).set(ekf.getLastCorrectionPositionNorm());
      }
      recordYawChange(yoYawChangeContact, yawBefore);
      heightAuditAfter(2);
      yawBefore = auditYaw();
      heightAuditBefore();
      ekf.setKinematicVelocityHeadingConsider(yoKinematicVelocityHeadingConsider.getValue());
      ekf.setKinematicVelocityNISGate(yoKinematicVelocityNISGate.getDoubleValue());
      ekf.setKinematicVelocityPositionConsider(yoKinematicVelocityPositionConsider.getValue());
      ekf.setKinematicVelocityPositionConsiderHorizontalOnly(yoKinematicVelocityPositionConsiderHorizontalOnly.getValue());
      ekf.setKinematicVelocityPositionConsiderNIS(yoKinematicVelocityPositionConsiderNIS.getDoubleValue());
      ekf.getState().getContactPosition(contactIndex(RobotSide.LEFT), contactAnchorLeft);
      ekf.getState().getContactPosition(contactIndex(RobotSide.RIGHT), contactAnchorRight);
      yoContactAnchorHeightLeft.set(contactAnchorLeft.getZ());
      yoContactAnchorHeightRight.set(contactAnchorRight.getZ());
      yoContactAnchorHeightDifference.set(contactAnchorLeft.getZ() - contactAnchorRight.getZ());
      updateKinematicVelocity();
      heightAuditAfter(3);
      recordYawChange(yoYawChangeKinematicVelocity, yawBefore);
      int r = ekf.getState().rotationTangentIndex();
      yoYawStd.set(Math.sqrt(Math.max(0.0, ekf.getState().getCovariance().get(r + 2, r + 2))));
      yoInvariantUpdateGateSkipCount.set(ekf.getUpdateGateSkipCount());
      yoContactInnovationInflatedCount.set(ekf.getInnovationInflatedCount());

      updateYoVariables();
   }

   /**
    * Where each foot's center of pressure comes from, for {@code invariantKinematicVelocityUseCoP}: the foot
    * switches (whose {@code getCenterOfPressure} is in their sole frame, NaN without enough force) and each
    * foot's contact points in its sole frame (the polygon a noisy CoP is projected into).
    */
   public void setCenterOfPressureSources(SideDependentList<? extends us.ihmc.robotics.sensors.FootSwitchInterface> footSwitches,
                                          SideDependentList<? extends java.util.List<? extends us.ihmc.euclid.referenceFrame.interfaces.FramePoint2DReadOnly>> footContactPoints)
   {
      copSources = footSwitches;
      for (RobotSide side : RobotSide.values)
      {
         MovingReferenceFrame sole = soleFrames.get(side);
         us.ihmc.euclid.referenceFrame.FrameConvexPolygon2D polygon = new us.ihmc.euclid.referenceFrame.FrameConvexPolygon2D(sole);
         for (us.ihmc.euclid.referenceFrame.interfaces.FramePoint2DReadOnly point : footContactPoints.get(side))
         {
            us.ihmc.euclid.referenceFrame.FramePoint3D p3 = new us.ihmc.euclid.referenceFrame.FramePoint3D(point.getReferenceFrame(), point.getX(), point.getY(), 0.0);
            p3.changeFrame(sole);
            polygon.addVertex(p3.getX(), p3.getY());
         }
         polygon.update();
         footPolygons.put(side, polygon);
         if (yoFilteredCoP.get(side) == null)
            yoFilteredCoP.put(side, new us.ihmc.yoVariables.euclid.referenceFrame.YoFramePoint2D("invariantKinematicVelocityCoP" + side.getPascalCaseName(), sole, registry));
      }
   }

   /**
    * The stationary point of a stance foot in its sole frame: the filtered, polygon-projected center of pressure,
    * or the sole origin when CoP use is off, has no source, or the switch reports none.
    */
   private void packStationaryPoint(RobotSide side, MovingReferenceFrame soleFrame)
   {
      stationaryPoint.setToZero(soleFrame);
      if (!yoKinematicVelocityUseCoP.getBooleanValue() || copSources == null)
         return;
      us.ihmc.euclid.referenceFrame.interfaces.FramePoint2DReadOnly cop = copSources.get(side).getCenterOfPressure();
      if (cop == null || cop.containsNaN())
      {
         rawCoP.setToZero(soleFrame);
      }
      else
      {
         stationaryPoint.setIncludingFrame(cop.getReferenceFrame(), cop.getX(), cop.getY(), 0.0);
         stationaryPoint.changeFrame(soleFrame);
         rawCoP.setIncludingFrame(soleFrame, stationaryPoint.getX(), stationaryPoint.getY());
         us.ihmc.euclid.referenceFrame.FrameConvexPolygon2D polygon = footPolygons.get(side);
         if (!polygon.isPointInside(rawCoP))
            polygon.orthogonalProjection(rawCoP);
      }
      us.ihmc.yoVariables.euclid.referenceFrame.YoFramePoint2D filtered = yoFilteredCoP.get(side);
      if (!copFilterInitialized.get(side)[0])
      {
         filtered.set(rawCoP);
         copFilterInitialized.get(side)[0] = true;
      }
      else
      {
         double alpha = us.ihmc.yoVariables.filters.AlphaFilterTools.computeAlphaGivenBreakFrequencyProperly(yoCoPFilterBreakFrequency.getDoubleValue(), dt);
         filtered.setX(alpha * filtered.getX() + (1.0 - alpha) * rawCoP.getX());
         filtered.setY(alpha * filtered.getY() + (1.0 - alpha) * rawCoP.getY());
      }
      stationaryPoint.setIncludingFrame(soleFrame, filtered.getX(), filtered.getY(), 0.0);

      double pivotRate = yoKinematicVelocityPivotPitchRate.getDoubleValue();
      if (pivotRate > 0.0)
      {
         soleFrame.getTwistOfFrame(soleTwist); // sole relative to world, expressed in the sole frame
         double pitchRate = soleTwist.getAngularPart().getY();
         yoKinematicVelocitySolePitchRate.get(side).set(pitchRate);
         boolean pivot = pitchRate > pivotRate && rawCoP.getX() >= yoKinematicVelocityPivotMinCoPX.getDoubleValue();
         yoKinematicVelocityPivoting.get(side).set(pivot);
         if (pivot)
            stationaryPoint.setX(yoKinematicVelocityPivotEdgeX.getDoubleValue());
      }
      else
      {
         yoKinematicVelocityPivoting.get(side).set(false);
      }
   }

   /** One body-velocity update per foot in contact: y = −(ω × r + ṙ), all in the pelvis frame. */
   /**
    * Installs the joint-level source whose velocity covariance enters the kinematic velocity noise (see
    * {@link #yoKinematicVelocityUseJointCovariance}). The leg Jacobians are built from the same one-DoF joint path
    * the covariance is packed against, so their columns line up by construction.
    */
   /** Per-leg rigidity violation from the IMU array (see invariantKinematicVelocityArrayViolationGain). */
   public void setKinematicVelocityLegViolationSource(java.util.function.ToDoubleFunction<RobotSide> source)
   {
      this.legViolationSource = source;
   }

   public void setKinematicVelocityJointCovarianceSource(us.ihmc.stateEstimation.jointLevel.OneDoFJointStateSource source,
                                                         us.ihmc.mecano.multiBodySystem.interfaces.RigidBodyBasics pelvis,
                                                         SideDependentList<? extends us.ihmc.mecano.multiBodySystem.interfaces.RigidBodyBasics> feet)
   {
      kinematicVelocityJointSource = source;
      if (source == null)
         return;
      for (RobotSide side : RobotSide.values)
      {
         us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics[] joints = us.ihmc.mecano.tools.MultiBodySystemTools.createOneDoFJointPath(pelvis,
                                                                                                                                             feet.get(side));
         us.ihmc.mecano.algorithms.GeometricJacobianCalculator calculator = new us.ihmc.mecano.algorithms.GeometricJacobianCalculator();
         calculator.setKinematicChain(joints); // same order as the covariance packed against joints
         calculator.setJacobianFrame(soleFrames.get(side));
         legJacobians.put(side, calculator);
         legJoints.put(side, joints);
         pointJacobianInPelvis.put(side, new DMatrixRMaj(3, joints.length));
         legVelocityCovariance.put(side, new DMatrixRMaj(joints.length, joints.length));
         pointJacobianTimesCovariance.put(side, new DMatrixRMaj(3, joints.length));
      }
   }

   /**
    * Adds s * J_c Sigma_qd J_c^T (pelvis frame) to {@code covariance}; {@link #stationaryPoint} must already hold c
    * in the sole frame. Returns the trace added, or 0 when no covariance is available.
    */
   private double addJointVelocityNoise(RobotSide side, us.ihmc.euclid.matrix.Matrix3D covariance)
   {
      if (kinematicVelocityJointSource == null || !yoKinematicVelocityUseJointCovariance.getBooleanValue() || !kinematicVelocityJointSource.hasCovariance())
         return 0.0;
      us.ihmc.mecano.algorithms.GeometricJacobianCalculator calculator = legJacobians.get(side);
      calculator.reset();
      DMatrixRMaj jacobian = calculator.getJacobianMatrix(); // 6 x n, angular rows first, in the sole frame
      DMatrixRMaj pointJacobian = pointJacobianInPelvis.get(side);
      soleFrames.get(side).getTransformToDesiredFrame(soleToPelvisTransform, pelvisFrame); // the one-argument overload allocates
      soleToPelvisRotation.set(soleToPelvisTransform.getRotation());
      computePointJacobian(jacobian, stationaryPoint, soleToPelvisRotation, pointJacobian);
      DMatrixRMaj sigma = legVelocityCovariance.get(side);
      kinematicVelocityJointSource.packVelocityCovariance(legJoints.get(side), yoKinematicVelocityUnfilteredJointVelocityVariance.getDoubleValue(), sigma);
      DMatrixRMaj jSigma = pointJacobianTimesCovariance.get(side);
      org.ejml.dense.row.CommonOps_DDRM.mult(pointJacobian, sigma, jSigma);
      org.ejml.dense.row.CommonOps_DDRM.multTransB(yoKinematicVelocityJointCovarianceScale.getDoubleValue(), jSigma, pointJacobian, jointVelocityNoise);
      for (int row = 0; row < 3; row++)
         for (int column = 0; column < 3; column++)
            covariance.setElement(row, column, covariance.getElement(row, column) + 0.5 * (jointVelocityNoise.get(row, column) + jointVelocityNoise.get(column, row)));
      return jointVelocityNoise.get(0, 0) + jointVelocityNoise.get(1, 1) + jointVelocityNoise.get(2, 2);
   }

   /**
    * From a 6 x n geometric Jacobian taken in the sole frame (angular rows first), the 3 x n Jacobian of the velocity
    * of the point {@code c} (sole-frame coordinates), rotated into the pelvis frame:
    * v_c = v_o + w x c = v_o - (c)x w, so J_c = R (J_lin - (c)x J_ang).
    */
   static void computePointJacobian(DMatrixRMaj jacobianInSole, us.ihmc.euclid.tuple3D.interfaces.Tuple3DReadOnly c,
                                    us.ihmc.euclid.matrix.interfaces.RotationMatrixReadOnly soleToPelvis, DMatrixRMaj pointJacobianToPack)
   {
      double cx = c.getX(), cy = c.getY(), cz = c.getZ();
      for (int column = 0; column < pointJacobianToPack.getNumCols(); column++)
      {
         double wx = jacobianInSole.get(0, column), wy = jacobianInSole.get(1, column), wz = jacobianInSole.get(2, column);
         double x = jacobianInSole.get(3, column) - (cy * wz - cz * wy);
         double y = jacobianInSole.get(4, column) - (cz * wx - cx * wz);
         double z = jacobianInSole.get(5, column) - (cx * wy - cy * wx);
         pointJacobianToPack.set(0, column, soleToPelvis.getM00() * x + soleToPelvis.getM01() * y + soleToPelvis.getM02() * z);
         pointJacobianToPack.set(1, column, soleToPelvis.getM10() * x + soleToPelvis.getM11() * y + soleToPelvis.getM12() * z);
         pointJacobianToPack.set(2, column, soleToPelvis.getM20() * x + soleToPelvis.getM21() * y + soleToPelvis.getM22() * z);
      }
   }

   private void updateKinematicVelocity()
   {
      for (RobotSide side : RobotSide.values)
      {
         yoKinematicVelocityApplied.get(side).set(false);
         yoKinematicVelocityNIS.get(side).setToNaN();
         for (YoDouble m : yoKinematicVelocityMeasurement.get(side))
            m.setToNaN();
      }
      if (!yoKinematicVelocityEnabled.getBooleanValue())
         return;
      double std = yoKinematicVelocityStd.getDoubleValue();
      boolean loadGate = yoKinematicVelocityUseLoadGate.getBooleanValue() && copSources != null;
      if (loadGate)
         updateRearFootRelease();
      for (RobotSide side : RobotSide.values)
      {
         if (loadGate)
         {
            double load = copSources.get(side).getFootLoadPercentage();
            YoBoolean trusted = yoKinematicVelocityLoadTrusted.get(side);
            if (!Double.isFinite(load))
               trusted.set(false);
            else if (yoKinematicVelocityRearReleased.get(side).getBooleanValue())
               trusted.set(false);
            else if (load > yoKinematicVelocityTrustLoad.getDoubleValue())
               trusted.set(true);
            else if (load < yoKinematicVelocityUntrustLoad.getDoubleValue())
               trusted.set(false);
         }
         YoDouble trustedContactTime = yoKinematicVelocityTrustedContactTime.get(side);
         if (yoContactProbability.get(side).getDoubleValue() <= 0.5)
         {
            trustedContactTime.set(0.0);
            continue;
         }
         trustedContactTime.add(dt);
         if (trustedContactTime.getDoubleValue() < yoKinematicVelocityTouchdownDelay.getDoubleValue())
            continue;
         if (loadGate && !yoKinematicVelocityLoadTrusted.get(side).getBooleanValue())
            continue;
         MovingReferenceFrame soleFrame = soleFrames.get(side);
         // ṙ_c comes from joint velocities only, never the root twist this filter writes.
         // The stationary point c: sole origin or center of pressure, in the sole frame. ṙ_c is the velocity of
         // the foot's material point at c relative to the pelvis, from the relative twist (expressed in the sole
         // frame, so c is expressed there too).
         packStationaryPoint(side, soleFrame);
         soleFrame.getTwistRelativeToOther(pelvisFrame, soleRelativeTwist);
         soleRelativeTwist.getLinearVelocityAt(stationaryPoint, soleRelativeVelocity);
         soleRelativeVelocity.changeFrame(pelvisFrame);
         soleInPelvis.setIncludingFrame(stationaryPoint);
         soleInPelvis.changeFrame(pelvisFrame);
         kinematicBodyVelocity.cross(angularVelocity, soleInPelvis); // ω × r, ω already in the pelvis frame
         kinematicBodyVelocity.add(soleRelativeVelocity);
         kinematicBodyVelocity.negate();
         kinematicVelocityCovariance.setIdentity();
         kinematicVelocityCovariance.scale(std * std);
         yoKinematicVelocityJointNoiseTrace.get(side).set(addJointVelocityNoise(side, kinematicVelocityCovariance));
         double violation = legViolationSource == null ? Double.NaN : legViolationSource.applyAsDouble(side);
         yoKinematicVelocityArrayViolation.get(side).set(violation);
         double violationGain = yoKinematicVelocityArrayViolationGain.getDoubleValue();
         us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics[] speedJoints = legJoints.get(side);
         double jointSpeedSquared = speedJoints == null ? Double.NaN : 0.0;
         for (int j = 0; speedJoints != null && j < speedJoints.length; j++)
            jointSpeedSquared += speedJoints[j].getQd() * speedJoints[j].getQd();
         yoKinematicVelocityJointSpeedSquared.get(side).set(jointSpeedSquared);
         double jointSpeedGain = yoKinematicVelocityJointSpeedGain.getDoubleValue();
         if (jointSpeedGain > 0.0 && Double.isFinite(jointSpeedSquared))
         {
            double extra = jointSpeedGain * jointSpeedSquared;
            kinematicVelocityCovariance.setM00(kinematicVelocityCovariance.getM00() + extra);
            kinematicVelocityCovariance.setM11(kinematicVelocityCovariance.getM11() + extra);
            kinematicVelocityCovariance.setM22(kinematicVelocityCovariance.getM22() + extra);
         }
         if (violationGain > 0.0 && Double.isFinite(violation))
         {
            double extra = violationGain * violation * violation;
            kinematicVelocityCovariance.setM00(kinematicVelocityCovariance.getM00() + extra);
            kinematicVelocityCovariance.setM11(kinematicVelocityCovariance.getM11() + extra);
            kinematicVelocityCovariance.setM22(kinematicVelocityCovariance.getM22() + extra);
         }
         double touchdownVerticalStd = yoKinematicVelocityTouchdownVerticalStd.getDoubleValue();
         if (touchdownVerticalStd > 0.0 && trustedContactTime.getDoubleValue() < yoKinematicVelocityTouchdownVerticalWindow.getDoubleValue())
         {
            // N += s^2 u u^T with u the world vertical in the body frame (the measurement is a body-frame velocity).
            ekf.getState().getRotation(touchdownRotation);
            touchdownRotation.inverseTransform(Axis3D.Z, touchdownVerticalInBody);
            double variance = touchdownVerticalStd * touchdownVerticalStd;
            for (int i = 0; i < 3; i++)
               for (int j = 0; j < 3; j++)
                  kinematicVelocityCovariance.setElement(i, j, kinematicVelocityCovariance.getElement(i, j)
                                                               + variance * touchdownVerticalInBody.getElement(i) * touchdownVerticalInBody.getElement(j));
         }
         ekf.updateBodyVelocity(kinematicBodyVelocity, kinematicVelocityCovariance, soleInPelvis); // r for the bias columns
         yoKinematicVelocityNIS.get(side).set(ekf.getLastNormalizedInnovationSquared());
         yoKinematicVelocityMeasurement.get(side)[0].set(kinematicBodyVelocity.getX());
         yoKinematicVelocityMeasurement.get(side)[1].set(kinematicBodyVelocity.getY());
         yoKinematicVelocityMeasurement.get(side)[2].set(kinematicBodyVelocity.getZ());
         yoKinematicVelocityApplied.get(side).set(ekf.wasLastUpdateApplied());
         if (ekf.wasLastUpdateApplied())
            anisKinematicVelocity.add(ekf.getLastNormalizedInnovationSquared(), 3);
      }
   }

   /** Advances {@link #rearFootReleaseLatch} and mirrors it into {@link #yoKinematicVelocityRearReleased}. */
   private void updateRearFootRelease()
   {
      rearFootReleaseLatch.update(yoKinematicVelocityRearRelease.getBooleanValue(),
                                  yoKinematicVelocityRearReleaseLoad.getDoubleValue(),
                                  yoKinematicVelocityUntrustLoad.getDoubleValue(),
                                  yoKinematicVelocityRearReleaseRate.getDoubleValue() * RearFootReleaseLatch.RATE_WINDOW * dt,
                                  copSources.get(RobotSide.LEFT).getFootLoadPercentage(),
                                  copSources.get(RobotSide.RIGHT).getFootLoadPercentage(),
                                  yoKinematicVelocityLoadTrusted.get(RobotSide.LEFT).getBooleanValue(),
                                  yoKinematicVelocityLoadTrusted.get(RobotSide.RIGHT).getBooleanValue());
      for (RobotSide side : RobotSide.values)
         yoKinematicVelocityRearReleased.get(side).set(rearFootReleaseLatch.isReleased(side));
   }

   /** Trace of the 3×3 diagonal block of the EKF covariance starting at {@code tangentIndex}. */
   private double covarianceBlockTrace(int tangentIndex)
   {
      org.ejml.data.DMatrixRMaj covariance = ekf.getState().getCovariance();
      return covariance.get(tangentIndex, tangentIndex)
           + covariance.get(tangentIndex + 1, tangentIndex + 1)
           + covariance.get(tangentIndex + 2, tangentIndex + 2);
   }

   /**
    * Refreshes the gravity-leveling tilt diagnostic (every tick) and applies the accelerometer tilt update when
    * enabled and quasi-static. The tilt diagnostic — the angle/roll/pitch between the measured gravity direction
    * and the filter's estimate — is a hardware-available "is pitch/roll wrong" signal that needs no ground truth
    * (unlike the sim-only ground-truth comparator, and unlike invariantMinusMain* which is NaN when the invariant
    * filter is the main estimator). Call right after {@link InvariantEKF#predict}.
    */
   private void updateGravityLeveling()
   {
      // Pitch is leveled only when observable: always in double support; in single support only if the
      // double-support pitch gate is off. Roll is always leveled. Set before assemble() (it builds R).
      boolean doubleSupport = getContactProbability(RobotSide.LEFT) >= DOUBLE_SUPPORT_CONTACT_PROBABILITY
                           && getContactProbability(RobotSide.RIGHT) >= DOUBLE_SUPPORT_CONTACT_PROBABILITY;
      boolean pitchObservable = !gatePitchOnDoubleSupport || doubleSupport;
      ekf.setGravityPitchObservable(pitchObservable);
      yoGravityPitchObservable.set(pitchObservable);

      ekf.assembleGravityLeveling(linearAcceleration);
      yoGravityTiltErrorAngle.set(ekf.getGravityTiltErrorAngle());
      yoGravityTiltErrorPitch.set(ekf.getGravityTiltErrorPitch());
      yoGravityTiltErrorRoll.set(ekf.getGravityTiltErrorRoll());

      boolean apply = gravityLevelingEnabled
            && !isStartupTiltAlignmentPending()
            && ekf.isGravityQuasiStatic(linearAcceleration,
                                        rawAngularVelocity,
                                        QUASI_STATIC_ACCEL_TOLERANCE,
                                        QUASI_STATIC_GYRO_THRESHOLD,
                                        QUASI_STATIC_HORIZONTAL_ACCEL_THRESHOLD);
      yoGravityUpdateActive.set(apply);
      if (apply)
      {
         ekf.applyGravityLeveling();
         yoGravitySecondsSinceUpdate.set(0.0);
         if (ekf.wasLastUpdateApplied())
         {
            yoGravityNIS.set(ekf.getLastNormalizedInnovationSquared());
            anisGravity.add(yoGravityNIS.getDoubleValue(), pitchObservable ? 2 : 1);
         }
         else
         {
            yoGravityNIS.setToNaN();
         }
      }
      else
      {
         yoGravityNIS.setToNaN();
         yoGravitySecondsSinceUpdate.add(dt);
      }
   }

   /** Enables/disables the accelerometer gravity-leveling (tilt) update. The tilt diagnostic is published regardless. */
   public void setGravityLevelingEnabled(boolean gravityLevelingEnabled)
   {
      this.gravityLevelingEnabled = gravityLevelingEnabled;
   }

   /**
    * If true, the PITCH leveling is applied only in double support (roll is always leveled). Default false.
    * Experimental knob to try if the anisotropic σ_pitch + horizontal-accel gate leave a residual forward lean;
    * off by default so single-support pitch stays observable for diagnosis rather than masked.
    */
   public void setGatePitchOnDoubleSupport(boolean gatePitchOnDoubleSupport)
   {
      this.gatePitchOnDoubleSupport = gatePitchOnDoubleSupport;
   }

   /**
    * Applies invariantEstimateGyroBias. On turning on, b̂ starts from the bias in use until now (rest-measured or the
    * provider's, clamped), with the initial variance and no cross-covariance. While on, a new rest estimate enters
    * as a direct bias measurement.
    */
   /**
    * Applies invariantKinematicVelocityErrorModel / TimeConstant / Std. On any change the block is re-seeded: zero mean,
    * stationary variance σ² (zero when WHITE), no cross-covariance.
    */
   private void syncKinematicVelocityErrorModel()
   {
      KinematicVelocityErrorModel model = yoKinematicVelocityErrorModel.getEnumValue();
      if (model == null)
         model = KinematicVelocityErrorModel.WHITE;
      double tau = yoKinematicVelocityErrorTimeConstant.getDoubleValue();
      double std = yoKinematicVelocityErrorStd.getDoubleValue();
      double stdZ = yoKinematicVelocityErrorStdZ.getDoubleValue();
      double parameters = 31.0 * tau + std + 7.0 * stdZ;
      if (model != kinematicVelocityErrorModelInUse || parameters != kinematicVelocityErrorParametersInUse)
      {
         boolean active = model != KinematicVelocityErrorModel.WHITE;
         ekf.setKinematicVelocityErrorModel(active, model == KinematicVelocityErrorModel.CONSIDER, tau, std, stdZ);
         org.ejml.data.DMatrixRMaj covariance = ekf.getState().getCovariance();
         int bv = ekf.getState().kinematicVelocityBiasTangentIndex();
         int m = covariance.getNumRows();
         for (int i = 0; i < 3; i++)
         {
            for (int k = 0; k < m; k++)
            {
               covariance.set(bv + i, k, 0.0);
               covariance.set(k, bv + i, 0.0);
            }
            covariance.set(bv + i, bv + i, active ? (i < 2 ? std * std : stdZ * stdZ) : 0.0);
         }
         ekf.getKinematicVelocityBias().setToZero();
         kinematicVelocityErrorModelInUse = model;
         kinematicVelocityErrorParametersInUse = parameters;
      }
      us.ihmc.euclid.tuple3D.Vector3D bias = ekf.getKinematicVelocityBias();
      yoKinematicVelocityErrorX.set(bias.getX());
      yoKinematicVelocityErrorY.set(bias.getY());
      yoKinematicVelocityErrorZ.set(bias.getZ());
      int bv = ekf.getState().kinematicVelocityBiasTangentIndex();
      org.ejml.data.DMatrixRMaj covariance = ekf.getState().getCovariance();
      yoKinematicVelocityErrorStateStd.set(Math.sqrt(Math.max(0.0, (covariance.get(bv, bv) + covariance.get(bv + 1, bv + 1) + covariance.get(bv + 2, bv + 2)) / 3.0)));
   }

   private void syncGyroBiasEstimation()
   {
      boolean active = yoEstimateGyroBias.getValue();
      double randomWalkStd = yoGyroBiasRandomWalkStd.getDoubleValue();
      ekf.setGyroBiasEstimation(active, randomWalkStd * randomWalkStd);
      org.ejml.data.DMatrixRMaj covariance = ekf.getState().getCovariance();
      int b = ekf.getState().gyroBiasTangentIndex();
      if (active != gyroBiasEstimationWasActive)
      {
         int m = covariance.getNumRows();
         for (int i = 0; i < 3; i++)
         {
            for (int k = 0; k < m; k++)
            {
               covariance.set(b + i, k, 0.0);
               covariance.set(k, b + i, 0.0);
            }
         }
         if (active)
         {
            if (yoUseRestGyroBias.getValue() && restGyroBias.getNumberOfUpdates() > 0)
               appliedGyroBias.setIncludingFrame(imuSensor.getMeasurementFrame(), restGyroBias.getBias());
            else
               appliedGyroBias.setIncludingFrame(imuSensor.getMeasurementFrame(), imuBiasProvider.getAngularVelocityBiasInIMUFrame(imuSensor));
            clampGyroBias(appliedGyroBias);
            appliedGyroBias.changeFrame(pelvisFrame);
            ekf.getGyroBias().set(appliedGyroBias);
            double initialVariance = us.ihmc.euclid.tools.EuclidCoreTools.square(yoGyroBiasInitialStd.getDoubleValue());
            for (int i = 0; i < 3; i++)
               covariance.set(b + i, b + i, initialVariance);
         }
         else
         {
            ekf.getGyroBias().setToZero();
         }
         gyroBiasEstimationWasActive = active;
      }

      int restUpdates = restGyroBias.getNumberOfUpdates();
      if (active && restUpdates != lastRestGyroBiasUpdates)
      {
         restBiasInPelvis.setIncludingFrame(imuSensor.getMeasurementFrame(), restGyroBias.getBias());
         restBiasInPelvis.changeFrame(pelvisFrame);
         ekf.updateGyroBias(restBiasInPelvis, us.ihmc.euclid.tools.EuclidCoreTools.square(yoRestGyroBiasMeasurementStd.getDoubleValue()));
      }
      lastRestGyroBiasUpdates = restUpdates;

      yoGyroBiasStateX.set(ekf.getGyroBias().getX());
      yoGyroBiasStateY.set(ekf.getGyroBias().getY());
      yoGyroBiasStateZ.set(ekf.getGyroBias().getZ());
      yoGyroBiasStateStdX.set(Math.sqrt(Math.max(0.0, covariance.get(b, b))));
      yoGyroBiasStateStdY.set(Math.sqrt(Math.max(0.0, covariance.get(b + 1, b + 1))));
      yoGyroBiasStateStdZ.set(Math.sqrt(Math.max(0.0, covariance.get(b + 2, b + 2))));
   }

   /** Selects the gyro bias the filter subtracts; see {@link InvariantGyroBiasSource}. */
   public void setGyroBiasSource(InvariantGyroBiasSource source)
   {
      setUseRestGyroBias(source == InvariantGyroBiasSource.REST);
      setEstimateGyroBias(source == InvariantGyroBiasSource.STATE);
   }

   /** Turns the filter's own gyro bias state on or off (invariantEstimateGyroBias). */
   public void setEstimateGyroBias(boolean estimateGyroBias)
   {
      yoEstimateGyroBias.set(estimateGyroBias);
   }

   /** Turns the start-up roll/pitch alignment to the accelerometer on or off (invariantStartupTiltAlignment). */
   public void setStartupTiltAlignment(boolean startupTiltAlignment)
   {
      yoStartupTiltAlignmentEnabled.set(startupTiltAlignment);
   }

   private void updateRestGyroBias()
   {
      boolean bothFeetLoaded = true;
      for (RobotSide side : RobotSide.values)
      {
         bothFeetLoaded &= yoContactProbability.get(side).getDoubleValue() >= REST_CONTACT_PROBABILITY;
         // The two-argument overload: the one-argument one allocates.
         imuSensor.getMeasurementFrame().getTransformToDesiredFrame(imuToSoleTransform, soleFrames.get(side));
         imuInSole.get(side).set(imuToSoleTransform.getRotation());
      }
      restGyroBias.update(imuSensor.getAngularVelocityMeasurement(), bothFeetLoaded, imuInSole.get(RobotSide.LEFT), imuInSole.get(RobotSide.RIGHT), dt);
   }

   /** Makes the filter subtract the rest-measured gyro bias instead of the upstream provider's; see {@link RestGyroBiasEstimator}. */
   public void setUseRestGyroBias(boolean useRestGyroBias)
   {
      yoUseRestGyroBias.set(useRestGyroBias);
   }

   public RestGyroBiasEstimator getRestGyroBiasEstimator()
   {
      return restGyroBias;
   }

   /** Clamps each gyro-bias component to ±{@link #MAX_GYRO_BIAS}; returns true if any axis was clamped. */
   private static boolean clampGyroBias(FrameVector3D bias)
   {
      double x = clampComponent(bias.getX());
      double y = clampComponent(bias.getY());
      double z = clampComponent(bias.getZ());
      boolean clamped = x != bias.getX() || y != bias.getY() || z != bias.getZ();
      bias.set(x, y, z);
      return clamped;
   }

   private static double clampComponent(double v)
   {
      return Math.max(-MAX_GYRO_BIAS, Math.min(MAX_GYRO_BIAS, v));
   }

   private void updateYoVariables()
   {
      // Every doControl path ends here; a channel that added nothing this tick keeps its average.
      anisKinematicVelocity.commit(dt);
      anisContact.commit(dt);
      anisGravity.commit(dt);
      ekf.getBasePosition(tempVector);
      yoBasePosition.set(tempVector);

      ekf.getRotation(tempRotation);
      yoBaseOrientation.set(tempRotation);

      ekf.getBaseVelocity(invariantLinearVelocityWorld);
      yoBaseVelocity.set(invariantLinearVelocityWorld);

      // Body-frame views + covariance envelope. Valid regardless of runningAsMain (they are the filter's own
      // estimate, not a cross-estimator comparison), so they are set here before the runningAsMain branch.
      updateBodyFrameYoVariables();
      updateCovarianceBoundYoVariables();

      // Main estimator's pelvis pose = the shared model's pelvis frame (the main estimator ticks first).
      // Position is unobservable here, so it is kept only for the 3D marker; orientation is observable.
      mainEstimatePelvisPose.setToZero(pelvisFrame);
      mainEstimatePelvisPose.changeFrame(ReferenceFrame.getWorldFrame());
      yoMainBasePosition.set(mainEstimatePelvisPose.getPosition());
      yoMainBaseOrientation.set(mainEstimatePelvisPose.getOrientation());

      if (runningAsMain)
      {
         // The shared pelvis frame is this filter's own previous-tick output (the root joint is written
         // after this update), so a "main" comparison here is a one-tick-stale self-comparison. NaN the
         // comparison variables; ground-truth comparisons live in the sim-side comparator instead.
         yoBaseOrientationErrorAngle.set(Double.NaN);
         yoMainRootLinearVelocity.setToNaN();
         yoLinearVelocityErrorMagnitude.set(Double.NaN);
         yoMainRootAngularVelocity.setToNaN();
         yoAngularVelocityErrorMagnitude.set(Double.NaN);

         yoInvariantRootLinearVelocity.set(invariantLinearVelocityWorld);
         invariantAngularVelocityBody.set(angularVelocity);
         yoInvariantRootAngularVelocity.set(invariantAngularVelocityBody);
         return;
      }

      yoBaseOrientationErrorAngle.set(yoBaseOrientation.distance(mainEstimatePelvisPose.getOrientation()));

      // DRC estimator's estimated root-joint twist = the shared model's pelvis-frame twist.
      TwistReadOnly pelvisTwist = pelvisFrame.getTwistOfFrame();

      // Linear velocity (observable), compared in the world frame.
      mainLinearVelocity.setIncludingFrame(pelvisTwist.getLinearPart());
      mainLinearVelocity.changeFrame(ReferenceFrame.getWorldFrame());
      yoMainRootLinearVelocity.set(mainLinearVelocity);
      yoInvariantRootLinearVelocity.set(invariantLinearVelocityWorld);
      velocityErrorTemp.sub(invariantLinearVelocityWorld, mainLinearVelocity);
      yoLinearVelocityErrorMagnitude.set(velocityErrorTemp.norm());

      // Angular velocity, compared in the pelvis (body) frame: the invariant filter's angular rate is the
      // gyro it integrates; the DRC value is the twist's angular part (both already in the pelvis frame).
      mainAngularVelocityBody.set(pelvisTwist.getAngularPart());
      invariantAngularVelocityBody.set(angularVelocity);
      yoMainRootAngularVelocity.set(mainAngularVelocityBody);
      yoInvariantRootAngularVelocity.set(invariantAngularVelocityBody);
      velocityErrorTemp.sub(invariantAngularVelocityBody, mainAngularVelocityBody);
      yoAngularVelocityErrorMagnitude.set(velocityErrorTemp.norm());
   }

   /**
    * Publishes the body-frame (pelvis-frame) views of the estimate: the base orientation as yaw-pitch-roll,
    * and the base velocity rotated from world into the estimated pelvis frame (v_body = Rᵀ v_world). Reads
    * {@code tempRotation} and {@code invariantLinearVelocityWorld}, both set at the top of
    * {@link #updateYoVariables()}. Allocation-free.
    */
   private void updateBodyFrameYoVariables()
   {
      yoBaseOrientationRPY.set(tempRotation);
      tempRotation.inverseTransform(invariantLinearVelocityWorld, invariantLinearVelocityBody);
      yoBaseVelocityBody.set(invariantLinearVelocityBody);
   }

   /**
    * Publishes the 1-sigma covariance envelope around the base estimate: position and velocity as
    * upper/lower = estimate +/- sqrt(diag(P)) in the world frame, and orientation as its per-axis tangent
    * standard deviation. Reads the tangent-ordered covariance and the base position/velocity set at the top
    * of {@link #updateYoVariables()}. Allocation-free.
    */
   private void updateCovarianceBoundYoVariables()
   {
      InvariantState state = ekf.getState();
      DMatrixRMaj covariance = state.getCovariance();
      int orientationIndex = state.rotationTangentIndex();
      int velocityIndex = state.baseVelocityTangentIndex();
      int positionIndex = state.basePositionTangentIndex();

      double sigmaPositionX = standardDeviation(covariance, positionIndex);
      double sigmaPositionY = standardDeviation(covariance, positionIndex + 1);
      double sigmaPositionZ = standardDeviation(covariance, positionIndex + 2);
      yoBasePositionUpperBound.set(tempVector.getX() + sigmaPositionX,
                                   tempVector.getY() + sigmaPositionY,
                                   tempVector.getZ() + sigmaPositionZ);
      yoBasePositionLowerBound.set(tempVector.getX() - sigmaPositionX,
                                   tempVector.getY() - sigmaPositionY,
                                   tempVector.getZ() - sigmaPositionZ);

      double sigmaVelocityX = standardDeviation(covariance, velocityIndex);
      double sigmaVelocityY = standardDeviation(covariance, velocityIndex + 1);
      double sigmaVelocityZ = standardDeviation(covariance, velocityIndex + 2);
      yoBaseVelocityUpperBound.set(invariantLinearVelocityWorld.getX() + sigmaVelocityX,
                                   invariantLinearVelocityWorld.getY() + sigmaVelocityY,
                                   invariantLinearVelocityWorld.getZ() + sigmaVelocityZ);
      yoBaseVelocityLowerBound.set(invariantLinearVelocityWorld.getX() - sigmaVelocityX,
                                   invariantLinearVelocityWorld.getY() - sigmaVelocityY,
                                   invariantLinearVelocityWorld.getZ() - sigmaVelocityZ);

      yoBaseOrientationStandardDeviation.set(standardDeviation(covariance, orientationIndex),
                                             standardDeviation(covariance, orientationIndex + 1),
                                             standardDeviation(covariance, orientationIndex + 2));
   }

   /** Diagonal standard deviation sqrt(P[index, index]), clamped at 0 to stay finite through numerical negatives. */
   private static double standardDeviation(DMatrixRMaj covariance, int index)
   {
      return Math.sqrt(Math.max(0.0, covariance.get(index, index)));
   }

   /**
    * Installs the contact-probability source (e.g. the controller-contact ground truth, or a learned ContactNet
    * head). Replaces the default forward-kinematics detector.
    *
    * @param provider the new provider. Not null.
    */
   public void setContactProbabilityProvider(ContactProbabilityProvider provider)
   {
      this.contactProbabilityProvider = Objects.requireNonNull(provider, "contactProbabilityProvider");
   }

   /** @return the installed contact-probability source. */
   public ContactProbabilityProvider getContactProbabilityProvider()
   {
      return contactProbabilityProvider;
   }

   /**
    * Marks this filter as the main estimator (it drives the shared robot model's root joint). Disables the
    * {@code invariantMinusMain*} comparisons, which would otherwise be stale self-comparisons — see
    * {@link #runningAsMain}. Called by {@link InvariantMainStateEstimator}.
    */
   public void setRunningAsMain(boolean runningAsMain)
   {
      this.runningAsMain = runningAsMain;
   }

   /** @return whether this filter drives the shared robot model's root joint as the main estimator. */
   public boolean isRunningAsMain()
   {
      return runningAsMain;
   }

   /** Sets the measurement-covariance inflation a fully-swing foot (p = 0) receives; 1 disables knob 1. */
   public void setSwingMeasurementInflation(double swingMeasurementInflation)
   {
      this.swingMeasurementInflation = swingMeasurementInflation;
   }

   /** Sets the contact-slip-variance inflation a fully-swing foot (p = 0) receives; 1 disables knob 2. */
   public void setSwingSlipInflation(double swingSlipInflation)
   {
      this.swingSlipInflation = swingSlipInflation;
   }

   /**
    * @param side the foot to query.
    * @return the most recent contact probability p ∈ [0,1] for {@code side} (set each {@code doControl}).
    *         Exposed for the yaw-seeding corrector when this filter drives the base as the main estimator.
    */
   public double getContactProbability(RobotSide side)
   {
      return yoContactProbability.get(side).getDoubleValue();
   }

   /** Knob 1: contact FK measurement covariance scale, inflation^(1−p) — 1 at p = 1, swing inflation at p = 0. */
   private double measurementInflation(double contactProbability)
   {
      return Math.pow(swingMeasurementInflation, 1.0 - contactProbability);
   }

   /** Knob 2: contact-position slip variance σ_{c,i}², base × inflation^(1−p). */
   private double contactSlipVariance(double contactProbability)
   {
      return baseContactVariance * Math.pow(swingSlipInflation, 1.0 - contactProbability);
   }

   private static double clamp(double value)
   {
      return value < 0.0 ? 0.0 : (value > 1.0 ? 1.0 : value);
   }

   @Override
   public void requestStateEstimatorMode(StateEstimatorMode operatingMode)
   {
      this.operatingMode = operatingMode; // used in doControl(); FROZEN->hold
   }

   @Override
   public void initialize()
   {
      referenceFrames.updateFrames();
      resetStartupSettle();
   }

   /** Installs the start-up static accelerometer bias; null restores the provider's bias. */
   public void setStaticAccelerometerBiasEstimator(StaticAccelerometerBiasEstimator estimator)
   {
      this.staticAccelerometerBias = estimator;
   }

   public StaticAccelerometerBiasEstimator getStaticAccelerometerBiasEstimator()
   {
      return staticAccelerometerBias;
   }

   @Override
   public YoRegistry getYoRegistry()
   {
      return registry;
   }

   @Override
   public String getName()
   {
      return name;
   }

   @Override
   public YoGraphicGroupDefinition getSCS2YoGraphics()
   {
      YoGraphicGroupDefinition group = new YoGraphicGroupDefinition(name);
      group.addChild(YoGraphicDefinitionFactory.newYoGraphicPoint3D("invariantPelvisEstimate", yoBasePosition, 0.05, ColorDefinitions.Red()));
      group.addChild(YoGraphicDefinitionFactory.newYoGraphicPoint3D("mainPelvisEstimate", yoMainBasePosition, 0.05, ColorDefinitions.Green()));
      return group;
   }

   /** @return the underlying filter, e.g. for tests or external inspection. */
   public InvariantEKF getInvariantEKF()
   {
      return ekf;
   }

   /**
    * @return the reference frames this estimator maintains on the shared robot model, refreshed at the
    *         top of every {@link #doControl()} <em>before</em> the contact-probability provider runs.
    *         Exposed so contactable feet / foot switches handed to
    *         {@link #setContactProbabilityProvider} can be built on frames that are guaranteed current
    *         when the provider is polled.
    */
   public HumanoidReferenceFrames getReferenceFrames()
   {
      return referenceFrames;
   }

   /**
    * @return the shared estimator robot model's pelvis frame, i.e. the <em>main</em> (DRC) estimator's
    *         pelvis pose/twist. This is the same frame used above to compute
    *         {@code invariantMinusMainOrientationErrorAngle} and the main-side velocity comparisons.
    *         Exposed so external comparators (e.g. against simulation ground truth) can read it directly
    *         instead of re-deriving it from the robot model.
    */
   public MovingReferenceFrame getMainPelvisFrame()
   {
      return pelvisFrame;
   }

   /**
    * Packs the body-frame angular velocity the filter integrates (the bias-free IMU gyro in the pelvis
    * frame). Exposed so external comparators can compare it against a reference angular velocity.
    *
    * @param angularVelocityToPack the body-frame angular velocity. Modified.
    */
   public void getMeasuredAngularVelocityInBody(us.ihmc.euclid.tuple3D.interfaces.Vector3DBasics angularVelocityToPack)
   {
      angularVelocityToPack.set(angularVelocity);
   }
}

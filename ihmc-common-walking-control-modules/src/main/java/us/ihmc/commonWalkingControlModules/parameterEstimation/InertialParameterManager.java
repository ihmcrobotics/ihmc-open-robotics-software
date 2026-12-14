package us.ihmc.commonWalkingControlModules.parameterEstimation;

import controller_msgs.InertialAdaptationCommandMessage;
import org.ejml.data.DMatrixRMaj;
import org.ejml.dense.row.CommonOps_DDRM;
import us.ihmc.communication.HumanoidROS2Topic;
import us.ihmc.jros2.AsyncROS2Node;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Subscription;
import us.ihmc.jros2.ROS2Topic;
import us.ihmc.commonWalkingControlModules.configurations.InertialEstimationParameters;
import us.ihmc.commonWalkingControlModules.momentumBasedController.HighLevelHumanoidControllerToolbox;
import us.ihmc.commonWalkingControlModules.momentumBasedController.optimization.JointIndexHandler;
import us.ihmc.euclid.referenceFrame.FramePoint3D;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.referenceFrame.tools.ReferenceFrameTools;
import us.ihmc.euclid.tools.EuclidCoreTools;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.tuple3D.Vector3D;
import us.ihmc.log.LogTools;
import us.ihmc.mecano.algorithms.InverseDynamicsCalculator;
import us.ihmc.mecano.algorithms.JointTorqueRegressorCalculator;
import us.ihmc.mecano.multiBodySystem.interfaces.*;
import us.ihmc.mecano.spatial.Wrench;
import us.ihmc.mecano.spatial.interfaces.SpatialInertiaReadOnly;
import us.ihmc.mecano.tools.JointStateType;
import us.ihmc.mecano.tools.MultiBodySystemFactories;
import us.ihmc.mecano.tools.MultiBodySystemTools;
import us.ihmc.parameterEstimation.inertial.RigidBodyInertialParameters;
import us.ihmc.parameterEstimation.inertial.RigidBodyInertialParametersTools;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotModels.FullHumanoidRobotModelWrapper;
import us.ihmc.robotics.MatrixMissingTools;
import us.ihmc.robotics.SCS2YoGraphicHolder;
import us.ihmc.yoVariables.filters.AlphaFilterTools;
import us.ihmc.yoVariables.filters.FilteredFiniteDifferenceYoVariable;
import us.ihmc.yoVariables.math.YoMatrix;
import us.ihmc.yoVariables.filters.AlphaFilteredYoMatrix;
import us.ihmc.robotics.robotSide.RobotSide;
import us.ihmc.robotics.robotSide.SideDependentList;
import us.ihmc.robotics.screwTheory.GeometricJacobian;
import us.ihmc.robotics.sensors.FootSwitchInterface;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicDefinition;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicGroupDefinition;
import us.ihmc.yoVariables.providers.DoubleProvider;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoInteger;
import us.ihmc.yoVariables.variable.YoEnum;

import java.util.*;

/**
 * This class is used to manage the estimation of the inertial parameters of a robot. It is designed to be used in a control loop, where the inertial parameters
 * are being estimated in parallel.
 *
 * @author James Foster
 */
public class InertialParameterManager implements SCS2YoGraphicHolder
{
   /** Physical inconsistency recurs every tick once it starts, so cap the logging to keep it out of the journal. */
   private static final int MAX_PHYSICAL_CONSISTENCY_WARNINGS = 10;

   private int physicalConsistencyWarningCount = 0;

   private final YoBoolean enableFilter;

   private final MultipleHumanoidModelHandler<RobotModelTask> modelHandler;
   private final HumanoidModelCovarianceHelper covarianceHelper;
   private final InertialBaselineCalculator baselineCalculator;

   // --- Per-limb operator-intent adaptation gate -----------------------------------------------------------------
   // Both forearms are always estimated (always physically consistent), but each limb's process noise Q and its
   // nominal (Tikhonov) prior are scaled at runtime according to which limb the operator is actually adapting
   // (grasping). This resolves the cross-limb identifiability failure where a one-sided load "leeches" mass off the
   // untouched arm: whole-body torque estimation sees the mass DIFFERENCE between the two forearms well (each arm's
   // own joint rows) but the SUM only weakly (distrusted floating-base rows), so a one-sided load is mis-split as
   // load-up / other-arm-down. Pinning the idle limb to nominal removes the free variable it was being dumped into.
   // Behind an enable flag; default OFF keeps every limb ACTIVE (scales 1.0) == legacy behavior.
   public enum AdaptationState { ACTIVE, IDLE_NOMINAL, IDLE_HOLD }

   /**
    * Operator switch per arm ({@code <side>ArmEstimateMode}), independent of the grasp gate below: once a load is established, hold its estimate (FREEZE) or
    * let it follow slowly (SLOW, at the fraction {@code armEstimateSlowScale} of the normal rate), so that model mismatch during a motion does not corrupt it.
    * It never pulls an estimate to nominal. A tare or an estimator reset goes back to ADAPT. The RDX MPC Experiment panel uses the ordinals.
    */
   public enum UpdateMode { ADAPT, SLOW, FREEZE }
   /** Requested by the operator. */
   private final SideDependentList<YoEnum<UpdateMode>> armEstimateMode = new SideDependentList<>();
   private final YoDouble armEstimateSlowScale;
   /** What the filter does, null if it does not support the modes. */
   private final YoEnum<UpdateMode>[] bodyUpdateMode;
   private final YoBoolean intentGatedAdaptation;
   /** Liveness of the grasp signal (Phase 2 heartbeat). True by default; when false, a limb that WAS grasping holds. */
   private final YoBoolean adaptationSignalAlive;
   /** Per-side grasp input the gate reads: true while that hand is grasping. Driven from the VR/ROS2 grasp stream
    * when subscribed, or by hand from SCS2 (directly when not subscribed, or via {@link #armGraspingScsOverride}). */
   private final SideDependentList<YoBoolean> armGrasping = new SideDependentList<>();
   /** Per-side SCS override: when true, that side's {@link #armGrasping} is owned by SCS and the incoming VR/ROS2
    * grasp stream is IGNORED for that side (SCS wins the tick instead of RDX). An overridden side is also treated as a
    * local, always-live source, so the grasp-signal timeout cannot force it idle. No effect when not subscribed --
    * {@code armGrasping} is already directly SCS-settable then. See {@link #updateAdaptationGate()}. */
   private final SideDependentList<YoBoolean> armGraspingScsOverride = new SideDependentList<>();
   private final YoEnum<AdaptationState>[] bodyAdaptationState;   // computed per estimated body
   private final RobotSide[] bodyAdaptationSide;                  // estimated body -> side (null if not an arm)
   /** Latch: has this body ever grasped since the last reset/tare. Set true on the first ACTIVE tick, and NOT cleared
    * on release -- so once a limb has grasped, releasing FREEZES the learned estimate (IDLE_HOLD) instead of pulling
    * it back to unloaded nominal. IDLE_NOMINAL is therefore only the pre-first-grasp state. Cleared by resetEstimator(). */
   private final boolean[] bodyHasGrasped;
   private final YoDouble adaptationQScaleActive;
   private final YoDouble adaptationQScaleIdle;
   private final YoDouble adaptationPriorScaleActive;
   private final YoDouble adaptationPriorScaleIdleNominal;
   private final YoDouble adaptationPriorScaleIdleHold;

   /**
    * Phase 2 transport: the VR teleop interface streams per-hand grasp intent (joystick trigger held) over ROS2 to
    * drive the gate. Opened only when the estimation parameters request it
    * ({@link InertialEstimationParameters#subscribeToGraspIntent()}); the VR side publishes on the identical topic.
    * A dedicated {@link InertialAdaptationCommandMessage} (no hand-command semantics). Fixed topic = single robot
    * per network. If the stream goes stale (link lost), the gate treats a still-grasping limb as IDLE_HOLD.
    */
   public static final ROS2Topic<InertialAdaptationCommandMessage> INERTIAL_ADAPTATION_TOPIC =
         new HumanoidROS2Topic<>().withPrefix("ihmc").withModule("inertial_adaptation").withType(InertialAdaptationCommandMessage.class);
   private final ROS2Node graspROS2Node;
   private final ROS2Subscription<InertialAdaptationCommandMessage> graspSubscriber;
   private final InertialAdaptationCommandMessage latestGraspMessage;
   private final double dtSeconds;
   private double secondsSinceGraspMessage;
   // Previous streamed tare-request levels, for rising-edge detection (fire the tare once per grip squeeze / button click).
   private boolean tareRequestWasActive = false;
   private boolean tareLinearRequestWasActive = false;
   private static final double GRASP_SIGNAL_TIMEOUT_SECONDS = 0.5;  // stream stale beyond this -> signal lost

   private final ArrayList<YoInertiaEllipsoid> yoInertiaEllipsoids;
   private final YoGraphicDefinition ellipsoidGraphicGroup;

   private final InverseDynamicsCalculator inverseDynamicsCalculator;
   private final JointTorqueRegressorCalculator regressorCalculator;

   private final SideDependentList<? extends FootSwitchInterface> footSwitches;
   private final SideDependentList<DMatrixRMaj> contactWrenches;
   private final JointIndexHandler jointIndexHandler;
   private final SideDependentList<JointBasics[]> legJoints;
   private final SideDependentList<GeometricJacobian> compactContactJacobians;
   private final SideDependentList<DMatrixRMaj> fullContactJacobians;

   // Two-nub force-closure grasp rejection: a per-side nub contact (arm joint path -> nub-end frame), whose
   // INTERNAL (squeeze) wrench is subtracted from the measurement so it is not attributed to forearm inertia.
   private final boolean graspRejectionEnabled;
   private final GraspInternalWrenchCalculator graspCalculator;
   private final SideDependentList<JointBasics[]> armJoints = new SideDependentList<>();
   private final SideDependentList<ReferenceFrame> nubFrames = new SideDependentList<>();
   private final SideDependentList<GeometricJacobian> compactNubJacobians = new SideDependentList<>();
   private final SideDependentList<DMatrixRMaj> fullNubJacobians = new SideDependentList<>();
   private final SideDependentList<DMatrixRMaj> handContactWrenches = new SideDependentList<>();
   private final FramePoint3D leftNubPosition = new FramePoint3D();
   private final FramePoint3D rightNubPosition = new FramePoint3D();
   private final double knownGraspSqueeze;
   private final YoDouble graspSqueezeApplied;
   private final YoDouble graspNubDistance;

   private final DMatrixRMaj wholeSystemTorques;
   /** SIM-ONLY constant measurement bias added to {@link #wholeSystemTorques} each tick, or null. See constructor. */
   private final DMatrixRMaj measurementBiasInjection;

   private final DMatrixRMaj jointVelocitiesContainer;
   private final FilteredFiniteDifferenceYoVariable[] jointAccelerations;
   /** [TMECH] Null unless -Dalex.inertiaEstimator.alignMode=MIDPOINT|CENTRAL; see {@link InertialMeasurementAligner}. */
   private final InertialMeasurementAligner measurementAligner;
   private final DMatrixRMaj alignConfiguration;
   private final DMatrixRMaj alignVelocity;
   /**
    * [TMECH] Innovation-adaptive process noise, default off (-Dalex.inertiaEstimator.innovBoost=true). A low-Q (smooth) filter
    * cannot follow an unannounced payload change: the payload's gravity torque needs the first moment m c to jump, which in
    * the (mass, CoM) parameterization means moving the slow CoM channel. While the normalized innovation runs well above its
    * own running baseline (fast EMA / slow EMA between innovBoostRatio = r0,r1, default 3,10), each diagonal entry of Q is
    * blended from its base value toward innovBoostQ (= qAlpha,qOther per body, default the paper tuning 0.01,1.0) by the weight
    * w in [0, 1]. Steady state keeps the smooth base Q; a real change gets the agile one. innovBoostTau = fast,slow EMA time
    * constants [s] (default 0.05,2.0). The slow baseline is fed min(nu, r0 * baseline) so a transient cannot drag it up.
    */
   private static final boolean INNOV_BOOST = Boolean.getBoolean("alex.inertiaEstimator.innovBoost");
   private static final double[] INNOV_BOOST_Q = parseDoubles(System.getProperty("alex.inertiaEstimator.innovBoostQ", "0.01,1.0"), 2);
   private static final double[] INNOV_BOOST_RATIO = parseDoubles(System.getProperty("alex.inertiaEstimator.innovBoostRatio", "3,10"), 2);
   private static final double[] INNOV_BOOST_TAU = parseDoubles(System.getProperty("alex.inertiaEstimator.innovBoostTau", "0.05,2.0"), 2);
   private double innovationFast = Double.NaN;
   private double innovationSlow = Double.NaN;
   private YoDouble innovationBoostWeight = null;
   private DMatrixRMaj boostedProcessCovariance = null;

   private static double[] parseDoubles(String csv, int n)
   {
      String[] parts = csv.split(",");
      if (parts.length != n)
         throw new IllegalArgumentException("expected " + n + " comma-separated values, got '" + csv + "'");
      double[] out = new double[n];
      for (int i = 0; i < n; i++)
         out[i] = Double.parseDouble(parts[i].trim());
      return out;
   }

   /** [TMECH] -Dalex.inertiaEstimator.contactFromLegs: foot wrenches from the leg rows of the measurement equation. */
   private final boolean contactFromLegTorques;
   private final SideDependentList<int[]> legDofIndices = new SideDependentList<>();
   private final DMatrixRMaj legJacobianTranspose = new DMatrixRMaj(Wrench.SIZE, Wrench.SIZE);
   private final DMatrixRMaj legTorqueGap = new DMatrixRMaj(Wrench.SIZE, 1);
   private final org.ejml.interfaces.linsol.LinearSolverDense<DMatrixRMaj> legSolver = org.ejml.dense.row.factory.LinearSolverFactory_DDRM.lu(Wrench.SIZE);

   private final Set<JointTorqueRegressorCalculator.SpatialInertiaBasisOption>[] basisSets;
   private final RigidBodyBasics[] regressorModelBodiesToProcess;
   private final DMatrixRMaj[] regressorBlocks;
   private final DMatrixRMaj regressor;

   private OnlineInertialEstimator filter;
   private final YoMatrix estimate;
   private final AlphaFilteredYoMatrix filteredEstimate;
   /**
    * Set by {@link #resetEstimator()} to clear the estimate filter's memory. {@link AlphaFilteredYoMatrix} has no
    * reset, but it asks us for its alpha every tick, so handing it alpha = 0 for one tick makes its own update
    * ({@code filtered = alpha * previous + (1 - alpha) * current}) overwrite the remembered (pre-reset, possibly
    * diverged) output with the current value. Without this the filter would drag the diverged estimate back into the
    * robot models on the tick after the reset. Cleared again as soon as that tick's filter call has happened.
    */
   private boolean clearEstimateFilterMemory = false;

   private final YoMatrix residual;

   /**
    * Debug split of the six FLOATING-BASE measurement rows into their two contributions, so the base residual can be
    * attributed to the model side vs the contact side. The base residual is
    * {@code residual_base = -torqueFromNominal_base - (Y*pi)_base + (J_contact^T w)_base - bias_base}, so if the deep
    * squat's ~200 N horizontal base residual lives on {@link #contactWrenchTermBase} it is a foot-switch decode issue,
    * and if it lives on {@link #torqueFromNominalBase} it is the whole-body inverse dynamics (base accel/frame). Both
    * are logged raw (no sign flip); {@link #receivedContactWrench} logs the exact wrench the estimator consumed, to
    * cross-check against the foot switch's own JTrans YoVariables.
    */
   private final YoMatrix torqueFromNominalBase;
   private final YoMatrix contactWrenchTermBase;
   private final SideDependentList<YoMatrix> receivedContactWrench;
   private final DMatrixRMaj baseRowScratch = new DMatrixRMaj(Wrench.SIZE, 1);
   private final DMatrixRMaj contactGeneralizedForce;      // sum_side J_side^T w_side, full nDoFs
   private final DMatrixRMaj contactGeneralizedForceSide;  // per-side scratch

   private final InertialBiasWindowFilter biasWindowFilter;
   private final YoBoolean excludeBias;
   private final YoBoolean eraseBias;

   /**
    * Operator request to TARE THE PROCESS: re-seed the parameters to nominal, then -- with the parameters held
    * there -- average the measurement residual over one window and fold it into the bias. See {@link #tareProcess()}.
    */
   private final YoBoolean tareProcess;
   /**
    * True while a {@link #tareProcess()} run is in progress; self-clears when the bias window fills. This is also
    * what gates the collection of residuals into the bias window: a tare is the ONLY way to move the bias, because
    * the bias is only meaningful when it is measured at a known (nominal, held) parameter value.
    */
   private final YoBoolean tareProcessInProgress;
   /**
    * Holds the estimator's parameters where they are: the residual is still computed, but the state and covariance
    * are not updated. Set by {@link #tareProcess()} for the duration of the tare; also exposed on its own so the
    * residual can be watched at nominal without the filter chasing it.
    */
   private final YoBoolean holdParametersAtNominal;

   /**
    * Operator request to tare ONLY the pose-independent floating-base LINEAR force rows (x, y, z) of the bias, leaving
    * every other measurement DoF untouched. Same mechanism as {@link #tareProcess()}, but the standing mismatch it
    * captures -- the net vertical/horizontal force offset, e.g. leg-torque calibration or a real-vs-model total-mass
    * gap -- is configuration-independent, so unlike a full tare it stays valid as the robot changes pose. The base
    * ANGULAR (moment) rows are deliberately excluded because those ARE pose-dependent (they scale with the CoM moment
    * arm). See {@link #startTareProcessFloatingBaseLinear()}.
    */
   private final YoBoolean tareProcessFloatingBaseLinear;
   /** Measurement-row indices of the floating base's LINEAR force DoFs (x, y, z); the target of the masked tare above. */
   private final int[] floatingBaseLinearForceRows;

   private final DoubleProvider accelerationCalculationAlpha;  // useful to have a master setting, we want to filter all DoFs equally

   private final YoDouble normalizedInnovation;
   private final YoDouble normalizedInnovationThreshold;

   private final YoBoolean passThroughEstimatesToController;
   private final YoDouble passThroughGain;
   private final YoBoolean resetEstimator;
   // Transient-test hook (see applyEstimatorSetpoint()): one-shot, self-cleared.
   private final YoBoolean applyEstimatorSetpoint;
   private final YoDouble estimatorSetpointMassScale;
   private final YoDouble estimatorSetpointComShiftX;
   private final YoDouble estimatorSetpointComShiftY;
   private final YoDouble estimatorSetpointComShiftZ;
   private final YoDouble estimatorSetpointCovarianceScale;
   private final YoBoolean estimatorSetpointBypassRateLimit;
   // [TMECH] Absolute-body reset (see applyBodyReset()): one-shot, self-cleared. Body index, Pi-basis body, covariance re-init.
   private final YoBoolean applyBodyReset;
   private final YoInteger bodyResetIndex;
   private final YoDouble[] bodyResetPi = new YoDouble[10];
   private final YoBoolean bodyResetCovariance;
   private final YoInteger bodyResetCount;
   /** Random resets of the estimate during a motion, by button or on a schedule. Off unless the operator asks. */
   private final InertialEstimateResetTrigger estimateResetTrigger;
   private boolean motionActive = false;

   private final YoBoolean areParametersPhysicallyConsistent;

   /**
    * [TMECH] Offline-analysis dump, default off: {@code -DinertialEstimator.diagDump=/path/file.csv} writes, every
    * {@code -DinertialEstimator.diagDumpEvery} (default 1) estimator ticks, the whole measurement equation -- the measured
    * torques z, the torque from the known (nominal) model, the summed contact term (sum J^T w), the bias, the compact
    * regressor of the estimated bodies, joint positions, velocities and filtered accelerations, the foot wrenches -- plus
    * the filter's estimate and the controller model's inertia of each estimated body. With it the residual at ANY
    * parameter vector (e.g. the ground truth) can be recomputed offline: r(pi) = z - tauNom - Y pi + contact - bias.
    * Logging only: nothing here feeds back into the estimator.
    */
   private static final String DIAG_DUMP_PATH = System.getProperty("inertialEstimator.diagDump");
   private static final int DIAG_DUMP_EVERY = Integer.getInteger("inertialEstimator.diagDumpEvery", 1);
   private java.io.PrintWriter diagWriter = null;
   private DoubleProvider diagTime = null;
   private DMatrixRMaj diagVelocities = null;
   private OneDoFJointBasics[] diagOneDoFJoints = null;
   private int[] diagEstimatedBodyIndices = null;
   private long diagTick = 0;
   private final StringBuilder diagLine = new StringBuilder(16384);

   /**
    * Whether the estimator has ever written its estimate into the controller's robot model, i.e. whether pass-through
    * has been on at any point. Used by {@link #resetEstimator()} to know whether the controller model needs restoring
    * to nominal -- if the estimator never touched it, it must be left well alone.
    */
   private boolean hasWrittenToControllerRobotModel = false;

   private enum RobotModelTask
   {
      // the robot model used in the controller that filtered inertial parameters are sent to
      CONTROLLER,
      // the model used to estimate inertial parameters and for visualization
      ESTIMATE,
      // a model where the parameters are being estimated are zeroed, so that an inverse dynamics call results in torques from only known parameters
      INVERSE_DYNAMICS,
      // a model to use for regressor calculations, which requires all bodies to be iteratively zeroed inertially
      REGRESSOR
   }

   @SuppressWarnings("unchecked")  // generic YoEnum[] for the per-body adaptation state
   public InertialParameterManager(HighLevelHumanoidControllerToolbox toolbox, InertialEstimationParameters inertialEstimationParameters, DoubleProvider dt, YoRegistry parentRegistry)
   {
      YoRegistry registry = new YoRegistry(getClass().getSimpleName());
      parentRegistry.addChild(registry);
      basisSets = inertialEstimationParameters.getBasisSets();

      enableFilter = new YoBoolean("enableFilter", registry);
      // Default from the parameters (false unless a robot opts in, e.g. Alex hardware runs the estimator open-loop
      // from startup). Sim entries additionally poke this true post-construction, which is a no-op when already true.
      enableFilter.set(inertialEstimationParameters.getEnableFilterOnStartup());

      modelHandler = new MultipleHumanoidModelHandler<>(RobotModelTask.class);
      FullHumanoidRobotModel controllerRobotModel = toolbox.getFullRobotModel();
      modelHandler.putRobotModel(RobotModelTask.CONTROLLER, controllerRobotModel);

      for (RobotModelTask task : new RobotModelTask[] {RobotModelTask.ESTIMATE, RobotModelTask.INVERSE_DYNAMICS, RobotModelTask.REGRESSOR})
      {
         RigidBodyBasics clonedElevator = MultiBodySystemFactories.cloneMultiBodySystem(controllerRobotModel.getElevator(),
                                                                                       controllerRobotModel.getModelStationaryFrame(),
                                                                                       "_" + task.name());
         FullHumanoidRobotModel clonedRobotModel = new FullHumanoidRobotModelWrapper(clonedElevator, false);
         modelHandler.putRobotModel(task, clonedRobotModel);
      }

      // Attachment-point prior: override the ESTIMATE-model reference CoM of selected bodies (e.g. shift a
      // loaded forearm's CoM to a known cuff/hand attachment point) BEFORE the baseline and filter capture the
      // nominal, so the estimator deposits estimated payload mass there rather than at the nominal link CoM.
      for (RigidBodyBasics estimateBody : modelHandler.getBodyArray(RobotModelTask.ESTIMATE))
      {
         if (estimateBody == null || estimateBody.getInertia() == null)
            continue;
         us.ihmc.euclid.tuple3D.Vector3D referenceCoMOverride = inertialEstimationParameters.getReferenceCenterOfMassOffsetOverride(estimateBody.getName());
         if (referenceCoMOverride != null)
         {
            // Move the reference CoM to the attachment point AND rebuild a physically-consistent (PD) moment of
            // inertia there -- moving the CoM alone would make the pseudo-inertia non-positive-definite and break
            // the log-Cholesky reference. Mass is unchanged.
            double referenceMass = estimateBody.getInertia().getMass();
            estimateBody.getInertia().getCenterOfMassOffset().set(referenceCoMOverride);
            us.ihmc.euclid.matrix.Matrix3D referenceMomentOfInertia = new us.ihmc.euclid.matrix.Matrix3D();
            InertialEstimationParameters.packAttachmentReferenceMomentOfInertia(referenceMass, referenceCoMOverride, referenceMomentOfInertia);
            estimateBody.getInertia().getMomentOfInertia().set(referenceMomentOfInertia);
            LogTools.info("InertialParameterManager: attachment-point reference for '" + estimateBody.getName() + "' -> CoM " + referenceCoMOverride);
         }
      }

      covarianceHelper = new HumanoidModelCovarianceHelper(controllerRobotModel, inertialEstimationParameters, registry);
      baselineCalculator = new InertialBaselineCalculator(modelHandler.getRobotModel(RobotModelTask.ESTIMATE), inertialEstimationParameters, 1.0, registry);

      yoInertiaEllipsoids = InertiaVisualizationTools.createYoInertiaEllipsoids(controllerRobotModel.getRootBody(), registry);
      ellipsoidGraphicGroup = InertiaVisualizationTools.getInertiaEllipsoidGroup(yoInertiaEllipsoids);

      inverseDynamicsCalculator = new InverseDynamicsCalculator(modelHandler.getRobotModel(RobotModelTask.INVERSE_DYNAMICS).getElevator());
      inverseDynamicsCalculator.setGravitationalAcceleration(-toolbox.getGravityZ());
      zeroInverseDynamicsParameters(basisSets);
      regressorCalculator = new JointTorqueRegressorCalculator(modelHandler.getRobotModel(RobotModelTask.REGRESSOR).getElevator());
      regressorCalculator.setGravitationalAcceleration(-toolbox.getGravityZ());

      int nDoFs = MultiBodySystemTools.computeDegreesOfFreedom(controllerRobotModel.getRootJoint().subtreeArray());
      int nParameters = inertialEstimationParameters.getNumberOfParameters();
      int nNonEmptyBasisSets = inertialEstimationParameters.getNumberOfNonEmptyBasisSets();

      // To be as efficient as possible, we construct a compact regressor that only contains the bodies being estimated
      regressorBlocks = new DMatrixRMaj[nNonEmptyBasisSets];
      for (int i = 0; i < nNonEmptyBasisSets; i++)
         regressorBlocks[i] = new DMatrixRMaj(nDoFs, RigidBodyInertialParameters.PARAMETERS_PER_RIGID_BODY);
      regressor = new DMatrixRMaj(nDoFs, nParameters);
      regressorModelBodiesToProcess = new RigidBodyBasics[nNonEmptyBasisSets];
      int regressorIndex = 0;
      for (int i = 0; i < basisSets.length; ++i)
      {
         if (basisSets[i].isEmpty())
            continue;

         regressorModelBodiesToProcess[regressorIndex] = modelHandler.getBodyArray(RobotModelTask.REGRESSOR)[i];
         regressorIndex++;
      }

      this.footSwitches = toolbox.getFootSwitches();
      contactWrenches = new SideDependentList<>();
      jointIndexHandler = new JointIndexHandler(controllerRobotModel.getRootJoint().subtreeArray());
      legJoints = new SideDependentList<>();
      compactContactJacobians = new SideDependentList<>();
      fullContactJacobians = new SideDependentList<>();
      // NOTE: for the leg joints and compact jacobians, we use the controller robot model because it has the full model information, including all joint names
      for (RobotSide side : RobotSide.values)
      {
         contactWrenches.put(side, new DMatrixRMaj(Wrench.SIZE, 1));
         legJoints.put(side, MultiBodySystemTools.createJointPath(controllerRobotModel.getElevator(), controllerRobotModel.getFoot(side)));
         compactContactJacobians.put(side, new GeometricJacobian(legJoints.get(side), footSwitches.get(side).getMeasurementFrame()));
         fullContactJacobians.put(side, new DMatrixRMaj(Wrench.SIZE, nDoFs));
      }

      // Two-nub force-closure grasp rejection: build a nub contact (arm joint path elevator->hand, Jacobian
      // expressed at a fixed nub-end frame off the hand link) per side. Requires a non-null nub offset for BOTH
      // sides (force closure needs both nubs). The nub frame coincides with where the sim wrencher applies the
      // grasp and where the nub-tracking monitor reports, so the estimator's contact frame matches the load point.
      knownGraspSqueeze = inertialEstimationParameters.getKnownGraspSqueeze();
      graspSqueezeApplied = new YoDouble("graspSqueezeApplied", registry);
      graspNubDistance = new YoDouble("graspNubDistance", registry);
      Vector3D leftNubOffset = inertialEstimationParameters.isGraspRejectionEnabled() ? inertialEstimationParameters.getNubContactOffsetInHandFrame(RobotSide.LEFT) : null;
      Vector3D rightNubOffset = inertialEstimationParameters.isGraspRejectionEnabled() ? inertialEstimationParameters.getNubContactOffsetInHandFrame(RobotSide.RIGHT) : null;
      graspRejectionEnabled = leftNubOffset != null && rightNubOffset != null;
      if (graspRejectionEnabled)
      {
         SideDependentList<Vector3D> nubOffsets = new SideDependentList<>(leftNubOffset, rightNubOffset);
         for (RobotSide side : RobotSide.values)
         {
            RigidBodyBasics hand = controllerRobotModel.getHand(side);
            RigidBodyTransform handToNub = new RigidBodyTransform();
            handToNub.getTranslation().set(nubOffsets.get(side));
            ReferenceFrame nubFrame = ReferenceFrameTools.constructFrameWithUnchangingTransformToParent("nubContactFrame" + side.name(),
                                                                                                       hand.getParentJoint().getFrameAfterJoint(),
                                                                                                       handToNub);
            nubFrames.put(side, nubFrame);
            armJoints.put(side, MultiBodySystemTools.createJointPath(controllerRobotModel.getElevator(), hand));
            compactNubJacobians.put(side, new GeometricJacobian(armJoints.get(side), nubFrame));
            fullNubJacobians.put(side, new DMatrixRMaj(Wrench.SIZE, nDoFs));
            handContactWrenches.put(side, new DMatrixRMaj(Wrench.SIZE, 1));
         }
         graspCalculator = new GraspInternalWrenchCalculator(nubFrames, ReferenceFrame.getWorldFrame());
         LogTools.info("InertialParameterManager: two-nub grasp rejection ON (method=" + inertialEstimationParameters.getGraspRejectionMethod()
                       + ", knownSqueeze=" + knownGraspSqueeze + " N, hands "
                       + controllerRobotModel.getHand(RobotSide.LEFT).getName() + "/" + controllerRobotModel.getHand(RobotSide.RIGHT).getName() + ").");
      }
      else
      {
         graspCalculator = null;
      }

      wholeSystemTorques = new DMatrixRMaj(nDoFs, 1);

      // SIM-ONLY: optional constant bias added to the torque measurement each tick, to emulate the persistent
      // hardware model/sensor bias the estimator cannot null (see getMeasurementBiasInjection). Null -> no bias.
      double[] biasInjection = inertialEstimationParameters.getMeasurementBiasInjection();
      if (biasInjection != null)
      {
         if (biasInjection.length != nDoFs)
            throw new RuntimeException("getMeasurementBiasInjection() length " + biasInjection.length + " != nDoFs " + nDoFs);
         measurementBiasInjection = new DMatrixRMaj(nDoFs, 1, true, biasInjection);
         LogTools.warn("InertialParameterManager: SIM measurement-bias injection ACTIVE (||bias|| = "
                       + String.format("%.2f", org.ejml.dense.row.NormOps_DDRM.normF(measurementBiasInjection)) + " Nm).");
      }
      else
      {
         measurementBiasInjection = null;
      }

      String[] measurementNames = inertialEstimationParameters.getMeasurementNames();
      residual = new YoMatrix("residual_", nDoFs, 1, measurementNames, registry);

      String[] baseRowNames = new String[Wrench.SIZE];
      System.arraycopy(measurementNames, 0, baseRowNames, 0, Wrench.SIZE);
      torqueFromNominalBase = new YoMatrix("torqueFromNominalBase_", Wrench.SIZE, 1, baseRowNames, registry);
      contactWrenchTermBase = new YoMatrix("contactWrenchTermBase_", Wrench.SIZE, 1, baseRowNames, registry);
      String[] wrenchRowNames = {"angularX", "angularY", "angularZ", "linearX", "linearY", "linearZ"};
      receivedContactWrench = new SideDependentList<>();
      for (RobotSide side : RobotSide.values)
         receivedContactWrench.put(side, new YoMatrix("receivedContactWrench_" + side.getCamelCaseNameForStartOfExpression() + "_",
                                                      Wrench.SIZE, 1, wrenchRowNames, registry));
      contactGeneralizedForce = new DMatrixRMaj(nDoFs, 1);
      contactGeneralizedForceSide = new DMatrixRMaj(nDoFs, 1);

      accelerationCalculationAlpha = () -> AlphaFilterTools.computeAlphaGivenBreakFrequencyProperly(inertialEstimationParameters.getBreakFrequencyForAccelerationCalculation(), dt.getValue());
      jointVelocitiesContainer = new DMatrixRMaj(nDoFs, 1);
      jointAccelerations = new FilteredFiniteDifferenceYoVariable[nDoFs];
      for (int i = 0; i < measurementNames.length; i++)
         jointAccelerations[i] = new FilteredFiniteDifferenceYoVariable("jointAcceleration_" + measurementNames[i], "", accelerationCalculationAlpha, dt, registry);

      InertialMeasurementAligner.Mode alignMode = InertialMeasurementAligner.parseMode(inertialEstimationParameters.getMeasurementAlignmentMode());
      if (alignMode != InertialMeasurementAligner.Mode.OFF)
      {
         int nq = 0;
         for (us.ihmc.mecano.multiBodySystem.interfaces.JointReadOnly joint : controllerRobotModel.getRootJoint().subtreeArray())
            nq += joint.getConfigurationMatrixSize();
         int rootConfigurationSize = controllerRobotModel.getRootJoint().getConfigurationMatrixSize();
         measurementAligner = new InertialMeasurementAligner(alignMode, nq, nDoFs, rootConfigurationSize, accelerationCalculationAlpha, dt);
         alignConfiguration = new DMatrixRMaj(nq, 1);
         alignVelocity = new DMatrixRMaj(nDoFs, 1);
         LogTools.info("InertialParameterManager: measurement alignment " + alignMode + " (q, qd, tau, w through the qdd filter chain, bfAccel "
                       + inertialEstimationParameters.getBreakFrequencyForAccelerationCalculation() + " Hz)");
      }
      else
      {
         measurementAligner = null;
         alignConfiguration = null;
         alignVelocity = null;
      }

      if (INNOV_BOOST)
      {
         innovationBoostWeight = new YoDouble("innovationBoostWeight", registry);
         boostedProcessCovariance = new DMatrixRMaj(nParameters, nParameters);
         LogTools.info("InertialParameterManager: innovation-adaptive Q ON (target qAlpha " + INNOV_BOOST_Q[0] + ", others " + INNOV_BOOST_Q[1]
                       + ", ratio " + INNOV_BOOST_RATIO[0] + ".." + INNOV_BOOST_RATIO[1] + ", tau " + INNOV_BOOST_TAU[0] + "/" + INNOV_BOOST_TAU[1] + " s)");
      }
      contactFromLegTorques = inertialEstimationParameters.getContactWrenchFromLegTorques();
      if (contactFromLegTorques)
      {
         for (RobotSide side : RobotSide.values)
         {
            int[] idx = new int[Wrench.SIZE];
            int n = 0;
            for (JointBasics joint : legJoints.get(side))
            {
               if (joint == controllerRobotModel.getRootJoint())
                  continue;
               for (int i : jointIndexHandler.getJointIndices(joint))
               {
                  if (n >= Wrench.SIZE)
                     throw new RuntimeException("contactFromLegs needs exactly 6 leg DoFs per side");
                  idx[n++] = i;
               }
            }
            if (n != Wrench.SIZE)
               throw new RuntimeException("contactFromLegs needs exactly 6 leg DoFs per side, got " + n);
            legDofIndices.put(side, idx);
         }
         LogTools.info("InertialParameterManager: foot wrenches from the leg rows of the measurement equation (contactFromLegs)");
      }

      String[] estimateNames = inertialEstimationParameters.getEstimateNames();
      estimate = new YoMatrix("", nParameters, 1, estimateNames, null, registry);
      DoubleProvider defaultEstimateFilteringAlpha = () -> clearEstimateFilterMemory ? 0.0
            : AlphaFilterTools.computeAlphaGivenBreakFrequencyProperly(inertialEstimationParameters.getBreakFrequencyForEstimateFiltering(), dt.getValue());
      filteredEstimate = new AlphaFilteredYoMatrix("filtered_", defaultEstimateFilteringAlpha, nParameters, 1, estimateNames, null, registry);

      int windowSizeInTicks = (int) (inertialEstimationParameters.getBiasCompensationWindowSizeInSeconds() / dt.getValue());
      biasWindowFilter = new InertialBiasWindowFilter(nDoFs, windowSizeInTicks, measurementNames, registry);
      excludeBias = new YoBoolean("excludeBias", registry);
      excludeBias.set(false);
      eraseBias = new YoBoolean("eraseBias", registry);
      eraseBias.set(false);

      tareProcess = new YoBoolean("tareProcess", registry);
      tareProcess.set(false);
      tareProcessInProgress = new YoBoolean("tareProcessInProgress", registry);
      tareProcessInProgress.set(false);
      holdParametersAtNominal = new YoBoolean("holdParametersAtNominal", registry);
      holdParametersAtNominal.set(false);
      tareProcessFloatingBaseLinear = new YoBoolean("tareProcessFloatingBaseLinear", registry);
      tareProcessFloatingBaseLinear.set(false);
      floatingBaseLinearForceRows = findFloatingBaseLinearForceRows(measurementNames);

      normalizedInnovation = new YoDouble("normalizedInnovation", registry);
      normalizedInnovation.set(0.0);
      normalizedInnovationThreshold = new YoDouble("normalizedInnovationThreshold", registry);
      normalizedInnovationThreshold.set(inertialEstimationParameters.getNormalizedInnovationThreshold());

      // Construct the type of filter used based on enum value
      switch (inertialEstimationParameters.getTypeOfEstimatorToUse())
      {
         case KF -> filter = new InertialKalmanFilter(modelHandler.getRobotModel(RobotModelTask.ESTIMATE), inertialEstimationParameters, dt, registry);
         case PHYSICALLY_CONSISTENT_EKF -> filter = new InertialPhysicallyConsistentKalmanFilter(modelHandler.getRobotModel(RobotModelTask.ESTIMATE),
                                                                                                 inertialEstimationParameters, dt, registry);
      }

      // Per-limb operator-intent adaptation gate (see field block). covarianceHelper and filter now both exist and
      // share the estimated-body order, so a single block index b maps to both the Q scale and the prior scale.
      intentGatedAdaptation = new YoBoolean("intentGatedAdaptation", registry);
      intentGatedAdaptation.set(false);
      adaptationSignalAlive = new YoBoolean("adaptationSignalAlive", registry);
      adaptationSignalAlive.set(true);
      for (RobotSide side : RobotSide.values)
      {
         YoBoolean grasping = new YoBoolean(side.getCamelCaseNameForStartOfExpression() + "ArmGrasping", registry);
         grasping.set(false);
         armGrasping.put(side, grasping);

         YoBoolean scsOverride = new YoBoolean(side.getCamelCaseNameForStartOfExpression() + "ArmGraspingScsOverride", registry);
         scsOverride.set(false);
         armGraspingScsOverride.put(side, scsOverride);
      }
      adaptationQScaleActive = new YoDouble("adaptationQScaleActive", registry);
      adaptationQScaleActive.set(1.0);
      // Process-noise (Q) scale for BOTH idle states (nominal + hold share this). Live YoDouble: lower it in SCS mid-sim
      // to make an idle limb more stationary -- less covariance grows per tick -> smaller Kalman gain -> the estimate
      // barely drifts. Drive toward 0 to effectively freeze it. Default stiffer than before per tuning.
      adaptationQScaleIdle = new YoDouble("adaptationQScaleIdle", registry);
      adaptationQScaleIdle.set(1.0e-6);
      adaptationPriorScaleActive = new YoDouble("adaptationPriorScaleActive", registry);
      adaptationPriorScaleActive.set(1.0);
      adaptationPriorScaleIdleNominal = new YoDouble("adaptationPriorScaleIdleNominal", registry);
      adaptationPriorScaleIdleNominal.set(1.0e-6);   // tight -> pins the idle limb to nominal
      adaptationPriorScaleIdleHold = new YoDouble("adaptationPriorScaleIdleHold", registry);
      adaptationPriorScaleIdleHold.set(1.0e6);       // no pull -> freeze in place (with low Q)
      int nEstimatedBodies = covarianceHelper.getNumberOfEstimatedBodies();
      bodyAdaptationState = new YoEnum[nEstimatedBodies];
      bodyAdaptationSide = new RobotSide[nEstimatedBodies];
      bodyHasGrasped = new boolean[nEstimatedBodies];
      for (RobotSide side : RobotSide.values)
      {
         armEstimateMode.put(side, new YoEnum<>(side.getCamelCaseNameForStartOfExpression() + "ArmEstimateMode", registry, UpdateMode.class, false));
         armEstimateMode.get(side).set(UpdateMode.ADAPT);
      }
      armEstimateSlowScale = new YoDouble("armEstimateSlowScale", registry);
      armEstimateSlowScale.set(0.01);
      bodyUpdateMode = new YoEnum[nEstimatedBodies];
      for (int b = 0; b < nEstimatedBodies; b++)
      {
         bodyUpdateMode[b] = new YoEnum<>(covarianceHelper.getEstimatedBodyName(b) + "_updateMode", registry, UpdateMode.class, true);
         bodyUpdateMode[b].set(UpdateMode.ADAPT);
      }
      for (int b = 0; b < nEstimatedBodies; b++)
      {
         String bodyName = covarianceHelper.getEstimatedBodyName(b);
         bodyAdaptationState[b] = new YoEnum<>(bodyName + "_adaptationState", registry, AdaptationState.class, false);
         bodyAdaptationState[b].set(AdaptationState.ACTIVE);
         bodyAdaptationSide[b] = bodyName.contains("LEFT") ? RobotSide.LEFT : (bodyName.contains("RIGHT") ? RobotSide.RIGHT : null);
      }

      // Phase 2 transport: subscribe to the VR grasp-intent stream when requested (default off -> no ROS2 in
      // sim/tests). When enabled, the gate is switched on too, so a grasping hand drives its forearm's adaptation
      // and idle hands pin to nominal out of the box.
      dtSeconds = dt.getValue();
      secondsSinceGraspMessage = Double.POSITIVE_INFINITY;
      if (inertialEstimationParameters.subscribeToGraspIntent())
      {
         graspROS2Node = new AsyncROS2Node("inertial_adaptation_grasp");
         latestGraspMessage = new InertialAdaptationCommandMessage();
         graspSubscriber = graspROS2Node.createSubscription(INERTIAL_ADAPTATION_TOPIC, message -> { });
         intentGatedAdaptation.set(true);
         LogTools.info("InertialParameterManager: grasp-intent gate subscribed on " + INERTIAL_ADAPTATION_TOPIC.getName());
      }
      else
      {
         graspROS2Node = null;
         latestGraspMessage = null;
         graspSubscriber = null;
      }

      passThroughEstimatesToController = new YoBoolean("passThroughEstimatesToController", registry);
      passThroughEstimatesToController.set(false);

      // Trust gain in [0, 1] scaling the estimator delta blended into the controller model when pass-through is
      // on: 0 = nominal (no estimate applied even with pass-through on), 1 = full estimate. Ramp up at runtime.
      passThroughGain = new YoDouble("inertialEstimatorPassthroughGain", registry);
      passThroughGain.set(0.0);

      // Operator escape hatch if the estimator diverges: throws away everything the filter has learned and starts
      // again from the nominal model. Polled and self-cleared in update(). See resetEstimator().
      resetEstimator = new YoBoolean("resetEstimator", registry);
      resetEstimator.set(false);

      // Transient testing: move the estimate to a setpoint relative to the current estimate (mass x scale, CoM +
      // shift, about-CoM inertia x scale, covariance x scale) and watch it reconverge. With bypassRateLimit the
      // controller model jumps to the setpoint at once; otherwise it slews through the usual rate limiters.
      applyEstimatorSetpoint = new YoBoolean("applyEstimatorSetpoint", registry);
      estimatorSetpointMassScale = new YoDouble("estimatorSetpointMassScale", registry);
      estimatorSetpointMassScale.set(1.0);
      estimatorSetpointComShiftX = new YoDouble("estimatorSetpointComShiftX", registry);
      estimatorSetpointComShiftY = new YoDouble("estimatorSetpointComShiftY", registry);
      estimatorSetpointComShiftZ = new YoDouble("estimatorSetpointComShiftZ", registry);
      estimatorSetpointCovarianceScale = new YoDouble("estimatorSetpointCovarianceScale", registry);
      estimatorSetpointCovarianceScale.set(1.0);
      estimatorSetpointBypassRateLimit = new YoBoolean("estimatorSetpointBypassRateLimit", registry);
      applyBodyReset = new YoBoolean("applyBodyReset", registry);
      bodyResetIndex = new YoInteger("bodyResetIndex", registry);
      for (int i = 0; i < bodyResetPi.length; i++)
         bodyResetPi[i] = new YoDouble("bodyResetPi_" + i, registry);
      bodyResetCovariance = new YoBoolean("bodyResetCovariance", registry);
      bodyResetCovariance.set(true);
      bodyResetCount = new YoInteger("bodyResetCount", registry);

      int bodyToReset = 0;
      for (int b = 0; b < nEstimatedBodies; b++)
      {
         if (bodyAdaptationSide[b] == RobotSide.RIGHT)  // the loaded forearm
            bodyToReset = b;
      }
      estimateResetTrigger = new InertialEstimateResetTrigger(filter, bodyToReset, toolbox.getYoTime(), registry);

      areParametersPhysicallyConsistent = new YoBoolean("areParametersPhysicallyConsistent", registry);
      areParametersPhysicallyConsistent.set(false);

      if (DIAG_DUMP_PATH != null)
         openDiagnosticDump(toolbox, measurementNames, estimateNames, nDoFs);
   }

   /** [TMECH] See {@link #DIAG_DUMP_PATH}. Writes the header; rows are appended by {@link #writeDiagnosticDump()}. */
   private void openDiagnosticDump(HighLevelHumanoidControllerToolbox toolbox, String[] measurementNames, String[] estimateNames, int nDoFs)
   {
      try
      {
         diagWriter = new java.io.PrintWriter(new java.io.BufferedWriter(new java.io.FileWriter(DIAG_DUMP_PATH), 1 << 20));
      }
      catch (java.io.IOException e)
      {
         LogTools.error("InertialParameterManager: cannot open diagnostic dump " + DIAG_DUMP_PATH + ": " + e.getMessage());
         return;
      }
      diagTime = toolbox.getYoTime();
      diagVelocities = new DMatrixRMaj(nDoFs, 1);
      diagOneDoFJoints = MultiBodySystemTools.filterJoints(modelHandler.getRobotModel(RobotModelTask.REGRESSOR).getRootJoint().subtreeArray(),
                                                           OneDoFJointBasics.class);
      int nEstimated = 0;
      for (Set<JointTorqueRegressorCalculator.SpatialInertiaBasisOption> set : basisSets)
         if (!set.isEmpty())
            nEstimated++;
      diagEstimatedBodyIndices = new int[nEstimated];
      for (int i = 0, b = 0; i < basisSets.length; i++)
         if (!basisSets[i].isEmpty())
            diagEstimatedBodyIndices[b++] = i;

      StringBuilder h = new StringBuilder("t,held,innov,innovThresh,boost");
      for (String prefix : new String[] {"z_", "tauNom_", "contact_", "bias_", "qd_", "qdd_"})
         for (String name : measurementNames)
            h.append(',').append(prefix).append(name);
      for (OneDoFJointBasics joint : diagOneDoFJoints)
         h.append(",q_").append(joint.getName());
      for (RobotSide side : RobotSide.values)
         for (String axis : new String[] {"wx", "wy", "wz", "fx", "fy", "fz"})
            h.append(",w").append(side.getCamelCaseName()).append('_').append(axis);
      for (int r = 0; r < nDoFs; r++)
         for (int c = 0; c < regressor.getNumCols(); c++)
            h.append(",Y_").append(measurementNames[r]).append("__").append(estimateNames[c].replaceAll(".*_LINK_", "").replaceAll("[^A-Za-z0-9]", ""))
             .append("_b").append(c / RigidBodyInertialParameters.PARAMETERS_PER_RIGID_BODY);
      for (String prefix : new String[] {"est_", "filt_"})
         for (String name : estimateNames)
            h.append(',').append(prefix).append(name);
      for (int b = 0; b < nEstimated; b++)
         for (String name : new String[] {"m", "cx", "cy", "cz", "Ixx", "Ixy", "Ixz", "Iyy", "Iyz", "Izz"})
            h.append(",ctrl").append(b).append('_').append(name);
      diagWriter.println(h);
      Runtime.getRuntime().addShutdownHook(new Thread(() ->
      {
         synchronized (diagLine)
         {
            diagWriter.flush();
         }
      }));
      LogTools.info("InertialParameterManager: diagnostic dump -> " + DIAG_DUMP_PATH + " (every " + DIAG_DUMP_EVERY + " ticks)");
   }

   /** [TMECH] One dump row; see {@link #DIAG_DUMP_PATH}. Call after the filter update of this tick. */
   private void writeDiagnosticDump()
   {
      if (diagWriter == null || (diagTick++ % DIAG_DUMP_EVERY) != 0)
         return;
      synchronized (diagLine)
      {
         StringBuilder s = diagLine;
         s.setLength(0);
         s.append(diagTime.getValue()).append(',').append(holdParametersAtNominal.getValue() ? 1 : 0).append(',').append(normalizedInnovation.getValue())
          .append(',').append(normalizedInnovationThreshold.getValue()).append(',').append(innovationBoostWeight == null ? 0.0 : innovationBoostWeight.getValue());
         appendColumn(s, wholeSystemTorques);
         appendColumn(s, inverseDynamicsCalculator.getJointTauMatrix());
         appendColumn(s, contactGeneralizedForce);
         appendColumn(s, excludeBias.getValue() ? biasWindowFilter.getZero() : biasWindowFilter.getBias());
         // The REGRESSOR model holds exactly the state the regressor was evaluated at (aligned or not).
         modelHandler.extractJointsState(RobotModelTask.REGRESSOR, JointStateType.VELOCITY, diagVelocities);
         appendColumn(s, diagVelocities);
         modelHandler.extractJointsState(RobotModelTask.REGRESSOR, JointStateType.ACCELERATION, diagVelocities);
         appendColumn(s, diagVelocities);
         for (OneDoFJointBasics joint : diagOneDoFJoints)
            s.append(',').append(joint.getQ());
         for (RobotSide side : RobotSide.values)
            appendColumn(s, contactWrenches.get(side));
         for (int r = 0; r < regressor.getNumRows(); r++)
            for (int c = 0; c < regressor.getNumCols(); c++)
               s.append(',').append(regressor.get(r, c));
         appendColumn(s, estimate);
         appendColumn(s, filteredEstimate);
         RigidBodyBasics[] controllerBodies = modelHandler.getBodyArray(RobotModelTask.CONTROLLER);
         for (int index : diagEstimatedBodyIndices)
         {
            SpatialInertiaReadOnly inertia = controllerBodies[index].getInertia();
            s.append(',').append(inertia.getMass());
            s.append(',').append(inertia.getCenterOfMassOffset().getX()).append(',').append(inertia.getCenterOfMassOffset().getY())
             .append(',').append(inertia.getCenterOfMassOffset().getZ());
            s.append(',').append(inertia.getMomentOfInertia().getM00()).append(',').append(inertia.getMomentOfInertia().getM01())
             .append(',').append(inertia.getMomentOfInertia().getM02()).append(',').append(inertia.getMomentOfInertia().getM11())
             .append(',').append(inertia.getMomentOfInertia().getM12()).append(',').append(inertia.getMomentOfInertia().getM22());
         }
         diagWriter.println(s);
      }
   }

   private static void appendColumn(StringBuilder s, org.ejml.data.DMatrix column)
   {
      for (int r = 0; r < column.getNumRows(); r++)
         s.append(',').append(column.get(r, 0));
   }

   public void update()
   {
      if (eraseBias.getValue())
      {
         biasWindowFilter.reset();
         eraseBias.set(false);
      }

      // Handle a requested process tare. Only the ARMING happens here; the residuals are collected at the bottom of
      // update(), after the filter has actually produced this tick's residual.
      if (tareProcess.getValue())
      {
         startTareProcess();
         tareProcess.set(false);
      }

      // A masked tare that captures ONLY the pose-independent floating-base linear force offset. Same flow as the full
      // tare, but the bias update is restricted to the base x/y/z rows so the result stays valid as the robot re-poses.
      if (tareProcessFloatingBaseLinear.getValue())
      {
         startTareProcessFloatingBaseLinear();
         tareProcessFloatingBaseLinear.set(false);
      }

      // Handle a requested reset of the estimator. Outside the enableFilter check, so that a diverged estimator can
      // also be cleaned up with the filter switched off. We skip the filter for this tick and pick it up again on the
      // next one, so that the nominal re-seed is actually what the estimate holds for a tick -- running the update
      // immediately would overwrite it before anyone (a log, a plot, the controller) could see it.
      if (resetEstimator.getValue())
      {
         resetEstimator();
         resetEstimator.set(false);
         return;
      }

      boolean anyFrozen = updateArmUpdateModes();

      // Not while an arm is frozen either, it would keep the random body
      boolean canResetEstimate = enableFilter.getValue() && !tareProcessInProgress.getValue() && !holdParametersAtNominal.getValue() && !anyFrozen;
      if (estimateResetTrigger.update(motionActive, canResetEstimate))
      {
         handOnImposedEstimate();
         return;
      }

      if (applyBodyReset.getValue())
      {
         applyBodyReset();
         applyBodyReset.set(false);
         return;
      }

      if (applyEstimatorSetpoint.getValue())
      {
         applyEstimatorSetpoint();
         applyEstimatorSetpoint.set(false);
         return;
      }

      // Main loop of inertial estimator
      if (enableFilter.getValue())
      {
         // Hold the parameters while a process tare is running: the filter still computes its residual, but does not
         // chase it. Without this the filter would absorb the very mismatch we are trying to measure.
         filter.setParametersHeld(holdParametersAtNominal.getValue());

         // Per-limb intent gate: push this tick's Q/prior scales before the covariances are read below.
         updateAdaptationGate();

         updateFilterCovariances();

         updateContactJacobians();
         updateContactWrenches();
         updateWholeSystemTorques();
         if (measurementAligner != null)
            alignMeasurement();
         if (measurementBiasInjection != null)  // SIM-ONLY: emulate persistent hardware measurement bias
            CommonOps_DDRM.addEquals(wholeSystemTorques, measurementBiasInjection);

         updateRegressorAndInverseDynamicsModels();
         inverseDynamicsCalculator.compute();
         regressorCalculator.compute(regressorModelBodiesToProcess);
         if (contactFromLegTorques)
            computeContactWrenchesFromLegRows();

         for (int i = 0; i < regressorModelBodiesToProcess.length; i++)
            regressorBlocks[i].set(regressorCalculator.getJointTorqueRegressorMatrixBlock(regressorModelBodiesToProcess[i]));
         packRegressorFromBlocks(regressorBlocks, basisSets, regressor);

         filter.setTorqueFromNominal(inverseDynamicsCalculator.getJointTauMatrix());
         filter.setRegressor(regressor);
         filter.setContactJacobians(fullContactJacobians);
         filter.setContactWrenches(contactWrenches);

         // Base-residual debug: split the six floating-base rows into their model term (torqueFromNominal_base) and
         // their contact term ((sum_side J_contact^T w_contact)_base), and log the raw wrench the estimator received.
         // See the field docs on torqueFromNominalBase. Logged raw (no residual sign flip).
         CommonOps_DDRM.extract(inverseDynamicsCalculator.getJointTauMatrix(), 0, Wrench.SIZE, 0, 1, baseRowScratch, 0, 0);
         torqueFromNominalBase.set(baseRowScratch);
         contactGeneralizedForce.zero();
         for (RobotSide side : RobotSide.values)
         {
            CommonOps_DDRM.multTransA(fullContactJacobians.get(side), contactWrenches.get(side), contactGeneralizedForceSide);
            CommonOps_DDRM.addEquals(contactGeneralizedForce, contactGeneralizedForceSide);
            receivedContactWrench.get(side).set(contactWrenches.get(side));
         }
         CommonOps_DDRM.extract(contactGeneralizedForce, 0, Wrench.SIZE, 0, 1, baseRowScratch, 0, 0);
         contactWrenchTermBase.set(baseRowScratch);

         if (graspRejectionEnabled)
         {
            updateNubContacts();
            filter.setHandContactJacobians(fullNubJacobians);
            filter.setHandContactWrenches(handContactWrenches);
         }

         if (excludeBias.getValue())
            filter.setTorqueFromBias(biasWindowFilter.getZero());
         else
            filter.setTorqueFromBias(biasWindowFilter.getBias());

         filter.setNormalizedInnovationThreshold(normalizedInnovationThreshold.getValue());

         estimate.set(filter.calculateEstimate(wholeSystemTorques));
         filteredEstimate.setAndSolve(estimate);
         // The filter has now consumed the one zeroed alpha, so its memory holds the post-reset estimate rather than a
         // pre-reset (possibly diverged) one. Back to the tuned alpha from here on.
         clearEstimateFilterMemory = false;
         residual.set(filter.getMeasurementResidual());

         normalizedInnovation.set(filter.getNormalizedInnovation());

         // Collect residuals for the bias HERE, not at the top of update(): this tick's residual has just been
         // produced, and -- during a process tare -- it was produced at a known, held parameter value, which is the
         // whole point. Reading it at the top would sample the PREVIOUS tick's residual instead.
         if (tareProcessInProgress.getValue() && biasWindowFilter.update(residual))
            finishTareProcess();  // window full: the bias has just been accumulated

         writeDiagnosticDump();  // [TMECH] no-op unless -DinertialEstimator.diagDump is set

         // Pack smoothed estimate back into estimate robot bodies
         RegressorTools.packRigidBodies(basisSets, filteredEstimate, modelHandler.getBodyArray(RobotModelTask.ESTIMATE));

         // Check physical consistency
         checkPhysicalConsistency();

         // Pass through estimates to controller
         if (passThroughEstimatesToController.getValue())
            updateControllerRobotModel();

         updateVisuals();
      }
   }

   /**
    * Throws away everything the estimator has learned and starts again from the nominal model, as a recovery action
    * if the filter diverges. The filter's state is re-seeded to the nominal inertial parameters and its covariance to
    * the value it was constructed with, the estimate and residual outputs and their smoothing filters are cleared,
    * and both the estimate and controller robot models are put back to their nominal inertias -- so a diverged
    * estimate is removed from the controller immediately rather than slewing back down through the rate limiters.
    * <p>
    * Deliberately NOT reset, because they are operator intent rather than filter state, and each has its own control:
    * the measurement bias ({@code eraseBias}), the process and measurement covariance tuning, whether the filter is
    * enabled ({@code enableFilter}), and the pass-through gain.
    * </p>
    */
   private void applyEstimatorSetpoint()
   {
      filter.applySetpoint(estimatorSetpointMassScale.getValue(),
                           estimatorSetpointComShiftX.getValue(),
                           estimatorSetpointComShiftY.getValue(),
                           estimatorSetpointComShiftZ.getValue(),
                           estimatorSetpointCovarianceScale.getValue());
      estimate.set(filter.getState());
      filteredEstimate.set(estimate);
      clearEstimateFilterMemory = true;
      residual.zero();
      if (estimatorSetpointBypassRateLimit.getValue())
         baselineCalculator.resetRateLimiters();
      LogTools.info("Estimator setpoint applied: mass x" + estimatorSetpointMassScale.getValue() + ", CoM shift ("
                    + estimatorSetpointComShiftX.getValue() + ", " + estimatorSetpointComShiftY.getValue() + ", "
                    + estimatorSetpointComShiftZ.getValue() + "), covariance x" + estimatorSetpointCovarianceScale.getValue());
   }

   /**
    * [TMECH] Puts estimated body {@code bodyResetIndex} at the absolute rigid body {@code bodyResetPi_*} (and, with
    * {@code bodyResetCovariance}, the covariance back to its initial value), for every estimator type alike. The
    * estimate is handed on at once (rate limiters reset) so the controller sees the imposed body immediately.
    */
   private void applyBodyReset()
   {
      DMatrixRMaj pi = new DMatrixRMaj(10, 1);
      for (int i = 0; i < 10; i++)
         pi.set(i, 0, bodyResetPi[i].getValue());
      filter.setBodyState(bodyResetIndex.getValue(), pi, bodyResetCovariance.getValue());
      handOnImposedEstimate();
      bodyResetCount.increment();
      LogTools.info("Body reset " + bodyResetCount.getValue() + ": body " + bodyResetIndex.getValue() + " set to m=" + pi.get(0, 0)
                    + " c=(" + pi.get(1, 0) / pi.get(0, 0) + ", " + pi.get(2, 0) / pi.get(0, 0) + ", " + pi.get(3, 0) / pi.get(0, 0) + ")"
                    + (bodyResetCovariance.getValue() ? ", covariance re-initialized" : ""));
   }

   /** After the state of the filter was replaced: the smoothing and the rate limiters start over from it, so the controller gets it at once. */
   private void handOnImposedEstimate()
   {
      estimate.set(filter.getState());
      filteredEstimate.set(estimate);
      clearEstimateFilterMemory = true;
      residual.zero();
      baselineCalculator.resetRateLimiters();
   }

   /**
    * Tells the estimator whether the robot is following a motion (a streamed or replayed one), which starts and ends a schedule of estimate resets, see
    * {@link InertialEstimateResetTrigger}. To be set every tick before {@link #update()}, never set means no motion.
    */
   public void setMotionActive(boolean motionActive)
   {
      this.motionActive = motionActive;
   }

   private void resetEstimator()
   {
      filter.reset();
      estimateResetTrigger.cancelAndForget();

      estimate.set(filter.getState());
      // Show the nominal re-seed immediately, and have the filter throw away its remembered output next tick.
      filteredEstimate.set(estimate);
      clearEstimateFilterMemory = true;
      residual.zero();
      normalizedInnovation.set(0.0);

      baselineCalculator.resetParameterDeltas();
      baselineCalculator.restoreNominalParameters(modelHandler.getBodyArray(RobotModelTask.ESTIMATE));

      // Only put the controller's model back if the estimator is the one that changed it -- with pass-through off it
      // is not ours to touch.
      if (hasWrittenToControllerRobotModel)
         baselineCalculator.restoreNominalParameters(modelHandler.getBodyArray(RobotModelTask.CONTROLLER));

      // Re-arm the physical consistency warnings, the estimate is nominal and therefore consistent again.
      physicalConsistencyWarningCount = 0;
      areParametersPhysicallyConsistent.set(true);

      // Re-arm the grasp latch: the estimate is back at nominal, so an ungrasped limb should sit in IDLE_NOMINAL
      // (pinned to unloaded) until it is grasped again, not IDLE_HOLD. startTareProcess() calls this too, so a fresh
      // tare also re-arms it -- exactly the "IDLE_NOMINAL is the post-tare, pre-grasp state" behaviour.
      Arrays.fill(bodyHasGrasped, false);

      // The estimate is back at nominal: freezing it there would leave a loaded arm without its load
      for (RobotSide side : RobotSide.values)
      {
         armEstimateMode.get(side).set(UpdateMode.ADAPT);
      }
      updateArmUpdateModes();

      // Abort any in-flight process tare. Note this is safe to run during startTareProcess()'s own call to this
      // method, which re-arms these flags immediately afterwards -- but if an operator resets MID-tare, the filter
      // must not be left held forever with a half-filled bias window.
      if (tareProcessInProgress.getValue())
      {
         tareProcessInProgress.set(false);
         holdParametersAtNominal.set(false);
         filter.setParametersHeld(false);
         biasWindowFilter.rearm();
         LogTools.warn("InertialParameterManager: estimator reset during a process tare -- tare ABORTED, bias unchanged.");
      }

      updateVisuals();

      LogTools.info("InertialParameterManager: estimator reset -- parameters re-seeded to nominal, covariance re-initialized.");
   }

   /**
    * Arms a process tare: the estimator is re-seeded to nominal, its parameters are HELD there, and the measurement
    * residual is collected over one bias window.
    * <p>
    * This is the "zero the scale before you put the load on it" operation. On hardware the residual is not zero even
    * with the correct (nominal) parameters, because the rest of the model is not ideal -- friction, torque-sensor
    * offsets, and inertial error in the OTHER links all show up in it. Left alone, the estimator will happily explain
    * that mismatch by moving the one body it is allowed to move, which is how the parameters walk off into the
    * degenerate directions. Taring instead attributes it to where it belongs: an additive measurement bias.
    * </p>
    * <p>
    * Afterwards, theta = 0 is a genuine fixed point -- parameters at nominal AND residual at zero -- so anything the
    * filter subsequently moves is the added payload, which is what the estimate is supposed to mean.
    * </p>
    * <p>
    * Run this UNLOADED, with the robot in (or near) the pose it will operate in. The bias is a single constant, but
    * the mismatch it stands in for is configuration-dependent, so a tare taken in one pose is only good near that
    * pose.
    * </p>
    */
   private void startTareProcess()
   {
      // Full tare: every measurement DoF participates.
      biasWindowFilter.setAllRowsActive();
      startTareProcess("all measurement DoFs");
   }

   /**
    * Masked tare that folds ONLY the floating base's linear force rows (x, y, z) into the bias; all other rows keep
    * their current value. See {@link #tareProcessFloatingBaseLinear}. Run this UNLOADED like a normal tare, but because
    * the linear force offset is configuration-independent the result can be reused across poses.
    */
   private void startTareProcessFloatingBaseLinear()
   {
      biasWindowFilter.setActiveRows(floatingBaseLinearForceRows);
      startTareProcess("floating-base linear force DoFs only (pose-independent)");
   }

   /**
    * Common body of the tare requests: re-seed the parameters to nominal, hold them there, and arm the bias window.
    * The active-row mask on the window filter (set by the caller) decides which rows the accumulated bias will touch.
    */
   private void startTareProcess(String modeDescription)
   {
      if (!enableFilter.getValue())
      {
         LogTools.warn("InertialParameterManager: tareProcess requested but the filter is disabled -- no residual is "
                       + "computed with the filter off, so there is nothing to tare. Ignoring.");
         return;
      }

      // Parameters back to nominal: the bias must be measured at a KNOWN parameter value, and nominal is the one the
      // estimate is defined as a deviation from.
      resetEstimator();

      // Keep the existing bias and collect the mismatch that REMAINS on top of it; the window filter accumulates.
      // The rearm() is what makes a re-tare safe: without it the window is still full from last time, and the very
      // next update() would re-average those stale samples and add them a second time.
      biasWindowFilter.rearm();
      holdParametersAtNominal.set(true);
      tareProcessInProgress.set(true);

      LogTools.info("InertialParameterManager: process tare STARTED [" + modeDescription + "] -- parameters re-seeded "
                    + "to nominal and held; collecting the residual over the bias window.");
   }

   /**
    * Finds the measurement-row indices of the floating base's linear force DoFs. The base is serialized as a 6-DoF
    * block with suffixes {@code {wX, wY, wZ, x, y, z}} (see the model's {@code getMeasurementNames()}), so the linear
    * force rows are the three whose name ends in a lowercase {@code _x}/{@code _y}/{@code _z}. One-DoF joint rows end in
    * an uppercase axis (e.g. {@code _Y}) and so never match. Deriving the indices by name avoids hard-coding the layout.
    */
   private static int[] findFloatingBaseLinearForceRows(String[] measurementNames)
   {
      int[] rows = new int[3];  // a floating base contributes exactly three linear force rows (x, y, z)
      int found = 0;
      for (int i = 0; i < measurementNames.length && found < rows.length; i++)
      {
         String name = measurementNames[i];
         if (name.endsWith("_x") || name.endsWith("_y") || name.endsWith("_z"))
            rows[found++] = i;
      }
      if (found != rows.length)
         throw new RuntimeException("InertialParameterManager: expected 3 floating-base linear force measurement rows "
                                    + "(names ending _x/_y/_z), but found " + found + ".");
      return rows;
   }

   /** Completes a process tare: the bias has just been accumulated, so release the parameters. */
   private void finishTareProcess()
   {
      holdParametersAtNominal.set(false);
      filter.setParametersHeld(false);
      tareProcessInProgress.set(false);

      LogTools.info("InertialParameterManager: process tare COMPLETE -- bias identified at nominal parameters, filter "
                    + "released. Deviations from here on are the added payload.");
   }

   /**
    * Operator-intent input to the per-limb adaptation gate: whether the given hand is currently grasping. Set from
    * the VR grasp trigger (Phase 2 transport) or by hand from SCS2. Only has effect while {@code intentGatedAdaptation}
    * is enabled. While subscribed, the VR/ROS2 stream overwrites this each tick unless {@code armGraspingScsOverride}
    * is set for that side (then SCS owns it). See {@link #updateAdaptationGate()}.
    */
   public void setArmGrasping(RobotSide side, boolean grasping)
   {
      armGrasping.get(side).set(grasping);
   }

   /**
    * Liveness of the grasp-intent signal (a heartbeat from the operator side). When set false, a limb that was
    * grasping switches to IDLE_HOLD (freezes) rather than relaxing to nominal, so a still-held load's gravity
    * compensation does not collapse if the operator link drops. See {@link #updateAdaptationGate()}.
    */
   public void setAdaptationSignalAlive(boolean alive)
   {
      adaptationSignalAlive.set(alive);
   }

   private void updateFilterCovariances()
   {
      DMatrixRMaj processCovariance = covarianceHelper.getProcessCovariance();
      if (INNOV_BOOST)
         processCovariance = boostProcessCovariance(processCovariance);
      filter.setProcessCovariance(processCovariance);
      filter.setMeasurementCovariance(covarianceHelper.getMeasurementCovariance());
   }

   /** [TMECH] See {@link #INNOV_BOOST}. Uses the previous tick's normalized innovation. */
   private DMatrixRMaj boostProcessCovariance(DMatrixRMaj base)
   {
      double nu = normalizedInnovation.getValue();
      if (!Double.isFinite(nu) || nu < 0.0)
         nu = 0.0;
      double h = dtSeconds;
      double aFast = Math.exp(-h / INNOV_BOOST_TAU[0]);
      double aSlow = Math.exp(-h / INNOV_BOOST_TAU[1]);
      if (Double.isNaN(innovationFast))
      {
         innovationFast = nu;
         innovationSlow = nu;
      }
      innovationFast = aFast * innovationFast + (1.0 - aFast) * nu;
      innovationSlow = aSlow * innovationSlow + (1.0 - aSlow) * Math.min(nu, INNOV_BOOST_RATIO[0] * Math.max(innovationSlow, 1.0e-12));
      double ratio = innovationFast / Math.max(innovationSlow, 1.0e-12);
      double w = Math.max(0.0, Math.min(1.0, (ratio - INNOV_BOOST_RATIO[0]) / (INNOV_BOOST_RATIO[1] - INNOV_BOOST_RATIO[0])));
      innovationBoostWeight.set(w);
      if (w <= 0.0)
         return base;
      boostedProcessCovariance.set(base);
      for (int i = 0; i < base.getNumRows(); i++)
      {
         double target = (i % RigidBodyInertialParameters.PARAMETERS_PER_RIGID_BODY) == 0 ? INNOV_BOOST_Q[0] : INNOV_BOOST_Q[1];
         double q = base.get(i, i);
         if (target > q)
            boostedProcessCovariance.set(i, i, q + w * (target - q));
      }
      return boostedProcessCovariance;
   }

   /** Hands the requested mode of each arm to the filter, see {@link UpdateMode}. @return whether an estimated arm is frozen. */
   private boolean updateArmUpdateModes()
   {
      boolean anyFrozen = false;
      for (int b = 0; b < bodyUpdateMode.length; b++)
      {
         RobotSide side = bodyAdaptationSide[b];
         UpdateMode mode = side == null ? UpdateMode.ADAPT : armEstimateMode.get(side).getEnumValue();
         double scale = mode == UpdateMode.ADAPT ? 1.0 : mode == UpdateMode.FREEZE ? 0.0 : armEstimateSlowScale.getValue();
         if (!filter.setUpdateScaleForBody(b, scale))
            mode = null; // not supported by this estimator, shown as such
         bodyUpdateMode[b].set(mode);
         anyFrozen |= mode == UpdateMode.FREEZE;
      }
      return anyFrozen;
   }

   /**
    * Per-limb operator-intent adaptation gate. Each estimated limb is placed in one of three regimes and the
    * matching process-noise (Q) and prior scales are pushed to the covariance helper and the filter. Disabled
    * ({@code intentGatedAdaptation} false) -> every limb ACTIVE with scales 1.0, i.e. legacy behavior. See
    * {@link AdaptationState}. Runs each tick just before the covariances are read.
    * <ul>
    * <li>ACTIVE (grasping): base Q, base (loose) prior -> the limb tracks its payload.</li>
    * <li>IDLE_NOMINAL (has NEVER grasped since the last reset/tare): low Q, tight prior -> pinned to nominal
    *     (prevents the leech). This is the pre-first-grasp / post-tare state only.</li>
    * <li>IDLE_HOLD (released, or signal lost, AFTER having grasped): low Q, no prior pull -> frozen at the last
    *     estimate, so a still-held load's gravity compensation persists (the estimate is NOT thrown away on release).</li>
    * </ul>
    */
   private void updateAdaptationGate()
   {
      // Phase 2: pull the latest per-hand grasp intent from the VR stream, and track liveness. A fresh message sets
      // the per-hand grasping booleans and marks the signal alive; if no message arrives within the timeout the
      // signal is marked lost, so a still-grasping limb switches to IDLE_HOLD (freeze) rather than relaxing.
      if (graspSubscriber != null)
      {
         if (graspSubscriber.readLatest(latestGraspMessage) > 0)
         {
            // SCS override wins: only accept the VR/ROS2 grasp for a side that SCS is not currently overriding.
            if (!armGraspingScsOverride.get(RobotSide.LEFT).getValue())
               armGrasping.get(RobotSide.LEFT).set(latestGraspMessage.getLeftHandGrasping());
            if (!armGraspingScsOverride.get(RobotSide.RIGHT).getValue())
               armGrasping.get(RobotSide.RIGHT).set(latestGraspMessage.getRightHandGrasping());
            secondsSinceGraspMessage = 0.0;

            // Tare requests are edge-triggered: fire the tare once on the false->true transition of the streamed
            // request (grip squeezed / RDX button). The tareProcess YoBooleans are polled and self-cleared at the top
            // of update(), so setting them here fires on the next tick -- same as an operator toggling them in SCS.
            boolean tareRequest = latestGraspMessage.getTareProcessRequested();
            if (tareRequest && !tareRequestWasActive)
               tareProcess.set(true);
            tareRequestWasActive = tareRequest;

            boolean tareLinearRequest = latestGraspMessage.getTareProcessFloatingBaseLinearRequested();
            if (tareLinearRequest && !tareLinearRequestWasActive)
               tareProcessFloatingBaseLinear.set(true);
            tareLinearRequestWasActive = tareLinearRequest;
         }
         else
         {
            secondsSinceGraspMessage += dtSeconds;
         }
         adaptationSignalAlive.set(secondsSinceGraspMessage < GRASP_SIGNAL_TIMEOUT_SECONDS);
      }

      boolean gated = intentGatedAdaptation.getValue();
      boolean alive = adaptationSignalAlive.getValue();
      for (int b = 0; b < bodyAdaptationState.length; b++)
      {
         RobotSide side = bodyAdaptationSide[b];
         boolean scsOverridden = side != null && armGraspingScsOverride.get(side).getValue();
         AdaptationState previousState = bodyAdaptationState[b].getEnumValue();
         AdaptationState state;
         if (!gated)
         {
            state = AdaptationState.ACTIVE;
         }
         else
         {
            // Effective grasp for this tick. A lost grasp signal (heartbeat timeout) cannot be trusted, so it reads as
            // NOT grasping -- which sends an already-grasped limb to IDLE_HOLD (freeze) below rather than keeping it
            // ACTIVE on dead data. An SCS-overridden side is a local, always-live source, so the timeout is ignored.
            boolean grasping = (alive || scsOverridden) && side != null && armGrasping.get(side).getValue();
            if (grasping)
            {
               state = AdaptationState.ACTIVE;
               bodyHasGrasped[b] = true;
            }
            else
            {
               // Releasing (or losing the signal) after a grasp FREEZES the learned estimate (IDLE_HOLD): the payload
               // is still on the arm, so its gravity comp must persist. IDLE_NOMINAL -- the tight prior that pulls the
               // estimate back to unloaded nominal -- is ONLY the pre-first-grasp state (fresh after a tare/reset).
               state = bodyHasGrasped[b] ? AdaptationState.IDLE_HOLD : AdaptationState.IDLE_NOMINAL;
            }
         }
         bodyAdaptationState[b].set(state);

         double qScale;
         double priorScale;
         switch (state)
         {
            case IDLE_NOMINAL ->
            {
               qScale = adaptationQScaleIdle.getValue();
               priorScale = adaptationPriorScaleIdleNominal.getValue();
            }
            case IDLE_HOLD ->
            {
               qScale = adaptationQScaleIdle.getValue();
               priorScale = adaptationPriorScaleIdleHold.getValue();
            }
            default ->
            {
               qScale = adaptationQScaleActive.getValue();
               priorScale = adaptationPriorScaleActive.getValue();
            }
         }
         covarianceHelper.setProcessScaleForBody(b, qScale);
         filter.setPriorScaleForBody(b, priorScale);

         // Log every gate transition for a link (adaptation ON = ACTIVE, OFF = pinned/frozen). Only on change, so no
         // per-tick spam. Reports the link, the state change, and the covariances now in effect: the process-noise (Q)
         // scale and Tikhonov prior scale the gate just applied to this body, plus the side's arm measurement (R) cov.
         if (state != previousState)
         {
            String linkMeasurementCovariance = side != null ? String.format("%.3e", covarianceHelper.getArmMeasurementCovariance(side)) : "n/a";
            LogTools.info(String.format("Inertial adaptation gate: %s  %s -> %s  (adaptation %s)  |  Q scale = %.3e  prior scale = %.3e  arm measurement cov (R) = %s",
                                        covarianceHelper.getEstimatedBodyName(b),
                                        previousState,
                                        state,
                                        state == AdaptationState.ACTIVE ? "ON" : "OFF",
                                        qScale,
                                        priorScale,
                                        linkMeasurementCovariance));
         }
      }
   }

   private void updateWholeSystemTorques()
   {
      modelHandler.extractJointsState(RobotModelTask.CONTROLLER, JointStateType.EFFORT, wholeSystemTorques);
   }

   private void updateContactJacobians()
   {
      for (RobotSide side : RobotSide.values)
      {
         compactContactJacobians.get(side).compute();
         jointIndexHandler.compactBlockToFullBlock(legJoints.get(side), compactContactJacobians.get(side).getJacobianMatrix(), fullContactJacobians.get(side));
      }
   }

   private void updateContactWrenches()
   {
      for (RobotSide side : RobotSide.values)
         footSwitches.get(side).getMeasuredWrench().get(contactWrenches.get(side));
   }

   /**
    * Update the nub contact Jacobians and the internal (squeeze) wrench to subtract. Stage A (KNOWN): the squeeze
    * magnitude is prescribed and the grasp line is taken from the two nub-frame origins. Stage B (JACOBIAN) is
    * added later. The packed {@code handContactWrenches} are pure point-contact forces in each nub frame.
    */
   private void updateNubContacts()
   {
      for (RobotSide side : RobotSide.values)
      {
         compactNubJacobians.get(side).compute();
         jointIndexHandler.compactBlockToFullBlock(armJoints.get(side), compactNubJacobians.get(side).getJacobianMatrix(), fullNubJacobians.get(side));
      }
      leftNubPosition.setToZero(nubFrames.get(RobotSide.LEFT));
      rightNubPosition.setToZero(nubFrames.get(RobotSide.RIGHT));
      graspCalculator.computeFromKnownSqueeze(leftNubPosition, rightNubPosition, knownGraspSqueeze, handContactWrenches);
      graspSqueezeApplied.set(graspCalculator.getSqueeze());
      graspNubDistance.set(graspCalculator.getDistance());
   }

   /**
    * [TMECH] See {@link #contactFromLegTorques}: per foot, solve {@code J_leg^T w = tau_nom,leg - tau_leg} with the 6x6 leg block of
    * the contact Jacobian, the nominal inverse dynamics of this tick (already at the aligned state) and the measured leg torques.
    */
   private void computeContactWrenchesFromLegRows()
   {
      DMatrixRMaj tauNominal = inverseDynamicsCalculator.getJointTauMatrix();
      for (RobotSide side : RobotSide.values)
      {
         int[] idx = legDofIndices.get(side);
         DMatrixRMaj jacobian = fullContactJacobians.get(side);
         for (int r = 0; r < Wrench.SIZE; r++)
         {
            for (int c = 0; c < Wrench.SIZE; c++)
               legJacobianTranspose.set(c, r, jacobian.get(r, idx[c]));
            legTorqueGap.set(r, 0, tauNominal.get(idx[r], 0) - wholeSystemTorques.get(idx[r], 0));
         }
         if (legSolver.setA(legJacobianTranspose))
            legSolver.solve(legTorqueGap, contactWrenches.get(side));
      }
   }

   /** [TMECH] Replace this tick's raw torques and foot wrenches by their aligned versions; see {@link InertialMeasurementAligner}. */
   private void alignMeasurement()
   {
      modelHandler.extractJointsState(RobotModelTask.CONTROLLER, JointStateType.CONFIGURATION, alignConfiguration);
      modelHandler.extractJointsState(RobotModelTask.CONTROLLER, JointStateType.VELOCITY, alignVelocity);
      measurementAligner.update(alignConfiguration, alignVelocity, wholeSystemTorques, contactWrenches);
      wholeSystemTorques.set(measurementAligner.getEffort());
      for (RobotSide side : RobotSide.values)
         contactWrenches.get(side).set(measurementAligner.getWrench(side));
   }

   private void updateRegressorAndInverseDynamicsModels()
   {
      if (measurementAligner != null)
      {
         for (RobotModelTask task : new RobotModelTask[] {RobotModelTask.REGRESSOR, RobotModelTask.INVERSE_DYNAMICS})
         {
            modelHandler.insertJointsState(task, JointStateType.CONFIGURATION, measurementAligner.getConfiguration());
            modelHandler.insertJointsState(task, JointStateType.VELOCITY, measurementAligner.getVelocity());
            modelHandler.insertJointsState(task, JointStateType.ACCELERATION, measurementAligner.getAcceleration());
            modelHandler.getRobotModel(task).updateFrames();
         }
         return;
      }

      modelHandler.copyJointsState(RobotModelTask.CONTROLLER, RobotModelTask.REGRESSOR, JointStateType.CONFIGURATION);
      modelHandler.copyJointsState(RobotModelTask.CONTROLLER, RobotModelTask.REGRESSOR, JointStateType.VELOCITY);
      modelHandler.copyJointsState(RobotModelTask.CONTROLLER, RobotModelTask.INVERSE_DYNAMICS, JointStateType.CONFIGURATION);
      modelHandler.copyJointsState(RobotModelTask.CONTROLLER, RobotModelTask.INVERSE_DYNAMICS, JointStateType.VELOCITY);

      // Update joint accelerations by processing joint velocities
      modelHandler.extractJointsState(RobotModelTask.CONTROLLER, JointStateType.VELOCITY, jointVelocitiesContainer);
      for (int i = 0; i < jointAccelerations.length; ++i)
      {
         jointAccelerations[i].update(jointVelocitiesContainer.get(i));
         // Reuse the joint velocities container to store the joint accelerations
         jointVelocitiesContainer.set(i ,0, jointAccelerations[i].getValue());
      }
      modelHandler.insertJointsState(RobotModelTask.REGRESSOR, JointStateType.ACCELERATION, jointVelocitiesContainer);
      modelHandler.insertJointsState(RobotModelTask.INVERSE_DYNAMICS, JointStateType.ACCELERATION, jointVelocitiesContainer);

      modelHandler.getRobotModel(RobotModelTask.REGRESSOR).updateFrames();
      modelHandler.getRobotModel(RobotModelTask.INVERSE_DYNAMICS).updateFrames();
   }

   private void updateControllerRobotModel()
   {
      baselineCalculator.calculateRateLimitedParameterDeltas(modelHandler.getBodyArray(RobotModelTask.ESTIMATE));
      baselineCalculator.addRateLimitedParameterDeltas(modelHandler.getBodyArray(RobotModelTask.CONTROLLER), passThroughGain.getValue());
      hasWrittenToControllerRobotModel = true;
   }

   private void zeroInverseDynamicsParameters(Set<JointTorqueRegressorCalculator.SpatialInertiaBasisOption>[] basisSets)
   {
      RigidBodyBasics[] bodies = modelHandler.getBodyArray(RobotModelTask.INVERSE_DYNAMICS);
      for (int i = 0; i < basisSets.length; ++i)
      {
         if (basisSets[i].isEmpty())
            continue;

         for (JointTorqueRegressorCalculator.SpatialInertiaBasisOption option : basisSets[i])
            RigidBodyInertialParametersTools.zeroInertialParameter(bodies[i], option);
      }
   }

   private void packRegressorFromBlocks(DMatrixRMaj[] regressorBlocks, Set<JointTorqueRegressorCalculator.SpatialInertiaBasisOption>[] basisSets, DMatrixRMaj regressorToPack)
   {
      int regressorBlockIndex = 0;
      int regressorToPackColumnIndex = 0;
      for (Set<JointTorqueRegressorCalculator.SpatialInertiaBasisOption> basisSet : basisSets)
      {
         if (basisSet.isEmpty())
            continue;

         for (int i = 0; i < JointTorqueRegressorCalculator.SpatialInertiaBasisOption.values.length; ++i)
         {
            if (basisSet.contains(JointTorqueRegressorCalculator.SpatialInertiaBasisOption.values[i]))
            {
               MatrixMissingTools.setMatrixColumn(regressorToPack, regressorToPackColumnIndex, regressorBlocks[regressorBlockIndex], i);
               regressorToPackColumnIndex++;
            }
         }
         regressorBlockIndex++;
      }
   }

   /**
    * We can only check for physical consistency online, and not *full* physical consistency as the latter requires an expensive eigendecomposition to find the
    * principal moments of inertia.
    */
   private void checkPhysicalConsistency()
   {
      areParametersPhysicallyConsistent.set(true);
      for (RigidBodyBasics estimateModelBody : modelHandler.getBodyArray(RobotModelTask.ESTIMATE))
      {
         if (!RigidBodyInertialParametersTools.isPhysicallyConsistent(estimateModelBody.getInertia()))
         {
            if (physicalConsistencyWarningCount < MAX_PHYSICAL_CONSISTENCY_WARNINGS)
            {
               physicalConsistencyWarningCount++;
               LogTools.warn("Inertial parameter estimate for " + estimateModelBody.getName() + " is not physically consistent"
                             + (physicalConsistencyWarningCount == MAX_PHYSICAL_CONSISTENCY_WARNINGS ? " (suppressing further warnings)" : ""));
            }
            areParametersPhysicallyConsistent.set(false);
            break;
         }
      }
   }

   private void updateVisuals()
   {
      RigidBodyReadOnly[] controllerModelBodies = modelHandler.getBodyArray(RobotModelTask.CONTROLLER);
      SpatialInertiaReadOnly[] nominalSpatialInertias = baselineCalculator.getURDFSpatialInertias();
      for (int i = 0; i < controllerModelBodies.length; i++)
      {
         RigidBodyReadOnly controllerBody = controllerModelBodies[i];
         SpatialInertiaReadOnly nominalForBody = nominalSpatialInertias[i];

         double scale = EuclidCoreTools.clamp(controllerBody.getInertia().getMass() / nominalForBody.getMass() / 2.0, 0.0, 1.0);

         if (controllerBody.getInertia() != null)
            yoInertiaEllipsoids.get(i).update(scale);
      }
   }

   @Override
   public YoGraphicDefinition getSCS2YoGraphics()
   {
      YoGraphicGroupDefinition group = new YoGraphicGroupDefinition(getClass().getSimpleName());
      group.addChild(ellipsoidGraphicGroup);
      return group;
   }
}
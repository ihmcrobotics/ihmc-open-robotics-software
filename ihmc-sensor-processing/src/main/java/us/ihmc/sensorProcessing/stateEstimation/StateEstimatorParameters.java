package us.ihmc.sensorProcessing.stateEstimation;

import java.util.Collections;
import java.util.List;

import us.ihmc.robotics.robotSide.SideDependentList;
import us.ihmc.robotics.sensors.FootSwitchFactory;
import us.ihmc.commons.UnitConversions;

public abstract class StateEstimatorParameters implements SensorProcessingConfiguration
{
   public static final double ROBOT_CONFIGURATION_DATA_PUBLISH_DT = UnitConversions.hertzToSeconds(50.0);

   @Override
   public abstract double getEstimatorDT();

   public abstract boolean trustCoPAsNonSlippingContactPoint();

   public boolean useControllerDesiredCenterOfPressure()
   {
      return false;
   }

   public List<IMUBasedJointStateEstimatorParameters> getIMUBasedJointStateEstimatorParameters()
   {
      return Collections.emptyList();
   }

   /**
    * Which joint-level pre-filter implementation the estimator should construct.
    * {@code ALPHA_COMPLEMENTARY} is the historical behavior (per-IMU-pair complementary joint fusion
    * plus alpha-filtered IMU bias rejection); {@code JOINT_KF} selects the joint-level Kalman filter;
    * {@code NONE} is an explicit pass-through (raw sensor values, zero biases) — the pre-seam
    * behavior of the invariant pipeline, useful as a control condition. Note that on the DRC
    * (kinematics-based) pipeline, {@code NONE} disables IMU-pair joint fusion AND IMU bias
    * compensation, which is NOT that pipeline's historical behavior.
    */
   public enum JointLevelEstimatorType
   {
      NONE, ALPHA_COMPLEMENTARY, JOINT_KF
   }

   /**
    * Selected once at construction time; the default preserves the historical behavior for all robots.
    *
    * <p>Keep this {@code ALPHA_COMPLEMENTARY}. {@code JOINT_KF} is an opt-in, and every user of it says so
    * explicitly at its own construction site. Making it the default here silently re-pointed every robot's
    * joint-level estimator, and on any target that does not eagerly build IMU-pair parameters it produces a
    * filter with an empty pair list — which either builds as a zero-dimension filter that estimates nothing
    * and never complains, or fails outright resolving a base IMU from an empty tree.</p>
    */
   public JointLevelEstimatorType getJointLevelEstimatorType()
   {
      return JointLevelEstimatorType.ALPHA_COMPLEMENTARY;
   }

   public boolean requestWristForceSensorCalibrationAtStart()
   {
      return false;
   }

   public SideDependentList<String> getWristForceSensorNames()
   {
      return null;
   }

   public abstract boolean requestFootForceSensorCalibrationAtStart();

   public boolean requestFrozenModeAtStart()
   {
      return false;
   }

   public abstract SideDependentList<String> getFootForceSensorNames();

   // Parameters related to the kinematics based state estimator
   public abstract double getKinematicsPelvisPositionFilterFreqInHertz();

   public abstract double getCoPFilterFreqInHertz();

   /**
    * Used to enable/disabled the IMUYawDriftEstimator
    */
   public boolean enableIMUYawDriftCompensation()
   {
      return false;
   }

   /**
    * When the IMU yaw drift cannot be estimated, the estimated rate of the yaw drift can be used to
    * partially compensate for the drift. Works well when the yaw drift is linear. When false, the yaw
    * drift will only be compensated whn the robot is standing.
    */
   public boolean integrateEstimatedIMUYawDriftRate()
   {
      return false;
   }

   /**
    * The estimation of the yaw drift uses the position of the feet that are loaded and static. This is
    * the delay from the moment a foot becomes loaded and the moment it is used in the estimation.
    */
   public double getIMUYawDriftEstimatorDelayBeforeTrustingFoot()
   {
      return 0.5;
   }

   /**
    * The estimation of the yaw drift uses the position of the feet that are loaded and static. This
    * the maximum value for the linear velocity magnitude for each foot. The estimation will start when
    * all feet are loaded and static.
    */
   public double getIMUYawDriftFootLinearVelocityThreshold()
   {
      return 0.04;
   }

   /**
    * Filter break frequency for the estimation of the yaw drift.
    */
   public double getIMUYawDriftFilterFreqInHertz()
   {
      return 0.8;
   }

   /**
    * Filter break frequency for the estimation of the yaw rate drift.
    */
   public double getIMUYawDriftRateFilterFreqInHertz()
   {
      return 1.5e-3;
   }

   /**
    * Per-joint encoder position measurement-noise standard deviation (rad), by joint name, consumed by the
    * {@code JOINT_KF} joint-level pre-filter for its direct encoder q update's measurement covariance.
    * Return {@code Double.NaN} (the default) to use the filter's built-in scalar fallback for that joint.
    */
   public double getEncoderPositionMeasurementStandardDeviation(String jointName)
   {
      return Double.NaN;
   }

   /**
    * Per-joint encoder velocity measurement-noise standard deviation (rad/s), by joint name. Consumed by the
    * {@code JOINT_KF} pre-filter's stance anchor for base->foot chain joints that are NOT filter states (their
    * measured velocity enters the anchor as a known input, so its noise is propagated into the anchor's
    * measurement covariance). Return {@code Double.NaN} (the default) to use the filter's built-in fallback.
    */
   public double getEncoderVelocityMeasurementStandardDeviation(String jointName)
   {
      return Double.NaN;
   }

   /**
    * Whether the {@code JOINT_KF} pre-filter should consume the sensed joint velocity as a direct measurement
    * of its q̇ states (in addition to the pair-gyro and stance-anchor observations). Enable only when the
    * velocity signal's low-pass corner is known — see
    * {@link #getJointVelocityMeasurementBreakFrequency(String)} — or verified to sit far above the motion band.
    */
   public boolean useDirectJointVelocityMeasurementInJointKF()
   {
      return false;
   }

   /**
    * Effective first-order break frequency (Hz) of the low-pass cascade the sensed joint velocity passed
    * through before reaching the estimator (e.g. drive-firmware LPF then the sensor-processing alpha filter;
    * corners compose as {@code 1/f_eff = sum of 1/f_stage}). The {@code JOINT_KF} direct-velocity channel uses
    * it to inflate that joint's measurement covariance by the instantaneous lag error. Return {@code NaN} (the
    * default) to treat the measurement as instantaneous — correct when there is no filtering (sim) and honest
    * on hardware only when the corner sits far above the motion band.
    */
   public double getJointVelocityMeasurementBreakFrequency(String jointName)
   {
      return Double.NaN;
   }

   public abstract boolean enableIMUBiasCompensation();

   public abstract double getIMUBiasFilterFreqInHertz();

   public abstract double getIMUBiasVelocityThreshold();

   public abstract boolean useAccelerometerForEstimation();

   public abstract boolean cancelGravityFromAccelerationMeasurement();

   public abstract double getPelvisPositionFusingFrequency();

   /** The smaller the value, the more it trusts the IMU **/
   public abstract double getPelvisLinearVelocityFusingFrequency();

   /**
    * The new fusing filter continuously estimates the bias from the accelerometer when integrating
    * into pelvis linear velocity and then position.
    */
   public boolean usePelvisLinearStateNewFusingFilter()
   {
      return false;
   }

   /**
    * Parameter for the new pelvis linear state fusing filter.
    * 
    * @return proportional gain to correct the integrated linear velocity using the information from
    *         the kinematics. A lower value means less correction, thus trusting more the IMU.
    */
   public double getPelvisPositionNewFusingFilterKp()
   {
      return 0.05;
   }

   /**
    * Parameter for the new pelvis linear state fusing filter.
    * 
    * @return integral gain used to estimate the linear velocity bias. A lower value means a slower
    *         update of the bias.
    */
   public double getPelvisPositionNewFusingFilterKi()
   {
      return 1.0e-4;
   }

   /**
    * Parameter for the new pelvis linear state fusing filter.
    * 
    * @return proportional gain to correct the integrated linear acceleration using the information
    *         from the kinematics. A lower value means less correction, thus trusting more the IMU.
    */
   public double getPelvisLinearVelocityNewFusingFilterKp()
   {
      return 0.025;
   }

   /**
    * Parameter for the new pelvis linear state fusing filter.
    * 
    * @return integral gain used to estimate the linear acceleration bias. A lower value means a slower
    *         update of the bias.
    */
   public double getPelvisLinearVelocityNewFusingFilterKi()
   {
      return 1.0e-4;
   }

   public MomentumEstimatorMode getMomentumEstimatorMode()
   {
      return MomentumEstimatorMode.NONE;
   }

   /**
    * Parameter for whether the CoM position adjustment in the {@link MomentumEstimatorMode#DISTRIBUTED_IMUS} module is used
    */
   public boolean enableCoMPositionAdjustment()
   {
      return false;
   }

   /**
    * Parameter for whether the CoM velocity adjustment in the {@link MomentumEstimatorMode#DISTRIBUTED_IMUS} module is used
    */
   public boolean enableCoMVelocityAdjustment()
   {
      return false;
   }

   /**
    * Whether the momentum (center-of-mass) estimator's variables are part of the logged registry tree. The
    * estimator runs either way; this only decides whether its registry and graphics are published. Default true.
    */
   public boolean logMomentumEstimator()
   {
      return true;
   }

   public String[] getIMUsToUseInMomentumEstimator()
   {
      return null;
   }

   /** The smaller the value, the more it trusts the IMU **/
   public abstract double getCenterOfMassVelocityFusingFrequency();

   public abstract double getDelayTimeForTrustingFoot();

   public abstract double getForceInPercentOfWeightThresholdToTrustFoot();

   public double getForceInPercentOfWeightThresholdToNotTrustFoot()
   {
      return getForceInPercentOfWeightThresholdToTrustFoot();
   }

   public double getAngularVelocityToNotTrustFoot()
   {
      return Double.POSITIVE_INFINITY;
   }

   public abstract double getPelvisLinearVelocityAlphaNewTwist();

   public boolean createFootWrenchSensorDriftEstimator()
   {
      return false;
   }

   public abstract FootSwitchFactory getFootSwitchFactory();

   public SideDependentList<FootSwitchFactory> getFootSwitchFactories()
   {
      FootSwitchFactory footSwitchFactory = getFootSwitchFactory();
      return new SideDependentList<>(footSwitchFactory, footSwitchFactory);
   }

   public abstract boolean getPelvisLinearStateUpdaterTrustImuWhenNoFeetAreInContact();

   /**
    * Time, in seconds, with no trusted foot after which the pelvis linear velocity starts decaying toward zero. This keeps
    * IMU drift from making planted feet look like they are moving, which velocity-gated foot switches would never
    * recover from.
    *
    * @return the time limit, or {@link Double#POSITIVE_INFINITY} to never decay.
    */
   public double getPelvisLinearStateUpdaterMaxTimeWithNoTrustedFeet()
   {
      return Double.POSITIVE_INFINITY;
   }

   /**
    * Time constant, in seconds, of the velocity decay that starts after
    * {@link #getPelvisLinearStateUpdaterMaxTimeWithNoTrustedFeet()}. An accelerometer bias {@code b} then builds up at most
    * about {@code b * timeConstant} of velocity error.
    *
    * @return the time constant, or 0 to zero the velocity at once.
    */
   public double getPelvisLinearStateUpdaterVelocityDecayTimeConstantWithNoTrustedFeet()
   {
      return 0.1;
   }

   public abstract boolean useGroundReactionForcesToComputeCenterOfMassVelocity();

   public boolean correctTrustedFeetPositions()
   {
      return false;
   }

   public enum MomentumEstimatorMode
   {
      /** Default mode: the state estimator does not instantiate a momentum estimator, the controller will have to compute it using kinematics data. */
      NONE,
      /** Old implementation from Georg and Jerry: estimates the CoM acceleration from F/T sensors and uses that to refines the momentum estimate. */
      SIMPLE,
      /** Effective when the robot has many IMUs and the kinematics is not trusted (unsensed backlash or elasticity). Exploit as much as possible measurements from IMUs to refine every rigid-body state. */
      DISTRIBUTED_IMUS,
      /** Similar to the {@link #SIMPLE} estimator, version from the paper: "Humanoid Momentum Estimation Using Sensed Contact Wrenches". */
      WRENCH_BASED
   }
}

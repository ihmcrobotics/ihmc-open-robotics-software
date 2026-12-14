package us.ihmc.commonWalkingControlModules.parameterEstimation;

import org.ejml.data.DMatrix;
import org.ejml.data.DMatrixRMaj;
import us.ihmc.robotics.robotSide.SideDependentList;

/**
 * Any inertial estimator intended for online use inside {@link InertialParameterManager} should implement this interface.
 */
public interface OnlineInertialEstimator
{
   DMatrix calculateEstimate(DMatrix observation);

   /**
    * Re-seeds the estimator to the nominal model and the covariance it was constructed with, discarding everything
    * it has learned. Intended as a recovery action if the estimator diverges.
    */
   void reset();

   /**
    * Hold the parameters where they are: the estimator still computes its measurement residual, but does not
    * update its state or covariance. Used to observe the residual at a KNOWN parameter value so that an additive
    * measurement bias can be identified -- see {@code tareProcess} in {@link InertialParameterManager}.
    */
   void setParametersHeld(boolean parametersHeld);

   boolean isParametersHeld();

   /**
    * Runtime multiplier on estimated body {@code bodyIndex}'s Tikhonov prior variances (generalized estimators only):
    * {@code < 1} pins that body's estimate to nominal, {@code > 1} removes the pull. Used by the per-limb
    * operator-intent adaptation gate. Default no-op for estimators without a nominal prior.
    */
   default void setPriorScaleForBody(int bodyIndex, double scale) { }

   /**
    * Fraction in [0, 1] of each tick's change that estimated body {@code bodyIndex} takes: 1 is the normal estimator, 0 freezes the body where it is,
    * in between it follows proportionally slower. Acts at once, on everything that moves the estimate (measurement update and prior), and the covariance
    * evolves as if it were 1, so that going back to 1 gives the normal gain at once.
    *
    * @return whether this estimator supports it.
    */
   default boolean setUpdateScaleForBody(int bodyIndex, double scale)
   {
      return false;
   }

   /**
    * Transient-test hook: moves every estimated body to a setpoint derived from its CURRENT estimate -- mass scaled by
    * {@code massScale}, CoM shifted by ({@code comShiftX}, {@code comShiftY}, {@code comShiftZ}) in the body frame, and
    * the rotational inertia about the CoM scaled by {@code massScale} -- and scales the covariance by
    * {@code covarianceScale}. Default no-op for estimators that do not support it.
    */
   default void applySetpoint(double massScale, double comShiftX, double comShiftY, double comShiftZ, double covarianceScale) { }

   /**
    * [TMECH] Transient-test hook: sets estimated body {@code bodyIndex} to the ABSOLUTE rigid body {@code pi} (Pi basis,
    * 10 x 1: m, m c, rotational inertia about the body origin Ixx Ixy Ixz Iyy Iyz Izz) and, if {@code resetCovariance},
    * re-initializes the covariance to the one the filter was constructed with. Unlike {@link #applySetpoint} it does not
    * depend on the current estimate, so the same body can be imposed on every estimator. Default no-op.
    */
   default void setBodyState(int bodyIndex, DMatrix pi, boolean resetCovariance) { }

   /** Packs the covariance of the estimate, to put it back later with {@link #setCovariance}. */
   void packCovariance(DMatrixRMaj covarianceToPack);

   /** Sets the covariance of the estimate to one packed earlier with {@link #packCovariance}. */
   void setCovariance(DMatrixRMaj covariance);

   /** The current estimate, in the Pi basis. */
   DMatrix getState();

   DMatrix getMeasurementResidual();

   void setRegressor(DMatrix regressor);

   void setTorqueFromNominal(DMatrix torqueFromNominal);

   void setTorqueFromBias(DMatrix torqueFromBias);

   void setContactJacobians(SideDependentList<DMatrixRMaj> jacobians);

   void setContactWrenches(SideDependentList<DMatrixRMaj> wrenches);

   /** Hand/nub contact Jacobians for grasp rejection (a second contact channel). See {@link #setHandContactWrenches}. */
   void setHandContactJacobians(SideDependentList<DMatrixRMaj> jacobians);

   /**
    * Hand/nub contact wrenches for grasp rejection: only the INTERNAL (squeeze / grasp-map null-space) component
    * of the two-nub grasp wrench, expressed in the same frame as the hand contact Jacobians. Subtracted from the
    * measurement exactly like the foot contacts so the squeeze is not attributed to the forearm inertial parameters.
    */
   void setHandContactWrenches(SideDependentList<DMatrixRMaj> wrenches);

   void setProcessCovariance(DMatrix processCovariance);

   void setMeasurementCovariance(DMatrix measurementCovariance);

   double getNormalizedInnovation();

   void setNormalizedInnovationThreshold(double threshold);
}

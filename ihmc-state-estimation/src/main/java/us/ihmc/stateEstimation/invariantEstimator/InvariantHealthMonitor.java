package us.ihmc.stateEstimation.invariantEstimator;

import us.ihmc.euclid.matrix.interfaces.RotationMatrixReadOnly;
import us.ihmc.euclid.tuple3D.Vector3D;
import us.ihmc.euclid.tuple3D.interfaces.Vector3DReadOnly;
import us.ihmc.log.LogTools;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoEnum;
import us.ihmc.yoVariables.variable.YoInteger;

/**
 * Decides, every tick, whether the invariant filter's estimate can still be trusted, and latches the first reason it
 * cannot. It only judges: what to do about it (re-initialize, or hand the robot to a backup estimator) is up to the
 * owner, {@link InvariantMainStateEstimator} or a fallback wrapper.
 * <p>
 * Criteria, each switchable and with its own threshold (all YoVariables, prefix {@code invariantHealth}):
 * <ul>
 * <li><b>NON_FINITE</b>: NaN/Inf in the rotation, velocity or covariance. Immediate.</li>
 * <li><b>SPEED</b>: base speed above {@code invariantHealthMaxSpeed} (default 5 m/s, far above any gait or fall).
 * Immediate.</li>
 * <li><b>TILT_VS_IMU</b>: the filter's gravity direction in the body disagrees with the IMU's own attitude estimate
 * by more than {@code invariantHealthTiltVsImuThreshold} (deg) for {@code invariantHealthTiltVsImuDuration} (s). The
 * IMU's orientation is an estimate too, with its own transients, hence the conservative defaults (8 deg for 1 s; on
 * Alex002 RL walking the two differ by 0.4-0.5 deg median).</li>
 * <li><b>TILT_VS_REFERENCE</b>, <b>VELOCITY_VS_REFERENCE</b>: disagreement with a reference estimator (the DRC
 * estimator when a fallback wrapper runs it), in the body frame so a world-yaw offset between the two does not count.
 * Defaults 8 deg / 0.75 m/s, each for 0.5 s.</li>
 * <li><b>CONSISTENCY</b>: the rolling kinematic-velocity ANIS per DoF above {@code invariantHealthAnisThreshold}
 * (default 20; walking reads 0.01-0.6) for {@code invariantHealthAnisDuration} (default 1 s).</li>
 * </ul>
 * The trip is latched (reason, count, time) until {@link #reset()}.
 */
public class InvariantHealthMonitor
{
   public enum Reason
   {
      NONE, NON_FINITE, SPEED, TILT_VS_IMU, TILT_VS_REFERENCE, VELOCITY_VS_REFERENCE, CONSISTENCY
   }

   private final YoBoolean enabled;
   private final YoBoolean tripped;
   private final YoEnum<Reason> reason;
   private final YoInteger tripCount;
   private final YoDouble tripTime;

   private final YoDouble maxSpeed;
   private final YoBoolean checkTiltVsImu;
   private final YoDouble tiltVsImuThreshold;
   private final YoDouble tiltVsImuDuration;
   private final YoBoolean checkReference;
   private final YoDouble tiltVsReferenceThreshold;
   private final YoDouble velocityVsReferenceThreshold;
   private final YoDouble referenceDuration;
   private final YoBoolean checkConsistency;
   private final YoDouble anisThreshold;
   private final YoDouble anisDuration;

   private final YoDouble tiltVsImu;
   private final YoDouble tiltVsReference;
   private final YoDouble velocityVsReference;
   private final YoDouble tiltVsImuTimer;
   private final YoDouble tiltVsReferenceTimer;
   private final YoDouble velocityVsReferenceTimer;
   private final YoDouble anisTimer;

   private final Vector3D gravityInBody = new Vector3D();
   private final Vector3D referenceGravityInBody = new Vector3D();
   private final Vector3D velocityInBody = new Vector3D();
   private final Vector3D referenceVelocityInBody = new Vector3D();
   private double time = 0.0;

   public InvariantHealthMonitor(YoRegistry parentRegistry)
   {
      YoRegistry registry = new YoRegistry(getClass().getSimpleName());
      enabled = new YoBoolean("invariantHealthEnabled", registry);
      tripped = new YoBoolean("invariantHealthTripped", registry);
      reason = new YoEnum<>("invariantHealthReason", registry, Reason.class);
      tripCount = new YoInteger("invariantHealthTripCount", registry);
      tripTime = new YoDouble("invariantHealthTripTime", registry);

      maxSpeed = new YoDouble("invariantHealthMaxSpeed", registry);
      checkTiltVsImu = new YoBoolean("invariantHealthCheckTiltVsImu", registry);
      tiltVsImuThreshold = new YoDouble("invariantHealthTiltVsImuThreshold", registry);
      tiltVsImuDuration = new YoDouble("invariantHealthTiltVsImuDuration", registry);
      checkReference = new YoBoolean("invariantHealthCheckReference", registry);
      tiltVsReferenceThreshold = new YoDouble("invariantHealthTiltVsReferenceThreshold", registry);
      velocityVsReferenceThreshold = new YoDouble("invariantHealthVelocityVsReferenceThreshold", registry);
      referenceDuration = new YoDouble("invariantHealthReferenceDuration", registry);
      checkConsistency = new YoBoolean("invariantHealthCheckConsistency", registry);
      anisThreshold = new YoDouble("invariantHealthAnisThreshold", registry);
      anisDuration = new YoDouble("invariantHealthAnisDuration", registry);

      tiltVsImu = new YoDouble("invariantHealthTiltVsImu", registry);
      tiltVsReference = new YoDouble("invariantHealthTiltVsReference", registry);
      velocityVsReference = new YoDouble("invariantHealthVelocityVsReference", registry);
      tiltVsImuTimer = new YoDouble("invariantHealthTiltVsImuTimer", registry);
      tiltVsReferenceTimer = new YoDouble("invariantHealthTiltVsReferenceTimer", registry);
      velocityVsReferenceTimer = new YoDouble("invariantHealthVelocityVsReferenceTimer", registry);
      anisTimer = new YoDouble("invariantHealthAnisTimer", registry);

      enabled.set(true);
      maxSpeed.set(5.0);
      checkTiltVsImu.set(true);
      tiltVsImuThreshold.set(8.0);
      tiltVsImuDuration.set(1.0);
      checkReference.set(true);
      tiltVsReferenceThreshold.set(8.0);
      velocityVsReferenceThreshold.set(0.75);
      referenceDuration.set(0.5);
      checkConsistency.set(true);
      anisThreshold.set(20.0);
      anisDuration.set(1.0);
      reason.set(Reason.NONE);
      tiltVsImu.setToNaN();
      tiltVsReference.setToNaN();
      velocityVsReference.setToNaN();

      parentRegistry.addChild(registry);
   }

   /**
    * One tick.
    *
    * @param rotation           the filter's base orientation (world from body).
    * @param velocityWorld      the filter's base velocity in world.
    * @param covarianceFinite   whether every covariance entry is finite.
    * @param imuGravityInBody   gravity direction in the body from the IMU's own attitude, or null / NaN if none.
    * @param referenceRotation  a reference estimator's orientation, or null if none this tick.
    * @param referenceVelocity  that reference's base velocity in ITS world, or null.
    * @param kinematicVelocityAnisPerDof the rolling kinematic-velocity ANIS per DoF (NaN when not available).
    * @param dt                 tick period (s).
    * @return true on the tick the monitor trips (not on later ticks while latched).
    */
   public boolean update(RotationMatrixReadOnly rotation,
                         Vector3DReadOnly velocityWorld,
                         boolean covarianceFinite,
                         Vector3DReadOnly imuGravityInBody,
                         RotationMatrixReadOnly referenceRotation,
                         Vector3DReadOnly referenceVelocity,
                         double kinematicVelocityAnisPerDof,
                         double dt)
   {
      return update(rotation, velocityWorld, covarianceFinite, imuGravityInBody, referenceRotation, referenceVelocity, kinematicVelocityAnisPerDof, true,
                    dt);
   }

   /**
    * @param supported whether the robot stands on its feet this tick. While it does not (hanging, limp, the estimator's
    *                  hold), only NON_FINITE and SPEED are judged: the attitude, reference and consistency checks compare
    *                  estimates that are allowed to disagree there (Alex002 12/01: about 11 deg against the IMU's own
    *                  attitude in DO_NOTHING and FREEZE after every walk, never while walking), and their timers restart.
    */
   public boolean update(RotationMatrixReadOnly rotation,
                         Vector3DReadOnly velocityWorld,
                         boolean covarianceFinite,
                         Vector3DReadOnly imuGravityInBody,
                         RotationMatrixReadOnly referenceRotation,
                         Vector3DReadOnly referenceVelocity,
                         double kinematicVelocityAnisPerDof,
                         boolean supported,
                         double dt)
   {
      time += dt;
      if (!enabled.getValue())
         return false;
      if (!supported)
      {
         imuGravityInBody = null;
         referenceRotation = null;
         referenceVelocity = null;
         kinematicVelocityAnisPerDof = Double.NaN;
      }

      Reason now = Reason.NONE;
      if (!covarianceFinite || rotation.containsNaN() || velocityWorld.containsNaN() || !Double.isFinite(velocityWorld.norm()))
         now = Reason.NON_FINITE;
      else if (velocityWorld.norm() > maxSpeed.getValue())
         now = Reason.SPEED;

      if (now == Reason.NONE)
      {
         gravityInBody.set(0.0, 0.0, 1.0);
         rotation.inverseTransform(gravityInBody);

         if (imuGravityInBody != null && !imuGravityInBody.containsNaN() && imuGravityInBody.norm() > 0.5)
            tiltVsImu.set(angleDegrees(gravityInBody, imuGravityInBody));
         else
            tiltVsImu.setToNaN();
         if (timer(checkTiltVsImu.getValue() && tiltVsImu.getValue() > tiltVsImuThreshold.getValue(), tiltVsImuTimer, dt) > tiltVsImuDuration.getValue())
            now = Reason.TILT_VS_IMU;

         if (referenceRotation != null && referenceVelocity != null && !referenceRotation.containsNaN() && !referenceVelocity.containsNaN())
         {
            referenceGravityInBody.set(0.0, 0.0, 1.0);
            referenceRotation.inverseTransform(referenceGravityInBody);
            tiltVsReference.set(angleDegrees(gravityInBody, referenceGravityInBody));
            rotation.inverseTransform(velocityWorld, velocityInBody);
            referenceRotation.inverseTransform(referenceVelocity, referenceVelocityInBody);
            velocityVsReference.set(velocityInBody.differenceNorm(referenceVelocityInBody));
         }
         else
         {
            tiltVsReference.setToNaN();
            velocityVsReference.setToNaN();
         }
         boolean reference = checkReference.getValue();
         if (timer(reference && tiltVsReference.getValue() > tiltVsReferenceThreshold.getValue(), tiltVsReferenceTimer, dt) > referenceDuration.getValue())
            now = Reason.TILT_VS_REFERENCE;
         if (timer(reference && velocityVsReference.getValue() > velocityVsReferenceThreshold.getValue(), velocityVsReferenceTimer, dt)
             > referenceDuration.getValue())
            now = Reason.VELOCITY_VS_REFERENCE;

         if (timer(checkConsistency.getValue() && kinematicVelocityAnisPerDof > anisThreshold.getValue(), anisTimer, dt) > anisDuration.getValue())
            now = Reason.CONSISTENCY;
      }

      if (now == Reason.NONE || tripped.getValue())
         return false;
      tripped.set(true);
      reason.set(now);
      tripCount.increment();
      tripTime.set(time);
      LogTools.warn("Invariant estimator health check tripped: " + now + " (trip " + tripCount.getValue() + ")");
      return true;
   }

   private static double timer(boolean condition, YoDouble timer, double dt)
   {
      timer.set(condition ? timer.getValue() + dt : 0.0);
      return timer.getValue();
   }

   private static double angleDegrees(Vector3DReadOnly a, Vector3DReadOnly b)
   {
      double cos = a.dot(b) / (a.norm() * b.norm());
      return Math.toDegrees(Math.acos(Math.max(-1.0, Math.min(1.0, cos))));
   }

   /** Clears the latch and the timers (after a re-initialization, or when an operator hands the robot back). */
   public void reset()
   {
      tripped.set(false);
      reason.set(Reason.NONE);
      tiltVsImuTimer.set(0.0);
      tiltVsReferenceTimer.set(0.0);
      velocityVsReferenceTimer.set(0.0);
      anisTimer.set(0.0);
   }

   public boolean hasTripped()
   {
      return tripped.getValue();
   }

   public Reason getReason()
   {
      return reason.getValue();
   }

   public int getTripCount()
   {
      return tripCount.getValue();
   }

   public void setEnabled(boolean enabled)
   {
      this.enabled.set(enabled);
   }

   public void setCheckReference(boolean check)
   {
      checkReference.set(check);
   }
}

package us.ihmc.commonWalkingControlModules.parameterEstimation;

import org.ejml.data.DMatrix;
import org.ejml.data.DMatrixRMaj;
import us.ihmc.parameterEstimation.inertial.RigidBodyInertialParameters;
import us.ihmc.parameterEstimation.inertial.RigidBodyInertialParametersTools;
import us.ihmc.yoVariables.providers.DoubleProvider;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoEnum;
import us.ihmc.yoVariables.variable.YoInteger;

import java.util.Random;

/**
 * Replaces the estimate of one body with a random rigid body while the robot runs, to see whether the robot stays up and the estimate recovers. Operated with
 * plain YoVariables (search "estimateReset"), everything is off by default:
 * <ul>
 * <li>{@code estimateResetTrigger}: one reset now (self-clearing).</li>
 * <li>{@code estimateResetScheduleEnable}: arms {@code estimateResetNumber} resets at random times in [{@code estimateResetWindowStart},
 * {@code estimateResetWindowEnd}] seconds after the next motion start, at least {@code estimateResetMinimumGap} apart. One schedule per enable: it clears
 * itself when the schedule is over. Clearing it, or the end of the motion, cancels the resets that are left.</li>
 * <li>{@code estimateResetRestore}: puts the estimate (and its covariance) back to what it was just before the last reset, and cancels the resets that are left
 * (self-clearing).</li>
 * </ul>
 * The random body is the nominal body plus a solid box: mass 0.3 to 10 kg, center of mass anywhere in the forearm, random sides and orientation (the reset study of
 * the sims). {@code estimateResetSize} in [0, {@value #MAX_SIZE}] is how far the estimate is moved toward it: 0 = not at all, 1 = replaced by it. Both ends are
 * physically consistent and the set of consistent bodies is convex, so is everything in between. The i-th body only depends on {@code estimateResetSeed} and i.
 * <p>
 * Does not allocate and does not log text after construction, what happened is in the YoVariables.
 * </p>
 */
class InertialEstimateResetTrigger
{
   private static final int PI_SIZE = RigidBodyInertialParameters.PARAMETERS_PER_RIGID_BODY;

   /** Hard cap on {@code estimateResetSize}, whatever the operator enters. */
   static final double MAX_SIZE = 1.0;
   static final int MAX_SCHEDULED_RESETS = 5;

   private static final double MIN_PAYLOAD_MASS = 0.3;
   private static final double MAX_PAYLOAD_MASS = 10.0;
   private static final double MAX_PAYLOAD_COM_XY = 0.06;
   private static final double MIN_PAYLOAD_COM_Z = -0.45;
   private static final double MAX_PAYLOAD_COM_Z = -0.05;
   private static final double MIN_PAYLOAD_SIDE = 0.02;
   private static final double MAX_PAYLOAD_SIDE = 0.30;

   enum ScheduleState
   {
      OFF, WAITING_FOR_MOTION, RUNNING, DONE, CANCELLED, INVALID_SETTINGS
   }

   private final OnlineInertialEstimator filter;
   private final DoubleProvider time;
   private final int numberOfBodies;
   private final DMatrixRMaj nominalState;

   // Operator inputs
   private final YoBoolean trigger;
   private final YoBoolean restore;
   private final YoBoolean scheduleEnable;
   private final YoInteger numberOfResets;
   private final YoDouble windowStart;
   private final YoDouble windowEnd;
   private final YoDouble minimumGap;
   private final YoInteger seed;
   private final YoDouble size;
   private final YoBoolean increasingSizes;
   private final YoInteger bodyIndex;
   /** Index of the next manually triggered body, back to 0 when the seed changes. Set it to repeat or skip a body. */
   private final YoInteger nextManualBody;

   // Status and log
   private final YoEnum<ScheduleState> scheduleState;
   private final YoBoolean motionActive;
   private final YoDouble motionStartTime;
   private final YoInteger nextScheduledReset;
   private final YoDouble[] scheduledTimes = new YoDouble[MAX_SCHEDULED_RESETS];
   private final YoInteger resetCount;
   private final YoInteger restoreCount;
   private final YoInteger blockedCount;
   private final YoBoolean restoreAvailable;
   private final YoDouble lastResetTime;
   private final YoDouble lastRestoreTime;
   private final YoInteger lastSeed;
   private final YoInteger lastBody;
   private final YoDouble lastSize;
   private final BodyLog beforeLog;
   private final BodyLog drawnLog;
   private final BodyLog imposedLog;

   private final Random random = new Random(0L);
   private final double[] sortedTimes = new double[MAX_SCHEDULED_RESETS];
   private int scheduleSize = 0;
   private int scheduleSeed = 0;
   private int manualSeed;
   private boolean wasMotionActive = false;

   private final DMatrixRMaj stateBeforeReset;
   private final DMatrixRMaj covarianceBeforeReset;
   private final DMatrixRMaj bodyBefore = new DMatrixRMaj(PI_SIZE, 1);
   private final DMatrixRMaj bodyDrawn = new DMatrixRMaj(PI_SIZE, 1);
   private final DMatrixRMaj bodyImposed = new DMatrixRMaj(PI_SIZE, 1);

   /**
    * @param filter           the estimator, at its nominal state.
    * @param defaultBodyIndex the estimated body to reset by default.
    */
   InertialEstimateResetTrigger(OnlineInertialEstimator filter, int defaultBodyIndex, DoubleProvider time, YoRegistry parentRegistry)
   {
      this.filter = filter;
      this.time = time;
      nominalState = new DMatrixRMaj(filter.getState().getNumRows(), 1);
      nominalState.set(filter.getState());
      numberOfBodies = nominalState.getNumRows() / PI_SIZE;
      stateBeforeReset = new DMatrixRMaj(nominalState.getNumRows(), 1);
      covarianceBeforeReset = new DMatrixRMaj(nominalState.getNumRows(), nominalState.getNumRows());

      YoRegistry registry = new YoRegistry(getClass().getSimpleName());
      parentRegistry.addChild(registry);

      trigger = new YoBoolean("estimateResetTrigger", registry);
      restore = new YoBoolean("estimateResetRestore", registry);
      scheduleEnable = new YoBoolean("estimateResetScheduleEnable", registry);
      numberOfResets = new YoInteger("estimateResetNumber", registry);
      numberOfResets.set(3);
      windowStart = new YoDouble("estimateResetWindowStart", registry);
      windowStart.set(1.0);
      windowEnd = new YoDouble("estimateResetWindowEnd", registry);
      windowEnd.set(8.5);
      minimumGap = new YoDouble("estimateResetMinimumGap", registry);
      minimumGap.set(3.0);
      seed = new YoInteger("estimateResetSeed", registry);
      seed.set(1);
      manualSeed = seed.getValue();
      size = new YoDouble("estimateResetSize", registry);
      size.set(1.0 / 3.0);
      increasingSizes = new YoBoolean("estimateResetIncreasingSizes", registry);
      bodyIndex = new YoInteger("estimateResetBodyIndex", registry);
      bodyIndex.set(defaultBodyIndex);
      nextManualBody = new YoInteger("estimateResetNextManualBody", registry);

      scheduleState = new YoEnum<>("estimateResetScheduleState", registry, ScheduleState.class, false);
      scheduleState.set(ScheduleState.OFF);
      motionActive = new YoBoolean("estimateResetMotionActive", registry);
      motionStartTime = new YoDouble("estimateResetMotionStartTime", registry);
      motionStartTime.setToNaN();
      nextScheduledReset = new YoInteger("estimateResetNextScheduled", registry);
      for (int i = 0; i < MAX_SCHEDULED_RESETS; i++)
      {
         scheduledTimes[i] = new YoDouble("estimateResetScheduledTime_" + i, registry);
         scheduledTimes[i].setToNaN();
      }
      resetCount = new YoInteger("estimateResetCount", registry);
      restoreCount = new YoInteger("estimateResetRestoreCount", registry);
      blockedCount = new YoInteger("estimateResetBlockedCount", registry);
      restoreAvailable = new YoBoolean("estimateResetRestoreAvailable", registry);
      lastResetTime = new YoDouble("estimateResetLastTime", registry);
      lastResetTime.setToNaN();
      lastRestoreTime = new YoDouble("estimateResetLastRestoreTime", registry);
      lastRestoreTime.setToNaN();
      lastSeed = new YoInteger("estimateResetLastSeed", registry);
      lastBody = new YoInteger("estimateResetLastBody", registry);
      lastBody.set(-1);
      lastSize = new YoDouble("estimateResetLastSize", registry);
      beforeLog = new BodyLog("estimateResetBefore_", registry);
      drawnLog = new BodyLog("estimateResetDrawn_", registry);
      imposedLog = new BodyLog("estimateResetImposed_", registry);
   }

   /**
    * Call every control tick.
    *
    * @param isMotionActive whether the robot is following a motion right now, its rising edge starts an armed schedule.
    * @param canReset       whether the estimator is running normally (filter on, no tare). Otherwise requests are dropped and counted in
    *                       {@code estimateResetBlockedCount}.
    * @return whether the state of the filter was replaced in this tick.
    */
   boolean update(boolean isMotionActive, boolean canReset)
   {
      boolean motionStarted = isMotionActive && !wasMotionActive;
      wasMotionActive = isMotionActive;
      motionActive.set(isMotionActive);

      if (manualSeed != seed.getValue())
      {
         manualSeed = seed.getValue();
         nextManualBody.set(0);
      }

      // Restoring comes first and drops everything else: it is the way out.
      if (restore.getValue())
      {
         restore.set(false);
         trigger.set(false);
         cancelSchedule();
         return restoreEstimate(canReset);
      }

      boolean scheduledResetDue = updateSchedule(isMotionActive, motionStarted);

      if (trigger.getValue())
      {
         trigger.set(false);
         if (!reset(seed.getValue(), nextManualBody.getValue(), size.getValue(), canReset))
            return false;
         nextManualBody.increment();
         return true;
      }

      if (scheduledResetDue)
      {
         int index = nextScheduledReset.getValue();
         double scale = increasingSizes.getValue() ? (index + 1.0) / scheduleSize : 1.0;
         nextScheduledReset.increment();
         if (nextScheduledReset.getValue() >= scheduleSize)
            endSchedule(ScheduleState.DONE);
         return reset(scheduleSeed, index, scale * clampSize(size.getValue()), canReset);
      }
      return false;
   }

   /** To call when the estimator is re-seeded or tared: the saved estimate does not go with the new bias, and the operator is starting over. */
   void cancelAndForget()
   {
      trigger.set(false);
      restore.set(false);
      cancelSchedule();
      restoreAvailable.set(false);
   }

   /** @return whether a scheduled reset is due in this tick. */
   private boolean updateSchedule(boolean isMotionActive, boolean motionStarted)
   {
      ScheduleState state = scheduleState.getEnumValue();
      boolean pending = state == ScheduleState.WAITING_FOR_MOTION || state == ScheduleState.RUNNING;

      if (!scheduleEnable.getValue())
      {
         if (pending)
            endSchedule(ScheduleState.CANCELLED);
         return false;
      }

      if (!pending)
      {
         // Just enabled. A motion that is already running does not start the schedule, the next one does.
         for (int i = 0; i < MAX_SCHEDULED_RESETS; i++)
            scheduledTimes[i].setToNaN();
         nextScheduledReset.set(0);
         scheduleState.set(ScheduleState.WAITING_FOR_MOTION);
         if (!areScheduleSettingsValid())
         {
            endSchedule(ScheduleState.INVALID_SETTINGS);
            return false;
         }
      }

      if (scheduleState.getEnumValue() == ScheduleState.WAITING_FOR_MOTION)
      {
         if (!motionStarted)
            return false;
         if (!areScheduleSettingsValid())
         {
            endSchedule(ScheduleState.INVALID_SETTINGS);
            return false;
         }
         drawSchedule();
         scheduleState.set(ScheduleState.RUNNING);
      }

      if (!isMotionActive)
      {
         endSchedule(ScheduleState.CANCELLED);
         return false;
      }
      return time.getValue() >= scheduledTimes[nextScheduledReset.getValue()].getValue();
   }

   private boolean areScheduleSettingsValid()
   {
      int n = numberOfResets.getValue();
      // Written so that a NaN fails
      return n >= 1 && n <= MAX_SCHEDULED_RESETS && windowStart.getValue() >= 0.0 && minimumGap.getValue() >= 0.0
             && windowEnd.getValue() - windowStart.getValue() >= (n - 1) * minimumGap.getValue();
   }

   /** Uniform over the times in the window that are at least the minimum gap apart: sorted uniform draws in the window less the gaps, then the gaps put back. */
   private void drawSchedule()
   {
      scheduleSeed = seed.getValue();
      scheduleSize = numberOfResets.getValue();
      nextScheduledReset.set(0);
      motionStartTime.set(time.getValue());
      double slack = windowEnd.getValue() - windowStart.getValue() - (scheduleSize - 1) * minimumGap.getValue();
      seedRandom(scheduleSeed, -1);
      for (int i = 0; i < scheduleSize; i++)
      {
         double draw = slack * random.nextDouble();
         int j = i;
         for (; j > 0 && sortedTimes[j - 1] > draw; j--)
            sortedTimes[j] = sortedTimes[j - 1];
         sortedTimes[j] = draw;
      }
      for (int i = 0; i < scheduleSize; i++)
         scheduledTimes[i].set(motionStartTime.getValue() + windowStart.getValue() + sortedTimes[i] + i * minimumGap.getValue());
   }

   private void cancelSchedule()
   {
      ScheduleState state = scheduleState.getEnumValue();
      if (scheduleEnable.getValue() || state == ScheduleState.WAITING_FOR_MOTION || state == ScheduleState.RUNNING)
         endSchedule(ScheduleState.CANCELLED);
   }

   private void endSchedule(ScheduleState endState)
   {
      scheduleState.set(endState);
      scheduleEnable.set(false);
   }

   private boolean reset(int bodySeed, int body, double requestedSize, boolean canReset)
   {
      int index = bodyIndex.getValue();
      if (!canReset || index < 0 || index >= numberOfBodies)
      {
         blockedCount.increment();
         return false;
      }

      DMatrix state = filter.getState();
      extractBody(state, index, bodyBefore);
      drawBody(bodySeed, body, index, bodyDrawn);

      // An estimate that is not physically consistent (only possible with the linear filter) is no valid end to blend from.
      double blend = clampSize(requestedSize);
      boolean beforeIsConsistent = isFullyConsistent(bodyBefore);
      for (int i = 0; i < PI_SIZE; i++)
      {
         double start = beforeIsConsistent ? bodyBefore.get(i) : nominalState.get(index * PI_SIZE + i);
         bodyImposed.set(i, (1.0 - blend) * start + blend * bodyDrawn.get(i));
      }
      if (!isFullyConsistent(bodyImposed))
      {
         blockedCount.increment();
         return false;
      }

      stateBeforeReset.set(state);
      filter.packCovariance(covarianceBeforeReset);
      restoreAvailable.set(true);

      filter.setBodyState(index, bodyImposed, true);

      resetCount.increment();
      lastResetTime.set(time.getValue());
      lastSeed.set(bodySeed);
      lastBody.set(body);
      lastSize.set(blend);
      beforeLog.set(bodyBefore);
      drawnLog.set(bodyDrawn);
      imposedLog.set(bodyImposed);
      return true;
   }

   private boolean restoreEstimate(boolean canReset)
   {
      if (!canReset || !restoreAvailable.getValue())
      {
         blockedCount.increment();
         return false;
      }
      for (int i = 0; i < numberOfBodies; i++)
      {
         extractBody(stateBeforeReset, i, bodyImposed);
         filter.setBodyState(i, bodyImposed, false);
      }
      filter.setCovariance(covarianceBeforeReset);
      restoreCount.increment();
      lastRestoreTime.set(time.getValue());
      return true;
   }

   /** Packs the nominal body plus a random solid box. */
   private void drawBody(int bodySeed, int body, int index, DMatrixRMaj bodyToPack)
   {
      seedRandom(bodySeed, body);
      double m = uniform(MIN_PAYLOAD_MASS, MAX_PAYLOAD_MASS);
      double cx = uniform(-MAX_PAYLOAD_COM_XY, MAX_PAYLOAD_COM_XY);
      double cy = uniform(-MAX_PAYLOAD_COM_XY, MAX_PAYLOAD_COM_XY);
      double cz = uniform(MIN_PAYLOAD_COM_Z, MAX_PAYLOAD_COM_Z);
      double a = uniform(MIN_PAYLOAD_SIDE, MAX_PAYLOAD_SIDE);
      double b = uniform(MIN_PAYLOAD_SIDE, MAX_PAYLOAD_SIDE);
      double d = uniform(MIN_PAYLOAD_SIDE, MAX_PAYLOAD_SIDE);
      double jx = m / 12.0 * (b * b + d * d);
      double jy = m / 12.0 * (a * a + d * d);
      double jz = m / 12.0 * (a * a + b * b);

      // Uniformly distributed rotation (Shoemake)
      double u = random.nextDouble();
      double p = 2.0 * Math.PI * random.nextDouble();
      double q = 2.0 * Math.PI * random.nextDouble();
      double qx = Math.sqrt(1.0 - u) * Math.sin(p);
      double qy = Math.sqrt(1.0 - u) * Math.cos(p);
      double qz = Math.sqrt(u) * Math.sin(q);
      double qs = Math.sqrt(u) * Math.cos(q);
      double r00 = 1.0 - 2.0 * (qy * qy + qz * qz), r01 = 2.0 * (qx * qy - qs * qz), r02 = 2.0 * (qx * qz + qs * qy);
      double r10 = 2.0 * (qx * qy + qs * qz), r11 = 1.0 - 2.0 * (qx * qx + qz * qz), r12 = 2.0 * (qy * qz - qs * qx);
      double r20 = 2.0 * (qx * qz - qs * qy), r21 = 2.0 * (qy * qz + qs * qx), r22 = 1.0 - 2.0 * (qx * qx + qy * qy);

      extractBody(nominalState, index, bodyToPack);
      bodyToPack.add(0, 0, m);
      bodyToPack.add(1, 0, m * cx);
      bodyToPack.add(2, 0, m * cy);
      bodyToPack.add(3, 0, m * cz);
      // R J R^T about the box center, moved to the body origin
      bodyToPack.add(4, 0, r00 * r00 * jx + r01 * r01 * jy + r02 * r02 * jz + m * (cy * cy + cz * cz));
      bodyToPack.add(5, 0, r00 * r10 * jx + r01 * r11 * jy + r02 * r12 * jz - m * cx * cy);
      bodyToPack.add(6, 0, r00 * r20 * jx + r01 * r21 * jy + r02 * r22 * jz - m * cx * cz);
      bodyToPack.add(7, 0, r10 * r10 * jx + r11 * r11 * jy + r12 * r12 * jz + m * (cx * cx + cz * cz));
      bodyToPack.add(8, 0, r10 * r20 * jx + r11 * r21 * jy + r12 * r22 * jz - m * cy * cz);
      bodyToPack.add(9, 0, r20 * r20 * jx + r21 * r21 * jy + r22 * r22 * jz + m * (cx * cx + cy * cy));
   }

   private double uniform(double min, double max)
   {
      return min + (max - min) * random.nextDouble();
   }

   /** Independent streams per seed and body: {@link Random} alone gives similar first draws for neighboring seeds, so the bits are mixed (splitmix64). */
   private void seedRandom(int streamSeed, int body)
   {
      long z = ((long) streamSeed << 32) ^ (body & 0xFFFFFFFFL);
      z += 0x9E3779B97F4A7C15L;
      z = (z ^ (z >>> 30)) * 0xBF58476D1CE4E5B9L;
      z = (z ^ (z >>> 27)) * 0x94D049BB133111EBL;
      random.setSeed(z ^ (z >>> 31));
   }

   private static double clampSize(double size)
   {
      return size > 0.0 ? Math.min(size, MAX_SIZE) : 0.0; // NaN gives 0
   }

   private static void extractBody(DMatrix state, int index, DMatrixRMaj bodyToPack)
   {
      for (int i = 0; i < PI_SIZE; i++)
         bodyToPack.set(i, 0, state.get(index * PI_SIZE + i, 0));
   }

   /** Whether a positive mass distribution has these parameters: positive mass and positive definite second moment of mass about the center of mass. */
   static boolean isFullyConsistent(DMatrixRMaj pi)
   {
      double m = pi.get(0);
      if (!(m > 0.0))
         return false;
      double hx = pi.get(1), hy = pi.get(2), hz = pi.get(3);
      double halfTrace = 0.5 * (pi.get(4) + pi.get(7) + pi.get(9));
      double sxx = halfTrace - pi.get(4) - hx * hx / m;
      double syy = halfTrace - pi.get(7) - hy * hy / m;
      double szz = halfTrace - pi.get(9) - hz * hz / m;
      double sxy = -pi.get(5) - hx * hy / m;
      double sxz = -pi.get(6) - hx * hz / m;
      double syz = -pi.get(8) - hy * hz / m;
      double minor = sxx * syy - sxy * sxy;
      double determinant = sxx * (syy * szz - syz * syz) - sxy * (sxy * szz - syz * sxz) + sxz * (sxy * syz - syy * sxz);
      return sxx > 0.0 && minor > 0.0 && determinant > 0.0 && determinant < Double.POSITIVE_INFINITY;
   }

   /** A body for the log: its ten parameters, and the center of mass for reading along. */
   private static class BodyLog
   {
      private final YoDouble[] parameters = new YoDouble[PI_SIZE];
      private final YoDouble[] centerOfMass = new YoDouble[3];

      BodyLog(String prefix, YoRegistry registry)
      {
         String[] names = RigidBodyInertialParametersTools.getNamesForPiBasis();
         for (int i = 0; i < PI_SIZE; i++)
         {
            parameters[i] = new YoDouble(prefix + names[i], registry);
            parameters[i].setToNaN();
         }
         for (int i = 0; i < 3; i++)
         {
            centerOfMass[i] = new YoDouble(prefix + "COM" + "XYZ".charAt(i), registry);
            centerOfMass[i].setToNaN();
         }
      }

      void set(DMatrixRMaj pi)
      {
         for (int i = 0; i < PI_SIZE; i++)
            parameters[i].set(pi.get(i));
         for (int i = 0; i < 3; i++)
            centerOfMass[i].set(pi.get(1 + i) / pi.get(0));
      }
   }
}

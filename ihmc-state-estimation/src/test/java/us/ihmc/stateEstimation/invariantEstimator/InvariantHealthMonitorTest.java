package us.ihmc.stateEstimation.invariantEstimator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import us.ihmc.euclid.matrix.RotationMatrix;
import us.ihmc.euclid.tuple3D.Vector3D;
import us.ihmc.stateEstimation.invariantEstimator.InvariantHealthMonitor.Reason;
import us.ihmc.yoVariables.registry.YoRegistry;

public class InvariantHealthMonitorTest
{
   private static final double DT = 0.001;

   private static InvariantHealthMonitor monitor()
   {
      return new InvariantHealthMonitor(new YoRegistry("test"));
   }

   /** Runs n ticks with the given inputs; returns the tick index (0-based) of the trip, or -1. */
   private static int run(InvariantHealthMonitor monitor, int n, RotationMatrix rotation, Vector3D velocity, Vector3D imuGravity,
                          RotationMatrix referenceRotation, Vector3D referenceVelocity, double anis)
   {
      for (int k = 0; k < n; k++)
      {
         if (monitor.update(rotation, velocity, true, imuGravity, referenceRotation, referenceVelocity, anis, DT))
            return k;
      }
      return -1;
   }

   @Test
   public void testHealthyWalkingNeverTrips()
   {
      InvariantHealthMonitor monitor = monitor();
      RotationMatrix rotation = new RotationMatrix();
      rotation.setYawPitchRoll(1.0, 0.02, -0.01);
      Vector3D velocity = new Vector3D(0.8, 0.1, 0.0);
      Vector3D imuGravity = new Vector3D();
      imuGravity.set(0.0, 0.0, 1.0);
      rotation.inverseTransform(imuGravity);
      assertEquals(-1, run(monitor, 5000, rotation, velocity, imuGravity, rotation, velocity, 0.3));
      assertFalse(monitor.hasTripped());
   }

   @Test
   public void testNonFiniteTripsImmediately()
   {
      InvariantHealthMonitor monitor = monitor();
      assertTrue(monitor.update(new RotationMatrix(), new Vector3D(Double.NaN, 0.0, 0.0), true, null, null, null, Double.NaN, DT));
      assertEquals(Reason.NON_FINITE, monitor.getReason());

      InvariantHealthMonitor covariance = monitor();
      assertTrue(covariance.update(new RotationMatrix(), new Vector3D(), false, null, null, null, Double.NaN, DT));
      assertEquals(Reason.NON_FINITE, covariance.getReason());
   }

   @Test
   public void testImpossibleSpeedTripsImmediately()
   {
      InvariantHealthMonitor monitor = monitor();
      assertEquals(0, run(monitor, 10, new RotationMatrix(), new Vector3D(6.0, 0.0, 0.0), null, null, null, Double.NaN));
      assertEquals(Reason.SPEED, monitor.getReason());
   }

   @Test
   public void testTiltAgainstTheImuNeedsTheFullDuration()
   {
      InvariantHealthMonitor monitor = monitor();
      RotationMatrix rotation = new RotationMatrix();
      rotation.setToPitchOrientation(Math.toRadians(12.0)); // filter thinks pitched 12 deg, IMU says level
      Vector3D imuGravity = new Vector3D(0.0, 0.0, 1.0);
      int trip = run(monitor, 2000, rotation, new Vector3D(), imuGravity, null, null, Double.NaN);
      assertEquals(Reason.TILT_VS_IMU, monitor.getReason());
      assertTrue(trip >= 999 && trip <= 1001, "trips after 1 s, at tick " + trip);

      InvariantHealthMonitor brief = monitor();
      assertEquals(-1, run(brief, 900, rotation, new Vector3D(), imuGravity, null, null, Double.NaN), "a 0.9 s excursion is not a trip");
      assertEquals(-1, run(brief, 900, new RotationMatrix(), new Vector3D(), imuGravity, null, null, Double.NaN), "and the timer restarts");
   }

   @Test
   public void testReferenceComparisonIgnoresAWorldYawOffset()
   {
      InvariantHealthMonitor monitor = monitor();
      RotationMatrix rotation = new RotationMatrix();
      rotation.setToYawOrientation(0.3);
      Vector3D velocity = new Vector3D(0.6, 0.0, 0.0);
      rotation.transform(velocity); // 0.6 m/s forward in the body
      RotationMatrix referenceRotation = new RotationMatrix();
      referenceRotation.setToYawOrientation(1.5); // the reference's world is yawed differently
      Vector3D referenceVelocity = new Vector3D(0.6, 0.0, 0.0);
      referenceRotation.transform(referenceVelocity); // also 0.6 m/s forward in the body
      assertEquals(-1, run(monitor, 3000, rotation, velocity, null, referenceRotation, referenceVelocity, Double.NaN));

      Vector3D wrong = new Vector3D(-0.4, 0.0, 0.0); // 1 m/s apart in the body
      referenceRotation.transform(wrong);
      int trip = run(monitor, 3000, rotation, velocity, null, referenceRotation, wrong, Double.NaN);
      assertEquals(Reason.VELOCITY_VS_REFERENCE, monitor.getReason());
      assertTrue(trip >= 499 && trip <= 501, "trips after 0.5 s, at tick " + trip);
   }

   @Test
   public void testConsistencyCollapseTripsAndTheLatchHoldsUntilReset()
   {
      InvariantHealthMonitor monitor = monitor();
      int trip = run(monitor, 3000, new RotationMatrix(), new Vector3D(), null, null, null, 50.0);
      assertEquals(Reason.CONSISTENCY, monitor.getReason());
      assertTrue(trip >= 999 && trip <= 1001);
      assertEquals(-1, run(monitor, 100, new RotationMatrix(), new Vector3D(), null, null, null, 0.1), "latched: no second trip");
      assertTrue(monitor.hasTripped());
      monitor.reset();
      assertFalse(monitor.hasTripped());
      assertEquals(Reason.NONE, monitor.getReason());
      assertEquals(1, monitor.getTripCount());
   }

   @Test
   public void testDisabledNeverTrips()
   {
      InvariantHealthMonitor monitor = monitor();
      monitor.setEnabled(false);
      assertEquals(-1, run(monitor, 10, new RotationMatrix(), new Vector3D(Double.NaN, 0.0, 0.0), null, null, null, Double.NaN));
   }

   /** Hanging or limp: the attitude disagreement is not judged (12/01 false trips), the unambiguous failures still are. */
   @Test
   public void testUnsupportedSkipsTheAttitudeCheckButNotTheNonFiniteOne()
   {
      InvariantHealthMonitor monitor = monitor();
      RotationMatrix rotation = new RotationMatrix();
      rotation.setToPitchOrientation(Math.toRadians(11.0));
      Vector3D imuGravity = new Vector3D(0.0, 0.0, 1.0);
      for (int k = 0; k < 3000; k++)
         assertFalse(monitor.update(rotation, new Vector3D(), true, imuGravity, null, null, 50.0, false, DT), "unsupported: no attitude/consistency trip");
      assertFalse(monitor.hasTripped());
      assertTrue(monitor.update(rotation, new Vector3D(Double.NaN, 0.0, 0.0), true, imuGravity, null, null, Double.NaN, false, DT));
      assertEquals(Reason.NON_FINITE, monitor.getReason());
   }
}

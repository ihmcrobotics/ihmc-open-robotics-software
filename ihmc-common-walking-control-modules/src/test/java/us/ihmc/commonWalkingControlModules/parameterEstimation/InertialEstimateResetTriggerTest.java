package us.ihmc.commonWalkingControlModules.parameterEstimation;

import org.ejml.data.DMatrix;
import org.ejml.data.DMatrixRMaj;
import org.ejml.dense.row.CommonOps_DDRM;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import us.ihmc.commonWalkingControlModules.parameterEstimation.InertialEstimateResetTrigger.ScheduleState;
import us.ihmc.mecano.spatial.SpatialInertia;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.parameterEstimation.inertial.RigidBodyInertialParameters;
import us.ihmc.robotics.robotSide.SideDependentList;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoInteger;

import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

public class InertialEstimateResetTriggerTest
{
   private static final double DT = 0.01;
   private static final int PI_SIZE = 10;

   private YoRegistry registry;
   private YoDouble time;
   private TestEstimator estimator;
   private InertialEstimateResetTrigger resetTrigger;

   @BeforeEach
   public void setUp()
   {
      registry = new YoRegistry("test");
      time = new YoDouble("time", registry);
      estimator = new TestEstimator();
      resetTrigger = new InertialEstimateResetTrigger(estimator, 1, time, registry);
   }

   @Test
   public void testOffByDefault()
   {
      for (int i = 0; i < 3000; i++)
         assertFalse(tick(i > 100 && i < 2000, true));
      assertEquals(0, estimator.numberOfWrites);
      assertEquals(ScheduleState.OFF.ordinal(), state());
   }

   @Test
   public void testBodiesAreConsistentAndRepeatable()
   {
      for (int seed = -50; seed < 50; seed++)
      {
         integer("estimateResetSeed").set(seed);
         for (double size : new double[] {0.1, 1.0 / 3.0, 1.0})
         {
            number("estimateResetSize").set(size);
            List<double[]> first = new ArrayList<>();
            integer("estimateResetNextManualBody").set(0);
            for (int i = 0; i < 10; i++)
            {
               press("estimateResetTrigger");
               assertTrue(isConsistentAccordingToEigenvalues(estimator.state, 1));
               first.add(body("estimateResetDrawn_"));
            }
            integer("estimateResetNextManualBody").set(0);
            for (int i = 0; i < 10; i++)
            {
               press("estimateResetTrigger");
               assertArrayEquals(first.get(i), body("estimateResetDrawn_"), 0.0);
            }
            assertNotEquals(first.get(0)[0], first.get(1)[0], 1.0e-3);
         }
      }
      assertEquals(0, integer("estimateResetBlockedCount").getValue());
   }

   @Test
   public void testSizeIsCapped()
   {
      double[] before = estimator.body(1);
      number("estimateResetSize").set(50.0);
      press("estimateResetTrigger");
      assertArrayEquals(body("estimateResetDrawn_"), body("estimateResetImposed_"), 1.0e-12);

      for (double size : new double[] {0.0, -3.0, Double.NaN})
      {
         before = estimator.body(1);
         number("estimateResetSize").set(size);
         press("estimateResetTrigger");
         assertArrayEquals(before, estimator.body(1), 1.0e-9);
      }

      number("estimateResetSize").set(0.25);
      press("estimateResetTrigger");
      for (int i = 0; i < PI_SIZE; i++)
         assertEquals(0.75 * before[i] + 0.25 * body("estimateResetDrawn_")[i], estimator.body(1)[i], 1.0e-9);
   }

   @Test
   public void testOnlyTheSelectedBodyMoves()
   {
      double[] otherBody = estimator.body(0);
      press("estimateResetTrigger");
      assertArrayEquals(otherBody, estimator.body(0), 0.0);

      integer("estimateResetBodyIndex").set(2);
      bool("estimateResetTrigger").set(true);
      assertFalse(tick(false, true));
      assertEquals(1, integer("estimateResetBlockedCount").getValue());
   }

   @Test
   public void testSchedule()
   {
      for (int seed = 0; seed < 200; seed++)
      {
         setUp();
         integer("estimateResetSeed").set(seed);
         bool("estimateResetScheduleEnable").set(true);
         for (int i = 0; i < 500; i++)
            assertFalse(tick(false, true));
         assertEquals(ScheduleState.WAITING_FOR_MOTION.ordinal(), state());

         List<Double> times = new ArrayList<>();
         double start = time.getValue() + DT;
         for (int i = 0; i < 1000; i++)
         {
            if (tick(true, true))
               times.add(time.getValue() - start);
         }
         assertEquals(3, times.size());
         assertTrue(times.get(0) >= 1.0 - 1.0e-9 && times.get(2) <= 8.5 + 2.0 * DT, times.toString());
         assertTrue(times.get(1) - times.get(0) >= 3.0 - 2.0 * DT && times.get(2) - times.get(1) >= 3.0 - 2.0 * DT, times.toString());
         assertEquals(ScheduleState.DONE.ordinal(), state());
         assertFalse(bool("estimateResetScheduleEnable").getValue());

         // One schedule per enable: another motion does nothing
         for (int i = 0; i < 1000; i++)
            assertFalse(tick(i > 10, true));
      }
   }

   @Test
   public void testScheduleDoesNotStartInARunningMotion()
   {
      for (int i = 0; i < 100; i++)
         tick(true, true);
      bool("estimateResetScheduleEnable").set(true);
      for (int i = 0; i < 2000; i++)
         assertFalse(tick(true, true));
      assertEquals(ScheduleState.WAITING_FOR_MOTION.ordinal(), state());
   }

   @Test
   public void testScheduleIsCancelled()
   {
      for (String how : new String[] {"disable", "motion ends", "restore", "estimator re-seeded"})
      {
         setUp();
         bool("estimateResetScheduleEnable").set(true);
         tick(false, true);
         while (!tick(true, true))
            ;
         boolean motion = true;
         switch (how)
         {
            case "disable" -> bool("estimateResetScheduleEnable").set(false);
            case "motion ends" -> motion = false;
            case "restore" -> bool("estimateResetRestore").set(true);
            case "estimator re-seeded" -> resetTrigger.cancelAndForget();
         }
         tick(motion, true);
         assertEquals(ScheduleState.CANCELLED.ordinal(), state(), how);
         assertFalse(bool("estimateResetScheduleEnable").getValue(), how);
         for (int i = 0; i < 2000; i++)
            assertFalse(tick(true, true), how);
         assertEquals(1, integer("estimateResetCount").getValue(), how);
      }
   }

   @Test
   public void testInvalidSettings()
   {
      for (Runnable setting : new Runnable[] {() -> integer("estimateResetNumber").set(0), () -> integer("estimateResetNumber").set(6),
                                              () -> number("estimateResetMinimumGap").set(4.0), () -> number("estimateResetWindowEnd").setToNaN(),
                                              () -> number("estimateResetWindowStart").set(-1.0)})
      {
         setUp();
         setting.run();
         bool("estimateResetScheduleEnable").set(true);
         for (int i = 0; i < 1000; i++)
            assertFalse(tick(i > 5, true));
         assertEquals(ScheduleState.INVALID_SETTINGS.ordinal(), state());
         assertFalse(bool("estimateResetScheduleEnable").getValue());
      }
   }

   @Test
   public void testIncreasingSizes()
   {
      number("estimateResetSize").set(0.9);
      bool("estimateResetIncreasingSizes").set(true);
      bool("estimateResetScheduleEnable").set(true);
      tick(false, true);
      int count = 0;
      for (int i = 0; i < 1000; i++)
      {
         if (tick(true, true))
            assertEquals(0.3 * ++count, number("estimateResetLastSize").getValue(), 1.0e-12);
      }
      assertEquals(3, count);
   }

   @Test
   public void testRestore()
   {
      // Nothing to restore yet
      bool("estimateResetRestore").set(true);
      assertFalse(tick(false, true));
      assertEquals(0, estimator.numberOfWrites);

      CommonOps_DDRM.scale(0.01, estimator.covariance);
      double[] before = estimator.body(1);
      DMatrixRMaj covarianceBefore = estimator.covariance.copy();
      number("estimateResetSize").set(1.0);
      press("estimateResetTrigger");
      assertNotEquals(before[0], estimator.body(1)[0], 1.0e-2);
      press("estimateResetRestore");
      assertArrayEquals(before, estimator.body(1), 1.0e-9);
      assertArrayEquals(covarianceBefore.data, estimator.covariance.data, 0.0);
   }

   @Test
   public void testBlockedWhileTheEstimatorIsHeld()
   {
      bool("estimateResetTrigger").set(true);
      assertFalse(tick(false, false));
      assertFalse(bool("estimateResetTrigger").getValue());
      assertFalse(tick(false, true)); // dropped, not postponed
      assertEquals(0, estimator.numberOfWrites);
      assertEquals(1, integer("estimateResetBlockedCount").getValue());
   }

   @Test
   public void testDoesNotAllocate()
   {
      com.sun.management.ThreadMXBean threads = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
      long thread = Thread.currentThread().getId();
      YoBoolean trigger = bool("estimateResetTrigger");
      YoBoolean restore = bool("estimateResetRestore");
      YoBoolean enable = bool("estimateResetScheduleEnable");
      long allocated = 0;
      for (int pass = 0; pass < 2; pass++) // the first one loads classes
      {
         long before = threads.getThreadAllocatedBytes(thread);
         for (int i = 0; i < 20000; i++)
         {
            int phase = i % 1500;
            if (phase == 0)
               enable.set(true);
            if (phase == 1200)
               trigger.set(true);
            if (phase == 1210)
               restore.set(true);
            time.add(DT);
            resetTrigger.update(phase > 10 && phase < 1300, true);
         }
         allocated = threads.getThreadAllocatedBytes(thread) - before;
      }
      assertTrue(integer("estimateResetCount").getValue() > 50);
      assertTrue(integer("estimateResetRestoreCount").getValue() > 10);
      assertTrue(allocated < 1000, "Allocated " + allocated + " bytes in 20000 ticks"); // the measurement itself takes a few bytes
   }

   private boolean tick(boolean motionActive, boolean canReset)
   {
      time.add(DT);
      return resetTrigger.update(motionActive, canReset);
   }

   private void press(String button)
   {
      bool(button).set(true);
      assertTrue(tick(false, true));
      assertFalse(bool(button).getValue());
   }

   private int state()
   {
      return (int) registry.findVariable("estimateResetScheduleState").getValueAsDouble();
   }

   private YoBoolean bool(String name)
   {
      return (YoBoolean) registry.findVariable(name);
   }

   private YoInteger integer(String name)
   {
      return (YoInteger) registry.findVariable(name);
   }

   private YoDouble number(String name)
   {
      return (YoDouble) registry.findVariable(name);
   }

   private double[] body(String prefix)
   {
      String[] names = us.ihmc.parameterEstimation.inertial.RigidBodyInertialParametersTools.getNamesForPiBasis();
      double[] body = new double[PI_SIZE];
      for (int i = 0; i < PI_SIZE; i++)
         body[i] = number(prefix + names[i]).getValue();
      return body;
   }

   /** Independent of the check in the class: smallest eigenvalue of the 4 x 4 pseudo-inertia. */
   private static boolean isConsistentAccordingToEigenvalues(DMatrixRMaj state, int index)
   {
      double[] p = new double[PI_SIZE];
      for (int i = 0; i < PI_SIZE; i++)
         p[i] = state.get(index * PI_SIZE + i);
      double h = 0.5 * (p[4] + p[7] + p[9]);
      DMatrixRMaj pseudoInertia = new DMatrixRMaj(new double[][] {{h - p[4], -p[5], -p[6], p[1]}, {-p[5], h - p[7], -p[8], p[2]}, {-p[6], -p[8], h - p[9], p[3]},
                                                                  {p[1], p[2], p[3], p[0]}});
      var eigen = org.ejml.dense.row.factory.DecompositionFactory_DDRM.eig(4, false, true);
      eigen.decompose(pseudoInertia);
      for (int i = 0; i < 4; i++)
      {
         if (!(eigen.getEigenvalue(i).getReal() > 0.0))
            return false;
      }
      return true;
   }

   /** Two forearms in the parameterization of the physically consistent filter, without its update step. */
   private static class TestEstimator implements OnlineInertialEstimator
   {
      private final RigidBodyInertialParameters[] bodies = new RigidBodyInertialParameters[2];
      private final DMatrixRMaj state = new DMatrixRMaj(2 * PI_SIZE, 1);
      private final DMatrixRMaj covariance = CommonOps_DDRM.identity(2 * PI_SIZE);
      private final DMatrixRMaj initialCovariance = CommonOps_DDRM.identity(2 * PI_SIZE);
      private final DMatrixRMaj container = new DMatrixRMaj(PI_SIZE, 1);
      private int numberOfWrites = 0;

      TestEstimator()
      {
         for (int i = 0; i < 2; i++)
         {
            ReferenceFrame frame = ReferenceFrame.getWorldFrame();
            SpatialInertia inertia = new SpatialInertia(frame, frame);
            inertia.setMass(2.9);
            inertia.getCenterOfMassOffset().set(-0.01, -0.01 * i, -0.3);
            inertia.getMomentOfInertia().set(0.30, 0.0, -0.01, 0.0, 0.30, -0.0087 * i, -0.01, -0.0087 * i, 0.004);
            bodies[i] = new RigidBodyInertialParameters(inertia);
            bodies[i].enableGeneralizedParameterization();
            CommonOps_DDRM.insert(bodies[i].getParameterVectorPiBasis(), state, i * PI_SIZE, 0);
            assertTrue(isConsistentAccordingToEigenvalues(state, i));
         }
      }

      double[] body(int index)
      {
         double[] body = new double[PI_SIZE];
         System.arraycopy(state.data, index * PI_SIZE, body, 0, PI_SIZE);
         return body;
      }

      @Override
      public void setBodyState(int bodyIndex, DMatrix pi, boolean resetCovariance)
      {
         numberOfWrites++;
         for (int i = 0; i < PI_SIZE; i++)
            container.set(i, 0, pi.get(i, 0));
         bodies[bodyIndex].setParameterVectorPiBasis(container);
         bodies[bodyIndex].update();
         for (int i = 0; i < PI_SIZE; i++)
            state.set(bodyIndex * PI_SIZE + i, 0, bodies[bodyIndex].getParameterVectorPiBasis().get(i));
         if (resetCovariance)
            covariance.set(initialCovariance);
      }

      @Override
      public void packCovariance(DMatrixRMaj covarianceToPack)
      {
         covarianceToPack.set(covariance);
      }

      @Override
      public void setCovariance(DMatrixRMaj covariance)
      {
         this.covariance.set(covariance);
      }

      @Override
      public DMatrix getState()
      {
         return state;
      }

      @Override
      public DMatrix calculateEstimate(DMatrix observation)
      {
         return state;
      }

      @Override
      public void reset()
      {
      }

      @Override
      public void setParametersHeld(boolean parametersHeld)
      {
      }

      @Override
      public boolean isParametersHeld()
      {
         return false;
      }

      @Override
      public DMatrix getMeasurementResidual()
      {
         return null;
      }

      @Override
      public void setRegressor(DMatrix regressor)
      {
      }

      @Override
      public void setTorqueFromNominal(DMatrix torqueFromNominal)
      {
      }

      @Override
      public void setTorqueFromBias(DMatrix torqueFromBias)
      {
      }

      @Override
      public void setContactJacobians(SideDependentList<DMatrixRMaj> jacobians)
      {
      }

      @Override
      public void setContactWrenches(SideDependentList<DMatrixRMaj> wrenches)
      {
      }

      @Override
      public void setHandContactJacobians(SideDependentList<DMatrixRMaj> jacobians)
      {
      }

      @Override
      public void setHandContactWrenches(SideDependentList<DMatrixRMaj> wrenches)
      {
      }

      @Override
      public void setProcessCovariance(DMatrix processCovariance)
      {
      }

      @Override
      public void setMeasurementCovariance(DMatrix measurementCovariance)
      {
      }

      @Override
      public double getNormalizedInnovation()
      {
         return 0.0;
      }

      @Override
      public void setNormalizedInnovationThreshold(double threshold)
      {
      }
   }
}

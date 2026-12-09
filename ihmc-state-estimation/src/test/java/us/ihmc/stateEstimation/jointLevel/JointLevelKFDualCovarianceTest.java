package us.ihmc.stateEstimation.jointLevel;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static us.ihmc.stateEstimation.jointLevel.JointLevelKFTestFixture.assertAllClose;
import static us.ihmc.stateEstimation.jointLevel.JointLevelKFTestFixture.assertPositiveSemiDefinite;
import static us.ihmc.stateEstimation.jointLevel.JointLevelKFTestFixture.assertSymmetric;
import static us.ihmc.stateEstimation.jointLevel.JointLevelKFTestFixture.identity;
import static us.ihmc.stateEstimation.jointLevel.JointLevelKFTestFixture.spd;
import static us.ihmc.stateEstimation.jointLevel.JointLevelKFTestFixture.trace;

import org.ejml.data.DMatrixRMaj;
import org.ejml.dense.row.CommonOps_DDRM;
import org.junit.jupiter.api.Test;

import us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics;

/**
 * offAxisInflationTarget 3, the dual-covariance mode. The filter carries the nominal P, which alone sets every
 * gain, and a true P, propagated with the same F, Q and gains but updated with the true noise R + E:
 * <pre>
 *   K_k       = P_k H^T (H P_k H^T + R)^-1                      (nominal only)
 *   P_k+      = (I - K_k H) P_k (I - K_k H)^T + K_k R K_k^T
 *   Ptrue_k+  = (I - K_k H) Ptrue_k (I - K_k H)^T + K_k (R + E) K_k^T
 * </pre>
 * The contract pinned here: the mean and the nominal P are exactly target 1's on every update (not only the
 * first, which is all target 2 manages), the true P is exactly the recursion above, and the mode can be entered
 * and left live without disturbing the estimate.
 */
public class JointLevelKFDualCovarianceTest
{
   private static DMatrixRMaj genericH(int k, int dim, long seed)
   {
      DMatrixRMaj H = new DMatrixRMaj(k, dim);
      for (int r = 0; r < k; r++)
         for (int c = 0; c < dim; c++)
            H.set(r, c, Math.sin(0.37 * (r * dim + c + 1) + seed));
      return H;
   }

   private static DMatrixRMaj measurement(int k, double scale)
   {
      DMatrixRMaj z = new DMatrixRMaj(k, 1);
      for (int i = 0; i < k; i++)
         z.set(i, 0, scale * (i + 1));
      return z;
   }

   private static void seed(JointLevelKFTestFixture f, long seed)
   {
      DMatrixRMaj x = new DMatrixRMaj(f.dim, 1);
      for (int i = 0; i < f.dim; i++)
         x.set(i, 0, 0.1 * (i + 1));
      f.filter.setStateForTest(x, spd(f.dim, seed));
   }

   private static void setMode(JointLevelKFTestFixture f, int target)
   {
      f.filter.setOffAxisInflationTargetForTest(target, false);
      f.filter.refreshDualCovarianceForTest();
   }

   /** The gain the nominal covariance gives: K = P H^T (H P H^T + R)^-1. */
   private static DMatrixRMaj gain(DMatrixRMaj P, DMatrixRMaj H, DMatrixRMaj R)
   {
      int dim = P.numRows, k = H.numRows;
      DMatrixRMaj PHt = new DMatrixRMaj(dim, k);
      CommonOps_DDRM.multTransB(P, H, PHt);
      DMatrixRMaj S = new DMatrixRMaj(k, k);
      CommonOps_DDRM.mult(H, PHt, S);
      CommonOps_DDRM.addEquals(S, R);
      DMatrixRMaj Sinv = new DMatrixRMaj(k, k);
      CommonOps_DDRM.invert(S, Sinv);
      DMatrixRMaj K = new DMatrixRMaj(dim, k);
      CommonOps_DDRM.mult(PHt, Sinv, K);
      return K;
   }

   /** Explicit (I - KH) P (I - KH)^T + K R K^T, for any K. */
   private static DMatrixRMaj joseph(DMatrixRMaj P, DMatrixRMaj K, DMatrixRMaj H, DMatrixRMaj R)
   {
      int dim = P.numRows, k = H.numRows;
      DMatrixRMaj ImKH = identity(dim);
      DMatrixRMaj KH = new DMatrixRMaj(dim, dim);
      CommonOps_DDRM.mult(K, H, KH);
      CommonOps_DDRM.subtractEquals(ImKH, KH);
      DMatrixRMaj tmp = new DMatrixRMaj(dim, dim);
      CommonOps_DDRM.mult(ImKH, P, tmp);
      DMatrixRMaj result = new DMatrixRMaj(dim, dim);
      CommonOps_DDRM.multTransB(tmp, ImKH, result);
      DMatrixRMaj KR = new DMatrixRMaj(dim, k);
      CommonOps_DDRM.mult(K, R, KR);
      CommonOps_DDRM.multAddTransB(KR, K, result);
      return result;
   }

   private static DMatrixRMaj plus(DMatrixRMaj a, DMatrixRMaj b)
   {
      DMatrixRMaj c = new DMatrixRMaj(a.numRows, a.numCols);
      CommonOps_DDRM.add(a, b, c);
      return c;
   }

   /**
    * Two consecutive updates with the extra noise. Target 1 never sees E; target 3 must give the SAME mean and
    * nominal P after both, and its true P must follow the recursion with the nominal gains. The second update is
    * the one that matters: it is where target 2's inflated P already feeds a gain.
    */
   @Test
   public void testMeanAndNominalCovarianceAreTargetOnesOverConsecutiveUpdates()
   {
      for (JointLevelKFTestFixture f : JointLevelKFTestFixture.shapes(7100L))
      {
         DMatrixRMaj H1 = genericH(3, f.dim, 2), H2 = genericH(3, f.dim, 5);
         DMatrixRMaj z1 = measurement(3, 0.05), z2 = measurement(3, -0.03);
         DMatrixRMaj R = spd(3, 7);
         DMatrixRMaj E = spd(3, 13);
         CommonOps_DDRM.scale(20.0, E);

         // Target 1 (nominal only): the extra is simply never applied.
         seed(f, 1);
         setMode(f, 1);
         f.filter.josephUpdate(H1, z1, R);
         f.filter.josephUpdate(H2, z2, R);
         DMatrixRMaj xTarget1 = f.filter.getStateVector();
         DMatrixRMaj pTarget1 = f.filter.getCovariance();

         // Target 3: the extra goes to the true covariance only.
         seed(f, 1);
         setMode(f, 3);
         assertTrue(f.filter.isDualCovarianceActiveForTest(), f.describe());
         DMatrixRMaj P0 = f.filter.getCovariance();
         f.filter.josephUpdateCovarianceOnly(H1, z1, R, E);
         DMatrixRMaj P1 = f.filter.getCovariance();
         f.filter.josephUpdateCovarianceOnly(H2, z2, R, E);

         assertAllClose(f.filter.getStateVector(), xTarget1, 1.0e-12, f.describe() + " mean is target 1's after two updates");
         assertAllClose(f.filter.getCovariance(), pTarget1, 1.0e-12, f.describe() + " nominal P is target 1's after two updates");

         DMatrixRMaj K1 = gain(P0, H1, R), K2 = gain(P1, H2, R);
         DMatrixRMaj expectedTrue = joseph(joseph(P0, K1, H1, plus(R, E)), K2, H2, plus(R, E));
         DMatrixRMaj Ptrue = f.filter.getTrueCovarianceForTest();
         assertAllClose(Ptrue, expectedTrue, 1.0e-9, f.describe() + " true P is the Joseph recursion with the nominal gains and R + E");
         assertSymmetric(Ptrue, 1.0e-9, f.describe() + " true P symmetric");
         assertPositiveSemiDefinite(Ptrue, f.describe() + " true P PSD");
         assertTrue(trace(Ptrue) > trace(pTarget1), f.describe() + " true P is larger than the nominal one");
      }
   }

   /** The contrast that motivated the mode: under target 2 the inflated P feeds the second gain, so the mean moves. */
   @Test
   public void testTargetTwoDoesNotKeepTheMeanOverConsecutiveUpdates()
   {
      JointLevelKFTestFixture f = JointLevelKFTestFixture.singlePair(7200L, 8, 1, 7);
      DMatrixRMaj H1 = genericH(3, f.dim, 2), H2 = genericH(3, f.dim, 5);
      DMatrixRMaj z1 = measurement(3, 0.05), z2 = measurement(3, -0.03);
      DMatrixRMaj R = spd(3, 7);
      DMatrixRMaj E = spd(3, 13);
      CommonOps_DDRM.scale(20.0, E);

      seed(f, 1);
      setMode(f, 1);
      f.filter.josephUpdate(H1, z1, R);
      f.filter.josephUpdate(H2, z2, R);
      DMatrixRMaj xTarget1 = f.filter.getStateVector();

      seed(f, 1);
      setMode(f, 2);
      assertFalse(f.filter.isDualCovarianceActiveForTest());
      f.filter.josephUpdateCovarianceOnly(H1, z1, R, E);
      f.filter.josephUpdateCovarianceOnly(H2, z2, R, E);
      double difference = 0.0;
      for (int i = 0; i < f.dim; i++)
         difference = Math.max(difference, Math.abs(f.filter.getStateVector().get(i) - xTarget1.get(i)));
      assertTrue(difference > 1.0e-6, "target 2's second gain reads the inflated P, so its mean differs from target 1's (" + difference + ")");
   }

   /** A channel with no extra noise still updates the true covariance, with its own R and the nominal gain. */
   @Test
   public void testChannelsWithoutExtraNoiseUpdateTheTrueCovarianceWithTheirOwnNoise()
   {
      for (JointLevelKFTestFixture f : JointLevelKFTestFixture.shapes(7300L))
      {
         DMatrixRMaj H1 = genericH(3, f.dim, 2), H2 = genericH(2, f.dim, 9);
         DMatrixRMaj R = spd(3, 7), R2 = spd(2, 3);
         DMatrixRMaj E = spd(3, 13);
         CommonOps_DDRM.scale(20.0, E);
         seed(f, 2);
         setMode(f, 3);
         f.filter.josephUpdateCovarianceOnly(H1, measurement(3, 0.05), R, E); // makes P_true != P
         DMatrixRMaj P1 = f.filter.getCovariance(), Ptrue1 = f.filter.getTrueCovarianceForTest();
         f.filter.josephUpdate(H2, measurement(2, 0.01), R2); // e.g. the encoder channel: no extra
         DMatrixRMaj K = gain(P1, H2, R2);
         assertAllClose(f.filter.getTrueCovarianceForTest(), joseph(Ptrue1, K, H2, R2), 1.0e-9, f.describe() + " true P updated with R alone");
         assertAllClose(f.filter.getCovariance(), joseph(P1, K, H2, R2), 1.0e-9, f.describe() + " nominal P is the plain update");
      }
   }

   /** With no extra noise anywhere the two covariances are the same matrix, through updates and predictions. */
   @Test
   public void testWithoutExtraNoiseTheTwoCovariancesAgree()
   {
      for (JointLevelKFTestFixture f : JointLevelKFTestFixture.shapes(7400L))
      {
         seed(f, 3);
         setMode(f, 3);
         for (int t = 0; t < 5; t++)
         {
            f.filter.predict();
            f.filter.josephUpdate(genericH(3, f.dim, t), measurement(3, 0.02 * t), spd(3, 7 + t));
         }
         assertAllClose(f.filter.getTrueCovarianceForTest(), f.filter.getCovariance(), 1.0e-12, f.describe() + " P_true == P");
      }
   }

   /** The time update propagates the true covariance with the same F and Q as the nominal one. */
   @Test
   public void testPredictPropagatesTheTrueCovarianceWithTheSameTransition()
   {
      for (JointLevelKFTestFixture f : JointLevelKFTestFixture.shapes(7500L))
      {
         DMatrixRMaj E = spd(3, 13);
         CommonOps_DDRM.scale(20.0, E);
         seed(f, 4);
         setMode(f, 3);
         f.filter.josephUpdateCovarianceOnly(genericH(3, f.dim, 2), measurement(3, 0.05), spd(3, 7), E);
         DMatrixRMaj prior = f.filter.getTrueCovarianceForTest();
         f.filter.predict();
         DMatrixRMaj F = f.filter.getTransitionMatrix(), Q = f.filter.getProcessNoise();
         DMatrixRMaj FP = new DMatrixRMaj(f.dim, f.dim);
         CommonOps_DDRM.mult(F, prior, FP);
         DMatrixRMaj expected = new DMatrixRMaj(f.dim, f.dim);
         CommonOps_DDRM.multTransB(FP, F, expected);
         CommonOps_DDRM.addEquals(expected, Q);
         assertAllClose(f.filter.getTrueCovarianceForTest(), expected, 1.0e-9, f.describe() + " P_true <- F P_true F^T + Q");
      }
   }

   /**
    * Live switching. Entering the mode starts the true covariance from the nominal one; leaving it never touches
    * the estimate; and the export switch chooses which covariance stage 2 reads.
    */
   @Test
   public void testLiveEntryAndTheExportSwitch()
   {
      JointLevelKFTestFixture f = JointLevelKFTestFixture.singlePair(7600L, 8, 1, 7);
      DMatrixRMaj E = spd(3, 13);
      CommonOps_DDRM.scale(20.0, E);
      seed(f, 5);
      setMode(f, 1);
      f.filter.josephUpdate(genericH(3, f.dim, 2), measurement(3, 0.05), spd(3, 7));
      setMode(f, 3);
      assertAllClose(f.filter.getTrueCovarianceForTest(), f.filter.getCovariance(), 0.0, "entering the mode copies P into P_true");

      f.filter.josephUpdateCovarianceOnly(genericH(3, f.dim, 4), measurement(3, 0.02), spd(3, 8), E);
      DMatrixRMaj P = f.filter.getCovariance(), Ptrue = f.filter.getTrueCovarianceForTest();
      int n = f.n;
      OneDoFJointBasics[] chain = f.filteredJoints.toArray(new OneDoFJointBasics[0]);
      DMatrixRMaj packed = new DMatrixRMaj(0, 0);

      f.filter.setOffAxisInflationTargetForTest(3, false);
      f.filter.packVelocityCovariance(chain, 1.0, packed);
      assertAllClose(packed, JointLevelKFTestFixture.block(P, n, n, n, n), 0.0, "export 0: stage 2 reads the nominal velocity block");

      f.filter.setOffAxisInflationTargetForTest(3, true);
      f.filter.packVelocityCovariance(chain, 1.0, packed);
      assertAllClose(packed, JointLevelKFTestFixture.block(Ptrue, n, n, n, n), 0.0, "export 1: stage 2 reads the true velocity block");

      DMatrixRMaj xBefore = f.filter.getStateVector();
      setMode(f, 1);
      assertFalse(f.filter.isDualCovarianceActiveForTest());
      f.filter.packVelocityCovariance(chain, 1.0, packed);
      assertAllClose(packed, JointLevelKFTestFixture.block(P, n, n, n, n), 0.0, "outside the mode the export switch is ignored");
      assertAllClose(f.filter.getStateVector(), xBefore, 0.0, "leaving the mode does not touch the mean");
   }

   /**
    * Full orchestration (predict, encoder, stacked gyro + anchors) under the mode: identical to target 1 tick by
    * tick, since without an off-axis provider the extra never exists, and the true covariance stays the nominal one.
    */
   @Test
   public void testFullTicksAreIdenticalToTargetOne()
   {
      JointLevelKFTestFixture a = JointLevelKFTestFixture.singlePair(7700L, 8, 1, 7);
      JointLevelKFTestFixture b = JointLevelKFTestFixture.singlePair(7700L, 8, 1, 7);
      a.filter.setOffAxisInflationTargetForTest(1, false);
      b.filter.setOffAxisInflationTargetForTest(3, true);
      for (JointLevelKFTestFixture f : new JointLevelKFTestFixture[] {a, b})
      {
         f.imus.get(0).setAngularVelocity(0.02, -0.01, 0.03);
         f.imus.get(1).setAngularVelocity(0.01, 0.02, -0.02);
         f.filter.initialize();
      }
      for (int t = 0; t < 40; t++)
      {
         for (JointLevelKFTestFixture f : new JointLevelKFTestFixture[] {a, b})
         {
            f.filter.computeJointState();
            f.filter.computeImuBiases(f.feet);
         }
      }
      assertTrue(b.filter.isDualCovarianceActiveForTest());
      assertAllClose(b.filter.getStateVector(), a.filter.getStateVector(), 0.0, "mean identical to target 1");
      assertAllClose(b.filter.getCovariance(), a.filter.getCovariance(), 0.0, "nominal P identical to target 1");
      assertAllClose(b.filter.getTrueCovarianceForTest(), b.filter.getCovariance(), 1.0e-12, "no extra noise: P_true == P");
   }
}

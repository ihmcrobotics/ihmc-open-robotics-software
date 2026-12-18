package us.ihmc.stateEstimation.invariantEstimator;

import gnu.trove.map.TObjectDoubleMap;
import us.ihmc.euclid.matrix.RotationMatrix;
import us.ihmc.euclid.referenceFrame.FramePoint3D;
import us.ihmc.euclid.referenceFrame.FrameVector3D;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.transform.interfaces.RigidBodyTransformReadOnly;
import us.ihmc.euclid.tuple3D.Vector3D;
import us.ihmc.humanoidRobotics.communication.packets.sensing.StateEstimatorMode;
import us.ihmc.log.LogTools;
import us.ihmc.mecano.multiBodySystem.interfaces.FloatingJointBasics;
import us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotics.sensors.CenterOfMassDataHolder;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicGroupDefinition;
import us.ihmc.stateEstimation.humanoid.StateEstimatorController;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;
import us.ihmc.yoVariables.variable.YoDouble;
import us.ihmc.yoVariables.variable.YoEnum;
import us.ihmc.yoVariables.variable.YoInteger;

/**
 * The invariant InEKF as the main estimator with a backup (the DRC estimator) running alongside, ready to take over.
 * <p>
 * <b>Both run every tick on the shared estimator model, one after the other.</b> They both write the root joint (and
 * the joints, and the CoM holder), and each reads the root joint it wrote on the previous tick (the InEKF's re-anchor,
 * the DRC pelvis updaters), so before each one runs its own previous root-joint state is put back, and after it runs
 * its output is saved. The model is then left holding the active estimator's output. Each therefore behaves exactly
 * as if it ran alone.
 * <p>
 * <b>Switching to the backup</b> happens when the InEKF's {@link InvariantHealthMonitor} trips (with the backup as its
 * reference estimate: tilt and body-frame velocity disagreement), or on request ({@code estimatorFallbackRequest}).
 * The backup's output is then published through a yaw-and-position offset fixed at the switch, so the published pose
 * does not jump. The InEKF is re-initialized at that pose and keeps running in the background.
 * <p>
 * <b>Switching back is manual only</b> ({@code estimatorFallbackReturnToInvariant}): the InEKF is re-initialized at the
 * published pose (zero velocity), its health latch cleared, and it is published again. Return while standing: the
 * re-initialization zeroes the velocity.
 */
public class InvariantWithFallbackStateEstimator implements StateEstimatorController
{
   public enum ActiveEstimator
   {
      INVARIANT, FALLBACK
   }

   private final String name = getClass().getSimpleName();
   private final YoRegistry registry = new YoRegistry(name);

   private final FullHumanoidRobotModel fullRobotModel;
   private final FloatingJointBasics rootJoint;
   private final OneDoFJointBasics[] joints;
   private final InvariantMainStateEstimator invariant;
   private final StateEstimatorController fallback;
   private final CenterOfMassDataHolder centerOfMassDataHolder; // may be null

   private final YoEnum<ActiveEstimator> active = new YoEnum<>("estimatorFallbackActive", registry, ActiveEstimator.class);
   private final YoBoolean fallbackRequest = new YoBoolean("estimatorFallbackRequest", registry);
   private final YoBoolean returnRequest = new YoBoolean("estimatorFallbackReturnToInvariant", registry);
   private final YoEnum<InvariantHealthMonitor.Reason> fallbackReason = new YoEnum<>("estimatorFallbackReason", registry, InvariantHealthMonitor.Reason.class,
                                                                                      true);
   private final YoInteger fallbackCount = new YoInteger("estimatorFallbackCount", registry);
   private final YoDouble offsetYaw = new YoDouble("estimatorFallbackOffsetYaw", registry);
   private final YoDouble offsetX = new YoDouble("estimatorFallbackOffsetX", registry);
   private final YoDouble offsetY = new YoDouble("estimatorFallbackOffsetY", registry);
   private final YoDouble offsetZ = new YoDouble("estimatorFallbackOffsetZ", registry);

   private final Snapshot invariantOutput;
   private final Snapshot fallbackOutput;
   private final RigidBodyTransform offset = new RigidBodyTransform();
   private final RigidBodyTransform published = new RigidBodyTransform();
   private final RotationMatrix referenceRotation = new RotationMatrix();
   private final Vector3D referenceVelocity = new Vector3D();
   private final FrameVector3D linearVelocity = new FrameVector3D();
   private final FramePoint3D movedCenterOfMass = new FramePoint3D();
   private final RotationMatrix yawOffset = new RotationMatrix();
   private final Vector3D rotatedFallbackPosition = new Vector3D();

   public InvariantWithFallbackStateEstimator(FullHumanoidRobotModel fullRobotModel,
                                              InvariantMainStateEstimator invariant,
                                              StateEstimatorController fallback,
                                              CenterOfMassDataHolder centerOfMassDataHolder)
   {
      this.fullRobotModel = fullRobotModel;
      this.rootJoint = fullRobotModel.getRootJoint();
      this.joints = fullRobotModel.getOneDoFJoints();
      this.invariant = invariant;
      this.fallback = fallback;
      this.centerOfMassDataHolder = centerOfMassDataHolder;
      invariantOutput = new Snapshot(joints.length);
      fallbackOutput = new Snapshot(joints.length);
      invariant.setHealthAutoRecover(false); // a trip hands the robot to the backup instead
      active.set(ActiveEstimator.INVARIANT);
      registry.addChild(invariant.getYoRegistry());
      registry.addChild(fallback.getYoRegistry());
   }

   @Override
   public void initialize()
   {
      fallback.initialize();
      fallbackOutput.save();
      invariant.initialize();
      invariantOutput.save();
   }

   @Override
   public void initializeEstimator(RigidBodyTransformReadOnly rootJointTransform, TObjectDoubleMap<String> jointPositions)
   {
      fallback.initializeEstimator(rootJointTransform, jointPositions);
      fallbackOutput.save();
      invariant.initializeEstimator(rootJointTransform, jointPositions);
      invariantOutput.save();
      offset.setIdentity();
      publishOffset();
   }

   @Override
   public void doControl()
   {
      // 1. The backup, on its own previous root-joint state.
      fallbackOutput.restoreRoot();
      fallback.doControl();
      fallbackOutput.save();

      // 2. The InEKF, with the backup as this tick's health reference.
      referenceRotation.set(fallbackOutput.pose.getRotation());
      referenceVelocity.set(fallbackOutput.linearVelocityWorld);
      invariant.setHealthReference(referenceRotation, referenceVelocity);
      invariantOutput.restoreRoot();
      invariant.doControl();
      invariantOutput.save();

      // 3. Decide.
      if (active.getValue() == ActiveEstimator.INVARIANT && (invariant.getHealthMonitor().hasTripped() || fallbackRequest.getValue()))
         switchToFallback();
      else if (active.getValue() == ActiveEstimator.FALLBACK && returnRequest.getValue())
         returnToInvariant();
      fallbackRequest.set(false);
      returnRequest.set(false);

      // 4. Publish the active one (the model holds the InEKF's output already).
      if (active.getValue() == ActiveEstimator.FALLBACK)
         publishFallback();
   }

   private void switchToFallback()
   {
      // offset * fallback pose = the InEKF pose just published, in yaw and position (tilt stays the backup's).
      yawOffset.setToYawOrientation(invariantOutput.pose.getRotation().getYaw() - fallbackOutput.pose.getRotation().getYaw());
      offset.getRotation().set(yawOffset);
      rotatedFallbackPosition.set(fallbackOutput.pose.getTranslation());
      yawOffset.transform(rotatedFallbackPosition);
      offset.getTranslation().sub(invariantOutput.pose.getTranslation(), rotatedFallbackPosition);
      publishOffset();

      InvariantHealthMonitor.Reason reason = invariant.getHealthMonitor().hasTripped() ? invariant.getHealthMonitor().getReason() : null;
      fallbackReason.set(reason);
      fallbackCount.increment();
      active.set(ActiveEstimator.FALLBACK);
      LogTools.warn("State estimator: switched to the fallback estimator (" + (reason == null ? "requested" : reason) + ")");

      // Keep the InEKF running in the background from where the robot is now.
      published.set(offset);
      published.multiply(fallbackOutput.pose);
      invariant.reinitializeAt(published);
      invariantOutput.save();
   }

   private void returnToInvariant()
   {
      published.set(offset);
      published.multiply(fallbackOutput.pose);
      invariantOutput.restoreRoot();
      invariant.reinitializeAt(published);
      invariantOutput.save();
      active.set(ActiveEstimator.INVARIANT);
      LogTools.info("State estimator: returned to the invariant estimator");
      // The model now holds the re-initialized InEKF pose; the joints are still the InEKF's from step 2.
   }

   private void publishFallback()
   {
      published.set(offset);
      published.multiply(fallbackOutput.pose);
      rootJoint.setJointConfiguration(published);
      rootJoint.getJointTwist().getAngularPart().set(fallbackOutput.angularVelocityBody); // body frame: no world offset
      rootJoint.getJointTwist().getLinearPart().set(fallbackOutput.linearVelocityBody);
      for (int i = 0; i < joints.length; i++)
      {
         joints[i].setQ(fallbackOutput.q[i]);
         joints[i].setQd(fallbackOutput.qd[i]);
         joints[i].setQdd(fallbackOutput.qdd[i]);
         joints[i].setTau(fallbackOutput.tau[i]);
      }
      fullRobotModel.getElevator().updateFramesRecursively();
      if (centerOfMassDataHolder != null)
         fallbackOutput.restoreCenterOfMass(offset);
   }

   private void publishOffset()
   {
      offsetYaw.set(offset.getRotation().getYaw());
      offsetX.set(offset.getTranslation().getX());
      offsetY.set(offset.getTranslation().getY());
      offsetZ.set(offset.getTranslation().getZ());
   }

   @Override
   public void requestStateEstimatorMode(StateEstimatorMode operatingMode)
   {
      fallback.requestStateEstimatorMode(operatingMode);
      invariant.requestStateEstimatorMode(operatingMode);
   }

   @Override
   public void requestReinitializeEstimator()
   {
      fallback.requestReinitializeEstimator();
      invariant.requestReinitializeEstimator();
   }

   @Override
   public void requestReinitializeEstimatorToWorldOrigin()
   {
      fallback.requestReinitializeEstimatorToWorldOrigin();
      invariant.requestReinitializeEstimatorToWorldOrigin();
   }

   public ActiveEstimator getActiveEstimator()
   {
      return active.getValue();
   }

   public InvariantMainStateEstimator getInvariantEstimator()
   {
      return invariant;
   }

   public StateEstimatorController getFallbackEstimator()
   {
      return fallback;
   }

   /** Programmatic equivalents of the YoVariable requests (applied on the next tick). */
   public void requestFallback()
   {
      fallbackRequest.set(true);
   }

   public void requestReturnToInvariant()
   {
      returnRequest.set(true);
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
   public String getDescription()
   {
      return "Invariant InEKF with a fallback estimator run alongside";
   }

   @Override
   public YoGraphicGroupDefinition getSCS2YoGraphics()
   {
      YoGraphicGroupDefinition group = new YoGraphicGroupDefinition(name);
      group.addChild(invariant.getSCS2YoGraphics());
      return group;
   }

   /** One estimator's output: what it wrote into the shared model, and the CoM it published. */
   private final class Snapshot
   {
      final RigidBodyTransform pose = new RigidBodyTransform();
      final Vector3D angularVelocityBody = new Vector3D();
      final Vector3D linearVelocityBody = new Vector3D();
      final Vector3D linearVelocityWorld = new Vector3D();
      final double[] q, qd, qdd, tau;
      final FramePoint3D centerOfMass = new FramePoint3D();
      final FrameVector3D centerOfMassVelocity = new FrameVector3D();
      boolean hasCenterOfMass, hasCenterOfMassVelocity;

      Snapshot(int n)
      {
         q = new double[n];
         qd = new double[n];
         qdd = new double[n];
         tau = new double[n];
      }

      void save()
      {
         rootJoint.getJointConfiguration(pose);
         angularVelocityBody.set(rootJoint.getJointTwist().getAngularPart());
         linearVelocityBody.set(rootJoint.getJointTwist().getLinearPart());
         pose.getRotation().transform(linearVelocityBody, linearVelocityWorld);
         for (int i = 0; i < joints.length; i++)
         {
            q[i] = joints[i].getQ();
            qd[i] = joints[i].getQd();
            qdd[i] = joints[i].getQdd();
            tau[i] = joints[i].getTau();
         }
         if (centerOfMassDataHolder != null)
         {
            hasCenterOfMass = centerOfMassDataHolder.hasCenterOfMassPosition();
            hasCenterOfMassVelocity = centerOfMassDataHolder.hasCenterOfMassVelocity();
            if (hasCenterOfMass)
               centerOfMass.setIncludingFrame(centerOfMassDataHolder.getCenterOfMassPosition());
            if (hasCenterOfMassVelocity)
               centerOfMassVelocity.setIncludingFrame(centerOfMassDataHolder.getCenterOfMassVelocity());
         }
      }

      /** Puts back the root joint this estimator left last tick, so it reads its own previous state. */
      void restoreRoot()
      {
         rootJoint.setJointConfiguration(pose);
         rootJoint.getJointTwist().getAngularPart().set(angularVelocityBody);
         rootJoint.getJointTwist().getLinearPart().set(linearVelocityBody);
         rootJoint.updateFramesRecursively();
      }

      /** The backup's CoM, moved by the publishing offset (it was computed in the backup's world). */
      void restoreCenterOfMass(RigidBodyTransformReadOnly worldOffset)
      {
         centerOfMassDataHolder.setHasCenterOfMassPosition(hasCenterOfMass);
         centerOfMassDataHolder.setHasCenterOfMassVelocity(hasCenterOfMassVelocity);
         if (hasCenterOfMass && centerOfMass.getReferenceFrame() == ReferenceFrame.getWorldFrame())
         {
            movedCenterOfMass.setIncludingFrame(centerOfMass);
            worldOffset.transform(movedCenterOfMass);
            centerOfMassDataHolder.setCenterOfMassPosition(movedCenterOfMass);
         }
         if (hasCenterOfMassVelocity && centerOfMassVelocity.getReferenceFrame() == ReferenceFrame.getWorldFrame())
         {
            linearVelocity.setIncludingFrame(centerOfMassVelocity);
            worldOffset.transform(linearVelocity);
            centerOfMassDataHolder.setCenterOfMassVelocity(linearVelocity);
         }
      }
   }
}

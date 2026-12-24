package us.ihmc.avatar.controllerAPI;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import controller_msgs.ChestTrajectoryMessage;
import controller_msgs.StopAllTrajectoryMessage;
import controller_msgs.TaskspaceTrajectoryStatusMessage;
import ihmc_common_msgs.SO3TrajectoryMessage;
import ihmc_common_msgs.SO3TrajectoryPointMessage;
import org.ejml.data.DMatrixRMaj;
import org.ejml.dense.row.CommonOps_DDRM;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import us.ihmc.avatar.DRCObstacleCourseStartingLocation;
import us.ihmc.avatar.MultiRobotTestInterface;
import us.ihmc.avatar.testTools.EndToEndTestTools;
import us.ihmc.avatar.testTools.scs2.SCS2AvatarTestingSimulation;
import us.ihmc.avatar.testTools.scs2.SCS2AvatarTestingSimulationFactory;
import us.ihmc.commonWalkingControlModules.controlModules.rigidBody.RigidBodyControlMode;
import us.ihmc.commonWalkingControlModules.controlModules.rigidBody.RigidBodyTaskspaceControlState;
import us.ihmc.commonWalkingControlModules.controllerCore.FeedbackControllerToolbox;
import us.ihmc.commons.MathTools;
import us.ihmc.commons.thread.ThreadTools;
import us.ihmc.communication.controllerAPI.command.QueueableCommand;
import us.ihmc.communication.packets.ExecutionMode;
import us.ihmc.communication.packets.MessageTools;
import us.ihmc.euclid.Axis3D;
import us.ihmc.euclid.matrix.RotationMatrix;
import us.ihmc.euclid.orientation.interfaces.Orientation3DReadOnly;
import us.ihmc.euclid.referenceFrame.FramePose3D;
import us.ihmc.euclid.referenceFrame.FrameQuaternion;
import us.ihmc.euclid.referenceFrame.FrameVector3D;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.tools.EuclidCoreTestTools;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.tuple3D.Vector3D;
import us.ihmc.euclid.tuple3D.interfaces.Vector3DReadOnly;
import us.ihmc.euclid.tuple4D.Quaternion;
import us.ihmc.euclid.tuple4D.interfaces.QuaternionReadOnly;
import us.ihmc.fastddsjava.cdr.idl.IDLObjectSequence;
import us.ihmc.humanoidRobotics.communication.packets.HumanoidMessageTools;
import us.ihmc.humanoidRobotics.communication.packets.TrajectoryExecutionStatus;
import us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics;
import us.ihmc.mecano.multiBodySystem.interfaces.RigidBodyBasics;
import us.ihmc.mecano.tools.JointStateType;
import us.ihmc.mecano.tools.MultiBodySystemFactories;
import us.ihmc.mecano.tools.MultiBodySystemRandomTools;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotics.math.interpolators.OrientationInterpolationCalculator;
import us.ihmc.robotics.math.trajectories.generators.MultipleWaypointsOrientationTrajectoryGenerator;
import us.ihmc.robotics.math.trajectories.trajectorypoints.SO3TrajectoryPoint;
import us.ihmc.robotics.partNames.SpineJointName;
import us.ihmc.robotics.referenceFrames.PoseReferenceFrame;
import us.ihmc.robotics.screwTheory.MovingZUpFrame;
import us.ihmc.robotics.screwTheory.SelectionMatrix3D;
import us.ihmc.robotics.weightMatrices.WeightMatrix3D;
import us.ihmc.sensorProcessing.frames.CommonHumanoidReferenceFrames;
import us.ihmc.simulationConstructionSetTools.tools.CITools;
import us.ihmc.simulationConstructionSetTools.util.environments.CommonAvatarEnvironmentInterface;
import us.ihmc.simulationConstructionSetTools.util.environments.FlatGroundEnvironment;
import us.ihmc.simulationToolkit.controllers.PushRobotControllerSCS2;
import us.ihmc.simulationconstructionset.util.RobotController;
import us.ihmc.simulationconstructionset.util.simulationTesting.SimulationTestingParameters;
import us.ihmc.tools.MemoryTools;
import us.ihmc.yoVariables.euclid.referenceFrame.YoFrameQuaternion;
import us.ihmc.yoVariables.euclid.referenceFrame.YoFrameVector3D;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.registry.YoVariableHolder;
import us.ihmc.yoVariables.variable.YoDouble;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

public abstract class EndToEndChestTrajectoryMessageTest implements MultiRobotTestInterface
{
   private static final SimulationTestingParameters simulationTestingParameters = SimulationTestingParameters.createFromSystemProperties();
   private static final double EPSILON_FOR_DESIREDS = 5.0e-4;
   /**
    * SO3TrajectoryMessage.taskspace_trajectory_points is IDL-bounded to 50.
    */
   private static final int MAX_SO3_TRAJECTORY_POINTS_PER_MESSAGE = 50;

   private SCS2AvatarTestingSimulation simulationTestHelper;

   private final String prefix = "Orientation";

   private SCS2AvatarTestingSimulation createSimulationTestHelper()
   {
      return createSimulationTestHelper(null, null, null);
   }

   private SCS2AvatarTestingSimulation createSimulationTestHelper(Boolean disableJointDamping)
   {
      return createSimulationTestHelper(null, null, disableJointDamping);
   }

   private SCS2AvatarTestingSimulation createSimulationTestHelper(DRCObstacleCourseStartingLocation selectedLocation)
   {
      return createSimulationTestHelper(selectedLocation, null, null);
   }

   private SCS2AvatarTestingSimulation createSimulationTestHelper(CommonAvatarEnvironmentInterface environment)
   {
      return createSimulationTestHelper(null, environment, null);
   }

   private SCS2AvatarTestingSimulation createSimulationTestHelper(DRCObstacleCourseStartingLocation selectedLocation,
                                                                  CommonAvatarEnvironmentInterface environment,
                                                                  Boolean disableJointDamping)
   {
      SCS2AvatarTestingSimulationFactory factory = SCS2AvatarTestingSimulationFactory.createDefaultTestSimulationFactory(getRobotModel(),
                                                                                                                         environment,
                                                                                                                         simulationTestingParameters);
      if (selectedLocation != null)
         factory.setStartingLocationOffset(selectedLocation.getStartingLocationOffset());
      if (disableJointDamping != null && disableJointDamping)
         factory.setEnableSimulatedRobotDamping(false);
      return factory.createAvatarTestingSimulation();
   }

   @Test
   public void testLookingLeftAndRight() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;
      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();
      assertTrue(simulationTestHelper.simulateNow(0.5));

      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();

      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      double trajectoryTime = 1.0;
      FrameQuaternion lookStraightAhead = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), new Quaternion());
      lookStraightAhead.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion lookLeftQuat = new Quaternion();
      lookLeftQuat.appendYawRotation(Math.PI / 8.0);
      lookLeftQuat.appendPitchRotation(Math.PI / 16.0);
      lookLeftQuat.appendRollRotation(-Math.PI / 16.0);
      FrameQuaternion lookLeft = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), lookLeftQuat);
      lookLeft.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion lookRightQuat = new Quaternion();
      lookRightQuat.appendYawRotation(-Math.PI / 8.0);
      lookRightQuat.appendPitchRotation(-Math.PI / 16.0);
      lookRightQuat.appendRollRotation(Math.PI / 16.0);
      FrameQuaternion lookRight = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), lookRightQuat);
      lookRight.changeFrame(ReferenceFrame.getWorldFrame());

      ChestTrajectoryMessage lookStraightAheadMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                          lookStraightAhead,
                                                                                                          ReferenceFrame.getWorldFrame(),
                                                                                                          pelvisZUpFrame);
      lookStraightAheadMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      lookStraightAheadMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookStraightAheadMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));

      ChestTrajectoryMessage lookLeftMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                 lookLeft,
                                                                                                 ReferenceFrame.getWorldFrame(),
                                                                                                 pelvisZUpFrame);
      lookLeftMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      lookLeftMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookLeftMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));

      ChestTrajectoryMessage lookRightMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                  lookRight,
                                                                                                  ReferenceFrame.getWorldFrame(),
                                                                                                  pelvisZUpFrame);
      lookRightMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      lookRightMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookRightMessage);

      assertTrue(simulationTestHelper.simulateNow(3.0 * trajectoryTime + 1.0));
   }

   public void testSingleTrajectoryPoint() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      Random random = new Random(564574L);

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;

      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();

      List<TaskspaceTrajectoryStatusMessage> statusMessages = new ArrayList<>();
      simulationTestHelper.createSubscriberFromController(TaskspaceTrajectoryStatusMessage.class, statusMessages::add);
      double controllerDT = simulationTestHelper.getCurrentControlDT();

      boolean success = simulationTestHelper.simulateNow(0.25 + simulationTestHelper.getRobotModel().getWalkingControllerParameters().getDefaultFinalTransferTime());
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();
      humanoidReferenceFrames.updateFrames();

      double trajectoryTime = 1.0;
      RigidBodyBasics pelvis = fullRobotModel.getPelvis();
      RigidBodyBasics chest = fullRobotModel.getChest();

      OneDoFJointBasics[] spineClone = MultiBodySystemFactories.cloneOneDoFJointKinematicChain(pelvis, chest);
      MultiBodySystemRandomTools.nextStateWithinJointLimits(random, JointStateType.CONFIGURATION, spineClone);
      RigidBodyBasics chestClone = spineClone[spineClone.length - 1].getSuccessor();
      FrameQuaternion desiredRandomChestOrientation = new FrameQuaternion(chestClone.getBodyFixedFrame());
      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion desiredOrientation = new Quaternion(desiredRandomChestOrientation);
      ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                        desiredOrientation,
                                                                                                        ReferenceFrame.getWorldFrame(),
                                                                                                        pelvisZUpFrame);
      chestTrajectoryMessage.setSequenceId(random.nextLong());
      simulationTestHelper.publishToController(chestTrajectoryMessage);

      assertTrue(simulationTestHelper.simulateNow(20.0 * controllerDT));

      // Give a little time for the message to make it through.
      ThreadTools.sleep(10);

      assertEquals(1, statusMessages.size());
      EndToEndTestTools.assertTaskspaceTrajectoryStatus(chestTrajectoryMessage.getSequenceId(),
                                                        TrajectoryExecutionStatus.STARTED,
                                                        0.0,
                                                        chest.getName(),
                                                        statusMessages.remove(0),
                                                        controllerDT);

      humanoidReferenceFrames.updateFrames();
      desiredRandomChestOrientation.changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());

      assertTrue(simulationTestHelper.simulateNow(trajectoryTime + 1.0));
      humanoidReferenceFrames.updateFrames();
      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());
      assertSingleWaypointExecuted(desiredRandomChestOrientation, simulationTestHelper, chest, prefix);

      assertEquals(1, statusMessages.size());
      EndToEndTestTools.assertTaskspaceTrajectoryStatus(chestTrajectoryMessage.getSequenceId(),
                                                        TrajectoryExecutionStatus.COMPLETED,
                                                        trajectoryTime,
                                                        null,
                                                        desiredRandomChestOrientation,
                                                        chest.getName(),
                                                        statusMessages.remove(0),
                                                        EPSILON_FOR_DESIREDS,
                                                        controllerDT);
   }

   public void testSelectionMatrixWithAllAxisOffUsingSingleTrajectoryPoint() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;

      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();

      ThreadTools.sleep(1000);
      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();
      humanoidReferenceFrames.updateFrames();

      double trajectoryTime = 1.0;
      RigidBodyBasics chest = fullRobotModel.getChest();

      //      OneDoFJoint[] spineClone = ScrewTools.cloneOneDoFJointPath(pelvis, chest);
      //      ScrewTestTools.setRandomPositionsWithinJointLimits(spineClone, random);
      //      RigidBody chestClone = spineClone[spineClone.length - 1].getSuccessor();
      //      FrameOrientation desiredRandomChestOrientation = new FrameOrientation(chestClone.getBodyFixedFrame());
      //      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      FrameQuaternion desiredChestOrientation = new FrameQuaternion(pelvisZUpFrame, Math.PI / 8.0, Math.PI / 8.0, Math.PI / 16.0);

      Quaternion desiredOrientation = new Quaternion(desiredChestOrientation);
      ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                        desiredOrientation,
                                                                                                        pelvisZUpFrame,
                                                                                                        pelvisZUpFrame);
      SelectionMatrix3D selectionMatrix3D = new SelectionMatrix3D();
      selectionMatrix3D.selectZAxis(false);
      selectionMatrix3D.selectYAxis(false);
      selectionMatrix3D.selectXAxis(false);
      selectionMatrix3D.setSelectionFrame(pelvisZUpFrame);
      chestTrajectoryMessage.getSo3Trajectory().getSelectionMatrix().set(MessageTools.createSelectionMatrix3DMessage(selectionMatrix3D));
      simulationTestHelper.publishToController(chestTrajectoryMessage);

      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));
      humanoidReferenceFrames.updateFrames();
      //      desiredRandomChestOrientation.changeFrame(fullRobotModel.getChest().getBodyFixedFrame());

      Vector3D rotationVector = new Vector3D();
      desiredChestOrientation.getRotationVector(rotationVector);
      DMatrixRMaj rotationVectorMatrix = new DMatrixRMaj(3, 1);
      rotationVector.get(rotationVectorMatrix);

      DMatrixRMaj selectionMatrix = new DMatrixRMaj(3, 3);
      selectionMatrix3D.getFullSelectionMatrixInFrame(pelvisZUpFrame, selectionMatrix);

      DMatrixRMaj result = new DMatrixRMaj(3, 1);
      CommonOps_DDRM.mult(selectionMatrix, rotationVectorMatrix, result);
      rotationVector.set(result);
      desiredChestOrientation.setRotationVector(rotationVector);

      System.out.println(desiredChestOrientation);

      assertTrue(simulationTestHelper.simulateNow(trajectoryTime + 1.0));
      humanoidReferenceFrames.updateFrames();
      desiredChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      //      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2);

      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);
      humanoidReferenceFrames.updateFrames();
      FrameQuaternion achievedChestOrientation = new FrameQuaternion();
      achievedChestOrientation.setToZero(chest.getBodyFixedFrame());
      achievedChestOrientation.changeFrame(pelvisZUpFrame);
      desiredChestOrientation.changeFrame(pelvisZUpFrame);
      EuclidCoreTestTools.assertEquals(desiredChestOrientation, achievedChestOrientation, 1e-2);
      //      assertSingleWaypointExecuted(desiredRandomChestOrientation, scs, chest);
   }

   public void testSettingWeightMatrixUsingSingleTrajectoryPoint() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      Random random = new Random(564574L);

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;

      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();

      ThreadTools.sleep(1000);
      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();
      humanoidReferenceFrames.updateFrames();

      double trajectoryTime = 1.0;
      RigidBodyBasics pelvis = fullRobotModel.getPelvis();
      RigidBodyBasics chest = fullRobotModel.getChest();

      OneDoFJointBasics[] spineClone = MultiBodySystemFactories.cloneOneDoFJointKinematicChain(pelvis, chest);

      for (int i = 0; i < 50; i++)
      {
         MultiBodySystemRandomTools.nextStateWithinJointLimits(random, JointStateType.CONFIGURATION, spineClone);
         RigidBodyBasics chestClone = spineClone[spineClone.length - 1].getSuccessor();
         FrameQuaternion desiredRandomChestOrientation = new FrameQuaternion(chestClone.getBodyFixedFrame());
         desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

         Quaternion desiredOrientation = new Quaternion(desiredRandomChestOrientation);

         ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                           desiredOrientation,
                                                                                                           pelvisZUpFrame,
                                                                                                           pelvisZUpFrame);

         WeightMatrix3D weightMatrix = new WeightMatrix3D();

         double xWeight = random.nextDouble();
         double yWeight = random.nextDouble();
         double zWeight = random.nextDouble();

         weightMatrix.setWeights(xWeight, yWeight, zWeight);
         chestTrajectoryMessage.getSo3Trajectory().getWeightMatrix().set(MessageTools.createWeightMatrix3DMessage(weightMatrix));
         simulationTestHelper.publishToController(chestTrajectoryMessage);

         assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 4.0));
         assertWeightsMatch(xWeight, yWeight, zWeight, chest, simulationTestHelper);
      }

      MultiBodySystemRandomTools.nextStateWithinJointLimits(random, JointStateType.CONFIGURATION, spineClone);
      RigidBodyBasics chestClone = spineClone[spineClone.length - 1].getSuccessor();
      FrameQuaternion desiredRandomChestOrientation = new FrameQuaternion(chestClone.getBodyFixedFrame());
      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion desiredOrientation = new Quaternion(desiredRandomChestOrientation);

      ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                        desiredOrientation,
                                                                                                        pelvisZUpFrame,
                                                                                                        pelvisZUpFrame);

      WeightMatrix3D weightMatrix = new WeightMatrix3D();

      double xWeight = Double.NaN;
      double yWeight = Double.NaN;
      double zWeight = Double.NaN;

      weightMatrix.setWeights(xWeight, yWeight, zWeight);
      chestTrajectoryMessage.getSo3Trajectory().getWeightMatrix().set(MessageTools.createWeightMatrix3DMessage(weightMatrix));
      simulationTestHelper.publishToController(chestTrajectoryMessage);

      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 4.0));
      assertAngularWeightsMatchDefault(chest, simulationTestHelper);

   }

   private void assertAngularWeightsMatchDefault(RigidBodyBasics rigidBody, YoVariableHolder scs)
   {
      String prefix = rigidBody.getName() + "TaskspaceOrientation";
      YoDouble angularWeightX = (YoDouble) scs.findVariable(prefix + "CurrentWeightX");
      YoDouble angularWeightY = (YoDouble) scs.findVariable(prefix + "CurrentWeightY");
      YoDouble angularWeightZ = (YoDouble) scs.findVariable(prefix + "CurrentWeightZ");
      YoDouble defaultAngularWeightX = (YoDouble) scs.findVariable("ChestAngularWeightX");
      YoDouble defaultAngularWeightY = (YoDouble) scs.findVariable("ChestAngularWeightY");
      YoDouble defaultAngularWeightZ = (YoDouble) scs.findVariable("ChestAngularWeightZ");
      assertEquals(defaultAngularWeightX.getDoubleValue(), angularWeightX.getDoubleValue(), 1e-8);
      assertEquals(defaultAngularWeightY.getDoubleValue(), angularWeightY.getDoubleValue(), 1e-8);
      assertEquals(defaultAngularWeightZ.getDoubleValue(), angularWeightZ.getDoubleValue(), 1e-8);

   }

   private void assertWeightsMatch(double xWeight, double yWeight, double zWeight, RigidBodyBasics rigidBody, YoVariableHolder scs)
   {
      String prefix = rigidBody.getName() + "TaskspaceOrientation";
      YoDouble angularWeightX = (YoDouble) scs.findVariable(prefix + "CurrentWeightX");
      YoDouble angularWeightY = (YoDouble) scs.findVariable(prefix + "CurrentWeightY");
      YoDouble angularWeightZ = (YoDouble) scs.findVariable(prefix + "CurrentWeightZ");

      assertEquals(xWeight, angularWeightX.getDoubleValue(), 1e-8);
      assertEquals(yWeight, angularWeightY.getDoubleValue(), 1e-8);
      assertEquals(zWeight, angularWeightZ.getDoubleValue(), 1e-8);
   }

   public void testSelectionMatrixDisableRandomAxisWithSingleTrajectoryPoint() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      Random random = new Random(56457L);

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;

      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();

      ThreadTools.sleep(1000);
      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();
      humanoidReferenceFrames.updateFrames();

      double trajectoryTime = 1.0;
      RigidBodyBasics chest = fullRobotModel.getChest();

      //      OneDoFJoint[] spineClone = ScrewTools.cloneOneDoFJointPath(pelvis, chest);
      //      ScrewTestTools.setRandomPositionsWithinJointLimits(spineClone, random);
      //      RigidBody chestClone = spineClone[spineClone.length - 1].getSuccessor();
      //      FrameOrientation desiredRandomChestOrientation = new FrameOrientation(chestClone.getBodyFixedFrame());
      //      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      FrameQuaternion desiredChestOrientation = new FrameQuaternion(pelvisZUpFrame, Math.PI / 16.0, Math.PI / 20.0, Math.PI / 24.0);

      Quaternion desiredOrientation = new Quaternion(desiredChestOrientation);
      ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                        desiredOrientation,
                                                                                                        pelvisZUpFrame,
                                                                                                        pelvisZUpFrame);
      SelectionMatrix3D selectionMatrix3D = new SelectionMatrix3D();
      selectionMatrix3D.selectZAxis(random.nextBoolean());
      selectionMatrix3D.selectYAxis(random.nextBoolean());
      selectionMatrix3D.selectXAxis(random.nextBoolean());
      selectionMatrix3D.setSelectionFrame(pelvisZUpFrame);
      chestTrajectoryMessage.getSo3Trajectory().getSelectionMatrix().set(MessageTools.createSelectionMatrix3DMessage(selectionMatrix3D));
      simulationTestHelper.publishToController(chestTrajectoryMessage);

      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));
      humanoidReferenceFrames.updateFrames();
      //      desiredRandomChestOrientation.changeFrame(fullRobotModel.getChest().getBodyFixedFrame());

      Vector3D rotationVector = new Vector3D();
      desiredChestOrientation.getRotationVector(rotationVector);
      DMatrixRMaj rotationVectorMatrix = new DMatrixRMaj(3, 1);
      rotationVector.get(rotationVectorMatrix);

      DMatrixRMaj selectionMatrix = new DMatrixRMaj(3, 3);
      selectionMatrix3D.getFullSelectionMatrixInFrame(pelvisZUpFrame, selectionMatrix);

      DMatrixRMaj result = new DMatrixRMaj(3, 1);
      CommonOps_DDRM.mult(selectionMatrix, rotationVectorMatrix, result);
      rotationVector.set(result);
      desiredChestOrientation.setRotationVector(rotationVector);

      System.out.println(desiredChestOrientation);

      assertTrue(simulationTestHelper.simulateNow(trajectoryTime + 1.0));
      humanoidReferenceFrames.updateFrames();
      desiredChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      //      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2);

      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);
      humanoidReferenceFrames.updateFrames();
      FrameQuaternion achievedChestOrientation = new FrameQuaternion();
      achievedChestOrientation.setToZero(chest.getBodyFixedFrame());
      achievedChestOrientation.changeFrame(pelvisZUpFrame);
      desiredChestOrientation.changeFrame(pelvisZUpFrame);
      EuclidCoreTestTools.assertEquals(desiredChestOrientation, achievedChestOrientation, 0.04);
      //      assertSingleWaypointExecuted(desiredRandomChestOrientation, simulationTestHelper, chest);
   }

   @Test
   public void testMultipleTrajectoryPoints() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      Random random = new Random(3456357);

      simulationTestHelper = createSimulationTestHelper();
      simulationTestHelper.start();

      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      List<TaskspaceTrajectoryStatusMessage> statusMessages = new ArrayList<>();
      List<FramePose3D> pelvisPosesAtTime = new ArrayList<>();
      simulationTestHelper.createSubscriberFromController(TaskspaceTrajectoryStatusMessage.class, message ->
                                                          {
                                                             synchronized (statusMessages)
                                                             {
                                                                humanoidReferenceFrames.updateFrames();
                                                                FramePose3D pose = new FramePose3D(pelvisZUpFrame);
                                                                pose.changeFrame(ReferenceFrame.getWorldFrame());
                                                                pelvisPosesAtTime.add(pose);
                                                                statusMessages.add(message);
                                                             }
                                                          });
      double controllerDT = simulationTestHelper.getCurrentControlDT();

      boolean success = simulationTestHelper.simulateNow(0.25 + simulationTestHelper.getRobotModel().getWalkingControllerParameters().getDefaultFinalTransferTime());
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();


      double timePerWaypoint = 0.1;
      int numberOfTrajectoryPoints = 15;
      double trajectoryTime = numberOfTrajectoryPoints * timePerWaypoint;
      RigidBodyBasics chest = fullRobotModel.getChest();

      ChestTrajectoryMessage chestTrajectoryMessage = new ChestTrajectoryMessage();
      SO3TrajectoryMessage so3Trajectory = chestTrajectoryMessage.getSo3Trajectory();
      so3Trajectory.getFrameInformation().setTrajectoryReferenceFrameId(MessageTools.toFrameId(pelvisZUpFrame));
      so3Trajectory.getFrameInformation().setDataReferenceFrameId(MessageTools.toFrameId(ReferenceFrame.getWorldFrame()));
      chestTrajectoryMessage.setSequenceId(random.nextLong());

      FrameQuaternion[] desiredChestOrientations = new FrameQuaternion[numberOfTrajectoryPoints];
      FrameVector3D[] desiredChestAngularVelocities = new FrameVector3D[numberOfTrajectoryPoints];

      double t = 0.0;
      double w = 2.0 * Math.PI / trajectoryTime;
      double amp = Math.toRadians(20.0);

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
      {
         t = (trajectoryPointIndex + 1) * timePerWaypoint;
         double angle = amp * Math.sin(t * w);
         double angleDot = w * amp * Math.cos(t * w);
         desiredChestOrientations[trajectoryPointIndex] = new FrameQuaternion();
         desiredChestAngularVelocities[trajectoryPointIndex] = new FrameVector3D();

         if (getAxisToMoveForQueuedMessages() == Axis3D.X)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, 0.0, angle);
            desiredChestAngularVelocities[trajectoryPointIndex].set(angleDot, 0.0, 0.0);
         }
         else if (getAxisToMoveForQueuedMessages() == Axis3D.Y)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, angle, 0.0);
            desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, angleDot, 0.0);
         }
         else if (getAxisToMoveForQueuedMessages() == Axis3D.Z)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(angle, 0.0, 0.0);
            desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, 0.0, angleDot);
         }

         if (trajectoryPointIndex == numberOfTrajectoryPoints - 1)
            desiredChestAngularVelocities[trajectoryPointIndex].setToZero();

         SO3TrajectoryPointMessage trajectoryPoint = so3Trajectory.getTaskspaceTrajectoryPoints().add();
         trajectoryPoint.setTime(t);
         trajectoryPoint.getOrientation().set(desiredChestOrientations[trajectoryPointIndex]);
         trajectoryPoint.getAngularVelocity().set(desiredChestAngularVelocities[trajectoryPointIndex]);
      }

      simulationTestHelper.publishToController(chestTrajectoryMessage);

      success = simulationTestHelper.simulateNow(controllerDT); // Trick to get frames synchronized with the controller.
      assertTrue(success);
      humanoidReferenceFrames.updateFrames();

      // Give a little time for the message to make it through.
      ThreadTools.sleep(10);

      synchronized (statusMessages)
      {
         assertEquals(1, statusMessages.size());
         EndToEndTestTools.assertTaskspaceTrajectoryStatus(chestTrajectoryMessage.getSequenceId(),
                                                           TrajectoryExecutionStatus.STARTED,
                                                           0.0,
                                                           chest.getName(),
                                                           statusMessages.remove(0),
                                                           controllerDT);
         pelvisPosesAtTime.remove(0);
      }

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
      {
         desiredChestOrientations[trajectoryPointIndex].changeFrame(pelvisZUpFrame);
         desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(pelvisZUpFrame);
      }

      success = simulationTestHelper.simulateNow(controllerDT);
      assertTrue(success);

      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, numberOfTrajectoryPoints + 1, simulationTestHelper);

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < RigidBodyTaskspaceControlState.maxPointsInGenerator - 1; trajectoryPointIndex++)
      {
         double time = so3Trajectory.getTaskspaceTrajectoryPoints().get(trajectoryPointIndex).getTime();
         SO3TrajectoryPoint controllerTrajectoryPoint = findTrajectoryPoint(trajectoryPointIndex + 1, simulationTestHelper, chest);
         assertEquals(time, controllerTrajectoryPoint.getTime(), EPSILON_FOR_DESIREDS);
         desiredChestOrientations[trajectoryPointIndex].epsilonEquals(controllerTrajectoryPoint.getOrientation(), EPSILON_FOR_DESIREDS);
         desiredChestAngularVelocities[trajectoryPointIndex].epsilonEquals(controllerTrajectoryPoint.getAngularVelocity(), EPSILON_FOR_DESIREDS);
      }

      success = simulationTestHelper.simulateNow(trajectoryTime);
      assertTrue(success);

      SO3TrajectoryPoint controllerTrajectoryPoint = findCurrentDesiredTrajectoryPoint(simulationTestHelper, chest);
      desiredChestOrientations[numberOfTrajectoryPoints - 1].epsilonEquals(controllerTrajectoryPoint.getOrientation(), EPSILON_FOR_DESIREDS);
      desiredChestAngularVelocities[numberOfTrajectoryPoints - 1].epsilonEquals(controllerTrajectoryPoint.getAngularVelocity(), EPSILON_FOR_DESIREDS);

      success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());

      synchronized (statusMessages)
      {
         assertEquals(1, statusMessages.size());
         humanoidReferenceFrames.updateFrames();

         // We have to do this transformation to account for the fact that the pelvis pose at the tiem the status message was broadcast was not necessarily
         // aligned with world. The desired trajectory sent down was in the pelivs pose, but the status message is broadcast in world frame.
         PoseReferenceFrame pelvisPoseFrame = new PoseReferenceFrame("PelvisPoseFrame", ReferenceFrame.getWorldFrame());
         pelvisPoseFrame.setPoseAndUpdate(pelvisPosesAtTime.get(0));

         EndToEndTestTools.assertTaskspaceTrajectoryStatus(chestTrajectoryMessage.getSequenceId(),
                                                           TrajectoryExecutionStatus.COMPLETED,
                                                           trajectoryTime,
                                                           null,
                                                           desiredChestOrientations[desiredChestOrientations.length - 1],
                                                           chest.getName(),
                                                           statusMessages.remove(0),
                                                           pelvisPoseFrame,
                                                           1.0e-3,
                                                           controllerDT);
      }
   }

   public void testMessageWithALotOfTrajectoryPoints() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      simulationTestHelper = createSimulationTestHelper();
      simulationTestHelper.start();

      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();

      double timePerWaypoint = 0.05;
      int numberOfTrajectoryPoints = MAX_SO3_TRAJECTORY_POINTS_PER_MESSAGE;
      double trajectoryTime = numberOfTrajectoryPoints * timePerWaypoint;
      RigidBodyBasics chest = fullRobotModel.getChest();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      ChestTrajectoryMessage chestTrajectoryMessage = new ChestTrajectoryMessage();
      SO3TrajectoryMessage so3Trajectory = chestTrajectoryMessage.getSo3Trajectory();
      so3Trajectory.getFrameInformation().setTrajectoryReferenceFrameId(MessageTools.toFrameId(pelvisZUpFrame));
      so3Trajectory.getFrameInformation().setDataReferenceFrameId(MessageTools.toFrameId(ReferenceFrame.getWorldFrame()));

      FrameQuaternion[] desiredChestOrientations = new FrameQuaternion[numberOfTrajectoryPoints];
      FrameVector3D[] desiredChestAngularVelocities = new FrameVector3D[numberOfTrajectoryPoints];

      double t = 0.0;
      double w = 2.0 * Math.PI / trajectoryTime;
      double amp = Math.toRadians(20.0);

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
      {
         t = (trajectoryPointIndex + 1) * timePerWaypoint + RigidBodyTaskspaceControlState.timeEpsilonForInitialPoint;
         double angle = amp * Math.sin(t * w);
         double angleDot = w * amp * Math.cos(t * w);
         desiredChestOrientations[trajectoryPointIndex] = new FrameQuaternion();
         desiredChestAngularVelocities[trajectoryPointIndex] = new FrameVector3D();

         if (getAxisToMoveForALotOfMessages() == Axis3D.X)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, 0.0, angle);
            desiredChestAngularVelocities[trajectoryPointIndex].set(angleDot, 0.0, 0.0);
         }
         else if (getAxisToMoveForALotOfMessages() == Axis3D.Y)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, angle, 0.0);
            desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, angleDot, 0.0);
         }
         else if (getAxisToMoveForALotOfMessages() == Axis3D.Z)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(angle, 0.0, 0.0);
            desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, 0.0, angleDot);
         }


         if (trajectoryPointIndex == 0 || trajectoryPointIndex == numberOfTrajectoryPoints - 1)
            desiredChestAngularVelocities[trajectoryPointIndex].setToZero();

         SO3TrajectoryPointMessage trajectoryPoint = so3Trajectory.getTaskspaceTrajectoryPoints().add();
         trajectoryPoint.setTime(t);
         trajectoryPoint.getOrientation().set(desiredChestOrientations[trajectoryPointIndex]);
         trajectoryPoint.getAngularVelocity().set(desiredChestAngularVelocities[trajectoryPointIndex]);
      }

      simulationTestHelper.publishToController(chestTrajectoryMessage);

      success = simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()); // Trick to get frames synchronized with the controller.
      assertTrue(success);
      humanoidReferenceFrames.updateFrames();

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
      {
         desiredChestOrientations[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
         desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
      }

      success = simulationTestHelper.simulateNow(timePerWaypoint + simulationTestHelper.getCurrentControlDT());
      assertTrue(success);

      int expectedTrajectoryPointIndex = 0;
      double previousTimeInState = timePerWaypoint;

      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(),
                                                                       prefix,
                                                                       Math.min(RigidBodyTaskspaceControlState.maxPoints,
                                                                                numberOfTrajectoryPoints - expectedTrajectoryPointIndex + 1),
                                                                       simulationTestHelper);

      double timeInState = 0.0;

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < RigidBodyTaskspaceControlState.maxPointsInGenerator - 1; trajectoryPointIndex++)
      {
         double time = so3Trajectory.getTaskspaceTrajectoryPoints().get(expectedTrajectoryPointIndex).getTime();
         SO3TrajectoryPoint controllerTrajectoryPoint = findTrajectoryPoint(trajectoryPointIndex + 1, simulationTestHelper, chest);
         assertEquals(time, controllerTrajectoryPoint.getTime(), EPSILON_FOR_DESIREDS);
         desiredChestOrientations[expectedTrajectoryPointIndex].epsilonEquals(controllerTrajectoryPoint.getOrientation(), EPSILON_FOR_DESIREDS);
         desiredChestAngularVelocities[expectedTrajectoryPointIndex].epsilonEquals(controllerTrajectoryPoint.getAngularVelocity(), EPSILON_FOR_DESIREDS);

         timeInState = Math.max(time, timeInState);

         expectedTrajectoryPointIndex++;

         if (expectedTrajectoryPointIndex == numberOfTrajectoryPoints)
            break;
      }

      double simulationTime = timeInState - previousTimeInState;
      success = simulationTestHelper.simulateNow(simulationTime);
      assertTrue(success);
      previousTimeInState = timeInState;

      SO3TrajectoryPoint controllerTrajectoryPoint = findCurrentDesiredTrajectoryPoint(simulationTestHelper, chest);
      desiredChestOrientations[numberOfTrajectoryPoints - 1].epsilonEquals(controllerTrajectoryPoint.getOrientation(), EPSILON_FOR_DESIREDS);
      desiredChestAngularVelocities[numberOfTrajectoryPoints - 1].epsilonEquals(controllerTrajectoryPoint.getAngularVelocity(), EPSILON_FOR_DESIREDS);

      success = simulationTestHelper.simulateNow(timePerWaypoint * numberOfTrajectoryPoints + 0.5);
      assertTrue(success);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());
   }


   public Axis3D getAxisToMoveForALotOfMessages()
   {
      // move pitch axis by default
      return Axis3D.X;
   }

   public void testMessageWithALotOfTrajectoryPointsExpressedInPelvisZUp() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      simulationTestHelper = createSimulationTestHelper();
      simulationTestHelper.start();

      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();

      double timePerWaypoint = 0.05;
      int numberOfTrajectoryPoints = MAX_SO3_TRAJECTORY_POINTS_PER_MESSAGE;
      double trajectoryTime = numberOfTrajectoryPoints * timePerWaypoint;
      RigidBodyBasics chest = fullRobotModel.getChest();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      ChestTrajectoryMessage chestTrajectoryMessage = new ChestTrajectoryMessage();
      SO3TrajectoryMessage so3Trajectory = chestTrajectoryMessage.getSo3Trajectory();
      so3Trajectory.getFrameInformation().setTrajectoryReferenceFrameId(MessageTools.toFrameId(pelvisZUpFrame));

      FrameQuaternion[] desiredChestOrientations = new FrameQuaternion[numberOfTrajectoryPoints];
      FrameVector3D[] desiredChestAngularVelocities = new FrameVector3D[numberOfTrajectoryPoints];

      double t = 0.0;
      double w = 2.0 * Math.PI / trajectoryTime;
      double amp = Math.toRadians(20.0);

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
      {
         t = (trajectoryPointIndex + 1) * timePerWaypoint + RigidBodyTaskspaceControlState.timeEpsilonForInitialPoint;
         double angle = amp * Math.sin(t * w);
         double angleDot = w * amp * Math.cos(t * w);
         desiredChestOrientations[trajectoryPointIndex] = new FrameQuaternion();
         desiredChestAngularVelocities[trajectoryPointIndex] = new FrameVector3D();

         if (getAxisToMoveForALotOfMessages() == Axis3D.X)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, 0.0, angle);
            desiredChestAngularVelocities[trajectoryPointIndex].set(angleDot, 0.0, 0.0);
         }
         else if (getAxisToMoveForALotOfMessages() == Axis3D.Y)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, angle, 0.0);
            desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, angleDot, 0.0);
         }
         else if (getAxisToMoveForALotOfMessages() == Axis3D.Z)
         {
            desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(angle, 0.0, 0.0);
            desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, 0.0, angleDot);
         }

         if (trajectoryPointIndex == 0 || trajectoryPointIndex == numberOfTrajectoryPoints - 1)
            desiredChestAngularVelocities[trajectoryPointIndex].setToZero();

         desiredChestOrientations[trajectoryPointIndex].changeFrame(pelvisZUpFrame);
         desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(pelvisZUpFrame);

         SO3TrajectoryPointMessage trajectoryPoint = so3Trajectory.getTaskspaceTrajectoryPoints().add();
         trajectoryPoint.setTime(t);
         trajectoryPoint.getOrientation().set(desiredChestOrientations[trajectoryPointIndex]);
         trajectoryPoint.getAngularVelocity().set(desiredChestAngularVelocities[trajectoryPointIndex]);
      }

      simulationTestHelper.publishToController(chestTrajectoryMessage);

      success = simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()); // Trick to get frames synchronized with the controller.
      assertTrue(success);
      humanoidReferenceFrames.updateFrames();

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
      {
         desiredChestOrientations[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
         desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
      }

      success = simulationTestHelper.simulateNow(timePerWaypoint + simulationTestHelper.getCurrentControlDT());
      assertTrue(success);

      int expectedTrajectoryPointIndex = 0;
      double previousTimeInState = timePerWaypoint;

      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(),
                                                                       prefix,
                                                                       Math.min(RigidBodyTaskspaceControlState.maxPoints,
                                                                                numberOfTrajectoryPoints - expectedTrajectoryPointIndex + 1),
                                                                       simulationTestHelper);

      double timeInState = 0.0;

      for (int trajectoryPointIndex = 0; trajectoryPointIndex < RigidBodyTaskspaceControlState.maxPointsInGenerator - 1; trajectoryPointIndex++)
      {
         double time = so3Trajectory.getTaskspaceTrajectoryPoints().get(expectedTrajectoryPointIndex).getTime();
         SO3TrajectoryPoint controllerTrajectoryPoint = findTrajectoryPoint(trajectoryPointIndex + 1, simulationTestHelper, chest);
         assertEquals(time, controllerTrajectoryPoint.getTime(), EPSILON_FOR_DESIREDS);
         desiredChestOrientations[expectedTrajectoryPointIndex].epsilonEquals(controllerTrajectoryPoint.getOrientation(), EPSILON_FOR_DESIREDS);
         desiredChestAngularVelocities[expectedTrajectoryPointIndex].epsilonEquals(controllerTrajectoryPoint.getAngularVelocity(), EPSILON_FOR_DESIREDS);

         timeInState = Math.max(time, timeInState);

         expectedTrajectoryPointIndex++;

         if (expectedTrajectoryPointIndex == numberOfTrajectoryPoints)
            break;
      }

      double simulationTime = timeInState - previousTimeInState;
      success = simulationTestHelper.simulateNow(simulationTime);
      assertTrue(success);
      previousTimeInState = timeInState;

      SO3TrajectoryPoint controllerTrajectoryPoint = findCurrentDesiredTrajectoryPoint(simulationTestHelper, chest);
      desiredChestOrientations[numberOfTrajectoryPoints - 1].epsilonEquals(controllerTrajectoryPoint.getOrientation(), EPSILON_FOR_DESIREDS);
      desiredChestAngularVelocities[numberOfTrajectoryPoints - 1].epsilonEquals(controllerTrajectoryPoint.getAngularVelocity(), EPSILON_FOR_DESIREDS);

      success = simulationTestHelper.simulateNow(timePerWaypoint * numberOfTrajectoryPoints + 0.5);
      assertTrue(success);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());
   }

   public Axis3D getAxisToMoveForQueuedMessages()
   {
      // move pitch axis by default
      return Axis3D.Y;
   }

   public int getExpectedTaskspaceWaypointsAfterQueueWithWrongPreviousId()
   {
      return 1;
   }

   public int getExpectedTaskspaceWaypointsAfterQueueWithUsingDifferentTrajectoryFrameWithoutOverride()
   {
      return 1;
   }

   public int getExpectedTaskspaceWaypointsAfterStopAllTrajectory()
   {
      return 1;
   }

   @Test
   public void testQueuedMessages() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      Random random = new Random(532);

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;

      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();

      List<TaskspaceTrajectoryStatusMessage> statusMessages = new ArrayList<>();
      simulationTestHelper.createSubscriberFromController(TaskspaceTrajectoryStatusMessage.class, statusMessages::add);
      double controllerDT = simulationTestHelper.getCurrentControlDT();

      boolean success = simulationTestHelper.simulateNow(0.25 + simulationTestHelper.getRobotModel().getWalkingControllerParameters().getDefaultFinalTransferTime());
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();

      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();

      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      double timePerWaypoint = 0.05;
      int numberOfTrajectoryPoints = 10;
      int numberOfMessages = 10;
      double trajectoryTime = numberOfTrajectoryPoints * timePerWaypoint;
      RigidBodyBasics chest = fullRobotModel.getChest();

      List<FrameQuaternion[]> desiredChestOrientationsList = new ArrayList<>();
      List<FrameVector3D[]> desiredChestAngularVelocitiesList = new ArrayList<>();
      List<ChestTrajectoryMessage> messageList = new ArrayList<>();

      double t = 0.0;
      double w = 2.0 * Math.PI / (trajectoryTime * numberOfMessages);
      double amp = Math.toRadians(20.0);
      long id = 4678L;

      for (int messageIndex = 0; messageIndex < numberOfMessages; messageIndex++)
      {
         FrameQuaternion[] desiredChestOrientations = new FrameQuaternion[numberOfTrajectoryPoints];
         FrameVector3D[] desiredChestAngularVelocities = new FrameVector3D[numberOfTrajectoryPoints];
         ChestTrajectoryMessage chestTrajectoryMessage = new ChestTrajectoryMessage();
         chestTrajectoryMessage.setSequenceId(random.nextLong());
         SO3TrajectoryMessage so3Trajectory = chestTrajectoryMessage.getSo3Trajectory();
         so3Trajectory.getFrameInformation().setTrajectoryReferenceFrameId(MessageTools.toFrameId(pelvisZUpFrame));
         so3Trajectory.getFrameInformation().setDataReferenceFrameId(MessageTools.toFrameId(ReferenceFrame.getWorldFrame()));

         so3Trajectory.getQueueingProperties().setMessageId(id);
         if (messageIndex > 0)
         {
            so3Trajectory.getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
            so3Trajectory.getQueueingProperties().setPreviousMessageId(id - 1);
         }
         id++;

         for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
         {
            double tOffset = messageIndex * numberOfTrajectoryPoints * timePerWaypoint;
            t = (trajectoryPointIndex + 1) * timePerWaypoint + RigidBodyTaskspaceControlState.timeEpsilonForInitialPoint;
            double angle = amp * Math.sin((t + tOffset) * w);
            double angleDot = w * amp * Math.cos((t + tOffset) * w);
            desiredChestOrientations[trajectoryPointIndex] = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame());
            desiredChestAngularVelocities[trajectoryPointIndex] = new FrameVector3D(humanoidReferenceFrames.getPelvisZUpFrame());
            if (getAxisToMoveForQueuedMessages() == Axis3D.X)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, 0.0, angle);
               desiredChestAngularVelocities[trajectoryPointIndex].set(angleDot, 0.0, 0.0);
            }
            else if (getAxisToMoveForQueuedMessages() == Axis3D.Y)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, angle, 0.0);
               desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, angleDot, 0.0);
            }
            else if (getAxisToMoveForQueuedMessages() == Axis3D.Z)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(angle, 0.0, 0.0);
               desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, 0.0, angleDot);
            }
            desiredChestOrientations[trajectoryPointIndex].changeFrame(ReferenceFrame.getWorldFrame());
            desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(ReferenceFrame.getWorldFrame());

            if (messageIndex == numberOfMessages - 1 && trajectoryPointIndex == numberOfTrajectoryPoints - 1)
               desiredChestAngularVelocities[trajectoryPointIndex].setToZero();
            if (messageIndex == 0 && trajectoryPointIndex == 0)
               desiredChestAngularVelocities[trajectoryPointIndex].setToZero();

            SO3TrajectoryPointMessage trajectoryPoint = so3Trajectory.getTaskspaceTrajectoryPoints().add();
            trajectoryPoint.setTime(t);
            trajectoryPoint.getOrientation().set(desiredChestOrientations[trajectoryPointIndex]);
            trajectoryPoint.getAngularVelocity().set(desiredChestAngularVelocities[trajectoryPointIndex]);
         }
         simulationTestHelper.publishToController(chestTrajectoryMessage);
         success = simulationTestHelper.simulateNow(controllerDT); // Trick to get frames synchronized with the controller.
         assertTrue(success);

         humanoidReferenceFrames.updateFrames();
         for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
         {
            desiredChestOrientations[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
            desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
         }

         desiredChestOrientationsList.add(desiredChestOrientations);
         desiredChestAngularVelocitiesList.add(desiredChestAngularVelocities);
         messageList.add(chestTrajectoryMessage);
      }

      success = simulationTestHelper.simulateNow(3.0 * controllerDT);
      assertTrue(success);

      int totalPoints = numberOfMessages * numberOfTrajectoryPoints + 1;
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, totalPoints, simulationTestHelper);

      for (int messageIndex = 0; messageIndex < numberOfMessages; messageIndex++)
      {
         ChestTrajectoryMessage chestTrajectoryMessage = messageList.get(messageIndex);
         double simulationTime = chestTrajectoryMessage.getSo3Trajectory().getTaskspaceTrajectoryPoints().getLast().getTime();
         success = simulationTestHelper.simulateNow(simulationTime);
         assertTrue(success);
      }

      success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      // These asserts do not work well since the controller switches frames on the desireds differently then the test.
      //      humanoidReferenceFrames.updateFrames();
      //      FrameOrientation desiredOrientation = desiredChestOrientationsList.get(numberOfMessages - 1)[numberOfTrajectoryPoints - 1];
      //      FrameVector desiredAngularVelocity = desiredChestAngularVelocitiesList.get(numberOfMessages - 1)[numberOfTrajectoryPoints - 1];
      //      SimpleSO3TrajectoryPoint controllerTrajectoryPoint = findCurrentDesiredTrajectoryPoint(scs, chest);
      //      desiredOrientation.changeFrame(ReferenceFrame.getWorldFrame());
      //      desiredAngularVelocity.changeFrame(ReferenceFrame.getWorldFrame());
      //      EuclidCoreTestTools.assertEquals(desiredOrientation.getQuaternion(), controllerTrajectoryPoint.getOrientationCopy(), 1.0e-3);
      //      EuclidCoreTestTools.assertEquals(desiredAngularVelocity.getVector(), controllerTrajectoryPoint.getAngularVelocityCopy(), 1.0e-3);

      int maxPointsInGenerator = RigidBodyTaskspaceControlState.maxPointsInGenerator;
      int pointsInLastTrajectory = totalPoints - Math.min((numberOfTrajectoryPoints + 1), maxPointsInGenerator); // fist set in generator
      while (pointsInLastTrajectory > (maxPointsInGenerator - 1))
         pointsInLastTrajectory -= (maxPointsInGenerator - 1); // keep filling the generator
      pointsInLastTrajectory++;

      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, pointsInLastTrajectory, simulationTestHelper);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());

      assertEquals(2 * messageList.size(), statusMessages.size());

      double startTime = 0.0;

      for (int inputIndex = 0; inputIndex < messageList.size(); inputIndex++)
      {
         ChestTrajectoryMessage chestTrajectoryMessage = messageList.get(inputIndex);
         IDLObjectSequence<SO3TrajectoryPointMessage> taskspaceTrajectoryPoints = chestTrajectoryMessage.getSo3Trajectory().getTaskspaceTrajectoryPoints();

         double endTime = startTime + taskspaceTrajectoryPoints.getLast().getTime();
         if (inputIndex > 0)
            startTime += taskspaceTrajectoryPoints.get(0).getTime();

         TaskspaceTrajectoryStatusMessage startedStatus = statusMessages.remove(0);
         TaskspaceTrajectoryStatusMessage completedStatus = statusMessages.remove(0);
         long expectedSequenceID = chestTrajectoryMessage.getSequenceId();
         EndToEndTestTools.assertTaskspaceTrajectoryStatus(expectedSequenceID,
                                                           TrajectoryExecutionStatus.STARTED,
                                                           startTime,
                                                           chest.getName(),
                                                           startedStatus,
                                                           controllerDT);
         EndToEndTestTools.assertTaskspaceTrajectoryStatus(expectedSequenceID,
                                                           TrajectoryExecutionStatus.COMPLETED,
                                                           endTime,
                                                           chest.getName(),
                                                           completedStatus,
                                                           controllerDT);
         startTime = endTime;
      }
   }

   public void testQueueWithWrongPreviousId() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      simulationTestHelper = createSimulationTestHelper();
      simulationTestHelper.start();

      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      RigidBodyBasics chest = fullRobotModel.getChest();

      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      double timePerWaypoint = 0.02;
      int numberOfTrajectoryPoints = 10;
      int numberOfMessages = 10;
      double trajectoryTime = numberOfTrajectoryPoints * timePerWaypoint;

      List<FrameQuaternion[]> desiredChestOrientationsList = new ArrayList<>();
      List<FrameVector3D[]> desiredChestAngularVelocitiesList = new ArrayList<>();
      List<ChestTrajectoryMessage> messageList = new ArrayList<>();

      double t = 0.0;
      double w = 2.0 * Math.PI / (trajectoryTime * numberOfMessages);
      double amp = Math.toRadians(20.0);
      long id = 4678L;

      for (int messageIndex = 0; messageIndex < numberOfMessages; messageIndex++)
      {
         FrameQuaternion[] desiredChestOrientations = new FrameQuaternion[numberOfTrajectoryPoints];
         FrameVector3D[] desiredChestAngularVelocities = new FrameVector3D[numberOfTrajectoryPoints];
         ChestTrajectoryMessage chestTrajectoryMessage = new ChestTrajectoryMessage();
         SO3TrajectoryMessage so3Trajectory = chestTrajectoryMessage.getSo3Trajectory();
         so3Trajectory.getFrameInformation().setTrajectoryReferenceFrameId(MessageTools.toFrameId(pelvisZUpFrame));
         so3Trajectory.getFrameInformation().setDataReferenceFrameId(MessageTools.toFrameId(ReferenceFrame.getWorldFrame()));
         so3Trajectory.getQueueingProperties().setMessageId(id);
         if (messageIndex > 0)
         {
            long previousMessageId = id - 1;
            if (messageIndex == numberOfMessages - 1)
               previousMessageId = id + 100; // Bad ID

            so3Trajectory.getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
            so3Trajectory.getQueueingProperties().setPreviousMessageId(previousMessageId);
         }
         id++;

         for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
         {
            double tOffset = messageIndex * numberOfTrajectoryPoints * timePerWaypoint;
            t = (trajectoryPointIndex + 1) * timePerWaypoint;
            double angle = amp * Math.sin((t + tOffset) * w);
            double angleDot = w * amp * Math.cos((t + tOffset) * w);
            desiredChestOrientations[trajectoryPointIndex] = new FrameQuaternion();
            desiredChestAngularVelocities[trajectoryPointIndex] = new FrameVector3D();
            if (getAxisToMoveForQueuedMessages() == Axis3D.X)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, 0.0, angle);
               desiredChestAngularVelocities[trajectoryPointIndex].set(angleDot, 0.0, 0.0);
            }
            else if (getAxisToMoveForQueuedMessages() == Axis3D.Y)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, angle, 0.0);
               desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, angleDot, 0.0);
            }
            else if (getAxisToMoveForQueuedMessages() == Axis3D.Z)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(angle, 0.0, 0.0);
               desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, 0.0, angleDot);
            }

            SO3TrajectoryPointMessage trajectoryPoint = so3Trajectory.getTaskspaceTrajectoryPoints().add();
            trajectoryPoint.setTime(t);
            trajectoryPoint.getOrientation().set(desiredChestOrientations[trajectoryPointIndex]);
            trajectoryPoint.getAngularVelocity().set(desiredChestAngularVelocities[trajectoryPointIndex]);
         }
         simulationTestHelper.publishToController(chestTrajectoryMessage);
         success = simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()); // Trick to get frames synchronized with the controller.
         assertTrue(success);
         humanoidReferenceFrames.updateFrames();

         for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
         {
            desiredChestOrientations[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
            desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
         }

         desiredChestOrientationsList.add(desiredChestOrientations);
         desiredChestAngularVelocitiesList.add(desiredChestAngularVelocities);
         messageList.add(chestTrajectoryMessage);
      }

      success = simulationTestHelper.simulateNow(0.05 + simulationTestHelper.getCurrentControlDT());
      assertTrue(success);

      RigidBodyControlMode defaultControlMode = getRobotModel().getWalkingControllerParameters().getDefaultControlModesForRigidBodies().get(chest.getName());
      if (defaultControlMode == null)
      {
         defaultControlMode = RigidBodyControlMode.JOINTSPACE;
      }
      assertEquals(defaultControlMode, EndToEndTestTools.findRigidBodyControlManagerState(chest.getName(), simulationTestHelper));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(),
                                                                       prefix,
                                                                       getExpectedTaskspaceWaypointsAfterQueueWithWrongPreviousId(),
                                                                       simulationTestHelper);
   }

   public void testQueueWithUsingDifferentTrajectoryFrameWithoutOverride() throws Exception
   {

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;
      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();
      assertTrue(simulationTestHelper.simulateNow(0.5));

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      RigidBodyBasics chest = fullRobotModel.getChest();

      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      double trajectoryTime = 1.0;
      FrameQuaternion lookStraightAhead = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), new Quaternion());
      lookStraightAhead.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion lookLeftQuat = new Quaternion();
      lookLeftQuat.appendYawRotation(Math.PI / 8.0);
      lookLeftQuat.appendPitchRotation(Math.PI / 16.0);
      lookLeftQuat.appendRollRotation(-Math.PI / 16.0);
      FrameQuaternion lookLeft = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), lookLeftQuat);
      lookLeft.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion lookRightQuat = new Quaternion();
      lookRightQuat.appendYawRotation(-Math.PI / 8.0);
      lookRightQuat.appendPitchRotation(-Math.PI / 16.0);
      lookRightQuat.appendRollRotation(Math.PI / 16.0);
      FrameQuaternion lookRight = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), lookRightQuat);
      lookRight.changeFrame(ReferenceFrame.getWorldFrame());

      ChestTrajectoryMessage lookStraightAheadMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                          lookStraightAhead,
                                                                                                          ReferenceFrame.getWorldFrame(),
                                                                                                          pelvisZUpFrame);
      lookStraightAheadMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.OVERRIDE.toByte());
      lookStraightAheadMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookStraightAheadMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);

      ChestTrajectoryMessage lookRightMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                  lookRight,
                                                                                                  ReferenceFrame.getWorldFrame(),
                                                                                                  pelvisZUpFrame);
      lookRightMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      lookRightMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookRightMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 3, simulationTestHelper);

      ChestTrajectoryMessage LookLeftMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                 lookLeft,
                                                                                                 ReferenceFrame.getWorldFrame(),
                                                                                                 pelvisZUpFrame);
      LookLeftMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      LookLeftMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(LookLeftMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 4, simulationTestHelper);

      ChestTrajectoryMessage LookLeftMessageWithChangeTrajFrame = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                                    lookLeft,
                                                                                                                    ReferenceFrame.getWorldFrame(),
                                                                                                                    ReferenceFrame.getWorldFrame());
      LookLeftMessageWithChangeTrajFrame.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      LookLeftMessageWithChangeTrajFrame.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(LookLeftMessageWithChangeTrajFrame);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));
      RigidBodyControlMode defaultControlMode = getRobotModel().getWalkingControllerParameters().getDefaultControlModesForRigidBodies().get(chest.getName());
      if (defaultControlMode == null)
      {
         defaultControlMode = RigidBodyControlMode.JOINTSPACE;
      }
      assertEquals(defaultControlMode, EndToEndTestTools.findRigidBodyControlManagerState(chest.getName(), simulationTestHelper));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(),
                                                                       prefix,
                                                                       getExpectedTaskspaceWaypointsAfterQueueWithUsingDifferentTrajectoryFrameWithoutOverride(),
                                                                       simulationTestHelper);

      simulationTestHelper.publishToController(lookRightMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);

      simulationTestHelper.publishToController(LookLeftMessageWithChangeTrajFrame);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));

      assertEquals(defaultControlMode, EndToEndTestTools.findRigidBodyControlManagerState(chest.getName(), simulationTestHelper));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(),
                                                                       prefix,
                                                                       getExpectedTaskspaceWaypointsAfterQueueWithUsingDifferentTrajectoryFrameWithoutOverride(),
                                                                       simulationTestHelper);

      simulationTestHelper.publishToController(lookStraightAheadMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);
      LookLeftMessageWithChangeTrajFrame.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.OVERRIDE.toByte());
      LookLeftMessageWithChangeTrajFrame.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT() * 2.0));
      simulationTestHelper.publishToController(LookLeftMessageWithChangeTrajFrame);
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);

      assertTrue(simulationTestHelper.simulateNow(3.0 * trajectoryTime + 1.0));

   }

   public void testLookingLeftAndRightInVariousTrajectoryFrames() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      DRCObstacleCourseStartingLocation selectedLocation = DRCObstacleCourseStartingLocation.DEFAULT_BUT_ALMOST_PI;
      simulationTestHelper = createSimulationTestHelper(selectedLocation);
      simulationTestHelper.start();
      assertTrue(simulationTestHelper.simulateNow(0.5));

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();

      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      double trajectoryTime = 1.0;
      FrameQuaternion lookStraightAhead = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), new Quaternion());
      lookStraightAhead.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion lookLeftQuat = new Quaternion();
      lookLeftQuat.appendYawRotation(Math.PI / 8.0);
      lookLeftQuat.appendPitchRotation(Math.PI / 16.0);
      lookLeftQuat.appendRollRotation(-Math.PI / 16.0);
      FrameQuaternion lookLeft = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), lookLeftQuat);
      lookLeft.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion lookRightQuat = new Quaternion();
      lookRightQuat.appendYawRotation(-Math.PI / 8.0);
      lookRightQuat.appendPitchRotation(-Math.PI / 16.0);
      lookRightQuat.appendRollRotation(Math.PI / 16.0);
      FrameQuaternion lookRight = new FrameQuaternion(humanoidReferenceFrames.getPelvisZUpFrame(), lookRightQuat);
      lookRight.changeFrame(ReferenceFrame.getWorldFrame());

      ChestTrajectoryMessage lookStraightAheadMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                          lookStraightAhead,
                                                                                                          ReferenceFrame.getWorldFrame(),
                                                                                                          pelvisZUpFrame);
      lookStraightAheadMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      lookStraightAheadMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookStraightAheadMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));

      ChestTrajectoryMessage lookLeftMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                 lookLeft,
                                                                                                 ReferenceFrame.getWorldFrame(),
                                                                                                 pelvisZUpFrame);
      lookLeftMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      lookLeftMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookLeftMessage);
      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));

      ChestTrajectoryMessage lookRightMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                  lookRight,
                                                                                                  ReferenceFrame.getWorldFrame(),
                                                                                                  pelvisZUpFrame);
      lookRightMessage.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
      lookRightMessage.getSo3Trajectory().getQueueingProperties().setPreviousMessageId(QueueableCommand.VALID_MESSAGE_DEFAULT_ID);
      simulationTestHelper.publishToController(lookRightMessage);

      assertTrue(simulationTestHelper.simulateNow(3.0 * trajectoryTime + 1.0));
   }

   public void testQueueStoppedWithOverrideMessage() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      simulationTestHelper = createSimulationTestHelper();
      simulationTestHelper.start();

      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();

      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();

      double timePerWaypoint = 0.02;
      int numberOfTrajectoryPoints = 10;
      int numberOfMessages = 10;
      double trajectoryTime = numberOfTrajectoryPoints * timePerWaypoint;
      RigidBodyBasics chest = fullRobotModel.getChest();

      List<FrameQuaternion[]> desiredChestOrientationsList = new ArrayList<>();
      List<FrameVector3D[]> desiredChestAngularVelocitiesList = new ArrayList<>();
      List<ChestTrajectoryMessage> messageList = new ArrayList<>();

      double t = 0.0;
      double w = 2.0 * Math.PI / (trajectoryTime * numberOfMessages);
      double amp = Math.toRadians(20.0);
      long id = 4678L;

      for (int messageIndex = 0; messageIndex < numberOfMessages; messageIndex++)
      {
         FrameQuaternion[] desiredChestOrientations = new FrameQuaternion[numberOfTrajectoryPoints];
         FrameVector3D[] desiredChestAngularVelocities = new FrameVector3D[numberOfTrajectoryPoints];
         ChestTrajectoryMessage chestTrajectoryMessage = new ChestTrajectoryMessage();
         SO3TrajectoryMessage so3Trajectory = chestTrajectoryMessage.getSo3Trajectory();
         so3Trajectory.getFrameInformation().setTrajectoryReferenceFrameId(MessageTools.toFrameId(pelvisZUpFrame));
         so3Trajectory.getFrameInformation().setDataReferenceFrameId(MessageTools.toFrameId(ReferenceFrame.getWorldFrame()));

         so3Trajectory.getQueueingProperties().setMessageId(id);
         if (messageIndex > 0)
         {
            so3Trajectory.getQueueingProperties().setExecutionMode(ExecutionMode.QUEUE.toByte());
            so3Trajectory.getQueueingProperties().setPreviousMessageId(id - 1);
         }
         id++;

         for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
         {
            double tOffset = messageIndex * numberOfTrajectoryPoints * timePerWaypoint;
            t = (trajectoryPointIndex + 1) * timePerWaypoint;
            double angle = amp * Math.sin((t + tOffset) * w);
            double angleDot = w * amp * Math.cos((t + tOffset) * w);
            desiredChestOrientations[trajectoryPointIndex] = new FrameQuaternion();
            desiredChestAngularVelocities[trajectoryPointIndex] = new FrameVector3D();
            if (getAxisToMoveForQueuedMessages() == Axis3D.X)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, 0.0, angle);
               desiredChestAngularVelocities[trajectoryPointIndex].set(angleDot, 0.0, 0.0);
            }
            else if (getAxisToMoveForQueuedMessages() == Axis3D.Y)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(0.0, angle, 0.0);
               desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, angleDot, 0.0);
            }
            else if (getAxisToMoveForQueuedMessages() == Axis3D.Z)
            {
               desiredChestOrientations[trajectoryPointIndex].setYawPitchRoll(angle, 0.0, 0.0);
               desiredChestAngularVelocities[trajectoryPointIndex].set(0.0, 0.0, angleDot);
            }

            SO3TrajectoryPointMessage trajectoryPoint = so3Trajectory.getTaskspaceTrajectoryPoints().add();
            trajectoryPoint.setTime(t);
            trajectoryPoint.getOrientation().set(desiredChestOrientations[trajectoryPointIndex]);
            trajectoryPoint.getAngularVelocity().set(desiredChestAngularVelocities[trajectoryPointIndex]);
         }
         simulationTestHelper.publishToController(chestTrajectoryMessage);
         success = simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()); // Trick to get frames synchronized with the controller.
         assertTrue(success);
         humanoidReferenceFrames.updateFrames();

         for (int trajectoryPointIndex = 0; trajectoryPointIndex < numberOfTrajectoryPoints; trajectoryPointIndex++)
         {
            desiredChestOrientations[trajectoryPointIndex].changeFrame(pelvisZUpFrame);
            desiredChestAngularVelocities[trajectoryPointIndex].changeFrame(pelvisZUpFrame);
         }

         desiredChestOrientationsList.add(desiredChestOrientations);
         desiredChestAngularVelocitiesList.add(desiredChestAngularVelocities);
         messageList.add(chestTrajectoryMessage);
      }

      success = simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT());
      assertTrue(success);

      RigidBodyBasics pelvis = fullRobotModel.getPelvis();

      OneDoFJointBasics[] spineClone = MultiBodySystemFactories.cloneOneDoFJointKinematicChain(pelvis, chest);

      Random random = new Random(21651L);
      MultiBodySystemRandomTools.nextStateWithinJointLimits(random, JointStateType.CONFIGURATION, spineClone);

      RigidBodyBasics chestClone = spineClone[spineClone.length - 1].getSuccessor();
      FrameQuaternion desiredRandomChestOrientation = new FrameQuaternion(chestClone.getBodyFixedFrame());
      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion desiredOrientation = new Quaternion(desiredRandomChestOrientation);
      trajectoryTime = 0.5;
      ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                        desiredOrientation,
                                                                                                        ReferenceFrame.getWorldFrame(),
                                                                                                        pelvisZUpFrame);
      simulationTestHelper.publishToController(chestTrajectoryMessage);

      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));
      humanoidReferenceFrames.updateFrames();
      desiredRandomChestOrientation.changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());

      assertTrue(simulationTestHelper.simulateNow(simulationTestHelper.getCurrentControlDT()));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);

      assertTrue(simulationTestHelper.simulateNow(trajectoryTime + 1.0));
      humanoidReferenceFrames.updateFrames();
      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      assertSingleWaypointExecuted(desiredRandomChestOrientation, simulationTestHelper, chest, prefix);

      success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());
   }

   public void testStopAllTrajectory() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      Random random = new Random(564574L);

      simulationTestHelper = createSimulationTestHelper();
      simulationTestHelper.start();

      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();

      double trajectoryTime = 5.0;
      RigidBodyBasics pelvis = fullRobotModel.getPelvis();
      RigidBodyBasics chest = fullRobotModel.getChest();

      MovingZUpFrame pelvisZUpFrame = new MovingZUpFrame(fullRobotModel.getRootJoint().getFrameAfterJoint(), "pelvisZUpFrame");
      OneDoFJointBasics[] spineClone = MultiBodySystemFactories.cloneOneDoFJointKinematicChain(pelvis, chest);

      MultiBodySystemRandomTools.nextStateWithinJointLimits(random, JointStateType.CONFIGURATION, spineClone);

      RigidBodyBasics chestClone = spineClone[spineClone.length - 1].getSuccessor();
      FrameQuaternion desiredRandomChestOrientation = new FrameQuaternion(chestClone.getBodyFixedFrame());
      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion desiredOrientation = new Quaternion(desiredRandomChestOrientation);
      ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                        desiredOrientation,
                                                                                                        ReferenceFrame.getWorldFrame(),
                                                                                                        pelvisZUpFrame);

      pelvisZUpFrame.update();
      desiredRandomChestOrientation.changeFrame(pelvisZUpFrame);

      simulationTestHelper.publishToController(chestTrajectoryMessage);

      success = simulationTestHelper.simulateNow(trajectoryTime / 2.0);
      assertTrue(success);

      QuaternionReadOnly desiredOrientationBeforeStop = EndToEndTestTools.findFeedbackControllerDesiredOrientation(chest.getName(), simulationTestHelper);

      assertEquals(RigidBodyControlMode.TASKSPACE, EndToEndTestTools.findRigidBodyControlManagerState(chest.getName(), simulationTestHelper));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(), prefix, 2, simulationTestHelper);

      StopAllTrajectoryMessage stopAllTrajectoryMessage = new StopAllTrajectoryMessage();
      simulationTestHelper.publishToController(stopAllTrajectoryMessage);

      success = simulationTestHelper.simulateNow(1.0);
      assertTrue(success);

      QuaternionReadOnly desiredOrientationAfterStop = EndToEndTestTools.findFeedbackControllerDesiredOrientation(chest.getName(), simulationTestHelper);

      RigidBodyControlMode defaultControlMode = getRobotModel().getWalkingControllerParameters().getDefaultControlModesForRigidBodies().get(chest.getName());
      if (defaultControlMode == null)
      {
         defaultControlMode = RigidBodyControlMode.JOINTSPACE;
      }
      assertEquals(defaultControlMode, EndToEndTestTools.findRigidBodyControlManagerState(chest.getName(), simulationTestHelper));
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(chest.getName(),
                                                                       prefix,
                                                                       getExpectedTaskspaceWaypointsAfterStopAllTrajectory(),
                                                                       simulationTestHelper);

      EuclidCoreTestTools.assertEquals(desiredOrientationBeforeStop, desiredOrientationAfterStop, 1.0e-3);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());
   }

   /**
    * This test is to reproduce a bug found on Valkyrie where sending a stop all trajectory would cause
    * the robot to move the chest.
    */
   public void testStopAllTrajectoryRepeatedly() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      simulationTestHelper = createSimulationTestHelper(new FlatGroundEnvironment());
      simulationTestHelper.start();
      simulationTestHelper.setCameraFocusPosition(0.4, 0.0, 1.0);
      simulationTestHelper.setCameraPosition(0.4, 8.0, 1.0);
      assertTrue(simulationTestHelper.simulateNow(0.1));

      // Apply a push to the robot so we get some tracking error going
      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();
      CommonHumanoidReferenceFrames humanoidReferenceFrames = simulationTestHelper.getControllerReferenceFrames();
      humanoidReferenceFrames.updateFrames();
      double forceMagnitude = fullRobotModel.getTotalMass() * 0.1;
      double zOffset = 0.3;
      String pushJointName = fullRobotModel.getChest().getParentJoint().getName();
      PushRobotControllerSCS2 pushController = new PushRobotControllerSCS2(simulationTestHelper.getSimulationConstructionSet().getTime(),
                                                                           simulationTestHelper.getSimulationConstructionSet().getRobots().get(0),
                                                                           pushJointName,
                                                                           new Vector3D(0, 0, zOffset),
                                                                           1.0 / forceMagnitude);
      simulationTestHelper.addYoGraphicDefinition(pushController.getForceVizDefinition());
      pushController.applyForce(new Vector3D(1.0, 0.0, 0.0), forceMagnitude, Double.POSITIVE_INFINITY);

      // Need to hold in world to avoid error from slight robot motions.
      double trajectoryTime = 0.5;
      Quaternion desiredOrientation = new Quaternion();
      ChestTrajectoryMessage chestTrajectoryMessage = HumanoidMessageTools.createChestTrajectoryMessage(trajectoryTime,
                                                                                                        desiredOrientation,
                                                                                                        humanoidReferenceFrames.getPelvisZUpFrame());
      simulationTestHelper.publishToController(chestTrajectoryMessage);
      simulationTestHelper.simulateNow(trajectoryTime + 0.1);

      // Step the trajectory repeatedly
      for (int i = 0; i < 20; i++)
      {
         StopAllTrajectoryMessage stopMessage = new StopAllTrajectoryMessage();
         simulationTestHelper.publishToController(stopMessage);
         assertTrue(simulationTestHelper.simulateNow(0.1));
      }

      // Record the desired chest orientation (in world)
      humanoidReferenceFrames.updateFrames();
      FrameQuaternion finalOrientation = new FrameQuaternion(ReferenceFrame.getWorldFrame(),
                                                             EndToEndTestTools.findFeedbackControllerDesiredOrientation(fullRobotModel.getChest().getName(),
                                                                                                                        simulationTestHelper));
      finalOrientation.changeFrame(humanoidReferenceFrames.getPelvisZUpFrame());
      Quaternion finalDesiredChestOrientation = new Quaternion(finalOrientation);
      EuclidCoreTestTools.assertOrientation3DGeometricallyEquals(desiredOrientation, finalDesiredChestOrientation, 1.0e-4);
   }

   @Test
   public void testStreaming() throws Exception
   {
      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      Random random = new Random(54651);
      ReferenceFrame worldFrame = ReferenceFrame.getWorldFrame();

      YoRegistry testRegistry = new YoRegistry("testStreaming");

      simulationTestHelper = createSimulationTestHelper(true);
      simulationTestHelper.start();
      simulationTestHelper.getControllerRegistry().addChild(testRegistry);

      boolean success = simulationTestHelper.simulateNow(0.5);
      assertTrue(success);

      FullHumanoidRobotModel fullRobotModel = simulationTestHelper.getControllerFullRobotModel();

      YoDouble startTime = new YoDouble("startTime", testRegistry);
      YoDouble yoTime = simulationTestHelper.getHighLevelHumanoidControllerFactory().getHighLevelHumanoidControllerToolbox().getYoTime();
      startTime.set(yoTime.getValue());
      YoDouble trajectoryTime = new YoDouble("trajectoryTime", testRegistry);
      trajectoryTime.set(2.0);

      YoFrameQuaternion initialOrientation = new YoFrameQuaternion("chestInitialOrientation", worldFrame, testRegistry);
      YoFrameQuaternion finalOrientation = new YoFrameQuaternion("chestFinalOrientation", worldFrame, testRegistry);
      YoFrameQuaternion desiredOrientation = new YoFrameQuaternion("chestDesiredOrientation", worldFrame, testRegistry);
      YoFrameVector3D desiredAngularVelocity = new YoFrameVector3D("chestDesiredAngularVelocity", worldFrame, testRegistry);

      RigidBodyBasics chest = fullRobotModel.getChest();
      initialOrientation.setFromReferenceFrame(chest.getBodyFixedFrame());
      OneDoFJointBasics[] cloneOneDoFJointKinematicChain = MultiBodySystemFactories.cloneOneDoFJointKinematicChain(fullRobotModel.getPelvis(), chest);
      MultiBodySystemRandomTools.nextStateWithinJointLimits(random, JointStateType.CONFIGURATION, cloneOneDoFJointKinematicChain);
      cloneOneDoFJointKinematicChain[0].updateFramesRecursively();
      finalOrientation.setFromReferenceFrame(cloneOneDoFJointKinematicChain[cloneOneDoFJointKinematicChain.length - 1].getSuccessor().getBodyFixedFrame());

      simulationTestHelper.addRobotControllerOnControllerThread(new RobotController()
      {
         @Override
         public void initialize()
         {
         }

         private final OrientationInterpolationCalculator calculator = new OrientationInterpolationCalculator();

         @Override
         public void doControl()
         {
            double timeInTrajectory = yoTime.getValue() - startTime.getValue();
            timeInTrajectory = MathTools.clamp(timeInTrajectory, 0.0, trajectoryTime.getValue());
            double alpha = timeInTrajectory / trajectoryTime.getValue();

            desiredOrientation.interpolate(initialOrientation, finalOrientation, alpha);
            if (alpha <= 0.0 || alpha >= 1.0)
               desiredAngularVelocity.setToZero();
            else
               calculator.computeAngularVelocity(desiredAngularVelocity, initialOrientation, finalOrientation, 1.0 / trajectoryTime.getValue());
            ChestTrajectoryMessage message = HumanoidMessageTools.createChestTrajectoryMessage(0.0, desiredOrientation, desiredAngularVelocity, worldFrame);
            message.getSo3Trajectory().getQueueingProperties().setExecutionMode(ExecutionMode.STREAM.toByte());
            message.getSo3Trajectory().getQueueingProperties().setStreamIntegrationDuration(0.01);
            simulationTestHelper.publishToController(message);
         }

         @Override
         public YoRegistry getYoRegistry()
         {
            return null;
         }

         @Override
         public String getDescription()
         {
            return RobotController.super.getDescription();
         }

         @Override
         public String getName()
         {
            return RobotController.super.getName();
         }
      });

      success = simulationTestHelper.simulateNow(0.5 * trajectoryTime.getValue());
      assertTrue(success);

      SO3TrajectoryPoint currentDesiredTrajectoryPoint = findCurrentDesiredTrajectoryPoint(simulationTestHelper, chest);
      double desiredEpsilon = 6.0e-3;

      EuclidCoreTestTools.assertOrientation3DGeometricallyEquals(desiredOrientation, currentDesiredTrajectoryPoint.getOrientation(), desiredEpsilon);
      EuclidCoreTestTools.assertEquals(desiredAngularVelocity, currentDesiredTrajectoryPoint.getAngularVelocity(), desiredEpsilon);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-2, getRobotModel().getJointMap().getSpineJointNames());

      success = simulationTestHelper.simulateNow(0.5 * trajectoryTime.getValue() + 1.5);
      assertTrue(success);

      currentDesiredTrajectoryPoint = findCurrentDesiredTrajectoryPoint(simulationTestHelper, chest);
      desiredEpsilon = 1.0e-7;

      EuclidCoreTestTools.assertOrientation3DGeometricallyEquals(desiredOrientation, currentDesiredTrajectoryPoint.getOrientation(), desiredEpsilon);
      EuclidCoreTestTools.assertEquals(desiredAngularVelocity, currentDesiredTrajectoryPoint.getAngularVelocity(), desiredEpsilon);
      assertControlErrorIsLow(simulationTestHelper, chest, 1.0e-3, getRobotModel().getJointMap().getSpineJointNames());
   }

   public static Vector3D findControlErrorRotationVector(YoVariableHolder scs, RigidBodyBasics chest)
   {
      String chestPrefix = chest.getName();
      String namespace = FeedbackControllerToolbox.class.getSimpleName();
      String varName = chestPrefix + "ErrorRotationVector";
      return EndToEndTestTools.findVector3D(namespace, varName, scs);
   }

   public static SO3TrajectoryPoint findTrajectoryPoint(int trajectoryPointIndex, YoVariableHolder scs, RigidBodyBasics chestRigidBody)
   {
      String chestPrefix = chestRigidBody.getName();
      String orientationTrajectoryName = chestPrefix + MultipleWaypointsOrientationTrajectoryGenerator.class.getSimpleName();

      String suffix = "AtWaypoint" + trajectoryPointIndex;

      String timeName = chestPrefix + "Time";
      String orientationName = chestPrefix + "Orientation";
      String angularVelocityName = chestPrefix + "AngularVelocity";

      SO3TrajectoryPoint simpleSO3TrajectoryPoint = new SO3TrajectoryPoint();
      simpleSO3TrajectoryPoint.setTime(scs.findVariable(orientationTrajectoryName, timeName + suffix).getValueAsDouble());
      simpleSO3TrajectoryPoint.getOrientation().set((Orientation3DReadOnly) EndToEndTestTools.findQuaternion(orientationTrajectoryName, orientationName, suffix, scs));
      simpleSO3TrajectoryPoint.getAngularVelocity().set(EndToEndTestTools.findVector3D(orientationTrajectoryName, angularVelocityName, suffix, scs));
      return simpleSO3TrajectoryPoint;
   }

   public static SO3TrajectoryPoint findCurrentDesiredTrajectoryPoint(YoVariableHolder scs, RigidBodyBasics chest)
   {
      SO3TrajectoryPoint simpleSO3TrajectoryPoint = new SO3TrajectoryPoint();
      simpleSO3TrajectoryPoint.getOrientation().set((Orientation3DReadOnly) EndToEndTestTools.findFeedbackControllerDesiredOrientation(chest.getName(), scs));
      simpleSO3TrajectoryPoint.getAngularVelocity().set(EndToEndTestTools.findFeedbackControllerDesiredAngularVelocity(chest.getName(), scs));
      return simpleSO3TrajectoryPoint;
   }

   public static void assertControlErrorIsLow(YoVariableHolder scs, RigidBodyBasics chest, double errorTolerance)
   {
      assertControlErrorIsLow(scs, chest, errorTolerance, null);
   }

   public static void assertControlErrorIsLow(YoVariableHolder scs, RigidBodyBasics chest, double errorTolerance, SpineJointName[] spineJointNames)
   {
      Vector3D error = findControlErrorRotationVector(scs, chest);
      if (spineJointNames != null)
         error = maskVectorWithActuation(error, spineJointNames);
      boolean isErrorLow = error.norm() <= errorTolerance;
      assertTrue(isErrorLow, "Error: " + error.norm() + ", wanted less than " + errorTolerance);
   }

   public static Vector3D maskVectorWithActuation(Vector3DReadOnly vector, SpineJointName[] spineJointNames)
   {
      Vector3D maskedVector = new Vector3D(vector);
      if (!Arrays.asList(spineJointNames).contains(SpineJointName.SPINE_ROLL))
         maskedVector.setX(0.0);
      if (!Arrays.asList(spineJointNames).contains(SpineJointName.SPINE_PITCH))
         maskedVector.setY(0.0);
      if (!Arrays.asList(spineJointNames).contains(SpineJointName.SPINE_YAW))
         maskedVector.setZ(0.0);
      return maskedVector;
   }


   public static void assertSingleWaypointExecuted(FrameQuaternion desiredOrientation, YoVariableHolder scs, RigidBodyBasics body, String prefix)
   {
      EndToEndTestTools.assertTotalNumberOfWaypointsInTaskspaceManager(body.getName(), prefix, 2, scs);

      QuaternionReadOnly controllerDesiredOrientation = EndToEndTestTools.findFeedbackControllerDesiredOrientation(body.getName(), scs);
      FrameQuaternion controllerDesiredFrameOrientation = new FrameQuaternion(ReferenceFrame.getWorldFrame(), controllerDesiredOrientation);
      controllerDesiredFrameOrientation.changeFrame(desiredOrientation.getReferenceFrame());

      EuclidCoreTestTools.assertEquals(desiredOrientation, controllerDesiredFrameOrientation, EPSILON_FOR_DESIREDS);
   }

   @BeforeEach
   public void showMemoryUsageBeforeTest()
   {
      MemoryTools.printCurrentMemoryUsageAndReturnUsedMemoryInMB(getClass().getSimpleName() + " before test.");
   }

   @AfterEach
   public void destroySimulationAndRecycleMemory()
   {
      CITools.reportTestFinishedMessage(simulationTestingParameters.getShowWindows());

      // Do this here in case a test fails. That way the memory will be recycled.
      if (simulationTestHelper != null)
      {
         simulationTestHelper.finishTest();
         simulationTestHelper = null;
      }

      MemoryTools.printCurrentMemoryUsageAndReturnUsedMemoryInMB(getClass().getSimpleName() + " after test.");
   }

   public static void main(String[] args)
   {
      RigidBodyTransform t1 = new RigidBodyTransform();
      Vector3D rotationVector = new Vector3D();
      DMatrixRMaj rotationVectorMatrix = new DMatrixRMaj(3, 1);

      t1.appendYawRotation(Math.PI / 8.0);
      t1.getRotation().getRotationVector(rotationVector);
      rotationVector.get(rotationVectorMatrix);

      SelectionMatrix3D selectionMatrix3d = new SelectionMatrix3D();
      selectionMatrix3d.selectZAxis(false);
      DMatrixRMaj selectionMatrix = new DMatrixRMaj(3, 3);
      selectionMatrix3d.getFullSelectionMatrixInFrame(null, selectionMatrix);

      DMatrixRMaj result = new DMatrixRMaj(3, 1);
      CommonOps_DDRM.mult(selectionMatrix, rotationVectorMatrix, result);

      System.out.println(result);
      rotationVector.set(result);
      RotationMatrix rm = new RotationMatrix(rotationVector);
      System.out.println(rm);
   }
}

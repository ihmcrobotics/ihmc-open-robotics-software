package us.ihmc.zulu;

import static org.junit.jupiter.api.Assertions.*;

import controller_msgs.*;
import gnu.trove.list.array.TIntArrayList;
import ihmc_common_msgs.SE3TrajectoryMessage;
import ihmc_common_msgs.SE3TrajectoryPointMessage;
import org.ejml.data.DMatrixRMaj;
import org.ejml.dense.row.decomposition.bidiagonal.BidiagonalDecompositionRow_DDRM;
import org.ejml.dense.row.decomposition.chol.CholeskyDecompositionCommon_DDRM;
import org.ejml.dense.row.decomposition.lu.LUDecompositionBase_DDRM;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import us.ihmc.avatar.AvatarControllerThread;
import us.ihmc.avatar.AvatarEstimatorThread;
import us.ihmc.avatar.drcRobot.DRCRobotModel;
import us.ihmc.avatar.drcRobot.RobotTarget;
import us.ihmc.avatar.testTools.scs2.SCS2AvatarTestingSimulation;
import us.ihmc.avatar.testTools.scs2.SCS2AvatarTestingSimulationFactory;
import us.ihmc.commons.PrintTools;
import us.ihmc.commons.RandomNumbers;
import us.ihmc.commons.allocations.AllocationProfiler;
import us.ihmc.commons.allocations.AllocationRecord;
import us.ihmc.commonWalkingControlModules.heightPlanning.SplinedHeightTrajectory;
import us.ihmc.commonWalkingControlModules.messageHandlers.WalkingMessageHandler;
import us.ihmc.commons.lists.RecyclingArrayList;
import us.ihmc.communication.controllerAPI.StatusMessageOutputManager;
import us.ihmc.euclid.geometry.BoundingBox3D;
import us.ihmc.euclid.geometry.ConvexPolygon2D;
import us.ihmc.robotics.geometry.ConvexPolygonConstructorFromInteriorOfRays;
import us.ihmc.robotics.geometry.ConvexPolygonScaler;
import us.ihmc.robotics.geometry.StringStretcher2d;
import us.ihmc.euclid.referenceFrame.*;
import us.ihmc.euclid.tools.EuclidCoreRandomTools;
import us.ihmc.euclid.tuple3D.Point3D;
import us.ihmc.euclid.tuple4D.Quaternion;
import us.ihmc.graphicsDescription.MeshDataGenerator;
import us.ihmc.humanoidRobotics.communication.packets.HumanoidMessageTools;
import us.ihmc.humanoidRobotics.frames.HumanoidReferenceFrames;
import us.ihmc.jMonkeyEngineToolkit.jme.JMEGraphicsObject;
import us.ihmc.log.LogTools;
import us.ihmc.mecano.frames.MovingReferenceFrame;
import us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics;
import us.ihmc.mecano.multiBodySystem.interfaces.RigidBodyBasics;
import us.ihmc.mecano.tools.JointStateType;
import us.ihmc.mecano.tools.MultiBodySystemFactories;
import us.ihmc.mecano.tools.MultiBodySystemRandomTools;
import us.ihmc.mecano.tools.MultiBodySystemTools;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotics.robotSide.RobotSide;
import us.ihmc.simulationConstructionSetTools.tools.CITools;
import us.ihmc.simulationConstructionSetTools.util.environments.FlatGroundEnvironment;
import us.ihmc.simulationconstructionset.dataBuffer.MirroredYoVariableRegistry;
import us.ihmc.simulationconstructionset.util.simulationTesting.SimulationTestingParameters;
import us.ihmc.tools.MemoryTools;

import java.util.List;
import java.util.Random;

public class ZuluAllocationTest
{
   private static final SimulationTestingParameters simulationTestingParameters = SimulationTestingParameters.createFromSystemProperties();
   static
   {
      simulationTestingParameters.setCreateGUI(false);
      simulationTestingParameters.setKeepSCSUp(false);
   }

   private SCS2AvatarTestingSimulation testHelper;
   private final AllocationProfiler allocationProfiler = new AllocationProfiler();

   @BeforeEach
   public void before()
   {
      MemoryTools.printCurrentMemoryUsageAndReturnUsedMemoryInMB(getClass().getSimpleName() + " before test.");

      AllocationProfiler.checkInstrumentation();

      allocationProfiler.includeAllocationsInsideClass(AvatarControllerThread.class.getName()); // only testing these classes!
      allocationProfiler.includeAllocationsInsideClass(AvatarEstimatorThread.class.getName()); // only testing these classes!
      allocationProfiler.excludeAllocationsInsideClass(MirroredYoVariableRegistry.class.getName());
      allocationProfiler.excludeAllocationsInsideClass(MeshDataGenerator.class.getName());
      allocationProfiler.excludeAllocationsInsideClass(JMEGraphicsObject.class.getName());
      allocationProfiler.excludeAllocationsInsideClass(StatusMessageOutputManager.class.getName()); // fix this

      // These methods are "safe" as they will only allocate to increase their capacity.
      allocationProfiler.excludeAllocationsInsideMethod(DMatrixRMaj.class.getName() + ".reshape");
      allocationProfiler.excludeAllocationsInsideMethod(TIntArrayList.class.getName() + ".ensureCapacity");
      allocationProfiler.excludeAllocationsInsideMethod(ConvexPolygon2D.class.getName() + ".setOrCreate");
      allocationProfiler.excludeAllocationsInsideMethod(FrameConvexPolygon2D.class.getName() + ".setOrCreate");
      allocationProfiler.excludeAllocationsInsideMethod(RecyclingArrayList.class.getName() + ".ensureCapacity");
      allocationProfiler.excludeAllocationsInsideMethod(LUDecompositionBase_DDRM.class.getName() + ".decomposeCommonInit");
      allocationProfiler.excludeAllocationsInsideMethod(CholeskyDecompositionCommon_DDRM.class.getName() + ".decompose");
      allocationProfiler.excludeAllocationsInsideMethod(BidiagonalDecompositionRow_DDRM.class.getName() + ".init");
      allocationProfiler.excludeAllocationsInsideMethod("org.ejml.sparse.csc.decomposition.lu.LuUpLooking_DSCC.initialize");
      // AsyncROS2Publisher queue slots grow IDL sequences and pool elements once on first use of each slot.
      allocationProfiler.excludeAllocationsInsideMethod("us.ihmc.fastddsjava.cdr.idl.IDLObjectSequence.ensureMinCapacity");
      allocationProfiler.excludeAllocationsInsideMethod("us.ihmc.fastddsjava.cdr.idl.IDLObjectSequence.newInstance");
      allocationProfiler.excludeAllocationsInsideMethod("us.ihmc.fastddsjava.cdr.idl.IDLFloatSequence.ensureMinCapacity");
      allocationProfiler.excludeAllocationsInsideMethod("us.ihmc.fastddsjava.cdr.idl.IDLDoubleSequence.ensureMinCapacity");
      allocationProfiler.excludeAllocationsInsideMethod("us.ihmc.fastddsjava.cdr.idl.IDLLongSequence.ensureMinCapacity");
      allocationProfiler.excludeAllocationsInsideMethod("us.ihmc.fastddsjava.cdr.idl.IDLShortSequence.ensureMinCapacity");
      allocationProfiler.excludeAllocationsInsideMethod("us.ihmc.fastddsjava.cdr.idl.IDLStringSequence.ensureMinCapacity");
      // Omit objects in expanding recycling array lists
      allocationProfiler.excludeAllocationsInsideClass(StringStretcher2d.class.getName());
      allocationProfiler.excludeAllocationsInsideClass(ConvexPolygonScaler.class.getName());
      allocationProfiler.excludeAllocationsInsideClass(ConvexPolygonConstructorFromInteriorOfRays.class.getName());
      allocationProfiler.excludeAllocationsInsideClass(WalkingMessageHandler.class.getName());
      allocationProfiler.excludeAllocationsInsideClass(SplinedHeightTrajectory.class.getName());

      // Ignore the following methods as they are related to printouts.
      allocationProfiler.excludeAllocationsInsideMethod(Throwable.class.getName() + ".printStackTrace");
      allocationProfiler.excludeAllocationsInsideMethod(PrintTools.class.getName() + ".print");
      allocationProfiler.excludeAllocationsInsideMethod(LogTools.class.getName() + ".warn");

      CITools.reportTestStartedMessage(simulationTestingParameters.getShowWindows());

      setup();
   }

   @Test
   @Tag("allocation-slow")
   public void testForAllocationsStanding()
   {
      testInternal(() ->
      {
         try
         {
            testHelper.simulateNow(0.25);
         }
         catch (Exception e)
         {
            fail(e.getMessage());
         }
      });
   }

   @Test
   @Tag("allocation-slow-2")
   public void testForAllocationsWalking()
   {
      double defaultSwingDuration = 0.5;
      double defaultTransferDuration = 0.1;

      int warmupSteps = 4;
      testHelper.publishToController(createFootsteps(warmupSteps, defaultSwingDuration, defaultTransferDuration, 0.0, 0.0));
      testHelper.simulateNow(3.0);

      int steps = 4;
      FootstepDataListMessage footsteps = createFootsteps(steps, defaultSwingDuration, defaultTransferDuration, 0.0, 0.3);

      testInternal(() ->
      {
         try
         {
            testHelper.publishToController(footsteps);
            testHelper.simulateNow(4.0);
         }
         catch (Exception e)
         {
            fail(e.getMessage());
         }
      });

      testHelper.assertRobotsRootJointIsInBoundingBox(new BoundingBox3D(0.9, -0.1, 0.0, 1.1, 0.1, 5.0));
   }

   @Test
   @Tag("allocation-slow")
   public void testForAllocationsDuringPelvisMotion()
   {
      Random random = new Random(42884L);
      double minMax = 0.05;
      double timeStep = 0.1;
      double duration = 1.0;
      PelvisTrajectoryMessage message = createPelvisTrajectory(random, minMax, timeStep, duration);

      testInternal(() ->
      {
         try
         {
            testHelper.publishToController(message);
            testHelper.simulateNow(duration + 0.25);
         }
         catch (Exception e)
         {
            fail(e.getMessage());
         }
      });
   }

   @Test
   @Tag("allocation-slow")
   public void testForAllocationsWithPelvisUserControl()
   {
      Random random = new Random(4281284L);
      double minMax = 0.05;
      double timeStep = 0.1;
      double duration = 1.0;
      PelvisTrajectoryMessage message = createPelvisTrajectory(random, minMax, timeStep, duration);

      message.setEnableUserPelvisControl(true);
      message.setEnableUserPelvisControlDuringWalking(true);

      testInternal(() ->
      {
         try
         {
            testHelper.publishToController(message);
            testHelper.simulateNow(duration + 0.25);
         }
         catch (Exception e)
         {
            fail(e.getMessage());
         }
      });
   }

   @Test
   @Tag("allocation-slow")
   public void testForAllocationsDuringArmMotion()
   {
      Random random = new Random(4281284L);
      double duration = 0.3;
      ArmTrajectoryMessage message = createArmTrajectory(random, duration);

      testInternal(() ->
      {
         try
         {
            testHelper.publishToController(message);
            testHelper.simulateNow(duration + 0.25);
         }
         catch (Exception e)
         {
            fail(e.getMessage());
         }
      });
   }

   @Test
   @Tag("allocation-slow")
   public void testForAllocationsDuringChestMotion()
   {
      Random random = new Random(4281284L);
      double duration = 0.3;
      ChestTrajectoryMessage message = createChestTrajectory(random, duration);

      testInternal(() ->
      {
         try
         {
            testHelper.publishToController(message);
            testHelper.simulateNow(duration + 0.25);
         }
         catch (Exception e)
         {
            fail(e.getMessage());
         }
      });
   }

   private ChestTrajectoryMessage createChestTrajectory(Random random, double duration)
   {
      FullHumanoidRobotModel fullRobotModel = testHelper.getControllerFullRobotModel();
      HumanoidReferenceFrames humanoidReferenceFrames = new HumanoidReferenceFrames(fullRobotModel);
      ReferenceFrame pelvisZUpFrame = humanoidReferenceFrames.getPelvisZUpFrame();
      humanoidReferenceFrames.updateFrames();

      RigidBodyBasics pelvis = fullRobotModel.getPelvis();
      RigidBodyBasics chest = fullRobotModel.getChest();
      OneDoFJointBasics[] spineClone = MultiBodySystemFactories.cloneOneDoFJointKinematicChain(pelvis, chest);
      MultiBodySystemRandomTools.nextStateWithinJointLimits(random, JointStateType.CONFIGURATION, spineClone);
      RigidBodyBasics chestClone = spineClone[spineClone.length - 1].getSuccessor();
      FrameQuaternion desiredRandomChestOrientation = new FrameQuaternion(chestClone.getBodyFixedFrame());
      desiredRandomChestOrientation.changeFrame(ReferenceFrame.getWorldFrame());

      Quaternion desiredOrientation = new Quaternion(desiredRandomChestOrientation);
      ChestTrajectoryMessage message = HumanoidMessageTools.createChestTrajectoryMessage(duration,
                                                                                         desiredOrientation,
                                                                                         ReferenceFrame.getWorldFrame(),
                                                                                         pelvisZUpFrame);
      return message;
   }

   private ArmTrajectoryMessage createArmTrajectory(Random random, double duration)
   {
      FullHumanoidRobotModel fullRobotModel = testHelper.getControllerFullRobotModel();
      RigidBodyBasics chest = fullRobotModel.getChest();
      RigidBodyBasics hand = fullRobotModel.getHand(RobotSide.LEFT);
      OneDoFJointBasics[] armJoints = MultiBodySystemTools.createOneDoFJointPath(chest, hand);
      double[] desiredJointPositions = new double[armJoints.length];
      for (int i = 0; i < armJoints.length; i++)
      {
         OneDoFJointBasics joint = armJoints[i];
         desiredJointPositions[i] = RandomNumbers.nextDouble(random, joint.getJointLimitLower(), joint.getJointLimitUpper());
      }
      ArmTrajectoryMessage message = HumanoidMessageTools.createArmTrajectoryMessage(RobotSide.LEFT, duration, desiredJointPositions);
      return message;
   }

   private PelvisTrajectoryMessage createPelvisTrajectory(Random random, double minMax, double timeStep, double duration)
   {
      RigidBodyBasics pelvis = testHelper.getControllerFullRobotModel().getPelvis();
      MovingReferenceFrame pelvisFrame = pelvis.getParentJoint().getFrameAfterJoint();
      SE3TrajectoryMessage trajectory = new SE3TrajectoryMessage();
      for (double time = 0.0; time <= duration; time += timeStep)
      {
         FramePoint3D position = new FramePoint3D(pelvisFrame, EuclidCoreRandomTools.nextPoint3D(random, minMax));
         FrameQuaternion orientation = new FrameQuaternion(pelvisFrame, EuclidCoreRandomTools.nextQuaternion(random, minMax));
         FrameVector3D linearVelocity = new FrameVector3D(pelvisFrame, EuclidCoreRandomTools.nextPoint3D(random, minMax));
         FrameVector3D angularVelocity = new FrameVector3D(pelvisFrame, EuclidCoreRandomTools.nextPoint3D(random, minMax));
         position.changeFrame(ReferenceFrame.getWorldFrame());
         orientation.changeFrame(ReferenceFrame.getWorldFrame());
         linearVelocity.changeFrame(ReferenceFrame.getWorldFrame());
         angularVelocity.changeFrame(ReferenceFrame.getWorldFrame());
         SE3TrajectoryPointMessage trajectoryPoint = HumanoidMessageTools.createSE3TrajectoryPointMessage(time,
                                                                                                          position,
                                                                                                          orientation,
                                                                                                          linearVelocity,
                                                                                                          angularVelocity);
         trajectory.getTaskspaceTrajectoryPoints().add().set(trajectoryPoint);
      }

      PelvisTrajectoryMessage message = new PelvisTrajectoryMessage();
      message.getSe3Trajectory().set(trajectory);
      return message;
   }

   private FootstepDataListMessage createFootsteps(int steps, double defaultSwingDuration, double defaultTransferDuration, double xLocation, double stepLength)
   {
      RobotSide robotSide = RobotSide.LEFT;
      FootstepDataListMessage footstepListMessage = new FootstepDataListMessage();
      footstepListMessage.setDefaultSwingDuration(defaultSwingDuration);
      footstepListMessage.setDefaultTransferDuration(defaultTransferDuration);
      footstepListMessage.setFinalTransferDuration(defaultTransferDuration);
      for (int i = 0; i < steps; i++)
      {
         xLocation += stepLength;
         FootstepDataMessage footstepMessage = footstepListMessage.getFootstepDataList().add();
         footstepMessage.getLocation().set(new Point3D(xLocation, robotSide.negateIfRightSide(0.15), 0.0));
         footstepMessage.getOrientation().set(new Quaternion());
         footstepMessage.setRobotSide(robotSide.toByte());
         robotSide = robotSide.getOppositeSide();
      }
      return footstepListMessage;
   }

   private void setup()
   {
      DRCRobotModel robotModel = new ZuluRobotModel(ZuluVersion.V1_FULL_ROBOT, RobotTarget.SCS);
      testHelper = SCS2AvatarTestingSimulationFactory.createDefaultTestSimulation(robotModel, new FlatGroundEnvironment(), simulationTestingParameters);
      testHelper.start();
      testHelper.simulateNow(0.25);
   }

   private void testInternal(Runnable whatToTestFor)
   {
      List<AllocationRecord> allocations = allocationProfiler.recordAllocations(whatToTestFor);

      if (!allocations.isEmpty())
      {
         allocations.forEach(System.out::println);
         fail("Found allocations in the controller.");
      }
   }

   @AfterEach
   public void destroySimulationAndRecycleMemory()
   {
      CITools.reportTestFinishedMessage(simulationTestingParameters.getShowWindows());

      if (testHelper != null)
      {
         testHelper.finishTest();
         testHelper = null;
      }
   }
}

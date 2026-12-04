package us.ihmc.avatar;

import controller_msgs.ControllerCrashNotificationPacket;
import gnu.trove.map.TObjectDoubleMap;
import org.apache.commons.lang3.tuple.ImmutablePair;
import us.ihmc.commonWalkingControlModules.barrierScheduler.context.HumanoidRobotContextData;
import us.ihmc.commonWalkingControlModules.barrierScheduler.context.HumanoidRobotContextTools;
import us.ihmc.commonWalkingControlModules.controllerCore.command.lowLevel.LowLevelOneDoFJointDesiredDataHolder;
import us.ihmc.commonWalkingControlModules.highLevelHumanoidControl.factories.HighLevelHumanoidControllerFactory;
import us.ihmc.commons.lists.PairList;
import us.ihmc.communication.packets.ControllerCrashLocation;
import us.ihmc.communication.packets.MessageTools;
import us.ihmc.euclid.tools.EuclidCoreTools;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.graphicsDescription.yoGraphics.YoGraphicsListRegistry;
import us.ihmc.humanoidRobotics.communication.packets.dataobjects.HighLevelControllerName;
import us.ihmc.stateEstimation.invariantEstimator.InvariantMainStateEstimator;
import us.ihmc.humanoidRobotics.communication.packets.sensing.StateEstimatorMode;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotics.SCS2YoGraphicHolder;
import us.ihmc.robotics.controllers.ControllerStateChangedListener;
import us.ihmc.robotics.robotController.ModularRobotController;
import us.ihmc.robotics.sensors.ForceSensorDataHolder;
import us.ihmc.robotics.time.ExecutionTimer;
import us.ihmc.scs2.definition.yoGraphic.YoGraphicGroupDefinition;
import us.ihmc.sensorProcessing.model.RobotMotionStatus;
import us.ihmc.sensorProcessing.simulatedSensors.SensorReader;
import us.ihmc.stateEstimation.humanoid.StateEstimatorController;
import us.ihmc.stateEstimation.humanoid.kinematicsBasedStateEstimation.ForceSensorCalibrationModule;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;

public class AvatarEstimatorThread extends ModularRobotController implements SCS2YoGraphicHolder
{
   private final YoRegistry estimatorRegistry;
   private final YoBoolean firstTick;

   private final SensorReader sensorReader;
   private final FullHumanoidRobotModel estimatorFullRobotModel;
   private final StateEstimatorController mainStateEstimator;
   private final PairList<BooleanSupplier, StateEstimatorController> secondaryStateEstimators;

   private final RigidBodyTransform rootToWorldTransform = new RigidBodyTransform();

   private final HumanoidRobotContextData humanoidRobotContextData;

   private final List<Runnable> runnables = new ArrayList<>();
   private final ROS2Publisher<ControllerCrashNotificationPacket> controllerCrashPublisher;

   private final ExecutionTimer estimatorThreadTimer;

   public AvatarEstimatorThread(SensorReader sensorReader,
                                FullHumanoidRobotModel estimatorFullRobotModel,
                                HumanoidRobotContextData humanoidRobotContextData,
                                StateEstimatorController mainStateEstimator,
                                PairList<BooleanSupplier, StateEstimatorController> secondaryStateEstimators,
                                ROS2Publisher<ControllerCrashNotificationPacket> controllerCrashPublisher,
                                YoRegistry estimatorRegistry)
   {
      super("EstimatorController");

      this.sensorReader = sensorReader;
      this.estimatorFullRobotModel = estimatorFullRobotModel;
      this.humanoidRobotContextData = humanoidRobotContextData;
      this.mainStateEstimator = mainStateEstimator;
      this.secondaryStateEstimators = secondaryStateEstimators;
      this.controllerCrashPublisher = controllerCrashPublisher;
      this.estimatorRegistry = estimatorRegistry;

      // This is to preserve the registry hierarchy for the parameters to work
      estimatorRegistry.addChild(super.getYoRegistry());

      if (mainStateEstimator != null)
         addRobotController(mainStateEstimator);

      for (int i = 0; i < secondaryStateEstimators.size(); i++)
      {
         addRobotController(secondaryStateEstimators.get(i).getRight());
      }

      estimatorThreadTimer = new ExecutionTimer("estimatorThreadTimer", super.getYoRegistry());

      firstTick = new YoBoolean("firstTick", estimatorRegistry);
      firstTick.set(true);
   }

   public void run()
   {
      estimatorThreadTimer.startMeasurement();

      try
      {
         // In the case the SensorReader.compute() does fill the sensor data, it has to be called before initialize of the state estimator.
         sensorReader.compute(humanoidRobotContextData.getTimestamp(), humanoidRobotContextData.getSensorDataContext());

         if (firstTick.getBooleanValue())
         {
            initialize();

            firstTick.set(false);
         }

         for (int i = 0; i < secondaryStateEstimators.size(); i++)
         {
            estimatorFullRobotModel.getRootJoint().getJointConfiguration(rootToWorldTransform);
            if (secondaryStateEstimators.get(i).getLeft().getAsBoolean())
               secondaryStateEstimators.get(i).getRight().initializeEstimator(rootToWorldTransform);
         }

         doControl();

         for (int i = 0; i < runnables.size(); i++)
         {
            runnables.get(i).run();
         }

         HumanoidRobotContextTools.updateContext(estimatorFullRobotModel, humanoidRobotContextData.getProcessedJointData());
         humanoidRobotContextData.setEstimatorRan(!firstTick.getValue());
      }
      catch (Throwable e)
      {
         if (controllerCrashPublisher != null)
         {
            controllerCrashPublisher.publish(MessageTools.createControllerCrashNotificationPacket(ControllerCrashLocation.ESTIMATOR_RUN, e));
         }
         throw new RuntimeException(e);
      }

      estimatorThreadTimer.stopMeasurement();
   }

   public void initializeStateEstimators(RigidBodyTransform rootJointTransform, TObjectDoubleMap<String> jointPositions)
   {
      sensorReader.initialize();

      if (mainStateEstimator != null)
         mainStateEstimator.initializeEstimator(rootJointTransform, jointPositions);

      for (int i = 0; i < secondaryStateEstimators.size(); i++)
      {
         secondaryStateEstimators.get(i).getRight().initializeEstimator(rootJointTransform, jointPositions);
      }

      firstTick.set(true);
      humanoidRobotContextData.setControllerRan(false);
      humanoidRobotContextData.setEstimatorRan(false);

      LowLevelOneDoFJointDesiredDataHolder jointDesiredOutputList = humanoidRobotContextData.getJointDesiredOutputList();

      for (int i = 0; i < jointDesiredOutputList.getNumberOfJointsWithDesiredOutput(); i++)
      {
         jointDesiredOutputList.getJointDesiredOutput(i).clear();
      }

      // The context data lives outside YoVariables; bring it back to its initial state so the first
      // estimator and controller ticks do not consume stale measurements, e.g. mid-gait wrenches
      // after the simulation has been reset to its initial state.
      ForceSensorDataHolder forceSensorDataHolder = humanoidRobotContextData.getForceSensorDataHolder();
      for (int i = 0; i < forceSensorDataHolder.getNumberOfForceSensors(); i++)
      {
         forceSensorDataHolder.getForceSensorDatas().get(i).setWrench(EuclidCoreTools.zeroVector3D, EuclidCoreTools.zeroVector3D);
      }
      humanoidRobotContextData.getCenterOfMassDataHolder().clear();
      humanoidRobotContextData.getRobotMotionStatusHolder().setCurrentRobotMotionStatus(RobotMotionStatus.UNKNOWN);
   }

   public void requestReinitializeEstimator()
   {
      if (mainStateEstimator != null)
         mainStateEstimator.requestReinitializeEstimator();
   }

   public void requestReinitializeEstimatorToWorldOrigin()
   {
      if (mainStateEstimator != null)
         mainStateEstimator.requestReinitializeEstimatorToWorldOrigin();
   }

   public void setupHighLevelControllerCallback(HighLevelHumanoidControllerFactory controllerFactory,
                                                Map<HighLevelControllerName, StateEstimatorMode> stateModeMap)
   {
      controllerFactory.attachControllerStateChangedListener(new ControllerStateChangedListener()
      {
         @Override
         public void controllerStateHasChanged(Enum<?> oldState, Enum<?> newState)
         {
            StateEstimatorMode requestedMode = stateModeMap.get(newState);
            if (requestedMode != null)
               mainStateEstimator.requestStateEstimatorMode(requestedMode);
         }
      });
      attachControllerStateToMainEstimator(controllerFactory);
   }

   /**
    * Tells the main estimator which high-level controller state is active, where it needs it: the invariant main
    * estimator's controller-facing hip/knee filter is off in the RL controller states by default
    * ({@code controllerFacingQdFilterInRL}). The hardware path calls this from {@link #setupHighLevelControllerCallback};
    * a simulation calls it directly.
    */
   public void attachControllerStateToMainEstimator(HighLevelHumanoidControllerFactory controllerFactory)
   {
      InvariantMainStateEstimator invariantMainStateEstimator;
      if (mainStateEstimator instanceof InvariantMainStateEstimator invariant)
         invariantMainStateEstimator = invariant;
      else if (mainStateEstimator instanceof us.ihmc.stateEstimation.invariantEstimator.InvariantWithFallbackStateEstimator fallback)
         invariantMainStateEstimator = fallback.getInvariantEstimator();
      else
         return;
      controllerFactory.attachControllerStateChangedListener((oldState, newState) -> invariantMainStateEstimator.setRLControllerStateActive(
            isRLControllerState(newState)));
   }

   /** The states that run an RL policy, or blend into or out of one. */
   public static boolean isRLControllerState(Enum<?> state)
   {
      return state == HighLevelControllerName.RL_TRANSITION_STATE || state == HighLevelControllerName.RL_CONTROL || state == HighLevelControllerName.EXIT_RL;
   }

   public void addEstimatorRunnable(Runnable runnable)
   {
      this.runnables.add(runnable);
   }

   @Deprecated // TODO: Split up the sensor reader and move the part needed outside out of this class!
   public SensorReader getSensorReader()
   {
      return sensorReader;
   }

   public FullHumanoidRobotModel getFullRobotModel()
   {
      return estimatorFullRobotModel;
   }

   /**
    * @return the main state estimator controller driving the root joint (e.g. the DRC estimator, or
    *         {@code InvariantMainStateEstimator} when the invariant InEKF has been promoted to main).
    *         Exposed so external comparators (e.g. against simulation ground truth) can reach the
    *         estimator regardless of which implementation owns the root. May be {@code null}.
    */
   public StateEstimatorController getMainStateEstimator()
   {
      return mainStateEstimator;
   }

   @Override
   public YoRegistry getYoRegistry()
   {
      return estimatorRegistry;
   }


   @Override
   public YoGraphicGroupDefinition getSCS2YoGraphics()
   {
      YoGraphicGroupDefinition group = new YoGraphicGroupDefinition(getClass().getSimpleName());
      if (mainStateEstimator != null)
         group.addChild(mainStateEstimator.getSCS2YoGraphics());
      for (ImmutablePair<BooleanSupplier, StateEstimatorController> entry : secondaryStateEstimators)
      {
         group.addChild(entry.getRight().getSCS2YoGraphics());
      }
      return group;
   }

   public HumanoidRobotContextData getHumanoidRobotContextData()
   {
      return humanoidRobotContextData;
   }

   public ForceSensorCalibrationModule getForceSensorCalibrationModule()
   {
      return mainStateEstimator.getForceSensorCalibrationModule();
   }
}

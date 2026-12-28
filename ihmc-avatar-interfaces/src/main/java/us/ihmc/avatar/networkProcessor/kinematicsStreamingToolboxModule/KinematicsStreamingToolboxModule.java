package us.ihmc.avatar.networkProcessor.kinematicsStreamingToolboxModule;

import controller_msgs.CapturabilityBasedStatus;
import controller_msgs.ControllerCrashNotificationPacket;
import controller_msgs.WholeBodyStreamingMessage;
import controller_msgs.WholeBodyTrajectoryMessage;
import toolbox_msgs.KinematicsStreamingToolboxConfigurationMessage;
import toolbox_msgs.KinematicsStreamingToolboxContactConfigurationMessage;
import toolbox_msgs.KinematicsStreamingToolboxInitialConfigurationMessage;
import toolbox_msgs.KinematicsStreamingToolboxInputMessage;
import toolbox_msgs.KinematicsToolboxConfigurationMessage;
import toolbox_msgs.KinematicsToolboxOutputStatus;
import toolbox_msgs.ToolboxStateMessage;
import us.ihmc.avatar.drcRobot.DRCRobotModel;
import us.ihmc.avatar.networkProcessor.kinematicsToolboxModule.KinematicsToolboxController.RobotConfigurationDataBasedUpdater;
import us.ihmc.avatar.networkProcessor.modules.ToolboxController;
import us.ihmc.avatar.networkProcessor.modules.ToolboxModule;
import us.ihmc.commonWalkingControlModules.highLevelHumanoidControl.highLevelStates.WholeBodySetpointParameters;
import us.ihmc.communication.HumanoidControllerAPI;
import us.ihmc.communication.HumanoidROS2Topic;
import us.ihmc.communication.StateEstimatorAPI;
import us.ihmc.communication.ToolboxAPIs;
import us.ihmc.communication.controllerAPI.ControllerAPI;
import us.ihmc.communication.controllerAPI.command.Command;
import us.ihmc.humanoidRobotics.communication.kinematicsStreamingToolboxAPI.KinematicsStreamingToolboxConfigurationCommand;
import us.ihmc.humanoidRobotics.communication.kinematicsStreamingToolboxAPI.KinematicsStreamingToolboxContactConfigurationCommand;
import us.ihmc.humanoidRobotics.communication.kinematicsStreamingToolboxAPI.KinematicsStreamingToolboxInitialConfigurationCommand;
import us.ihmc.humanoidRobotics.communication.kinematicsStreamingToolboxAPI.KinematicsStreamingToolboxInputCommand;
import us.ihmc.humanoidRobotics.communication.kinematicsToolboxAPI.KinematicsToolboxConfigurationCommand;
import us.ihmc.humanoidRobotics.communication.kinematicsToolboxAPI.KinematicsToolboxPrivilegedConfigurationCommand;
import us.ihmc.jros2.ROS2Message;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Topic;
import us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics;
import us.ihmc.robotDataLogger.util.JVMStatisticsGenerator;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.yoVariables.registry.YoRegistry;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * This class is a toolbox module that provides the ability to stream kinematics commands to the robot.
 * <p>
 * It's useful to understand the API of the IK streaming.
 * </p>
 * <p>
 * Typically extended for each robot, the final implementation contains a main to run as a standalone app.
 * </p>
 */
public class KinematicsStreamingToolboxModule extends ToolboxModule
{
   protected final KinematicsStreamingToolboxController controller;
   private ROS2Publisher<WholeBodyTrajectoryMessage> trajectoryMessagePublisher;
   private ROS2Publisher<WholeBodyStreamingMessage> streamingMessagePublisher;

   RobotConfigurationDataBasedUpdater robotStateUpdater = new RobotConfigurationDataBasedUpdater();

   public KinematicsStreamingToolboxModule(DRCRobotModel robotModel, boolean startYoVariableServer)
   {
      this(robotModel, KinematicsStreamingToolboxParameters.defaultParameters(), startYoVariableServer);
   }

   public KinematicsStreamingToolboxModule(DRCRobotModel robotModel,
                                           KinematicsStreamingToolboxParameters parameters,
                                           boolean startYoVariableServer)
   {
      this(robotModel, parameters, startYoVariableServer, null);
   }

   public KinematicsStreamingToolboxModule(DRCRobotModel robotModel,
                                           KinematicsStreamingToolboxParameters parameters,
                                           boolean startYoVariableServer,
                                           YoRegistry childRegistry) // optional child registry to share the server
   {
      this(robotModel, parameters, startYoVariableServer, childRegistry, null);
   }

   public KinematicsStreamingToolboxModule(DRCRobotModel robotModel,
                                           KinematicsStreamingToolboxParameters parameters,
                                           boolean startYoVariableServer,
                                           YoRegistry childRegistry,  // optional child registry to share the server
                                           ROS2Node ros2Node) // ros2 node to use instead of creating one
   {
      super(robotModel.getSimpleRobotName(),
            robotModel.createFullRobotModel(),
            robotModel.getLogModelProvider(),
            startYoVariableServer,
            (int) (parameters.getToolboxUpdatePeriod() * 1000),
            ros2Node);

      setTimeWithoutInputsBeforeGoingToSleep(parameters.getTimeThresholdForSleeping());
      controller = new KinematicsStreamingToolboxController(commandInputManager,
                                                            statusOutputManager,
                                                            parameters,
                                                            fullRobotModel,
                                                            robotModel,
                                                            registry);
      graphicGroupDefinition.addChild(controller.getSCS2YoGraphics());
      controller.setRobotStateUpdater(robotStateUpdater);
      controller.setCollisionModel(robotModel.getHumanoidRobotKinematicsCollisionModel());
      List<String> inactiveJoints = parameters.getInactiveJoints();
      for (int i = 0; i < inactiveJoints.size(); i++)
      {
         controller.getActiveOptimizationSettings().deactivateJoint(controller.getDesiredFullRobotModel().getOneDoFJointByName(inactiveJoints.get(i)));
      }
      Map<String, Double> initialConfiguration = fromStandPrep(robotModel);
      if (initialConfiguration != null)
         controller.setInitialRobotConfigurationNamedMap(initialConfiguration);
      controller.setTrajectoryMessagePublisher(trajectoryMessagePublisher::publish);
      controller.setStreamingMessagePublisher(streamingMessagePublisher::publish);
      if (childRegistry != null)
         registry.addChild(childRegistry);
      startYoVariableServer();
      if (yoVariableServer != null)
      {
         JVMStatisticsGenerator jvmStatisticsGenerator = new JVMStatisticsGenerator(yoVariableServer);
         jvmStatisticsGenerator.start();
      }
      controller.setCenterOfMassOffset(parameters.getCenterOfMassOffset());
   }

   private static Map<String, Double> fromStandPrep(DRCRobotModel robotModel)
   {
      WholeBodySetpointParameters standPrepParameters = robotModel.getHighLevelControllerParameters().getStandPrepParameters();
      if (standPrepParameters == null)
         return null;

      Map<String, Double> initialConfigurationMap = new HashMap<>();
      FullHumanoidRobotModel fullRobotModel = robotModel.createFullRobotModel();

      for (OneDoFJointBasics joint : fullRobotModel.getOneDoFJoints())
      {
         String jointName = joint.getName();
         initialConfigurationMap.put(jointName, standPrepParameters.getSetpoint(jointName));
      }
      return initialConfigurationMap;
   }

   @Override
   public void registerExtraPuSubs(ROS2Node ros2Node)
   {
      trajectoryMessagePublisher = ros2Node.createPublisher(HumanoidControllerAPI.getTopic(WholeBodyTrajectoryMessage.class, robotName));
      streamingMessagePublisher = ros2Node.createPublisher(HumanoidControllerAPI.getTopic(WholeBodyStreamingMessage.class, robotName));

      ros2Node.createSubscriptionSampler(StateEstimatorAPI.getRobotConfigurationDataTopic(robotName), sample ->
      {
         if (robotStateUpdater != null) // In some apps this can get called before robotStateUpdater is created
            robotStateUpdater.setRobotConfigurationData(sample);
      });

      ros2Node.createSubscriptionSampler(HumanoidControllerAPI.getTopic(CapturabilityBasedStatus.class, robotName), sample ->
      {
         if (controller != null)
            controller.updateCapturabilityBasedStatus(sample);
      });
   }

   @Override
   public ToolboxController getToolboxController()
   {
      return controller;
   }

   @Override
   public List<Class<? extends Command<?, ?>>> createListOfSupportedCommands()
   {
      return supportedCommands();
   }

   public static List<Class<? extends Command<?, ?>>> supportedCommands()
   {
      List<Class<? extends Command<?, ?>>> commands = new ArrayList<>();
      commands.add(KinematicsStreamingToolboxInputCommand.class);
      commands.add(KinematicsStreamingToolboxConfigurationCommand.class);
      commands.add(KinematicsToolboxConfigurationCommand.class);
      commands.add(KinematicsToolboxPrivilegedConfigurationCommand.class);
      commands.add(KinematicsStreamingToolboxInitialConfigurationCommand.class);
      commands.add(KinematicsStreamingToolboxContactConfigurationCommand.class);
      return commands;
   }

   @Override
   public List<Class<? extends ROS2Message<?>>> createListOfSupportedStatus()
   {
      return supportedStatus();
   }

   public static List<Class<? extends ROS2Message<?>>> supportedStatus()
   {
      List<Class<? extends ROS2Message<?>>> status = new ArrayList<>();
      status.add(KinematicsToolboxOutputStatus.class);
      status.add(ControllerCrashNotificationPacket.class);
      return status;
   }

   @Override
   public HumanoidROS2Topic<?> getOutputTopic()
   {
      return getOutputTopic(robotName);
   }

   public static HumanoidROS2Topic<?> getOutputTopic(String robotName)
   {
      return ToolboxAPIs.KINEMATICS_STREAMING_TOOLBOX.withRobot(robotName).withOutput();
   }

   @Override
   public HumanoidROS2Topic<?> getInputTopic()
   {
      return getInputTopic(robotName);
   }

   public static HumanoidROS2Topic<?> getInputTopic(String robotName)
   {
      return ToolboxAPIs.KINEMATICS_STREAMING_TOOLBOX.withRobot(robotName).withInput();
   }

   public static ROS2Topic<ToolboxStateMessage> getInputStateTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), ToolboxStateMessage.class);
   }

   public static ROS2Topic<KinematicsStreamingToolboxInputMessage> getInputCommandTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), KinematicsStreamingToolboxInputMessage.class);
   }

   public static ROS2Topic<KinematicsStreamingToolboxConfigurationMessage> getInputStreamingConfigurationTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), KinematicsStreamingToolboxConfigurationMessage.class);
   }

   public static ROS2Topic<KinematicsToolboxConfigurationMessage> getInputToolboxConfigurationTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), KinematicsToolboxConfigurationMessage.class);
   }

   public static ROS2Topic<KinematicsStreamingToolboxInitialConfigurationMessage> getInputStreamingInitialConfigurationTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), KinematicsStreamingToolboxInitialConfigurationMessage.class);
   }

   public static ROS2Topic<KinematicsStreamingToolboxContactConfigurationMessage> getInputStreamingContactConfigurationTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), KinematicsStreamingToolboxContactConfigurationMessage.class);
   }

   public static ROS2Topic<KinematicsToolboxOutputStatus> getOutputStatusTopic(String robotName)
   {
      return ControllerAPI.getTopic(getOutputTopic(robotName), KinematicsToolboxOutputStatus.class);
   }

   public static ROS2Topic<ControllerCrashNotificationPacket> getOutputCrashNotificationTopic(String robotName)
   {
      return ControllerAPI.getTopic(getOutputTopic(robotName), ControllerCrashNotificationPacket.class);
   }
}

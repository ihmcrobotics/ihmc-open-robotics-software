package us.ihmc.avatar.networkProcessor.footstepStreamingModule;

import controller_msgs.ControllerCrashNotificationPacket;
import toolbox_msgs.FootstepStreamingToolboxInputMessage;
import toolbox_msgs.FootstepStreamingToolboxOutputStatus;
import toolbox_msgs.ToolboxStateMessage;
import us.ihmc.avatar.drcRobot.DRCRobotModel;
import us.ihmc.avatar.networkProcessor.modules.ToolboxController;
import us.ihmc.avatar.networkProcessor.modules.ToolboxModule;
import us.ihmc.communication.HumanoidROS2Topic;
import us.ihmc.communication.ToolboxAPIs;
import us.ihmc.communication.controllerAPI.ControllerAPI;
import us.ihmc.communication.controllerAPI.command.Command;
import us.ihmc.humanoidRobotics.communication.footstepStreamingToolboxAPI.FootstepStreamingToolboxInputCommand;
import us.ihmc.jros2.ROS2Message;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Topic;
import us.ihmc.robotDataLogger.util.JVMStatisticsGenerator;

import java.util.ArrayList;
import java.util.List;

/**
 * This class implements a toolbox module designed to stream footstep commands to the robot based on real-time VR user input.
 * It continuously estimates the robot's target footstep by tracking the user's stepping movements in VR.
 * The primary goal of this module is to provide a fast and responsive footstep estimate, enabling the robot to move in sync with the user.
 * Simultaneously, the target footstep is dynamically updated to reflect the user's actual stepping position,
 * ensuring accurate and adaptive robot locomotion.
 * <p>
 * The input typically comes from VR trackers strapped around the ankles of the user
 * </p>
 * <p>
 * The module is typically extended for each robot, the final implementation contains a main to run as a standalone app.
 * </p>
 */
public class FootstepStreamingToolboxModule extends ToolboxModule
{
   protected final FootstepStreamingToolboxController controller;

   public FootstepStreamingToolboxModule(DRCRobotModel robotModel, boolean startYoVariableServer)
   {
      this(robotModel, FootstepStreamingToolboxParameters.defaultParameters(), startYoVariableServer);
   }

   public FootstepStreamingToolboxModule(DRCRobotModel robotModel,
                                         FootstepStreamingToolboxParameters parameters,
                                         boolean startYoVariableServer)
   {
      super(robotModel.getSimpleRobotName(),
            robotModel.createFullRobotModel(),
            robotModel.getLogModelProvider(),
            startYoVariableServer,
            (int) (parameters.getToolboxUpdatePeriod() * 1000));

      setTimeWithoutInputsBeforeGoingToSleep(parameters.getTimeThresholdForSleeping());
      controller = new FootstepStreamingToolboxController(commandInputManager,
                                                          statusOutputManager,
                                                          parameters,
                                                          fullRobotModel,
                                                          robotModel,
                                                          yoGraphicsListRegistry,
                                                          registry);
      startYoVariableServer();
      if (yoVariableServer != null)
      {
         JVMStatisticsGenerator jvmStatisticsGenerator = new JVMStatisticsGenerator(yoVariableServer);
         jvmStatisticsGenerator.start();
      }
   }

   @Override
   public void registerExtraPuSubs(ROS2Node ros2Node)
   {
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
      commands.add(FootstepStreamingToolboxInputCommand.class);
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
      status.add(FootstepStreamingToolboxOutputStatus.class);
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
      return ToolboxAPIs.FOOTSTEP_STREAMING_TOOLBOX.withRobot(robotName).withOutput();
   }

   @Override
   public HumanoidROS2Topic<?> getInputTopic()
   {
      return getInputTopic(robotName);
   }

   public static HumanoidROS2Topic<?> getInputTopic(String robotName)
   {
      return ToolboxAPIs.FOOTSTEP_STREAMING_TOOLBOX.withRobot(robotName).withInput();
   }

   public static ROS2Topic<ToolboxStateMessage> getInputStateTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), ToolboxStateMessage.class);
   }

   public static ROS2Topic<FootstepStreamingToolboxInputMessage> getInputCommandTopic(String robotName)
   {
      return ControllerAPI.getTopic(getInputTopic(robotName), FootstepStreamingToolboxInputMessage.class);
   }

   public static ROS2Topic<FootstepStreamingToolboxOutputStatus> getOutputStatusTopic(String robotName)
   {
      return ControllerAPI.getTopic(getOutputTopic(robotName), FootstepStreamingToolboxOutputStatus.class);
   }
}

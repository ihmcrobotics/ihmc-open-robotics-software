package us.ihmc.communication.ros2log;

import controller_msgs.RobotConfigurationData;
import us.ihmc.commons.Conversions;
import us.ihmc.communication.StateEstimatorAPI;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Topic;

import java.time.Clock;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.LongSupplier;

public enum ROS2LogTimeSource
{
   /* Record/Replay is timestamped by system time */
   SYSTEM,
   /* Record/Replay is timestamped by simulation time via RobotConfigurationData#getSyncTimestamp */
   SIMULATION;

   public LongSupplier createTimestampProvider(String robotName, ROS2Node ros2Node)
   {
      if (this == ROS2LogTimeSource.SYSTEM)
      {
         return Clock.systemUTC()::millis;
      }
      else
      {
         AtomicLong timestamp = new AtomicLong(-1);

         if (ros2Node != null)
         {
            ROS2Topic<RobotConfigurationData> robotConfigurationData = StateEstimatorAPI.getRobotConfigurationDataTopic(robotName);
            ros2Node.createSubscription(robotConfigurationData, reader ->
            {
               RobotConfigurationData message = reader.read();
               if (message != null)
                  timestamp.set(Conversions.nanosecondsToMilliseconds(message.getSyncTimestamp()));
            });
         }

         return timestamp::get;
      }
   }

}

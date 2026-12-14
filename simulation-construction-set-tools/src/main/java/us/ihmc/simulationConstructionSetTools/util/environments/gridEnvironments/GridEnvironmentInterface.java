package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

import us.ihmc.euclid.geometry.Pose2D;
import us.ihmc.simulationConstructionSetTools.util.environments.CommonAvatarEnvironmentInterface;

/**
 * Defines the interface for a grid-based environment
 *
 * @version 1.0
 */
public interface GridEnvironmentInterface<T> extends CommonAvatarEnvironmentInterface
{
   T getPosVal(Pose2D pose2D);

   default Object castFirstHitRay(Pose2D worldPosition, Pose2D checkPos)
   {
      return null;
   }
}

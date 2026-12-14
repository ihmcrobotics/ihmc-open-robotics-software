package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

import us.ihmc.euclid.geometry.Pose2D;
import us.ihmc.simulationConstructionSetTools.util.ground.CombinedTerrainObject3D;
import us.ihmc.simulationconstructionset.util.ground.TerrainObject3D;

public abstract class GridEnvironmentObject
{

   public abstract CombinedTerrainObject3D createTerrainObject(double x, double y, double z);

   public abstract Pose2D getHitPos(Pose2D start, Pose2D end);
}

package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

import us.ihmc.euclid.geometry.Pose2D;
import us.ihmc.euclid.shape.primitives.Box3D;
import us.ihmc.graphicsDescription.appearance.AppearanceDefinition;
import us.ihmc.graphicsDescription.appearance.YoAppearance;
import us.ihmc.simulationConstructionSetTools.util.ground.CombinedTerrainObject3D;
import us.ihmc.simulationconstructionset.util.ground.RotatableBoxTerrainObject;
import us.ihmc.simulationconstructionset.util.ground.TerrainObject3D;

public class GridEnvironmentObjectBlock extends GridEnvironmentObject
{

   @Override
   public CombinedTerrainObject3D createTerrainObject(double x, double y, double z)
   {
      var b = new Box3D();
      b.getSize().set(1, 1, 1);
      b.getPosition().set(x, y, z);
      var c = new CombinedTerrainObject3D("block");
      c.addTerrainObject(new RotatableBoxTerrainObject(b, YoAppearance.DarkGray()));
      return c;
   }

   @Override
   public Pose2D getHitPos(Pose2D start, Pose2D end)
   {
      // TODO: Implement hit position calculation.
      return null;
   }
}

package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

import us.ihmc.euclid.shape.primitives.Box3D;
import us.ihmc.graphicsDescription.appearance.YoAppearance;
import us.ihmc.simulationConstructionSetTools.util.ground.CombinedTerrainObject3D;
import us.ihmc.simulationconstructionset.util.ground.RotatableBoxTerrainObject;

import java.util.HashMap;

/**
 * Represents a grid environment made up of blocks
 *
 * @version 1.0
 */
public class GridBlockEnvironment extends GridEnvironment
{
   public GridBlockEnvironment(CombinedTerrainObject3D terrain, GridMap gridMap, HashMap gridVals)
   {
      super(terrain, gridMap, gridVals);

      createTerrainObjects();
   }

   @Override
   protected void createTerrainObjects()
   {
      for (int y = 0; y < gridMap.getSizeY(); y++)
      {
         for (int x = 0; x < gridMap.getSizeX(); x++)
         {
            if (gridMap.getGridVal(x, y) > 0)
            {
               var b = new Box3D();
               b.getPosition().set(x - (double) gridMap.getSizeX() / 2 + .5, y - (double) gridMap.getSizeY() / 2 + .5, .5);
               terrain.addTerrainObject(new RotatableBoxTerrainObject(b, YoAppearance.DarkGray()));
            }
         }
      }
   }
}

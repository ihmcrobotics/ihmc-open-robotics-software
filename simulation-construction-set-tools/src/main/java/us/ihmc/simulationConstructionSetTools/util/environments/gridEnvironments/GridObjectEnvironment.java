package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

import us.ihmc.euclid.shape.primitives.Box3D;
import us.ihmc.graphicsDescription.appearance.YoAppearance;
import us.ihmc.simulationConstructionSetTools.util.ground.CombinedTerrainObject3D;
import us.ihmc.simulationconstructionset.util.ground.RotatableBoxTerrainObject;

import java.util.HashMap;

/**
 * Represents a grid environment made of objects
 *
 * @version 1.0
 */
public class GridObjectEnvironment extends GridEnvironment
{

   public GridObjectEnvironment(CombinedTerrainObject3D terrain, GridMap gridMap, HashMap<Integer, GridEnvironmentObject> gridVals)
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
            var val = gridMap.getGridVal(x, y);
            if (val > 0)
            {
               var terrainObject = ((GridEnvironmentObject) gridVals.get(val)).createTerrainObject(x - (double) gridMap.getSizeX() / 2 + .5,
                                                                                                   y - (double) gridMap.getSizeY() / 2 + .5,
                                                                                                   .5);
               terrain.addTerrainObject(terrainObject);
            }
         }
      }
   }
}

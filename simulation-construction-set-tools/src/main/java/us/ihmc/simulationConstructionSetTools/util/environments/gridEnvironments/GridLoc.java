package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

/**
 * Represents a location in a 2D grid.
 * @version 1.0
 */
public record GridLoc(int x,int y)
{
   public GridLoc()
   {
      this(0,0);
   }
}

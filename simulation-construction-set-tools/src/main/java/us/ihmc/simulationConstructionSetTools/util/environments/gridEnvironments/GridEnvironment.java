package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

import us.ihmc.euclid.geometry.Pose2D;
import us.ihmc.log.LogTools;
import us.ihmc.simulationConstructionSetTools.util.environments.DefaultCommonAvatarEnvironment;
import us.ihmc.simulationConstructionSetTools.util.ground.CombinedTerrainObject3D;
import us.ihmc.simulationconstructionset.util.ground.TerrainObject3D;

import java.util.ArrayList;
import java.util.HashMap;

/**
 * Represents a grid environment
 *
 * @version 1.0
 */
public class GridEnvironment<T> implements GridEnvironmentInterface
{

   final CombinedTerrainObject3D terrain;
   protected final GridMap<T> gridMap;
   final HashMap<Integer, T> gridVals;

   public GridEnvironment(CombinedTerrainObject3D terrain, GridMap<T> gridMap, HashMap<Integer, T> gridVals)
   {
      this.terrain = terrain;
      this.gridMap = gridMap;
      this.gridVals = gridVals;
   }

   @Override
   public T getPosVal(Pose2D pose2D)
   {

      var l = new GridLoc(pose2D, gridMap.getSizeX(), gridMap.getSizeY(), 1);

      gridMap.printAt(l.x(), l.y());
      return gridVals.get(gridMap.getGridVal(l.x(), l.y()));
   }

   public T getPosVal(GridLoc l)
   {
      return gridVals.get(gridMap.getGridVal(l.x(), l.y()));
   }

   public boolean isHit(GridLoc l)
   {
      var c = gridVals.get(gridMap.getGridVal(l.x(), l.y()));
      if (c == null)
         return false;
      else
         try
         {
            return (int) c != 0;
         }
         catch (Exception e)
         {
            return true;
         }
   }

   public Pose2D castFirstHitRay(Pose2D from, Pose2D to)
   {
      var hits = castRay(from, to);
      if (hits.isEmpty())
      {
         return null;
      }
      var h = hits.get(0);

      double cellSize = 1;
      double worldX = (h.getPosition().getX() - (gridMap.getSizeX() - 1) / 2.0) * cellSize;
      double worldY = (h.getPosition().getY() - (gridMap.getSizeX() - 1) / 2.0) * cellSize;
      return new Pose2D(worldX, worldY, 0);
   }

   public ArrayList<Pose2D> castRay(Pose2D from, Pose2D to)
   {
      var res = new ArrayList<Pose2D>();

      var s = new GridLoc(from, gridMap.getSizeX(), gridMap.getSizeY(), 1);
      var e = new GridLoc(to, gridMap.getSizeX(), gridMap.getSizeY(), 1);

      double dx = (e.x() - s.x());
      double dy = (e.y() - s.y());

      double step = Math.max(Math.abs(dx), Math.abs(dy));

      dx = dx / step;
      dy = dy / step;
      double x = s.x();
      double y = s.y();
      var i = 0;

      var px = (int) x;
      var py = (int) y;

      while (i <= step)
      {
         int ix = (int) Math.round(x);
         int iy = (int) Math.round(y);

         if (isHit(new GridLoc(ix, iy)))
         {
            res.add(new Pose2D(ix, iy, 0));
         }

         if (i > 0 && ix != px && iy != py)
         {
            if (isHit(new GridLoc(ix, py)))
            {
               res.add(new Pose2D(ix, py, 0));
            }
         }
         px = ix;
         py = iy;

         x += dx;
         y += dy;
         i++;
      }

      return res;
   }

   @Override
   public TerrainObject3D getTerrainObject3D()
   {
      return terrain;
   }

   protected void createTerrainObjects()
   {

   }

   private record GridLoc(int x, int y)
   {
      GridLoc(Pose2D pose2D, int gridSizeX, int gridSizeY, double cellSize)
      {
         this((int) Math.round((gridSizeX - 1) / 2.0 + pose2D.getX() / cellSize), (int) Math.round((gridSizeY - 1) / 2.0 + pose2D.getY() / cellSize));
      }
   }
}

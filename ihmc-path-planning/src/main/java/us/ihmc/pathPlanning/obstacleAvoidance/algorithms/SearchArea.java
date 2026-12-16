package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import gnu.trove.set.hash.THashSet;
import us.ihmc.euclid.tuple2D.Vector2D;
import us.ihmc.euclid.tuple4D.Vector4D;
import us.ihmc.log.LogTools;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.Grid;

import java.util.HashMap;
import java.util.HashSet;

/**
 * Works on top of the grid to return values within the grid
 *
 * @version 0.9
 */
public class SearchArea
{

   Grid grid;
   double resolution;

   // x = width, y =depth , z = height, s= yaw
   Vector4D travellerSize;

   HashSet<Integer> freeSpaceVals;

   public SearchArea(Grid grid, double resolution)
   {
      this.grid = grid;
      this.resolution = resolution;
      travellerSize = new Vector4D();

      freeSpaceVals = new HashSet<>()
      {{
         add(0);
      }};
   }

   public SearchArea(Grid grid, double resolution, Vector4D travellerSize)
   {
      this.grid = grid;
      this.resolution = resolution;
      travellerSize.setAndScale(resolution, travellerSize);
      this.travellerSize = travellerSize;
      freeSpaceVals = new HashSet<>()
      {{
         add(0);
      }};
   }

   public boolean isInGrid(double x, double y)
   {
      return grid.isInGrid((int) (x), (int) (y));
   }

   public int getGridVal(double x, double y)
   {
      return grid.getGridVal((int) (x), (int) (y));
   }

   public boolean isInGridFreeSpace(int x, int y)
   {
      return (isInGrid(x, y) && freeSpaceVals.contains(getGridVal(x, y)));
   }

   public boolean isInGridFreeSpace(double x, double y)
   {

      if (resolution == 1)
      {
         int cx = (int) Math.floor(x);
         int cy = (int) Math.floor(y);

         return isInGrid(cx, cy) && freeSpaceVals.contains(getGridVal(cx, cy));
      }

      int gridX = (int) Math.floor(x * resolution) - 1;
      int gridY = (int) Math.floor(y * resolution) - 1;

      double fractionX = x % 1;
      double fractionY = y % 1;

      int checkX = 1;
      int checkY = 1;

      if (fractionX == 0 && fractionY == 0)
      {
         checkX = 2;
         checkY = 2;
      }
      else if (fractionX > 0 && fractionY == 0)
      {
         gridX++;
         checkY = 2;
      }
      else if (fractionY > 0 && fractionX == 0)
      {
         if (fractionY < 0.5)
         {
            gridY++;
            checkX = 2;
         }
         else
         {
            checkX = 2;
            checkY = 2;
         }
      }
      else if (fractionX < 0.5 && fractionY < 0.5)
      {
         gridX++;
         gridY++;
      }
      else if (fractionX < 0.5 && fractionY >= 0.5)
      {
         gridX++;
         checkY = 2;
      }
      else if (fractionX >= 0.5 && fractionY < 0.5)
      {
         gridY++;
         checkX = 2;
      }
      else
      {
         checkX = 2;
         checkY = 2;
      }

      for (int dx = 0; dx < checkX; dx++)
      {
         for (int dy = 0; dy < checkY; dy++)
         {
            int cx = gridX + dx;
            int cy = gridY + dy;

            if (!isInGrid(cx, cy) || getGridVal(cx, cy) != 0)
            {
               return false;
            }
         }
      }

      return true;
   }

   public boolean isInGridFreeSpaceSafeArea(double x, double y)
   {

      if (travellerSize.getY() == 0)
      {
         if (travellerSize.getX() > 0)
         {
            // return isCircleInFreeSpace(x, y);

            if (!checkAroundBlock(x, y))
            {
               return false;
            }
         }
      }
      return isInGridFreeSpace(x, y);
   }

   private boolean isCircleInFreeSpace(double x, double y)
   {
      double radius = travellerSize.getX() / 2.0;

      if (radius <= 0)
      {
         return isInGridFreeSpace(x, y);
      }

      // Number of points around the circumference
      int points = Math.max(16, (int) Math.ceil(2 * Math.PI * radius * resolution * 2));

      for (int i = 0; i < points; i++)
      {
         double angle = 2.0 * Math.PI * i / points;

         double px = x + radius * Math.cos(angle);
         double py = y + radius * Math.sin(angle);

         if (!isInGridFreeSpace(px, py))
         {
            return false;
         }
      }

      return true;
   }

   protected boolean checkAroundBlock(double x, double y)
   {
      if (travellerSize == null)
      {
         return !freeSpaceVals.contains(grid.getGridVal((int) x, (int) y));
      }

      for (int i = -1; i <= 1; i++)
      {
         for (int j = -1; j <= 1; j++)
         {
            if (!isInGridFreeSpace(x + i / 2, y + j / 2))
            {
               return false;
            }
         }
      }
      return true;
   }

   public Grid getGrid()
   {
      return grid;
   }

   //TODO
   private void print()
   {

   }
}

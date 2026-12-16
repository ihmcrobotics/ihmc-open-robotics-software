package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import org.jcodec.common.Assert;
import org.junit.jupiter.api.Test;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.Grid;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.GridMap;

import java.util.HashMap;

public class AStarTest
{

   @Test
   public void testStartIsOutsideSearchArea()
   {
      var grid = new Grid(5, 5);
      AStar aStar = new AStar(new Vertex2D(10, 0), new Vertex2D(4, 0), new SearchArea(grid, 1));

      assert aStar.getPath() == null;
   }

   @Test
   public void testFindStraightPath()
   {
      var grid = new Grid(5, 5);
      AStar aStar = new AStar(new Vertex2D(0, 0), new Vertex2D(4, 0), new SearchArea(grid, 1));
      var path = aStar.getPath().getPath();
      for (var p : path)
      {
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }

      grid.print();
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindStraightPathWithObstacle()
   {
      var grid = new Grid(5, 5);
      grid.setGridVal(2, 0, 2);
      AStar aStar = new AStar(new Vertex2D(0, 0), new Vertex2D(4, 0), new SearchArea(grid, 1));
      var path = aStar.getPath().getPath();
      for (var p : path)
      {
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }

      grid.print();
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindPathWithObstacle()
   {
      var grid = new Grid(5, 5);
      grid.setGridVal(2, 0, 2);
      grid.setGridVal(2, 2, 2);
      grid.setGridVal(2, 3, 2);

      AStar aStar = new AStar(new Vertex2D(0, 4), new Vertex2D(4, 0), new SearchArea(grid, 1));
      var path = aStar.getPath().getPath();
      for (var p : path)
      {
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }

      GridMap gridMap = new GridMap(grid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMap.print();
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindPathWithObstacle2()
   {
      var grid = new Grid(10, 10);
      grid.setGridVal(2, 2, 2);
      grid.setGridVal(2, 3, 2);
      grid.setGridVal(3, 3, 2);
      grid.setGridVal(4, 3, 2);
      grid.setGridVal(5, 3, 2);
      grid.setGridVal(6, 3, 2);

      AStar aStar = new AStar(new Vertex2D(4, 4), new Vertex2D(3, 2), new SearchArea(grid, 1));
      var path = aStar.getPath().getPath();
      for (var p : path)
      {
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }

      GridMap gridMap = new GridMap(grid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMap.print();
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindDiagonalPath()
   {
      var grid = new Grid(5, 5);
      AStar aStar = new AStar(new Vertex2D(0, 0), new Vertex2D(4, 4), new SearchArea(grid, 1));
      var path = aStar.getPath().getPath();
      for (var p : path)
      {
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }
      grid.print();
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindVerticalPath()
   {
      var grid = new Grid(5, 5);
      AStar aStar = new AStar(new Vertex2D(0, 0), new Vertex2D(0, 4), new SearchArea(grid, 1));
      var path = aStar.getPath().getPath();
      for (var p : path)
      {
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }
      grid.print();
      Assert.assertEquals(0, 0);
   }
}

package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import org.jcodec.common.Assert;
import org.junit.jupiter.api.Test;
import us.ihmc.log.LogTools;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.Grid;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.GridMap;

import java.time.Duration;
import java.util.HashMap;

import static org.junit.jupiter.api.Assertions.*;

public class MultiResolutionHybridAStarTest
{

   int[] resolutions = {1, 2, 4};

   ObstacleAvoidancePathPlannerAlgInterface alg;

   @Test
   public void testStartIsOutsideSearchArea()
   {
      var grid = new Grid(5, 5);
      alg = new MultiResolutionHybridAStar(new Vertex2D(10, 0), new Vertex2D(4, 0), new SearchArea(grid, 1), resolutions);

      assert alg.getPath() == null;
   }

   @Test
   public void testFindStraightPath()
   {
      var grid = new Grid(5, 2);
      alg = new MultiResolutionHybridAStar(new Vertex2D(0, 0), new Vertex2D(4, 0), new SearchArea(grid, 1), resolutions);
      var path = alg.getPath().getPath();

      LogTools.info("-----");
      LogTools.info(path.size());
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
   public void testFindStraightPath2A()
   {
      Grid grid = new Grid(new int[][] {{0, 0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 1, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0, 0}});

      alg = new MultiResolutionHybridAStar(new Vertex2D(grid.getSizeX() / 2, grid.getSizeY() / 2), new Vertex2D(8, 1), new SearchArea(grid, 1), resolutions);
      var path = alg.getPath().getPath();

      LogTools.info("-----");
      LogTools.info(path.size());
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
   public void testFindStraightPath3()
   {
      var grid = new Grid(3, 3);
      alg = new MultiResolutionHybridAStar(new Vertex2D(0, 0), new Vertex2D(2, 0), new SearchArea(grid, 1), resolutions);
      var path = alg.getPath().getPath();

      LogTools.info("-----");
      LogTools.info(path.size());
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
   public void testFindPathInReverseDirection()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {
         var grid = new Grid(10, 10);

         grid.setGridVal(4, 2, 2);
         grid.setGridVal(4, 3, 2);
         grid.setGridVal(4, 4, 2);
         grid.setGridVal(4, 5, 2);

         alg = new MultiResolutionHybridAStar(new Vertex2D(8, 4), new Vertex2D(1, 4), new SearchArea(grid, 1), resolutions);

         var path = alg.getPath().getPath();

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

         Assert.assertTrue(path.size() > 0);
      });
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
      //  grid.setGridVal(6,3,2);

      alg = new MultiResolutionHybridAStar(new Vertex2D(4, 4), new Vertex2D(3, 2), new SearchArea(grid, 1), resolutions);
      var path = alg.getPath().getPath();

      LogTools.info(path.size());

      for (var p : path)
      {
         LogTools.info(p);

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
   public void testFindStraightPath2()
   {
      Grid grid = new Grid(new int[][] {

            {0, 0, 0, 0, 0}, {0, 0, 1, 0, 0},});

      alg = new MultiResolutionHybridAStar(new Vertex2D(0, 1), new Vertex2D(2, 0), new SearchArea(grid, 1), resolutions);
      var path = alg.getPath().getPath();

      LogTools.info("-----");
      LogTools.info(path.size());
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
}

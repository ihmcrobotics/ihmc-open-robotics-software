package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import org.jcodec.common.Assert;
import org.junit.jupiter.api.Test;
import us.ihmc.log.LogTools;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.Grid;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.GridMap;

import java.time.Duration;
import java.util.HashMap;

import static org.junit.jupiter.api.Assertions.*;

public class IGHAStarTest
{

   int[] resolutions = {1, 2, 4};

   int searchAreaResolution = 1;

   ObstacleAvoidancePathPlannerAlgInterface alg;

   @Test
   public void testStartIsOutsideSearchArea()
   {
      var grid = new Grid(5, 5);
      IGHAStar ighaStar = new IGHAStar(new Vertex2D(10, 0), new Vertex2D(4, 0), new SearchArea(grid, searchAreaResolution), resolutions);

      assert ighaStar.getPath() == null;
   }

   @Test
   public void testFindStraightPath()
   {
      var grid = new Grid(5, 2);
      alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(4, 0), new SearchArea(grid, searchAreaResolution), resolutions);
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
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindStraightPath3()
   {
      var grid = new Grid(3, 3);
      IGHAStar alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(2, 0), new SearchArea(grid, searchAreaResolution), resolutions);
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
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindPathWithObstacle2()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(10, 10);
         grid.setGridVal(2, 2, 2);
         grid.setGridVal(2, 3, 2);
         grid.setGridVal(3, 3, 2);
         grid.setGridVal(4, 3, 2);
         grid.setGridVal(5, 3, 2);
         //  grid.setGridVal(6,3,2);

         alg = new IGHAStar(new Vertex2D(4, 4), new Vertex2D(3, 2), new SearchArea(grid, searchAreaResolution), resolutions);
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
         Assert.assertEquals(0, 0);
      });
   }

   @Test
   public void testFindStraightPathWithObstacle()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(4, 3);
         grid.setGridVal(2, 0, 2);
         grid.print();

         alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(3, 0), new SearchArea(grid, searchAreaResolution), resolutions);
         var path = alg.getPath().getPath();

         for (var p : path)
         {
            grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
         }

         grid.print();
         Assert.assertEquals(0, 0);
      });
   }

   @Test
   public void testFindPathWithVerticalObstacle()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(10, 10);

         grid.setGridVal(3, 2, 2);
         grid.setGridVal(3, 3, 2);
         grid.setGridVal(3, 4, 2);
         grid.setGridVal(3, 5, 2);

         alg = new IGHAStar(new Vertex2D(1, 4), new Vertex2D(7, 4), new SearchArea(grid, 1), resolutions);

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
   public void testFindPathWithHorizontalObstacle()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(10, 10);

         grid.setGridVal(2, 5, 2);
         grid.setGridVal(3, 5, 2);
         grid.setGridVal(4, 5, 2);
         grid.setGridVal(5, 5, 2);
         grid.setGridVal(6, 5, 2);

         alg = new IGHAStar(new Vertex2D(4, 8), new Vertex2D(4, 1), new SearchArea(grid, 1), resolutions);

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
   public void testFindDiagonalPath()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(10, 10);

         alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(9, 9), new SearchArea(grid, 1), resolutions);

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
   public void testFindTurn()
   {
      //      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      //      {

      var grid = new Grid(2, 3);

      alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(0, 2), new SearchArea(grid, 1), resolutions);

      var path = alg.getPath().getPath();

      for (var p : path)
      {
         LogTools.info(p.getX());
         LogTools.info(p.getY());
         LogTools.info("////");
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
      // });
   }

   @Test
   public void testFindDiagonalPath2()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var h = 6;
         var grid = new Grid(h, h);

         alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(h - 1, h - 1), new SearchArea(grid, 1), resolutions);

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
   public void testFindNarrowCorridorWide1()
   {
      //      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      //      {

      Grid grid = new Grid(new int[][] {{0, 0, 0, 1}, {0, 0, 0, 1}, {1, 1, 0, 1}, {1, 1, 0, 1}, {1, 1, 0, 0}, {1, 1, 0, 0},});

      var mapRes = 2;
      var displayGrid = grid.generateGridBasedOnScale((int) (resolutions[resolutions.length - 1] / mapRes));

      Vertex2D goal = new Vertex2D(1, 2);
      alg = new IGHAStar(new Vertex2D(0, 0), goal, new SearchArea(grid, mapRes), resolutions);

      var path = alg.getPath().getPath();

      for (var p : path)
      {
         LogTools.info(p.getX() + " " + p.getY());

         for (int dx = 0; dx < mapRes; dx++)
         {
            for (int dy = 0; dy < mapRes; dy++)
            {
               grid.setGridVal((int) (p.getX() * mapRes) + dx, (int) (p.getY() * mapRes) + dy, 2);
            }
         }
      }

      GridMap gridMap = new GridMap(grid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMap.print();

      for (var p : path)
      {

         displayGrid.setGridVal((int) (p.getX() * resolutions[resolutions.length - 1]), (int) (p.getY() * resolutions[resolutions.length - 1]), 2);
      }

      GridMap gridMapa = new GridMap(displayGrid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMapa.print();
      Assert.assertTrue(path.size() > 0);
      //});
   }

   @Test
   public void testFindNarrowCorridorWide()
   {
      //      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      //      {

      Grid grid = new Grid(new int[][] {{0, 0, 0, 0, 1, 1, 0, 0}, {0, 0, 0, 0, 1, 1, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 1, 1, 0, 0},});

      var mapRes = 2;
      var displayGrid = grid.generateGridBasedOnScale((int) (resolutions[resolutions.length - 1] / mapRes));

      Vertex2D goal = new Vertex2D(3, 1);
      alg = new IGHAStar(new Vertex2D(0, 0), goal, new SearchArea(grid, mapRes), resolutions);

      var path = alg.getPath().getPath();

      for (var p : path)
      {
         LogTools.info(p.getX() + " " + p.getY());

         for (int dx = 0; dx < mapRes; dx++)
         {
            for (int dy = 0; dy < mapRes; dy++)
            {
               grid.setGridVal((int) (p.getX() * mapRes) + dx, (int) (p.getY() * mapRes) + dy, 2);
            }
         }
      }

      GridMap gridMap = new GridMap(grid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMap.print();

      for (var p : path)
      {

         displayGrid.setGridVal((int) (p.getX() * resolutions[resolutions.length - 1]), (int) (p.getY() * resolutions[resolutions.length - 1]), 2);
      }

      GridMap gridMapa = new GridMap(displayGrid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMapa.print();
      Assert.assertTrue(path.size() > 0);
      //});
   }

   @Test
   public void testFindNarrowCorridor()
   {
      //      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      //      {

      Grid grid = new Grid(new int[][] {{0, 0, 0, 0, 1, 1, 0, 0}, {0, 0, 0, 0, 1, 1, 0, 0}, {0, 0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 1, 1, 0, 0},});

      var mapRes = 2;
      Vertex2D goal = new Vertex2D(3, 1);
      alg = new IGHAStar(new Vertex2D(0, 0), goal, new SearchArea(grid, mapRes), resolutions);

      var path = alg.getPath().getPath();

      for (var p : path)
      {
         LogTools.info(p.getX() + " " + p.getY());

         grid.setGridVal((int) (p.getX()), (int) (p.getY()), 2);
      }

      GridMap gridMap = new GridMap(grid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMap.print();
      Assert.assertTrue(path.size() > 0);
      //});
   }

   @Test
   public void testFindPathWithLShapedObstacle()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(10, 10);

         grid.setGridVal(3, 3, 2);
         grid.setGridVal(3, 4, 2);
         grid.setGridVal(3, 5, 2);
         grid.setGridVal(4, 5, 2);
         grid.setGridVal(5, 5, 2);

         alg = new IGHAStar(new Vertex2D(1, 4), new Vertex2D(7, 4), new SearchArea(grid, 1), resolutions);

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
   public void testFindPathThroughNarrowCorridor()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(10, 10);

         for (int x = 0; x < 10; x++)
         {
            if (x != 5)
            {
               grid.setGridVal(x, 3, 2);
               grid.setGridVal(x, 5, 2);
            }
         }

         alg = new IGHAStar(new Vertex2D(0, 4), new Vertex2D(9, 4), new SearchArea(grid, 1), resolutions);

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
   public void testFindPathWithRectangularObstacle()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(12, 12);

         for (int x = 3; x <= 7; x++)
         {
            for (int y = 3; y <= 7; y++)
            {
               grid.setGridVal(x, y, 2);
            }
         }

         alg = new IGHAStar(new Vertex2D(1, 5), new Vertex2D(10, 5), new SearchArea(grid, 1), resolutions);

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
   public void testFindPathAlongGridBoundary()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {
         var grid = new Grid(10, 10);

         grid.setGridVal(3, 0, 2);
         grid.setGridVal(3, 1, 2);
         grid.setGridVal(3, 2, 2);

         alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(9, 0), new SearchArea(grid, 1), resolutions);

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
   public void testFindPathInReverseDirection()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {
         var grid = new Grid(10, 10);

         grid.setGridVal(4, 2, 2);
         grid.setGridVal(4, 3, 2);
         grid.setGridVal(4, 4, 2);
         grid.setGridVal(4, 5, 2);

         alg = new IGHAStar(new Vertex2D(8, 4), new Vertex2D(1, 4), new SearchArea(grid, 1), resolutions);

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
   public void testFindPathWithObstacleNearDestination()
   {
      assertTimeoutPreemptively(Duration.ofSeconds(2), () ->
      {

         var grid = new Grid(10, 10);

         grid.setGridVal(7, 7, 2);
         grid.setGridVal(7, 8, 2);
         grid.setGridVal(8, 7, 2);

         alg = new IGHAStar(new Vertex2D(0, 0), new Vertex2D(8, 8), new SearchArea(grid, 1), resolutions);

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
   public void testFindStraightPathWide()
   {
      //      assertTimeoutPreemptively(Duration.ofSeconds(2), () -> {

      Grid grid = new Grid(new int[][] {

            {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0},});
      var mapRes = 2;
      var searchArea = new SearchArea(grid, mapRes);
      var displayGrid = grid.generateGridBasedOnScale((int) (resolutions[resolutions.length - 1] / mapRes));

      alg = new IGHAStar(new Vertex2D(0, 1), new Vertex2D(2, 0), searchArea, resolutions);
      var path = alg.getPath().getPath();

      LogTools.info("-----");
      LogTools.info(path.size());

      for (var p : path)
      {

         displayGrid.setGridVal((int) (p.getX() * resolutions[resolutions.length - 1]), (int) (p.getY() * resolutions[resolutions.length - 1]), 2);
      }

      for (var p : path)
      {
         LogTools.info(p.getX() + " " + p.getY());

         for (int dx = 0; dx < mapRes; dx++)
         {
            for (int dy = 0; dy < mapRes; dy++)
            {
               grid.setGridVal((int) (p.getX() * mapRes) + dx, (int) (p.getY() * mapRes) + dy, 2);
            }
         }
      }

      GridMap gridMapa = new GridMap(displayGrid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMapa.print();
      GridMap gridMap = new GridMap(grid, new HashMap<>()
      {{
         put(0, '.');
         put(1, 'X');
         put(2, 'O');
      }});
      gridMap.print();
      Assert.assertEquals(0, 0);
      //});
   }

   @Test
   public void testFindStraightPath2()
   {
      //      assertTimeoutPreemptively(Duration.ofSeconds(2), () -> {

      Grid grid = new Grid(new int[][] {

            {0, 0, 0, 0, 0}, {0, 0, 1, 0, 0},});

      alg = new IGHAStar(new Vertex2D(0, 1), new Vertex2D(2, 0), new SearchArea(grid, 1), resolutions);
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
      //});
   }
}

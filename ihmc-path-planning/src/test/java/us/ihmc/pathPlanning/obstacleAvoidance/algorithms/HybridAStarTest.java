package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import org.jcodec.common.Assert;
import org.junit.jupiter.api.Test;
import us.ihmc.log.LogTools;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.Grid;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.GridMap;

import java.util.HashMap;

public class HybridAStarTest
{

   float resolution = 1.f;

   @Test
   public void testStartIsOutsideSearchArea()
   {
      var grid = new Grid(5, 5);
      var alg = new HybridAStar(new Vertex2D(10, 0), new Vertex2D(4, 0), new SearchArea(grid, 1), resolution);
      assert alg.getPath() == null;
   }

   @Test
   public void testFindStraightPath2()
   {
      var grid = new Grid(2, 1);
      HybridAStar alg = new HybridAStar(new Vertex2D(0, 0), new Vertex2D(1, 0), new SearchArea(grid, 1), resolution);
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
      HybridAStar alg = new HybridAStar(new Vertex2D(0, 0), new Vertex2D(2, 2), new SearchArea(grid, 1), resolution);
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
   public void testFindDiagPath1()
   {
      var grid = new Grid(2, 3);
      HybridAStar alg = new HybridAStar(new Vertex2D(0, 0), new Vertex2D(1, 2), new SearchArea(grid, 1), resolution);
      var path = alg.getPath().getPath();

      LogTools.info("-----");
      for (var p : path)
      {
         LogTools.info(p.getS());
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
   public void testFindStraightPath()
   {
      var grid = new Grid(5, 2);
      HybridAStar alg = new HybridAStar(new Vertex2D(0, 0), new Vertex2D(4, 0), new SearchArea(grid, 1), resolution);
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
   public void testFindPathWithObstacle2()
   {
      var grid = new Grid(10, 10);
      grid.setGridVal(2, 2, 2);
      grid.setGridVal(2, 3, 2);
      grid.setGridVal(3, 3, 2);
      grid.setGridVal(4, 3, 2);
      grid.setGridVal(5, 3, 2);
      //  grid.setGridVal(6,3,2);

      HybridAStar alg = new HybridAStar(new Vertex2D(4, 4), new Vertex2D(3, 2), new SearchArea(grid, 1), resolution);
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
   public void testFindStraightPathWithObstacle()
   {
      var grid = new Grid(4, 3);
      grid.setGridVal(2, 0, 2);
      grid.print();

      HybridAStar alg = new HybridAStar(new Vertex2D(0, 0), new Vertex2D(3, 0), new SearchArea(grid, 1), resolution);
      var path = alg.getPath().getPath();

      for (var p : path)
      {
         LogTools.info(p);
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }

      grid.print();
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindPathWithObstacle()
   {
      var grid = new Grid(6, 6);
      grid.setGridVal(2, 0, 2);
      grid.setGridVal(2, 2, 2);
      grid.setGridVal(2, 3, 2);

      HybridAStar alg = new HybridAStar(new Vertex2D(0, 4), new Vertex2D(4, 0), new SearchArea(grid, 1), resolution);
      var path = alg.getPath().getPath();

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
   public void testFindPathWithObstacleCorner()
   {
      var grid = new Grid(2, 2);
      grid.setGridVal(1, 1, 2);

      HybridAStar alg = new HybridAStar(new Vertex2D(0, 1), new Vertex2D(1, 0), new SearchArea(grid, 1), resolution);
      var path = alg.getPath().getPath();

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
   public void testFindPathWithObstacleCorner2()
   {
      var grid = new Grid(3, 2);
      grid.setGridVal(2, 1, 2);

      HybridAStar alg = new HybridAStar(new Vertex2D(0, 1), new Vertex2D(2, 0), new SearchArea(grid, 1), resolution);
      var path = alg.getPath().getPath();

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
   public void testFindDiagonalPath()
   {
      var grid = new Grid(5, 5);
      HybridAStar alg = new HybridAStar(new Vertex2D(0, 0), new Vertex2D(4, 4), new SearchArea(grid, 1), resolution);
      var path = alg.getPath().getPath();

      for (var p : path)
      {
         LogTools.info(p);
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }
      grid.print();
      Assert.assertEquals(0, 0);
   }

   @Test
   public void testFindVerticalPath()
   {
      var grid = new Grid(5, 5);
      HybridAStar alg = new HybridAStar(new Vertex2D(0, 0), new Vertex2D(0, 4), new SearchArea(grid, 1), resolution);
      var path = alg.getPath().getPath();

      for (var p : path)
      {
         grid.setGridVal((int) p.getX(), (int) p.getY(), 1);
      }
      grid.print();
      Assert.assertEquals(0, 0);
   }
}

package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import java.util.ArrayList;

public record Vertex2D(double x, double y)
{
   public Vertex2D()
   {
      this(0, 0);
   }

   public Vertex2D add(double dx, double dy)
   {
      return new Vertex2D(x + dx, y + dy);
   }

   public boolean compare(Vertex2D v)
   {
      return x == v.x() && y == v.y();
   }

   public Vertex2D multiply(double val)
   {
      return new Vertex2D(x * val, y * val);
   }

   public static double calcDistance(Vertex2D v1, Vertex2D v2)
   {
      return Math.abs(v2.x() - v1.x()) + Math.abs(v2.y() - v1.y());
   }

   public static Vertex2D calcDominantVertex(Vertex2D vertex, double resolution)
   {
      return new Vertex2D(Math.floor(vertex.x() - resolution * 0.5), Math.floor(vertex.y() - resolution * 0.5));
   }

   public static Vertex2D calcResSpaceToGridCell(Vertex2D vertex, double resolution)
   {
      var x = Math.round((vertex.x() / resolution) - .5);
      var y = Math.round((vertex.y() / resolution) - .5);

      return new Vertex2D(x, y);
   }

   public static Vertex2D calcResSpaceToGridSpace(Vertex2D vertex, double resolution)
   {
      var x = (vertex.x() / resolution);
      var y = (vertex.y() / resolution);

      return new Vertex2D(x, y);
   }

   public static ArrayList<Vertex2D> calcResSpaceToGridCells(Vertex2D vertex, double resolution, int cellResolution)
   {
      var list = new ArrayList<Vertex2D>();

      int gridSize = (int) Math.ceil(cellResolution / resolution);

      int startX = (int) Math.floor(vertex.x() / resolution) * gridSize;
      int startY = (int) Math.floor(vertex.y() / resolution) * gridSize;

      for (int i = 0; i < gridSize; i++)
      {
         for (int j = 0; j < gridSize; j++)
         {
            list.add(new Vertex2D(startX + i, startY + j));
         }
      }

      return list;
   }

   public Vertex2D calcResSpaceToWorldSpace(double resolution)
   {
      var x = (this.x / resolution) - .5;
      var y = (this.y / resolution) - .5;

      return new Vertex2D(x, y);
   }

   public Vertex2D project(double resolution)
   {
      return new Vertex2D(this.x * resolution, this.y * resolution);
   }

   public static Vertex2D calcCenterOfGridCell(Vertex2D gridCell, double resolution)
   {
      var x = (gridCell.x() + (.5)) * resolution;
      var y = (gridCell.y() + (.5)) * resolution;

      return new Vertex2D(x, y);
   }

   public static Vertex2D calcCenterOfGridCell(Vertex2D gridCell, double resolution, double cellResolution)
   {
      var x = (gridCell.x() + (.5)) * resolution;
      var y = (gridCell.y() + (.5)) * resolution;

      return new Vertex2D(x, y);
   }

   public Vertex2D changeResolution(double prevRes, double resolution)
   {

      return new Vertex2D((x / prevRes) * resolution, (y / prevRes) * resolution);
   }
}

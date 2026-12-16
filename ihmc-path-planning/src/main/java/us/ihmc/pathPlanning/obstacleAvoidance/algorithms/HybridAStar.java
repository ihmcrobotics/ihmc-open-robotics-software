package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import us.ihmc.euclid.tuple2D.Vector2D;
import us.ihmc.euclid.tuple4D.Vector4D;
import us.ihmc.log.LogTools;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;

/**
 * Hybrid A* alg
 * https://felipe-jeon.vercel.app/blog/post19
 *
 * @version 1.0
 */
public class HybridAStar extends AStar
{

   protected final double resolution;
   protected Vertex2D startInResSpace;
   protected Vertex2D goalInResSpace;
   protected final HashMap<Vertex2D, Node> discretizedRegion;

   public HybridAStar(Vertex2D startCell, Vertex2D goalCell, SearchArea searchArea, double resolution)
   {
      super(startCell, goalCell, searchArea);
      this.resolution = resolution;
      this.startInResSpace = calcCenterOfGridCell(startCell, resolution);
      this.goalInResSpace = calcCenterOfGridCell(this.goalCell, resolution);
      this.discretizedRegion = new HashMap<>();
   }

   public void setStartInWorldSpace(Vertex2D start)
   {

      var x = (start.x() + (.5)) * resolution;
      var y = (start.y() + (.5)) * resolution;

      this.startInResSpace = new Vertex2D(x, y);
   }

   private Vertex2D calcCenterOfGridCell(Vertex2D gridCell, double resolution)
   {
      var x = (gridCell.x() + (.5)) * resolution;
      var y = (gridCell.y() + (.5)) * resolution;

      return new Vertex2D(x, y);
   }

   private Vertex2D calcResSpaceToGridCell(Vertex2D vertex)
   {
      var x = Math.round((vertex.x() / resolution) - .5);
      var y = Math.round((vertex.y() / resolution) - .5);

      return new Vertex2D(x, y);
   }

   private Vertex2D calcResSpaceToWorldSpace(Vertex2D vertex)
   {
      var x = (vertex.x() / resolution) - .5;
      var y = (vertex.y() / resolution) - .5;

      return new Vertex2D(x, y);
   }

   private Vertex2D calcDominantVertex(Vertex2D vertex)
   {

      return new Vertex2D((int) (vertex.x() + .5), (int) (vertex.y() + .5));
   }

   protected boolean addNextNode(Node u, double dx, double dy)
   {

      Vector2D dir = rotate(dx, dy, u.getYaw());

      var yaw = u.getYaw();

      yaw += (dy == 0) ? 0 : (dy == -1) ? Math.toRadians(-90) : Math.toRadians(90);

      var vertex = u.getVertex().add(dir.getX(), dir.getY());
      var vertexGrid = calcResSpaceToGridCell(vertex);

      if (!closedSet.contains(vertex) && searchArea.isInGridFreeSpace((int) vertexGrid.x(), (int) vertexGrid.y()))
      {

         double dxg = Math.abs(goalInResSpace.x() - vertex.x());
         double dyg = Math.abs(goalInResSpace.y() - vertex.y());

         double h = Math.max(dxg, dyg) + (Math.sqrt(2) - 1) * Math.min(dxg, dyg);

         var parent = u.getParent();
         var g = (parent == null) ? calcDistance(startInResSpace, vertex) : u.getG() + calcDistance(u.getVertex(), vertex);

         var dominantVertex = calcDominantVertex(vertex);
         var curNode = new Node(u, vertex, g, h, h + g, yaw);
         if (!discretizedRegion.containsKey(dominantVertex))
         {
            var node = new Node(u, dominantVertex, u.getG(), u.getH(), u.getF(), yaw);
            discretizedRegion.put(vertex, node);
            openList.add(curNode);
         }
         else
         {
            var dominantNode = discretizedRegion.get(dominantVertex);
            if (g < dominantNode.getG())
            {
               openList.remove(dominantNode);
               discretizedRegion.replace(dominantVertex, new Node(u, dominantVertex, g, h, g + h, yaw));
               openList.add(curNode);
            }
         }

         return true;
      }

      return false;
   }

   @Override
   protected void addAdjacentNodes(Node u)
   {

      if (addNextNode(u, 1, 0))
      {
         addNextNode(u, 1, 1);
         addNextNode(u, 1, -1);
      }

      closedSet.add(u.getVertex());
   }

   @Override
   public Path getPath()
   {

      if (!isInSearchArea(startCell) || !isInSearchArea(goalCell))
      {
         return null;
      }

      openList.add(new Node(null, startInResSpace, 0, 0, 0));

      while (!openList.isEmpty())
      {
         var u = openList.poll();

         if (calcDistance(u.getVertex(), goalInResSpace) < .5)
         {

            Path path = new Path();
            var vertex = u.getVertex();
            var vertexWorld = calcResSpaceToWorldSpace(vertex);

            var waypoint = new Vector4D(vertexWorld.x(), vertexWorld.y(), 0, u.getYaw());
            Node parent;
            while ((parent = u.getParent()) != null)
            {
               vertex = parent.getVertex();
               vertexWorld = calcResSpaceToWorldSpace(vertex);

               var angle = Math.atan2(waypoint.getY() - vertexWorld.y(), waypoint.getX() - vertexWorld.x());

               path.addToStart(waypoint);
               waypoint = new Vector4D(vertexWorld.x(), vertexWorld.y(), 0, angle);

               u = parent;
            }
            path.addToStart(waypoint);

            return path;
         }
         else
         {
            addAdjacentNodes(u);
         }
      }
      return null;
   }

   protected double calcDistance(Vertex2D v1, Vertex2D v2)
   {
      double dx = Math.abs(v2.x() - v1.x());
      double dy = Math.abs(v2.y() - v1.y());
      return dx + dy;
   }

   protected Vector2D rotate(double dx, double dy, double angle)
   {
      return new Vector2D(dx * Math.cos(angle) - dy * Math.sin(angle), dx * Math.sin(angle) + dy * Math.cos(angle));
   }
}


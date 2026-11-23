package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import us.ihmc.euclid.tuple2D.Vector2D;
import us.ihmc.euclid.tuple4D.Vector4D;
import us.ihmc.log.LogTools;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.Grid;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Vector;

public class HybridAStarNew extends AStar
{


   protected final double resolution;
   protected Vertex2D startInResSpace;
   protected Vertex2D goalInResSpace;
   protected final HashMap<Vertex2D, Node> discretizedRegion;

   public HybridAStarNew(Vertex2D startCell, Vertex2D goalCell, SearchArea searchArea, double resolution)
   {
      super(startCell, goalCell, searchArea);
      this.resolution = resolution;
      this.startInResSpace = calcCenterOfGridCell(startCell, resolution);
      this.goalInResSpace = calcCenterOfGridCell(this.goalCell, resolution);
      this.discretizedRegion = new HashMap<>();

   }

   private Vertex2D calcCenterOfGridCell(Vertex2D gridCell, double resolution)
   {
      var x = (gridCell.x() + (.5))*resolution;
      var y = (gridCell.y() + (.5))*resolution;

      return new Vertex2D(x,y);


   }

   private Vertex2D calcResSpaceToGridCell(Vertex2D vertex)
   {
      var x = Math.round((vertex.x()/resolution)  -.5);
      var y = Math.round((vertex.y()/resolution)  -.5);

      return new Vertex2D(x,y);


   }

   private Vertex2D calcDominantVertex(Vertex2D vertex)
   {

      return new Vertex2D((int) (vertex.x()+.5),(int) (vertex.y()+.5));


   }


      protected boolean addNextNode(Node u, double dx, double dy){

         Vector2D dir = rotate(dx,dy,u.yaw());


      var yaw = u.yaw();

      yaw += (dy == 0) ? 0 : (dy == -1) ? Math.toRadians(-90)  : Math.toRadians(90) ;

         // v = rotate(v.getX(),v.getY(),yaw);

         var vertex = u.vertex().add(dir.getX(), dir.getY());
         var vertexGrid = calcResSpaceToGridCell(vertex);




      if (!closedSet.contains(vertex) &&  searchArea.isInGridFreeSpace(vertexGrid.x(),vertexGrid.y())){

         double dxg = Math.abs(goalInResSpace.x() - vertex.x());
         double dyg = Math.abs(goalInResSpace.y() - vertex.y());

         double h = Math.max(dxg, dyg) + (Math.sqrt(2) - 1) * Math.min(dxg, dyg);

         var parent = u.parent();
         var g = (parent == null) ? calcDistance(startInResSpace,vertex) : u.g()+calcDistance(u.vertex(),vertex);

         var dominantVertex =calcDominantVertex(vertex);
         var curNode = new Node(u,vertex,g,h,h+g,yaw);
         if(!discretizedRegion.containsKey(dominantVertex)){
            var node = new Node(u,dominantVertex,u.g(),u.h(),u.f(),yaw);
            discretizedRegion.put(vertex,node);
            openList.add(curNode);
         }
         else{
            var dominantNode = discretizedRegion.get(dominantVertex);
            if(g < dominantNode.g()){
               openList.remove(dominantNode);
               discretizedRegion.replace(dominantVertex,new Node(u,dominantVertex,g,h,g+h, yaw));
               openList.add(curNode);

            }

         }





      return  true;
      }

      return false;
   }


   @Override
   protected void addAdjacentNodes(Node u)
   {

      if(addNextNode(u,1,0)){
         addNextNode(u,1,1);
         addNextNode(u , 1, -1);

      }


      closedSet.add(u.vertex());

   }

   @Override
   public List<Vector4D> getPath()
   {

      if (!isInSearchArea(startCell) || !isInSearchArea(goalCell))
      {
         return null;
      }


      openList.add(new Node(null, startInResSpace, 0, 0, 0));

      while (!openList.isEmpty())
      {
         var u = openList.poll();
         LogTools.info(u.vertex());
         LogTools.info(calcResSpaceToGridCell(u.vertex()));
         LogTools.info("------");

         if (calcDistance(u.vertex(),goalInResSpace) < .5){

            List<Vector4D> path = new ArrayList<>();
            var vertex = u.vertex();
            var vertexGrid = calcResSpaceToGridCell(vertex);

            path.add(new Vector4D(vertexGrid.x(),vertexGrid.y(),0,u.yaw()));
            Node parent;
            while ((parent = u.parent()) != null)
            {
               LogTools.info(vertex);
               vertex = parent.vertex();
               vertexGrid = calcResSpaceToGridCell(vertex);

               path.add(0, new Vector4D(vertexGrid.x(),vertexGrid.y(),0,parent.yaw()));
               u = parent;

            }
            return path;
         }else{
            addAdjacentNodes(u);
         }

      }
      return null;
   }

   protected double calcDistance(Vertex2D v1, Vertex2D v2){
      double dx = Math.abs(v2.x() - v1.x());
      double dy = Math.abs(v2.y() - v1.y());
      return dx+dy;
   }

   protected Vector2D rotate(double dx, double dy, double angle) {
  return new Vector2D(dx * Math.cos(angle) - dy * Math.sin(angle), dx * Math.sin(angle) + dy * Math.cos(angle));
   }

}


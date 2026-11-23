package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import us.ihmc.euclid.tuple4D.Vector4D;
import us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments.Grid;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.PriorityQueue;
import java.util.Queue;
import java.util.Set;

public class AStar implements ObstacleAvoidancePathPlannerAlgInterface
{

   Queue<Node> openList = new PriorityQueue<>(Comparator.comparingDouble(Node::f));
   protected Set<Vertex2D> closedSet;

   protected Vertex2D startCell;
   protected Vertex2D goalCell;
   protected SearchArea searchArea;

   public AStar(Vertex2D start, Vertex2D goal, SearchArea searchArea)
   {
      this.startCell = start;
      this.goalCell = goal;
      this.searchArea = searchArea;
      this.closedSet = new HashSet<>();
   }

   protected void addAdjacentNodes(Node u)
   {

      for(int dy = -1; dy <= 1; dy++){
         for(int dx = -1; dx <= 1; dx++){

            var vertex = u.vertex().add(dx,dy);

            if( (dx != 0 || dy != 0) &&  !closedSet.contains(vertex) && searchArea.isInGrid(vertex.x(), vertex.y()) && searchArea.getGridVal(vertex.x(),vertex.y()) == 0){

               double dxg = Math.abs(goalCell.x() - vertex.x());
               double dyg = Math.abs(goalCell.y() - vertex.y());

               double h = Math.max(dxg, dyg) + (Math.sqrt(2) - 1) * Math.min(dxg, dyg);

               var parent = u.parent();
               double g = (parent != null) ? calcCostOfPath(u,parent) : 1;

               var n = new Node(u, vertex,g,h,g+h);

               openList.add(n);
               closedSet.add(vertex);
            }
         }
      }



   }

   protected double calcCostOfPath(Node n1, Node n2){

      double dx = n1.vertex().x() - n2.vertex().x();
      double dy = n1.vertex().y() - n2.vertex().y();
      return n2.g() + Math.hypot(dx, dy);
}


   protected boolean isInSearchArea(Vertex2D v){
      return searchArea.isInGrid((int) startCell.x(), (int) startCell.y());
   }

   @Override
   public List<Vector4D> getPath()
   {

      if(!isInSearchArea(startCell) || !isInSearchArea(goalCell)){
         return null;
      }

      openList.add(new Node(startCell));
      while (!openList.isEmpty()) {
         var u = openList.poll();
         closedSet.add(u.vertex());

         if (u.vertex().equals(goalCell)) {
            List<Vector4D> path = new ArrayList<>();
            path.add(new Vector4D(u.vertex().x(),u.vertex().y(),0,0));
            Node parent;
            while ((parent = u.parent()) != null) {
               var v = parent.vertex();
               path.add(0, new Vector4D(u.vertex().x(),u.vertex().y(),0,0));
               u = parent;
            }
            return path;
         } else {
            addAdjacentNodes(u);
         }
      }
      return null;
   }
}

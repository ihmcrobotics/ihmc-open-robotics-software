package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import us.ihmc.euclid.tuple2D.Vector2D;
import us.ihmc.euclid.tuple4D.Vector4D;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.PriorityQueue;
import java.util.Set;

/**
 * Incremental Generalized Hybrid A*  alg
 * https://personalrobotics.cs.washington.edu/IGHAStar/index.html
 * https://personalrobotics-files.cs.washington.edu/talia2025ighastar.pdf
 *
 * @version 1.0
 */
public class IGHAStar extends MultiResolutionHybridAStar
{

   private final PriorityQueue<IGHANode> activeNodes = new PriorityQueue<>(Comparator.comparingDouble(IGHANode::getF));

   private final PriorityQueue<IGHANode> inactiveNodes = new PriorityQueue<>(Comparator.comparingDouble(IGHANode::getF));

   private final List<HashMap<Vertex2D, IGHANode>> dominantNodes = new ArrayList<>();

   private final Set<IGHANode> expandedNodes = new HashSet<>();
   private final HashMap<IGHANode, HashSet<Integer>> expandedNodesMap = new HashMap<>();

   private int nextLevel = 0;
   private int level = 0;
   private int hysteresis = 0;


   private float disToGoal = .5f;

   private boolean greedy = false;

   private int hysteresis_threshold = 16;

   private boolean atLeastOneExpansion = false;

   private boolean addCorners = false;


   public IGHAStar(Vertex2D startCell, Vertex2D goalCell, SearchArea searchArea, int[] resolutions)
   {

      super(startCell, goalCell, searchArea, resolutions);

      for (int i = 0; i < resolutions.length; i++)
      {
         dominantNodes.add(new HashMap<>());
      }
   }

   private void processSuccessors(List<IGHANode> successors)
   {

      for (IGHANode node : successors)
      {

         Vertex2D vertex = Vertex2D.calcDominantVertex(node.getVertex(), resolutions[level]);

         double previousG = getG(level, vertex);

         if (node.getG() < previousG)
         {

            updateDominance(node);

            node.activate();
            activeNodes.add(node);
            atLeastOneExpansion = true;
         }
         else
         {
            node.deactivate();
            inactiveNodes.add(node);
         }
      }
   }

   private void updateDominance(IGHANode node)
   {

      node.setDomLevel(level);

      for (int l = 0; l < level; l++)
      {

         Vertex2D vertex = Vertex2D.calcDominantVertex(node.getVertex(), resolutions[l]);

         double previousG = getG(l, vertex);

         if (node.getG() < previousG)
         {

            node.setDomLevel(l);

            dominantNodes.get(l).put(vertex, node);

            break;
         }
      }

      Vertex2D currentVertex = Vertex2D.calcDominantVertex(node.getVertex(), resolutions[level]);

      IGHANode previous = dominantNodes.get(level).get(currentVertex);

      if (previous != null && previous != node)
      {

         if (activeNodes.remove(previous))
         {

            previous.deactivate();
            inactiveNodes.add(previous);
         }
      }

      dominantNodes.get(level).put(currentVertex, node);
   }

   @Override
   public Path getPath()
   {

      Path bestPath = new Path();

      double bestCost = bestPath.getTotalCost();

      level = 0;
      nextLevel = 0;
      hysteresis = 0;

      atLeastOneExpansion = false;

      activeNodes.clear();
      inactiveNodes.clear();
      expandedNodes.clear();

      for (int i = 0; i < resolutions.length; i++)
      {
         dominantNodes.get(i).clear();
      }

      IGHANode startNode = new IGHANode(null, startInResSpace, 0, 0, 0, 0, true);

      startNode.setDomLevel(0);
      startNode.setRank(0);

      activeNodes.add(startNode);

      if (!isInSearchArea(startCell) )
      {


         return null;
      }

      if (!isInSearchArea(goalCell) && !generateNewGoal())
      {

         return null;
      }

      while (!activeNodes.isEmpty() || (!inactiveNodes.isEmpty() && atLeastOneExpansion))
      {

         activate();
         atLeastOneExpansion = false;

         while (!activeNodes.isEmpty())
         {

            IGHANode peek = activeNodes.peek();

            if (peek.getF() >= bestCost)
            {
               break;
            }

            var vg = Vertex2D.calcCenterOfGridCell(this.goalCell, resolutions[level]);

            if (Vertex2D.calcDistance(peek.getVertex(), vg) < disToGoal * resolutions[level])
            {

               bestPath = emitPath(peek);
               bestCost = bestPath.getTotalCost();
               if(greedy){
                  return bestPath;
               }
               break;
            }

            if (shift())
            {
               break;
            }

            IGHANode u = activeNodes.poll();

            u.deactivate();
            inactiveNodes.add(u);

            expandedNodes.add(u);

            if (expandedNodesMap.containsKey(u))
            {
               expandedNodesMap.get(u).add(level);
            }
            else
            {
               expandedNodesMap.put(u, new HashSet<>(level));
               expandedNodesMap.get(u).add(level);
            }

            List<IGHANode> successors = getSuccessors(u);

            processSuccessors(successors);
         }

         combineQueues(bestCost);

         changeResolution();
      }

      return bestPath;
   }


   //TODO implement
   private boolean generateNewGoal()
   {
      return false;
   }

   private Path emitPath(IGHANode u)
   {


      Path path = new Path();

      double resolution = resolutions[level];

      var vertex = u.getVertex();
      var vertexWorld = vertex.calcResSpaceToWorldSpace(resolution);

      var waypoint = new Vector4D(vertexWorld.x(), vertexWorld.y(), 0, u.getYaw());

      IGHANode parent;

      while ((parent = u.getParent()) != null)
      {
         vertex = parent.getVertex();
         vertexWorld = vertex.calcResSpaceToWorldSpace(resolution);

         double angle = Math.atan2(waypoint.getY() - vertexWorld.y(), waypoint.getX() - vertexWorld.x());

         path.addToStart(waypoint);

         waypoint = new Vector4D(vertexWorld.x(), vertexWorld.y(), 0, angle);

         u = parent;
      }

      path.addToStart(waypoint);

      return path;


   }


   // checks the one in front, only if this one is free then it checks the sides
   // it is based on the general hybrid a* kinematic movement
   private List<IGHANode> getSuccessors(IGHANode u)
   {

      var successors = new ArrayList<IGHANode>();
      IGHANode parent = addSuccessor(u, 1, 0);
      if (parent != null)
      {
         successors.add(parent);


         var successor = addSuccessor(u, 1, 1);
         if (successor != null)
         {

            if(addCorners)
               successor.setParent(parent);
            successors.add(successor);
         }

         successor = addSuccessor(u, 1, -1);
         if (successor != null)
         {

            if(addCorners)
               successor.setParent(parent);

            successors.add(successor);
         }
      }

      atLeastOneExpansion = true;

      return successors;
   }

   private IGHANode addSuccessor(IGHANode u, double dx, double dy)
   {

      Vector2D dir = rotate(dx, dy, u.getYaw());

      double yaw = u.getYaw();

      if (dy == -1)
      {
         yaw -= Math.toRadians(90);
      }
      else if (dy == 1)
      {
         yaw += Math.toRadians(90);
      }

      Vertex2D vertex = u.getVertex().add(dir.getX(), dir.getY());

      var gridcc = Vertex2D.calcResSpaceToGridSpace(vertex, resolutions[level]);

      if (!searchArea.isInGridFreeSpaceSafeArea(gridcc.x(), gridcc.y()))
      {
         return null;
      }

      var resolution = resolutions[level];

      double h = calcH(vertex);

      double g= calcG(vertex,u,resolution);


      IGHANode successor = new IGHANode(u, vertex, g, h, g + h, yaw);

      successor.setLevel(level);
      successor.setDomLevel(level);

      return successor;
   }


   private double calcH(Vertex2D vertex){
      return  Vertex2D.calcDistance(vertex, goalInResSpace);
   }

   private double calcG(Vertex2D vertex, IGHANode u, double resolution ){
      return  u.getG() + Vertex2D.calcDistance(u.getVertex(), vertex) / resolution;
   }

   private void activate()
   {

      List<IGHANode> activated = new ArrayList<>();

      Iterator<IGHANode> iterator = inactiveNodes.iterator();

      while (iterator.hasNext())
      {

         IGHANode node = iterator.next();

         if (expandedNodesMap.containsKey(node) && expandedNodesMap.get(node).contains(level))
         {
            continue;
         }

         Vertex2D vertex = Vertex2D.calcDominantVertex(node.getVertex(), resolutions[level]);

         double previousG = getG(level, vertex);

         if (node.getRank() == 0 && node.getG() <= previousG)
         {

            node.activate();
            activated.add(node);
            iterator.remove();

            dominantNodes.get(level).put(vertex, node);
         }
      }

      activeNodes.addAll(activated);
   }

   private boolean shift()
   {

      IGHANode u = activeNodes.peek();

      if (u == null)
      {
         nextLevel = Math.min(level + 1, resolutions.length - 1);
         return false;
      }

      if (!atLeastOneExpansion)
      {
         return false;
      }

      nextLevel = Math.min(level + 1, resolutions.length - 1);

      if (u.getDomLevel() < level)
      {

         hysteresis++;

         if (hysteresis > hysteresis_threshold)
         {

            hysteresis = 0;
            nextLevel = u.getDomLevel();

            return true;
         }
      }

      return false;
   }

   private double getG(int l, Vertex2D vertex)
   {
      return (dominantNodes.get(l).containsKey(vertex)) ? dominantNodes.get(l).get(vertex).getG() : Double.POSITIVE_INFINITY;
   }

   private void localGUpdate(IGHANode node)
   {

      Vertex2D vertex = Vertex2D.calcDominantVertex(node.getVertex(), resolutions[level]);

      if (node.getG() < getG(level, vertex))
      {
         dominantNodes.get(level).put(vertex, node);
      }
   }

   private void combineQueues(double bestCost)
   {

      while (!activeNodes.isEmpty())
      {

         IGHANode node = activeNodes.poll();

         node.deactivate();

         if (node.getF() <= bestCost)
         {
            inactiveNodes.add(node);
         }
      }

      inactiveNodes.removeIf(node -> node.getF() > bestCost);
   }

   private void changeResolution()
   {

      if (level == nextLevel)
      {
         nextLevel = Math.min(level + 1, resolutions.length - 1);
      }
      level = nextLevel;

      var resolution = resolutions[level];

      for (IGHANode node : expandedNodes)
      {

         Vertex2D projected = node.getVertex().changeResolution(resolutions[node.getLevel()], resolution);

         node.setVertex(projected);
         node.setLevel(level);

         localGUpdate(node);
      }

      HashMap<Vertex2D, List<IGHANode>> gridCells = new HashMap<>();

      for (IGHANode node : inactiveNodes)
      {

         Vertex2D projected = node.getVertex().changeResolution(resolutions[node.getLevel()], resolution);

         node.setVertex(projected);
         node.setLevel(level);

         gridCells.computeIfAbsent(projected, k -> new ArrayList<>()).add(node);

         localGUpdate(node);
      }

      for (List<IGHANode> nodes : gridCells.values())
      {

         nodes.sort(Comparator.comparingDouble(IGHANode::getF));

         for (int i = 0; i < nodes.size(); i++)
         {
            nodes.get(i).setRank(i);
         }
      }
   }

   protected Vector2D rotate(double dx, double dy, double angle)
   {
      return new Vector2D(dx * Math.cos(angle) - dy * Math.sin(angle), dx * Math.sin(angle) + dy * Math.cos(angle));
   }
}

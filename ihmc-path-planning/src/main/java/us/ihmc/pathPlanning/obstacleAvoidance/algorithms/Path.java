package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

import us.ihmc.euclid.tuple4D.Vector4D;
import us.ihmc.log.LogTools;

import java.util.ArrayList;
import java.util.List;

/**
 * Holds vertices of path
 *
 * @version 1.0
 */
public class Path
{

   private List<Vector4D> path;
   private List<Double> transitionCosts;

   public Path()
   {
      path = new ArrayList<>();
      transitionCosts = new ArrayList<>();
   }

   public void add(Vector4D p)
   {
      path.add(p);
   }

   public void add(Vector4D p, double cost)
   {
      path.add(p);
      transitionCosts.add(cost);
   }

   public void addToStart(Vector4D p)
   {
      path.add(0, p);
   }

   public void addToStart(Vector4D p, double cost)
   {
      transitionCosts.add(0, cost);
      path.add(0, p);
   }

   public void print()
   {
      for (int i = 0; i < path.size(); ++i)
      {
         LogTools.info(path.get(i));
      }
   }

   public List<Vector4D> getPath()
   {
      return path;
   }

   public double getTotalCost()
   {
      if (path.isEmpty())
      {
         return Double.MAX_VALUE;
      }
      if (transitionCosts.isEmpty())
      {
         return path.size() << 2;
      }

      return transitionCosts.stream().mapToDouble(Double::doubleValue).sum();
   }
}

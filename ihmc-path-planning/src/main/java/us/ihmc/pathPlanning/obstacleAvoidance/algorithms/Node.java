package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

/**
 * Node used for pathfinding
 *
 * @version 1.0
 */
public class Node
{

   private Node parent;
   private Vertex2D vertex;

   private double g;
   private double h;
   private double f;

   private double yaw;

   public Node(Vertex2D vertex)
   {
      this(null, vertex, 0.0, 0.0, 0.0);
   }

   public Node(Node parent, Vertex2D vertex)
   {
      this(parent, vertex, 0.0, 0.0, 0.0);
   }

   public Node(Node parent, Vertex2D vertex, double g, double h, double f)
   {
      this(parent, vertex, g, h, f, 0.0);
   }

   public Node(Node parent, Vertex2D vertex, double g, double h, double f, double yaw)
   {

      this.parent = parent;
      this.vertex = vertex;
      this.g = g;
      this.h = h;
      this.f = f;
      this.yaw = yaw;
   }

   public Node getParent()
   {
      return parent;
   }

   public Vertex2D getVertex()
   {
      return vertex;
   }

   public double getG()
   {
      return g;
   }

   public double getH()
   {
      return h;
   }

   public double getF()
   {
      return f;
   }

   public double getYaw()
   {
      return yaw;
   }

   public void setParent(Node parent)
   {
      this.parent = parent;
   }

   public void setG(double g)
   {
      this.g = g;
   }

   public void setH(double h)
   {
      this.h = h;
   }

   public void setF(double f)
   {
      this.f = f;
   }

   public void setYaw(double yaw)
   {
      this.yaw = yaw;
   }
}


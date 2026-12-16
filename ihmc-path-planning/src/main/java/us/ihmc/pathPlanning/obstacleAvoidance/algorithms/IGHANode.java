package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

/**
 * Node used for IGHA pathfinding
 *
 * @version 1.0
 */
public class IGHANode
{

   private IGHANode parent;
   private Vertex2D vertex;

   private double g = Double.POSITIVE_INFINITY;
   private double h;
   private double f;

   private double yaw;

   private boolean active;
   private int level = 0;
   private int domLevel;
   private int rank = 0;

   private double resolution = 1;

   public IGHANode(Vertex2D vertex)
   {
      this.vertex = vertex;
   }

   public IGHANode(IGHANode parent, Vertex2D vertex)
   {
      this.parent = parent;
      this.vertex = vertex;
   }

   public IGHANode(IGHANode parent, Vertex2D vertex, double g, double h, double f)
   {
      this.parent = parent;
      this.vertex = vertex;
      this.g = g;
      this.h = h;
      this.f = f;
   }

   public IGHANode(IGHANode parent, Vertex2D vertex, double g, double h, double f, double yaw)
   {
      this.parent = parent;
      this.vertex = vertex;
      this.g = g;
      this.h = h;
      this.f = f;
      this.yaw = yaw;
   }

   public IGHANode(IGHANode parent, Vertex2D vertex, double g, double h, double f, double yaw, boolean active)
   {
      this.parent = parent;
      this.vertex = vertex;
      this.g = g;
      this.h = h;
      this.f = f;
      this.yaw = yaw;
      this.active = active;
   }

   public IGHANode getParent()
   {
      return parent;
   }

   public void setParent(IGHANode parent)
   {
      this.parent = parent;
   }

   public Vertex2D getVertex()
   {
      return vertex;
   }

   public void setVertex(Vertex2D vertex)
   {
      this.vertex = vertex;
   }

   public double getG()
   {
      return g;
   }

   public void setG(double g)
   {
      this.g = g;
   }

   public double getH()
   {
      return h;
   }

   public void setH(double h)
   {
      this.h = h;
   }

   public double getF()
   {
      return f;
   }

   public void setF(double f)
   {
      this.f = f;
   }

   public double getYaw()
   {
      return yaw;
   }

   public void setYaw(double yaw)
   {
      this.yaw = yaw;
   }

   public boolean isActive()
   {
      return active;
   }

   public void setActive(boolean active)
   {
      this.active = active;
   }

   public void activate()
   {
      this.active = true;
   }

   public void deactivate()
   {
      this.active = false;
   }

   public int getLevel()
   {
      return level;
   }

   public void setLevel(int level)
   {
      this.level = level;
   }

   public int getDomLevel()
   {
      return domLevel;
   }

   public void setDomLevel(int domLevel)
   {
      this.domLevel = domLevel;
   }

   public int getRank()
   {
      return rank;
   }

   public void setRank(int rank)
   {
      this.rank = rank;
   }
}

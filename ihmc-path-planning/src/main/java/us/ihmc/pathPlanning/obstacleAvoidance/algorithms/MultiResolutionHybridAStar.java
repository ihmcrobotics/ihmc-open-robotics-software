package us.ihmc.pathPlanning.obstacleAvoidance.algorithms;

/**
 * Multi-Resolution Hybrid A*
 * https://personalrobotics-files.cs.washington.edu/talia2025ighastar.pdf
 *
 * @version 1.0
 */
public class MultiResolutionHybridAStar extends AStar
{

   protected final int[] resolutions;
   protected Vertex2D startInResSpace;
   protected Vertex2D goalInResSpace;

   public MultiResolutionHybridAStar(Vertex2D startCell, Vertex2D goalCell, SearchArea searchArea, int[] resolutions)
   {
      super(startCell, goalCell, searchArea);
      this.resolutions = resolutions;

      // /searchArea.resolution not needed
      this.startInResSpace = Vertex2D.calcCenterOfGridCell(startCell, resolutions[0]);
      this.goalInResSpace = Vertex2D.calcCenterOfGridCell(this.goalCell, resolutions[0]);
   }

   public Path getPath()
   {
      Path path = null;
      Path newpath = null;
      for (int i = 0; i < resolutions.length; i++)
      {
         var hastar = new HybridAStar(startCell, goalCell, searchArea, resolutions[i]);
         newpath = hastar.getPath();
         if (path == null || newpath.getTotalCost() < path.getTotalCost())
         {
            path = newpath;
         }
      }

      return path;
   }
}

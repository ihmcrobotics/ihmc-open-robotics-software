package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;

import us.ihmc.log.LogTools;

/**
 * Represents matrix of ints
 * @version 1.0
 */
public class Grid
{

      // matrix storing items locations and code
      private int[][] matrix;
      private int sizeX;
      private int sizeY;

      private int outOfBoundsVal = 1;


      public Grid(int[][] matrix){
         this.matrix = matrix;
         this.sizeX = matrix[0].length;
         this.sizeY = matrix.length;
      }


      public Grid(int sizeX, int sizeY){
         this.sizeX = sizeX;
         this.sizeY = sizeY;
         matrix =   new int[sizeY][sizeX];
      }

      public void setGridVal(int x, int y, int valcode){
         if (matrix == null || y < 0 || y >= matrix.length ||
             x < 0 || x >= matrix[y].length)
         {
            return;
         }

         matrix[y][x] = valcode;      }

      public int getGridVal(int x, int y){
         return checkBounds(x,y) ? matrix[y][x]: outOfBoundsVal;
      }



      private boolean checkBounds(int x, int y){
         return x>= 0 && x < sizeX && y>= 0 && y < sizeY;
      }

      public int getSizeX()
      {
         return sizeX;
      }

      public int getSizeY()
      {
         return sizeY;
      }


      public void print(){
         StringBuilder s = new StringBuilder();

         s.append("Grid: → x, ↓ y \n");
         for(int y = 0; y < sizeY; y++){
            s.append('[');
            for(int x = 0; x < sizeX-1; x++){
               s.append(matrix[y][x]).append(", ");

            }
            s.append(matrix[y][sizeX-1]).append(']');

            s.append('\n');



         }

         LogTools.info(s);



      }





      public void printAt(int xl, int yl){
         for(int y = 0; y < sizeY; y++){
            StringBuilder s = new StringBuilder();
            for(int x = 0; x < sizeX; x++){
               if(x==xl && y==yl)
                  s.append("+").append(", ");
               else
                  s.append(matrix[y][x]).append(", ");


            }

            LogTools.info(s);


         }


      }

   public Grid generateGridBasedOnScale(int scale){

      int originalWidth = getSizeX();
      int originalHeight = getSizeY();


      int displayWidth = originalWidth * scale;
      int displayHeight = originalHeight * scale;

      Grid displayGrid = new Grid(new int[displayHeight][displayWidth]);

      for (int y = 0; y < originalHeight; y++) {
         for (int x = 0; x < originalWidth; x++) {

            int value = getGridVal(x, y);

            for (int dy = 0; dy < scale; dy++) {
               for (int dx = 0; dx < scale; dx++) {

                  displayGrid.setGridVal(
                        x * scale + dx,
                        y * scale + dy,
                        value
                  );
               }
            }
         }
      }

      return displayGrid;
   }

   public boolean isInGrid(int x, int y)
   {
      return checkBounds(x,y);
   }
}

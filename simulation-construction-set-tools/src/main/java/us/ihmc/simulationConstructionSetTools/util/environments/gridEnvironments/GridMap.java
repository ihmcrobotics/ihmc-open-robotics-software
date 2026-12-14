package us.ihmc.simulationConstructionSetTools.util.environments.gridEnvironments;


import us.ihmc.euclid.tuple4D.Vector4D;
import us.ihmc.log.LogTools;

import java.util.HashMap;
import java.util.Random;

/**
 * Holder of grid with translation of the int values
 * @version 1.0
 */
public class GridMap<T>
{

   private Grid grid;
   private HashMap<Integer, T> vals;
   private GridLoc start;



   public GridMap(int[][] matrix){

      this.grid = new Grid(matrix);
      this.vals = null;
      this.start = new GridLoc();
   }

   public GridMap(Grid grid,  HashMap<Integer,T> vals){

      this.grid = grid;
      this.vals = vals;
      this.start = new GridLoc();
   }





   public GridMap(int sizeX, int sizeY, HashMap<Integer,T> vals){

      this.grid = new Grid(sizeX,sizeY);
      this.vals = vals;
      this.start = new GridLoc();
   }

   public GridMap(int sizeX, int sizeY, HashMap<Integer,T> vals, GridLoc start){

      this.grid = new Grid(sizeX,sizeY);
      this.vals = vals;
      this.start = start;
   }


   public void swapVals(HashMap<Integer, T> vals){
      this.vals = vals;
   }



   public void setGridVal(int x, int y, int valcode){
       grid.setGridVal(x,y,valcode);
   }

   public int getGridVal(int x, int y){
         return grid.getGridVal(x,y);
   }


   public int getSizeX()
   {
      return grid.getSizeX();
   }

   public int getSizeY()
   {
      return grid.getSizeY();
   }

   private int rndInRange(int min, int max){
      return new Random().nextInt((max - min) + 1) + min;
   }

   private int rndInRange( int max){
      return new Random().nextInt((max) + 1);
   }


   public void printAt(int xl, int yl){
      grid.printAt(xl,yl);

   }


   //TODO abstract
   public Vector4D getStartPos()
   {
      return new Vector4D(start.x(),start.y(),0,0);
   }

   public void print()
   {
      StringBuilder s = new StringBuilder();

      s.append("Grid: → x, ↓ y \n");
      for(int y = 0; y < grid.getSizeY(); y++){
         s.append('[');
         for(int x = 0; x < grid.getSizeX()-1; x++){
            s.append(vals.get(grid.getGridVal(x,y))).append(" ");

         }

         s.append(vals.get(grid.getGridVal(grid.getSizeX()-1,y))).append(']');

         s.append('\n');

      }

      LogTools.info(s);

   }




}

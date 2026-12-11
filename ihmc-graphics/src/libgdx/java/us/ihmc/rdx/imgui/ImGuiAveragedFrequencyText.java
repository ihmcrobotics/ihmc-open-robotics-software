package us.ihmc.rdx.imgui;

import imgui.ImGui;
import us.ihmc.commons.time.FrequencyCalculator;

public class ImGuiAveragedFrequencyText
{
   private final FrequencyCalculator averagedFrequencyCalculator = new FrequencyCalculator();
   private long lastQueryTimeMs;
   private String text;
   private double frequency;

   public void ping()
   {
      averagedFrequencyCalculator.ping();
   }

   public void render()
   {
      ImGui.text(getText());
   }

   public String getText()
   {
      refresh();
      return text;
   }

   /** @return the averaged message rate in Hz, refreshed at most twice a second like {@link #getText()} */
   public double getFrequencyHz()
   {
      refresh();
      return frequency;
   }

   private void refresh()
   {
      long now = System.currentTimeMillis();

      if (text == null || now - lastQueryTimeMs > 500)
      {
         frequency = averagedFrequencyCalculator.getFrequencyDecaying();
         text = "%3d Hz".formatted((int) frequency);
         lastQueryTimeMs = now;
      }
   }
}

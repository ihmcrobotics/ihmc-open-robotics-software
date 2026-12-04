package us.ihmc.rdx.ui.graphics;

import com.badlogic.gdx.graphics.g3d.Renderable;
import com.badlogic.gdx.utils.Array;
import com.badlogic.gdx.utils.Pool;
import imgui.ImGui;
import imgui.flag.ImGuiTreeNodeFlags;
import imgui.type.ImBoolean;
import imgui.type.ImString;
import us.ihmc.rdx.imgui.ImGuiTools;
import us.ihmc.rdx.imgui.RDXPanel;
import us.ihmc.rdx.input.ImGui3DViewInput;
import us.ihmc.rdx.sceneManager.RDXRenderableProvider;
import us.ihmc.rdx.sceneManager.RDXSceneLevel;
import us.ihmc.rdx.ui.RDXBaseUI;
import us.ihmc.rdx.ui.graphics.ros2.RDXROS2ImageVisualizer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

public class RDXPerceptionVisualizersPanel extends RDXPanel implements RDXRenderableProvider
{
   private static final String WINDOW_NAME = "Perception Visualizers";
   /** Time a stream gets after being turned on before the panel reports that no messages arrive */
   private static final double NO_DATA_GRACE_PERIOD = 3.0;

   private final TreeSet<RDXVisualizer> visualizers = new TreeSet<>(Comparator.comparing(RDXVisualizer::getTitle));
   /** In the order they were added, which is the row order inside a group */
   private final List<RDXVisualizer> visualizersInAddedOrder = new ArrayList<>();
   private final List<String> groupOrder = new ArrayList<>();
   /** Rows that were on when their group was turned off, to turn back on with the group */
   private final Map<String, Set<RDXVisualizer>> activeBeforeGroupTurnedOff = new HashMap<>();
   private final Set<String> groupsRenderedBefore = new HashSet<>();
   private final ImBoolean groupActive = new ImBoolean();
   private final ImBoolean rowActive = new ImBoolean();
   // Search filter
   private final ImString filter = new ImString();
   private boolean created = false;

   public RDXPerceptionVisualizersPanel()
   {
      super(WINDOW_NAME);
      setRenderMethod(this::renderImGuiWidgets);
   }

   public void addVisualizer(RDXVisualizer visualizer)
   {
      visualizers.add(visualizer);
      visualizersInAddedOrder.add(visualizer);
      RDXPanel panel = visualizer.getPanel();
      if (panel != null)
         addChild(panel);
      if (created)
         visualizer.create();
   }

   public void removeVisualizer(RDXVisualizer visualizer)
   {
      visualizers.remove(visualizer);
      visualizersInAddedOrder.remove(visualizer);
      RDXPanel panel = visualizer.getPanel();
      if (panel != null)
         queueRemoveChild(panel);
   }

   /**
    * Sets the order groups are drawn in. Groups not listed follow, in the order their first visualizer was added.
    */
   public void setGroupOrder(String... groups)
   {
      groupOrder.clear();
      groupOrder.addAll(Arrays.asList(groups));
   }

   public void create(RDXBaseUI baseUI)
   {
      baseUI.getPrimary3DPanel().addImGui3DViewPickCalculator(this::calculate3DViewPick);
      baseUI.getPrimary3DPanel().addImGui3DViewInputProcessor(this::processImGuiInput);
      baseUI.getImGuiPanelManager().addPanel(this);
      baseUI.getPrimaryScene().addRenderableProvider(this);

      for (RDXVisualizer visualizer : visualizers)
      {
         visualizer.create();
      }
      created = true;
   }

   public void update()
   {
      for (RDXVisualizer visualizer : visualizers)
      {
         if (visualizer.isActive())
            visualizer.update();
      }
   }

   public void calculate3DViewPick(ImGui3DViewInput input)
   {
      for (RDXVisualizer visualizer : visualizers)
      {
         if (visualizer.isActive())
            visualizer.calculate3DViewPick(input);
      }
   }

   public void processImGuiInput(ImGui3DViewInput input)
   {
      for (RDXVisualizer visualizer : visualizers)
      {
         if (visualizer.isActive())
            visualizer.processImGuiInput(input);
      }
   }

   public void renderImGuiWidgets()
   {
      ImGui.setNextItemWidth(-1);
      ImGui.inputTextWithHint("##searchPerceptionVisualizers", "Search visualizers...", filter);
      String search = filter.get().trim().toLowerCase(Locale.ROOT);

      // Closing a visualizer's panel turns it off and the heartbeat follows whether it is on, so do it for every grouped
      // visualizer every frame, also when its group is folded or filtered out
      for (RDXVisualizer visualizer : visualizersInAddedOrder)
         if (visualizer.getGroup() != null)
            visualizer.updatePanelLinkAndHeartbeat();

      for (String group : getGroupsInOrder())
         renderGroup(group, search);

      renderUngroupedVisualizers(search);
   }

   private List<String> getGroupsInOrder()
   {
      LinkedHashSet<String> groups = new LinkedHashSet<>();
      Set<String> registered = new HashSet<>();
      for (RDXVisualizer visualizer : visualizersInAddedOrder)
         if (visualizer.getGroup() != null)
            registered.add(visualizer.getGroup());

      for (String group : groupOrder)
         if (registered.contains(group))
            groups.add(group);
      for (RDXVisualizer visualizer : visualizersInAddedOrder)
         if (visualizer.getGroup() != null)
            groups.add(visualizer.getGroup());
      return new ArrayList<>(groups);
   }

   private List<RDXVisualizer> getVisualizersInGroup(String group)
   {
      List<RDXVisualizer> members = new ArrayList<>();
      for (RDXVisualizer visualizer : visualizersInAddedOrder)
         if (group.equals(visualizer.getGroup()))
            members.add(visualizer);
      return members;
   }

   private static boolean matches(String search, String text)
   {
      return search.isEmpty() || text.toLowerCase(Locale.ROOT).contains(search);
   }

   private void renderGroup(String group, String search)
   {
      List<RDXVisualizer> members = getVisualizersInGroup(group);
      List<RDXVisualizer> shownMembers = new ArrayList<>();
      for (RDXVisualizer visualizer : members)
         if (matches(search, group) || matches(search, visualizer.getDisplayName()))
            shownMembers.add(visualizer);
      if (shownMembers.isEmpty())
         return;

      boolean anyActive = false;
      for (RDXVisualizer visualizer : members)
         anyActive |= visualizer.isActive();

      ImGui.spacing();
      groupActive.set(anyActive);
      if (ImGui.checkbox("##groupActive" + group, groupActive))
         setGroupActive(group, members, groupActive.get());
      ImGuiTools.previousWidgetTooltip(anyActive ? "Turn off everything in " + group : "Turn on " + group);
      ImGui.sameLine();

      // A group with something on starts unfolded
      int headerFlags = ImGuiTreeNodeFlags.None;
      if (groupsRenderedBefore.add(group) && anyActive)
         headerFlags = ImGuiTreeNodeFlags.DefaultOpen;
      float headerCursorY = ImGui.getCursorPosY();
      boolean open = ImGui.collapsingHeader(group + "##perceptionGroup", headerFlags);
      float afterHeaderCursorY = ImGui.getCursorPosY();
      renderRightAligned(headerCursorY, getGroupSummary(members), ImGuiTools.WHITE, ImGuiTools.GRAY);
      ImGui.setCursorPosY(afterHeaderCursorY);

      String problem = getGroupProblem(group, members);
      if (problem != null)
      {
         ImGui.indent();
         ImGui.textColored(ImGuiTools.DARK_ORANGE, problem);
         ImGui.unindent();
      }

      if (open)
      {
         ImGui.indent();
         for (RDXVisualizer visualizer : shownMembers)
            renderRow(visualizer);
         ImGui.unindent();
      }
   }

   private void setGroupActive(String group, List<RDXVisualizer> members, boolean active)
   {
      if (!active)
      {
         Set<RDXVisualizer> wereActive = new HashSet<>();
         for (RDXVisualizer visualizer : members)
         {
            if (visualizer.isActive())
            {
               wereActive.add(visualizer);
               visualizer.setActiveFromUser(false);
            }
         }
         activeBeforeGroupTurnedOff.put(group, wereActive);
         return;
      }

      // Turn back on what was on; the first time, everything but images, which open their own windows
      Set<RDXVisualizer> toTurnOn = activeBeforeGroupTurnedOff.getOrDefault(group, Set.of());
      if (toTurnOn.isEmpty())
      {
         toTurnOn = new HashSet<>();
         for (RDXVisualizer visualizer : members)
            if (!(visualizer instanceof RDXROS2ImageVisualizer<?>))
               toTurnOn.add(visualizer);
         if (toTurnOn.isEmpty())
            toTurnOn.addAll(members);
      }
      for (RDXVisualizer visualizer : toTurnOn)
         visualizer.setActiveFromUser(true);
   }

   private void renderRow(RDXVisualizer visualizer)
   {
      rowActive.set(visualizer.isActive());
      if (ImGui.checkbox(visualizer.labels.get("##RowActive"), rowActive))
         visualizer.setActiveFromUser(rowActive.get());
      ImGui.sameLine();
      float rowCursorY = ImGui.getCursorPosY();
      // While on, the name unfolds the visualizer's settings, folded by default, so tuning stays out of the way
      boolean settingsOpen = false;
      if (visualizer.isActive())
         settingsOpen = ImGui.treeNodeEx(visualizer.labels.get(visualizer.getDisplayName(), "settings"), ImGuiTreeNodeFlags.None);
      else
         ImGui.textDisabled(visualizer.getDisplayName());
      String tooltip = visualizer.getTopicsTooltip();
      if (!tooltip.isEmpty())
         ImGuiTools.previousWidgetTooltip(tooltip);
      float afterRowCursorY = ImGui.getCursorPosY();

      String rate = getRowRate(visualizer);
      int color = ImGuiTools.GRAY;
      if (visualizer.isActive() && visualizer.hasFrequency())
         color = visualizer.getFrequencyHz() >= 1.0 ? ImGuiTools.DARK_GREEN : ImGuiTools.DARK_ORANGE;
      renderRightAligned(rowCursorY, rate, color, color);
      ImGui.setCursorPosY(afterRowCursorY);

      if (settingsOpen)
      {
         visualizer.renderSettingsWidgets();
         ImGui.treePop();
      }
   }

   /** @return "14 Hz", "off", "no data", "starting", or empty for a visualizer that has no topic */
   private static String getRowRate(RDXVisualizer visualizer)
   {
      if (!visualizer.isActive())
         return "off";
      if (!visualizer.hasFrequency())
         return "";
      double frequency = visualizer.getFrequencyHz();
      if (frequency >= 1.0)
         return "%d Hz".formatted(Math.round(frequency));
      return visualizer.getSecondsActive() < NO_DATA_GRACE_PERIOD ? "starting" : "no data";
   }

   /** @return the highest rate of the rows that are on, "off" when none is on, "no data" when the ones on get nothing */
   private static String getGroupSummary(List<RDXVisualizer> members)
   {
      boolean anyActive = false;
      boolean anyActiveWithFrequency = false;
      double highestFrequency = 0.0;
      for (RDXVisualizer visualizer : members)
      {
         if (!visualizer.isActive())
            continue;
         anyActive = true;
         if (visualizer.hasFrequency())
         {
            anyActiveWithFrequency = true;
            highestFrequency = Math.max(highestFrequency, visualizer.getFrequencyHz());
         }
      }
      if (!anyActive)
         return "off";
      if (!anyActiveWithFrequency)
         return "";
      return highestFrequency >= 1.0 ? "%d Hz".formatted(Math.round(highestFrequency)) : "no data";
   }

   /** @return what is wrong with the group in operator words, or null when nothing is */
   private static String getGroupProblem(String group, List<RDXVisualizer> members)
   {
      for (RDXVisualizer visualizer : members)
      {
         if (visualizer.isActive() && visualizer.hasFrequency() && visualizer.getFrequencyHz() < 1.0 && visualizer.getSecondsActive() >= NO_DATA_GRACE_PERIOD)
         {
            String hint = visualizer.getNoDataHint();
            if (hint == null)
               hint = "Check that the %s is running.".formatted(group.toLowerCase(Locale.ROOT));
            return "No messages for %s. %s".formatted(visualizer.getDisplayName().toLowerCase(Locale.ROOT), hint);
         }
      }
      return null;
   }

   /** Draws text at the right edge of the line that started at {@code lineCursorY}, colored by whether it is a rate. */
   private static void renderRightAligned(float lineCursorY, String text, int rateColor, int otherColor)
   {
      if (text.isEmpty())
         return;
      ImGui.setCursorPosY(lineCursorY + ImGui.getStyle().getFramePaddingY());
      float x = ImGui.getWindowContentRegionMaxX() - ImGuiTools.calcTextSizeX(text) - ImGui.getStyle().getFramePaddingX();
      ImGui.setCursorPosX(Math.max(ImGui.getCursorPosX(), x));
      ImGui.textColored(text.endsWith("Hz") ? rateColor : otherColor, text);
   }

   /** Visualizers without a group, in the old flat style, so apps that set no groups look as before */
   private void renderUngroupedVisualizers(String search)
   {
      List<RDXVisualizer> ungrouped = new ArrayList<>();
      for (RDXVisualizer visualizer : visualizers)
         if (visualizer.getGroup() == null)
            ungrouped.add(visualizer);
      if (ungrouped.isEmpty())
         return;

      double longestVisualizerNameLength = 0.0;
      for (RDXVisualizer visualizer : ungrouped)
         longestVisualizerNameLength = Math.max(longestVisualizerNameLength, ImGuiTools.calcTextSizeX(visualizer.getTitle()));
      boolean renderRightContext = (ImGui.getWindowSizeX() - 120) > longestVisualizerNameLength;

      // Pinned visualizers
      ImGui.separator();
      for (RDXVisualizer visualizer : ungrouped)
         if (visualizer.isPinned())
            visualizer.renderMenuEntry(false, renderRightContext);
      ImGui.separator();

      // All other visualizers in alphabetical order (filtered)
      for (RDXVisualizer visualizer : ungrouped)
         if (!visualizer.isPinned() && matches(search, visualizer.getTitle()))
            visualizer.renderMenuEntry(false, renderRightContext);
   }

   @Override
   public void getRenderables(Array<Renderable> renderables, Pool<Renderable> pool, Set<RDXSceneLevel> sceneLevels)
   {
      for (RDXVisualizer visualizer : visualizers)
      {
         if (visualizer.isActive())
         {
            visualizer.getRenderables(renderables, pool, sceneLevels);
         }
      }
   }

   public void destroy()
   {
      for (RDXVisualizer visualizer : visualizers)
         visualizer.destroy();

      visualizers.clear();
   }
}

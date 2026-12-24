package us.ihmc.rdx.ui.graphics;

import com.badlogic.gdx.graphics.g3d.Renderable;
import com.badlogic.gdx.utils.Array;
import com.badlogic.gdx.utils.Pool;
import imgui.ImGui;
import imgui.flag.ImGuiCond;
import imgui.type.ImBoolean;
import std_msgs.Empty;
import us.ihmc.communication.ros2.ROS2Heartbeat;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Topic;
import us.ihmc.rdx.imgui.ImGuiTools;
import us.ihmc.rdx.imgui.ImGuiUniqueLabelMap;
import us.ihmc.rdx.imgui.RDXPanel;
import us.ihmc.rdx.input.ImGui3DViewInput;
import us.ihmc.rdx.sceneManager.RDXRenderableProvider;
import us.ihmc.rdx.sceneManager.RDXSceneLevel;
import us.ihmc.rdx.ui.graphics.ros2.RDXROS2ImageVisualizer;
import us.ihmc.rdx.ui.graphics.ros2.RDXROS2MultiTopicVisualizer;
import us.ihmc.rdx.ui.graphics.ros2.RDXROS2SingleTopicVisualizer;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.function.Consumer;
import javax.annotation.Nullable;

public abstract class RDXVisualizer implements RDXRenderableProvider
{
   private final ImBoolean active = new ImBoolean(false);
   protected final ImGuiUniqueLabelMap labels = new ImGuiUniqueLabelMap(getClass());
   private final String title;
   private boolean createdYet = false;
   private Set<RDXSceneLevel> sceneLevels = Set.of(RDXSceneLevel.MODEL);
   private final List<Consumer<Boolean>> activenessChangeCallbacks = new ArrayList<>();
   private boolean wasActive = false;

   @Nullable
   private ROS2Heartbeat heartbeat;

   // If this visualizer should be at the top of the list in all visualizers
   private boolean pinned;

   /** Operator-facing group, such as "Head camera". Null renders the visualizer in the old flat list. */
   @Nullable
   private String group;
   /** Operator-facing row name inside the group, such as "Point cloud". The title stays the ID and image panel name. */
   @Nullable
   private String displayName;
   /** Says what to check when the visualizer is on but gets no messages, in operator words. */
   @Nullable
   private String noDataHint;
   private long activatedTimeMillis = System.currentTimeMillis();

   public RDXVisualizer(String title)
   {
      this.title = title;
   }

   public void createRequestHeartbeat(ROS2Node node, ROS2Topic<Empty> heartbeatTopic)
   {
      heartbeat = new ROS2Heartbeat(node, heartbeatTopic);
      heartbeat.setAlive(isActive());
   }

   public boolean hasHeartbeat()
   {
      return heartbeat != null;
   }

   @Nullable
   public ROS2Heartbeat getHeartbeat()
   {
      return heartbeat;
   }

   public void create()
   {
      createdYet = true;
   }

   protected void renderMenuEntry(boolean collapse, boolean renderRightContext)
   {
      StringBuilder rightAlignedContextText = new StringBuilder();
      StringBuilder rightAlignedContextTextTooltip = new StringBuilder();

      if (this instanceof RDXROS2SingleTopicVisualizer<?> topicVisualizer)
      {
         rightAlignedContextText.append(topicVisualizer.getFrequency().getText());
         rightAlignedContextTextTooltip.append(topicVisualizer.getTopic().getName());
      }
      else if (this instanceof RDXROS2MultiTopicVisualizer multiTopicVisualizer)
      {
         for (ROS2Topic<?> topic : multiTopicVisualizer.getTopics())
         {
            rightAlignedContextText.append(multiTopicVisualizer.getFrequency(topic).getText());
            rightAlignedContextTextTooltip.append(topic.getName()).append("\n");
         }
      }

      if (ImGui.checkbox(labels.get("##Active"), active))
         setActiveFromUser(active.get());
      ImGui.sameLine();

      if (collapse)
         ImGui.setNextItemOpen(false, ImGuiCond.Always);
      float preHeaderCursorY = ImGui.getCursorPosY();
      if (ImGui.collapsingHeader(labels.get(title)))
      {
         ImGui.indent();
         renderSettingsWidgets();
         ImGui.unindent();
      }
      float postHeaderCursorY = ImGui.getCursorPosY();
      if (renderRightContext)
      {
         ImGui.setCursorPosY(preHeaderCursorY + (ImGui.getTextLineHeight() / 2) - 2);
         ImGuiTools.rightAlignText(rightAlignedContextText.toString());
         ImGui.setCursorPosY(postHeaderCursorY);
         ImGuiTools.previousWidgetTooltip(rightAlignedContextTextTooltip.toString());
      }

      updatePanelLinkAndHeartbeat();
   }

   /** Turns the visualizer on or off as the operator asked, showing or hiding its panel along with it. */
   public void setActiveFromUser(boolean active)
   {
      setActive(active);

      // Image visualizers show their window in setActive, minding "Subscription only"
      if (getPanel() != null && !(this instanceof RDXROS2ImageVisualizer<?>))
         getPanel().getIsShowing().set(active);
   }

   /**
    * Call once per frame while the visualizer list is drawn: closing a visualizer's own panel turns the visualizer off,
    * and the request heartbeat follows whether it is on.
    */
   public void updatePanelLinkAndHeartbeat()
   {
      if (getPanel() != null)
      {
         boolean deactivate = !getPanel().getIsShowing().get();

         if (this instanceof RDXROS2ImageVisualizer<?> imageVisualizer)
            deactivate &= !imageVisualizer.getSubscriptionOnly().get();

         if (deactivate)
            setActive(false);
      }

      updateHeartbeat();
   }

   /** The visualizer's own settings, shown under its row in the flat list or in the panel's Developer section. */
   public void renderSettingsWidgets()
   {
      renderImGuiWidgets();
      renderImGuiWidgetsPost();
   }

   /** @return whether this visualizer receives messages on a ROS 2 topic, so it has a rate to show */
   public boolean hasFrequency()
   {
      return this instanceof RDXROS2SingleTopicVisualizer<?> || this instanceof RDXROS2MultiTopicVisualizer;
   }

   /** @return the message rate in Hz, the highest of its topics for a multi topic visualizer, or NaN without a topic */
   public double getFrequencyHz()
   {
      if (this instanceof RDXROS2SingleTopicVisualizer<?> topicVisualizer)
         return topicVisualizer.getFrequency().getFrequencyHz();

      if (this instanceof RDXROS2MultiTopicVisualizer multiTopicVisualizer)
      {
         double highest = 0.0;
         for (ROS2Topic<?> topic : multiTopicVisualizer.getTopics())
            highest = Math.max(highest, multiTopicVisualizer.getFrequency(topic).getFrequencyHz());
         return highest;
      }

      return Double.NaN;
   }

   /** @return the topic names and their rates, one per line, for a tooltip; empty without a topic */
   public String getTopicsTooltip()
   {
      StringBuilder tooltip = new StringBuilder();
      if (this instanceof RDXROS2SingleTopicVisualizer<?> topicVisualizer)
      {
         tooltip.append(topicVisualizer.getTopic().getName()).append(": ").append(topicVisualizer.getFrequency().getText().trim());
      }
      else if (this instanceof RDXROS2MultiTopicVisualizer multiTopicVisualizer)
      {
         for (ROS2Topic<?> topic : multiTopicVisualizer.getTopics())
         {
            if (!tooltip.isEmpty())
               tooltip.append("\n");
            tooltip.append(topic.getName()).append(": ").append(multiTopicVisualizer.getFrequency(topic).getText().trim());
         }
      }
      return tooltip.toString();
   }

   /** @return how long the visualizer has been on, in seconds, so a stream gets time to start before it is reported missing */
   public double getSecondsActive()
   {
      return isActive() ? (System.currentTimeMillis() - activatedTimeMillis) / 1000.0 : 0.0;
   }

   public void calculate3DViewPick(ImGui3DViewInput input)
   {

   }

   public void processImGuiInput(ImGui3DViewInput input)
   {

   }

   public abstract void renderImGuiWidgets();

   public void renderImGuiWidgetsPost()
   {

   }

   /**
    * Only called when active.
    */
   public void update()
   {
      if (!createdYet)
      {
         create();
      }
   }

   /** Some classes have weird heartbeats and need to override this. */
   public void updateHeartbeat()
   {
      if (heartbeat != null)
         heartbeat.setAlive(isActive());
   }

   /**
    * It is assumed by extending classes that this will be called when the active
    * state changes.
    */
   public void setActive(boolean active)
   {
      this.active.set(active);

      if (active != wasActive)
      {
         wasActive = active;
         if (active)
            activatedTimeMillis = System.currentTimeMillis();
         for (Consumer<Boolean> activenessChangeCallback : activenessChangeCallbacks)
            activenessChangeCallback.accept(active);
      }
   }

   public boolean isActive()
   {
      return active.get();
   }

   /**
    * Only called when active.
    */
   @Override
   public void getRenderables(Array<Renderable> renderables, Pool<Renderable> pool, Set<RDXSceneLevel> sceneLevels)
   {

   }

   public void setSceneLevels(RDXSceneLevel... sceneLevels)
   {
      this.sceneLevels = Set.of(sceneLevels);
   }

   public boolean sceneLevelCheck(Set<RDXSceneLevel> sceneLevels)
   {
      for (RDXSceneLevel sceneLevel : this.sceneLevels)
         if (sceneLevels.contains(sceneLevel))
            return true;
      return false;
   }

   public void addActivenessChangeCallback(Consumer<Boolean> activenessChangeCallback)
   {
      activenessChangeCallbacks.add(activenessChangeCallback);
   }

   @Nullable
   public RDXPanel getPanel()
   {
      return null;
   }

   public void destroy()
   {
      if (heartbeat != null)
         heartbeat.destroy();
   }

   public String getTitle()
   {
      return title;
   }

   public void setPinned(boolean pinned)
   {
      this.pinned = pinned;
   }

   public boolean isPinned()
   {
      return pinned;
   }

   /**
    * Puts this visualizer in an operator-facing group of the Perception Visualizers panel.
    *
    * @param group       the group, in operator words, such as "Head camera"
    * @param displayName the row name in the group, such as "Point cloud"
    */
   public void setGroup(String group, String displayName)
   {
      this.group = group;
      this.displayName = displayName;
   }

   @Nullable
   public String getGroup()
   {
      return group;
   }

   /** @return the row name in its group, or the title when it has none */
   public String getDisplayName()
   {
      return displayName == null ? title : displayName;
   }

   /** @param noDataHint what to check when no messages arrive, in operator words, such as "Check that the head camera is running." */
   public void setNoDataHint(String noDataHint)
   {
      this.noDataHint = noDataHint;
   }

   @Nullable
   public String getNoDataHint()
   {
      return noDataHint;
   }
}
